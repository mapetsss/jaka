#include "jaka_driver/compliance_operation.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <cerrno>
#include <algorithm>
#include <sys/stat.h>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unistd.h>
namespace jaka_driver {
namespace {
const std::vector<std::string> fields={"sensor_compensation","compliance_type",
  "compliance_linear_speed_limit_mm_s","compliance_angular_speed_limit_rad_s",
  "approach_linear_speed_limit_mm_s","approach_angular_speed_limit_rad_s"};
const std::vector<std::string> groups={"set_compliant_speed_limit","set_approach_speed_limit","set_compliant_type"};
int64_t wall_ns() {return std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::system_clock::now().time_since_epoch()).count();}
bool healthy(const ControllerDiagnostic & f) {return f.valid && !f.sdk_read_error &&
  !f.controller_code && f.motion_state==0 && f.power_state==1 &&
  f.servo_state==1 && f.collision_state==0;}
bool diagnostic_fault(const ControllerDiagnostic & f) {
  return ((f.valid || f.controller_status_valid) && f.controller_code!=0) ||
    (f.valid && (f.motion_state!=0 || f.power_state!=1 || f.servo_state!=1 || f.collision_state!=0));
}
bool finite_values(const ComplianceJson & value, std::string & path) {
  if (value.isDouble() && !std::isfinite(value.asDouble())) return false;
  if (value.isArray()) {
    for (Json::ArrayIndex i=0; i<value.size(); ++i) {
      std::string child;
      if (!finite_values(value[i],child)) {path="["+std::to_string(i)+"]"+child; return false;}
    }
  } else if (value.isObject()) {
    for (const auto & key:value.getMemberNames()) {
      std::string child;
      if (!finite_values(value[key],child)) {path="."+key+child; return false;}
    }
  }
  return true;
}
void sync_directory(const std::filesystem::path & p) {
  int fd=::open(p.c_str(),O_RDONLY|O_DIRECTORY);
  if(fd<0) throw std::runtime_error("journal directory open failed");
  const int result=::fsync(fd);::close(fd);
  if(result!=0) throw std::runtime_error("journal directory fsync failed");
}
}
int64_t compliance_now_ns() {return std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::steady_clock::now().time_since_epoch()).count();}
std::string compliance_json_text(const ComplianceJson & value) {
  Json::StreamWriterBuilder b;b["indentation"]="";return Json::writeString(b,value);
}
ComplianceJson compliance_parse_json(const std::string & text) {
  Json::CharReaderBuilder b;b["rejectDupKeys"]=true;
  ComplianceJson value;std::string error;std::istringstream input(text);
  if(!Json::parseFromStream(b,input,&value,&error)) throw std::runtime_error("invalid JSON: "+error);
  return value;
}
ComplianceJson diagnostic_json(const ControllerDiagnostic & f) {
  const auto &reader=massage_msgs::host_clock::feedback_reader_id();
  ComplianceJson j; j["host_id"]=massage_msgs::host_clock::host_id();j["boot_id"]=massage_msgs::host_clock::boot_id();j["reader_instance_id"]=reader;
  j["sequence"]=Json::UInt64(f.sequence);j["session_epoch"]=Json::UInt64(f.session_epoch);
  j["read_monotonic_ns"]=Json::Int64(f.read_monotonic_ns);j["read_unix_ns"]=Json::Int64(f.read_unix_ns);
  j["valid"]=f.valid;j["sdk_read_error"]=f.sdk_read_error;
  const bool controller_valid=f.valid || f.controller_status_valid;
  j["controller_code_valid"]=controller_valid;
  j["controller_code"]=controller_valid?ComplianceJson(f.controller_code):ComplianceJson();
  j["controller_text"]=controller_valid?ComplianceJson(f.controller_text):ComplianceJson();
  j["motion_state"]=f.motion_state;j["power_state"]=f.power_state;
  j["servo_state"]=f.servo_state;j["collision_state"]=f.collision_state;
  j["hardware_time"]=ComplianceJson();j["hardware_sequence"]=ComplianceJson();return j;
}
const char * compliance_result_name(ComplianceResult r) {
  switch(r) {
    case ComplianceResult::Preparing:return "preparing_no_write_yet";
    case ComplianceResult::Rejected:return "rejected_before_write";
    case ComplianceResult::Acknowledged:return "configuration_acknowledged_observation_pending";
    case ComplianceResult::Observed:return "observed_configuration_confirmed_not_physical_calibration";
    case ComplianceResult::AdoptedWithDiagnostic:return "adopted_values_with_diagnostic";
    case ComplianceResult::Partial:return "partial_execution";
    case ComplianceResult::Uncertain:return "possibly_executed_unconfirmed";
    case ComplianceResult::ObservationIncomplete:return "observation_incomplete";
  }return "unknown";
}
ComplianceJournal::ComplianceJournal(const std::filesystem::path & p):directory_(p) {
  if(p.empty())throw std::runtime_error("journal root is required");
  std::filesystem::create_directories(p.parent_path());
  if(!std::filesystem::create_directory(p))throw std::runtime_error("operation directory exists");
  ::chmod(p.c_str(),0700);
  for (auto parent=p.parent_path(); !parent.empty(); parent=parent.parent_path()) {
    sync_directory(parent);
    if (parent==parent.root_path()) break;
  }
}
void ComplianceJournal::put(const std::string & name,const ComplianceJson & value) const {
  if(name.empty() || name.find('/')!=std::string::npos)throw std::runtime_error("invalid journal name");
  const auto data=compliance_json_text(value)+"\n";
  int fd=::open((directory_/name).c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);
  if(fd<0)throw std::runtime_error("exclusive journal write failed: "+name);
  std::size_t offset=0;
  while(offset<data.size()) {auto n=::write(fd,data.data()+offset,data.size()-offset);
    if(n<0 && errno==EINTR)continue;
    if(n<=0){::close(fd);throw std::runtime_error("journal write failed: "+name);}offset+=n;}
  const int result=::fsync(fd);::close(fd);
  if(result!=0)throw std::runtime_error("journal file fsync failed: "+name);
  sync_directory(directory_);
}
bool compliance_request_valid(const ComplianceJson & r,std::string & reason) {
  if(!r.isObject()){reason="request must be an object";return false;}
  if(r.isMember("local_input_error")){reason=r["local_input_error"].asString();return false;}
  for(std::size_t i=0;i<fields.size();++i) {
    const auto & v=r[fields[i]];
    if(!v.isNumeric() || !std::isfinite(v.asDouble()) || v.asDouble()<0) {
      reason="missing, nonfinite or negative field: "+fields[i];return false;}
    if(i<2 && (!v.isInt() || v.asInt()>(i==0?1:2))) {reason="invalid enumeration: "+fields[i];return false;}
  }
  if(r.isMember("selected_groups")) {
    if(!r["selected_groups"].isArray() || r["selected_groups"].empty()) {reason="empty selected groups";return false;}
    std::vector<std::string> seen;
    for(const auto & g:r["selected_groups"]) {
      if(!g.isString() || std::find(groups.begin(),groups.end(),g.asString())==groups.end() ||
        std::find(seen.begin(),seen.end(),g.asString())!=seen.end()) {reason="unknown or repeated write group";return false;}
      seen.push_back(g.asString());
    }
  }
  if(r.isMember("restore_of_operation_id") && !r["restore_of_operation_id"].asString().empty() &&
    !r["expected_current_context"].isObject()) {reason="restore requires full expected current context";return false;}
  return true;
}
ComplianceJson compliance_configuration(const ComplianceJson & context) {
  ComplianceJson r;
  for(const auto & name:{"get_compliant_type","get_compliant_speed_limit","get_approach_speed_limit"}) {
    const auto & g=context["reads"][name];
    if(g["valid"].asBool())for(const auto & k:g["value"].getMemberNames())r[k]=g["value"][k];
  }return r;
}
bool compliance_matches(const ComplianceJson & request,const ComplianceJson & actual,std::string & reason) {
  for(const auto & k:fields) {
    if(!actual.isMember(k) || !actual[k].isNumeric() || !std::isfinite(actual[k].asDouble())) {
      reason="unavailable/nonfinite readback: "+k;return false;}
    // No device resolution was documented for these speeds. Exact finite comparison
    // is a conservative configuration contract, not an invented physical tolerance.
    if(actual[k].asDouble()!=request[k].asDouble()) {reason="readback mismatch: "+k;return false;}
  }return true;
}
struct ComplianceOperations::Operation {
  std::string id,reason,failed_step,journal_error;
  ComplianceResult result{ComplianceResult::Preparing};
  ComplianceJson request,before,actual,plan{Json::arrayValue},steps{Json::arrayValue},diagnostics{Json::arrayValue},
    frames{Json::arrayValue},prior_diagnostics{Json::arrayValue};
  std::unique_ptr<ComplianceJournal> journal;
  int64_t start_ns{0},ack_ns{0},last_ns{0},observation_end_ns{0};
  uint64_t epoch{0},start_sequence{0},interrupt_generation{0};
  unsigned state_revision{0},writes_started{0};
  bool coverage_lost{false},matched{false},reused_lease{false};
};
ComplianceOperations::ComplianceOperations(ComplianceDevice & d,std::mutex & sm,
  const std::atomic<bool> & li,std::atomic<ControlOwner> & owner,std::filesystem::path root,
  double seconds,double gap,std::size_t capacity,std::function<int64_t()> now):device_(d),sdk_mutex_(sm),logged_in_(li),
  owner_(owner),root_(std::move(root)),observation_ns_(seconds*1e9),maximum_gap_ns_(gap*1e9),capacity_(capacity),now_(std::move(now)) {
  if(!std::isfinite(seconds)||seconds<=0||!std::isfinite(gap)||gap<=0||capacity<2)
    throw std::invalid_argument("invalid compliance observation policy");
}
void ComplianceOperations::save_locked(Operation & op,const std::string & name,const ComplianceJson & value) {
  if(!op.journal || !op.journal_error.empty())throw std::runtime_error("operation journal unavailable");
  try {op.journal->put(name,value);}catch(const std::exception & e) {
    op.journal_error=e.what();op.result=op.writes_started?ComplianceResult::Uncertain:ComplianceResult::Rejected;
    op.reason="critical persistence failure: "+op.journal_error;throw;
  }
}
ComplianceJson ComplianceOperations::response_locked(const Operation & op) const {
  ComplianceJson j;j["operation_id"]=op.id;j["result"]=compliance_result_name(op.result);
  j["success"]=op.result==ComplianceResult::Observed;j["reason"]=op.reason;j["failed_step"]=op.failed_step;
  j["request"]=op.request;j["original_context"]=op.before;j["actual_configuration"]=op.actual;
  j["steps"]=op.steps;j["prior_diagnostics"]=op.prior_diagnostics;j["diagnostics"]=op.diagnostics;
  j["observation_frames"]=op.frames;j["coverage_lost"]=op.coverage_lost;
  j["journal_error"]=op.journal_error;j["journal_path"]=op.journal?op.journal->directory().string():"";
  j["planned_writes"]=op.plan;
  j["unexecuted_writes"]=ComplianceJson(Json::arrayValue);
  for (Json::ArrayIndex i=op.writes_started; i<op.plan.size(); ++i) j["unexecuted_writes"].append(op.plan[i]);
  j["writes_started"]=op.writes_started;j["configuration_readback_matched"]=op.matched;
  j["start_monotonic_ns"]=Json::Int64(op.start_ns);j["ack_monotonic_ns"]=Json::Int64(op.ack_ns);
  j["observation_closed_monotonic_ns"]=Json::Int64(op.observation_end_ns);
  j["required_observation_ns"]=Json::Int64(observation_ns_);
  j["physical_compensation_effect"]=Json::nullValue;return j;
}
void ComplianceOperations::conclude_locked(Operation & op,ComplianceResult result,const std::string & reason) {
  op.result=result;op.reason=reason;
  try {save_locked(op,"state-"+std::to_string(++op.state_revision)+".json",response_locked(op));}
  catch(const std::exception &) {}
  if(active_.get()==&op && (op.result==ComplianceResult::Observed ||
    (op.result==ComplianceResult::Rejected&&!op.writes_started&&!op.reused_lease)))
    release_control(owner_,ControlOwner::kConfiguration);
}
ComplianceJson ComplianceOperations::read_locked(Operation * op,const std::string & phase,const std::string & only) {
  ComplianceJson context;context["reads"]=ComplianceJson(Json::objectValue);
  for(auto call:device_.reads()) {
    if (!only.empty() && only!=call.name) continue;
    ComplianceJson value,record;record["step"]=call.name;record["phase"]=phase;
    const auto start=now_();int code=0;const bool performed=call.prerequisite();
    if(performed){std::lock_guard<std::mutex> sdk_lock(sdk_mutex_);code=call.invoke(value);}
    record["start_monotonic_ns"]=Json::Int64(start);record["end_monotonic_ns"]=Json::Int64(now_());
    record["sdk_return_code"]=performed?ComplianceJson(code):ComplianceJson();
    std::string invalid_path;
    const bool finite=finite_values(value,invalid_path);
    record["valid"]=performed && code==0 && finite;
    record["value"]=record["valid"].asBool()?value:ComplianceJson();
    if (performed && code==0 && !finite) {
      record["local_error"]="SDK returned nonfinite data at "+invalid_path;
      record["raw_value_nonfinite_serialized_as_null"]=value;
    }
    if(!performed)record["local_error"]="prerequisite getter unavailable; no SDK call executed";
    context["reads"][call.name]=record;
    if(op) {std::lock_guard<std::mutex> lock(mutex_);op->steps.append(record);
      save_locked(*op,phase+"-"+call.name+".json",record);}
  }context["identity"]=device_.identity();context["completed_monotonic_ns"]=Json::Int64(now_());return context;
}
ComplianceJson ComplianceOperations::read_context() {
  std::unique_lock<std::mutex> reading(configure_mutex_,std::try_to_lock);
  if (!reading.owns_lock()) throw std::runtime_error("configuration currently executing; read snapshot refused");
  if(!logged_in_.load())throw std::runtime_error("SDK is not logged in");
  return read_locked(nullptr,"read_only");
}
ComplianceJson ComplianceOperations::configure(const ComplianceJson & request) {
  std::unique_lock<std::mutex> configure_lock(configure_mutex_,std::try_to_lock);
  auto op=std::make_shared<Operation>();
  {std::lock_guard<std::mutex> lock(mutex_);op->start_ns=now_();
    op->last_ns=op->start_ns;
    op->id="compliance-"+std::to_string(::getpid())+"-"+std::to_string(op->start_ns)+"-"+std::to_string(++counter_);
    op->request=request;op->epoch=epoch_;op->start_sequence=sequence_;
    op->interrupt_generation=interrupt_counter_.load();
    for(const auto & f:history_)if(diagnostic_fault(f))op->prior_diagnostics.append(diagnostic_json(f));
    operations_[op->id]=op;
    while (operations_.size()>32) {
      auto old=std::find_if(operations_.begin(),operations_.end(),[&](const auto & item) {
        return item.second!=active_ && item.second!=op;
      });
      if (old==operations_.end()) break;
      operations_.erase(old); // Durable operation directories remain independently readable.
    }
  }
  std::shared_ptr<Operation> previous;
  bool acquired=false;
  try {
    std::string reason;
    if(root_.empty() || !root_.is_absolute())throw std::runtime_error("absolute operation journal root required");
    {std::lock_guard<std::mutex> lock(mutex_);
      op->journal=std::make_unique<ComplianceJournal>(root_/op->id);
      ComplianceJson identity=device_.identity();identity["request"]=request;identity["operation_id"]=op->id;
      identity["created_unix_ns"]=Json::Int64(wall_ns());identity["hidden_calibration_exportable"]=false;
      save_locked(*op,"identity-request.json",identity);
    }
    if(!configure_lock.owns_lock())throw std::runtime_error("another configuration callback is running");
    if(!compliance_request_valid(request,reason))throw std::runtime_error(reason);
    if(!logged_in_.load())throw std::runtime_error("SDK is not logged in");
    acquired=try_acquire_control(owner_,ControlOwner::kConfiguration);
    if(!acquired) {
      std::lock_guard<std::mutex> lock(mutex_);
      if(owner_.load()==ControlOwner::kConfiguration && active_ &&
        request["restore_of_operation_id"].asString()==active_->id && request["expected_current_context"].isObject()) {
        if (active_->result==ComplianceResult::Preparing ||
            (active_->ack_ns && !active_->observation_end_ns))
          throw std::runtime_error("previous operation observation still open; finish read-only query before explicit recovery");
        acquired=true;op->reused_lease=true;
      }else throw std::runtime_error(std::string("control owned by ")+control_owner_name(owner_.load()));
    }
    {std::lock_guard<std::mutex> lock(mutex_);
      if(active_ && active_->result!=ComplianceResult::Observed && active_->result!=ComplianceResult::Rejected && !op->reused_lease)
        throw std::runtime_error("previous operation unresolved; explicit audited recovery required");
      previous=active_;active_=op;
      for (const auto & call:device_.writes(request)) {
        ComplianceJson item;item["step"]=call.name;item["parameters"]=call.parameters;op->plan.append(item);
      }
    }
    auto context=read_locked(op.get(),"before");
    {std::lock_guard<std::mutex> lock(mutex_);op->before=context;
      ComplianceJson baseline;baseline["original_context"]=context;baseline["request"]=request;
      baseline["write_allowlist"]=op->plan;
      baseline["units"]="speeds:mm/s,rad/s; toolTCP/COM:mm; payload:kg; force:N; torque:N*m";
      baseline["hidden_zero_and_calibration"]=Json::nullValue;
      baseline["previous_diagnostics"]=op->prior_diagnostics;
      save_locked(*op,"baseline.json",baseline);
      for(const auto & g:context["reads"].getMemberNames())if(!context["reads"][g]["valid"].asBool())
        throw std::runtime_error("original readback unavailable: "+g);
      const auto & status=context["reads"]["get_robot_status_simple"]["value"];
      const auto & motion=context["reads"]["get_motion_status"]["value"];
      if (!status["controller_code"].isInt() || status["controller_code"].asInt()!=0 ||
          !status["powered_on"].isBool() || !status["powered_on"].asBool() ||
          !status["enabled"].isBool() || !status["enabled"].asBool() ||
          !motion["inpos"].isBool() || !motion["inpos"].asBool() ||
          !motion["estop"].isBool() || motion["estop"].asBool() ||
          !motion["collision"].isBool() || motion["collision"].asBool() ||
          !motion["on_limit"].isBool() || motion["on_limit"].asBool() ||
          !motion["queue"].isInt() || motion["queue"].asInt()!=0 ||
          !motion["active_queue"].isInt() || motion["active_queue"].asInt()!=0)
        throw std::runtime_error("immediate baseline is not powered, enabled, stopped and fault-free");
      if (context["reads"].isMember("is_in_drag_mode") &&
          context["reads"]["is_in_drag_mode"]["value"]["enabled"]!=false)
        throw std::runtime_error("drag mode must be off");
      if (context["reads"].isMember("get_program_state") &&
          context["reads"]["get_program_state"]["value"]["idle"]!=true)
        throw std::runtime_error("program state must be idle");
      std::string original_invalid;
      if (!compliance_request_valid(compliance_configuration(context),original_invalid))
        throw std::runtime_error("invalid original configuration: "+original_invalid);
      if(history_.empty() || !healthy(history_.back()) || now_()-history_.back().read_monotonic_ns>maximum_gap_ns_)
        throw std::runtime_error("no fresh healthy diagnostic baseline");
      const auto & force=context["reads"]["get_ft_ctrl_mode"]["value"]["enabled"];
      if(!force.isBool() || force.asBool())throw std::runtime_error("requires force mode off");
      if(request.isMember("expected_current_context")) {
        // Compare values/validity, not read times, which necessarily change.
        if (request["expected_current_context"]["identity"]!=context["identity"])
          throw std::runtime_error("runtime/SDK/assembly identity changed since restore plan");
        auto expected=request["expected_current_context"]["reads"];
        for(const auto & k:context["reads"].getMemberNames())
          if(expected[k]["valid"]!=context["reads"][k]["valid"] || expected[k]["value"]!=context["reads"][k]["value"])
            throw std::runtime_error("current configuration changed since restore plan: "+k);
      }
      const auto rejection=device_.compatibility_rejection();if(!rejection.empty())throw std::runtime_error(rejection);
    }
    unsigned index=0;
    for(auto call:device_.writes(request)) {
      const auto label=std::to_string(++index)+"-"+call.name;
      {std::lock_guard<std::mutex> lock(mutex_);
        op->failed_step=call.name;
        if (now_()-op->last_ns>maximum_gap_ns_) op->coverage_lost=true;
        if((interrupt_counter_.load()!=op->interrupt_generation) || !op->diagnostics.empty() || op->coverage_lost || !logged_in_.load() || owner_.load()!=ControlOwner::kConfiguration)
          throw std::runtime_error("diagnostic, interrupt, coverage or ownership changed; remaining writes not executed");
        ComplianceJson intent;intent["step"]=call.name;intent["parameters"]=call.parameters;
        intent["intent_monotonic_ns"]=Json::Int64(now_());intent["crash_semantics"]="may execute after durable intent; missing return is UNKNOWN";
        save_locked(*op,"intent-"+label+".json",intent);}
      int code;const auto start=now_();
      {std::lock_guard<std::mutex> sdk_lock(sdk_mutex_);
        {std::lock_guard<std::mutex> lock(mutex_);
          if ((interrupt_counter_.load()!=op->interrupt_generation) || !op->diagnostics.empty() || op->coverage_lost ||
              !op->journal_error.empty() || !logged_in_.load() ||
              owner_.load()!=ControlOwner::kConfiguration)
            throw std::runtime_error("stop, diagnostic, persistence or session changed while waiting for SDK; no later write");
          ++op->writes_started;
        }
        code=call.invoke();}
      {std::lock_guard<std::mutex> lock(mutex_);ComplianceJson record;record["step"]=call.name;
        record["phase"]="write";record["sdk_return_code"]=code;record["start_monotonic_ns"]=Json::Int64(start);
        record["end_monotonic_ns"]=Json::Int64(now_());op->steps.append(record);
        save_locked(*op,"return-"+label+".json",record);
        if(code!=0){op->result=ComplianceResult::Partial;op->reason="SDK write failed; call may have changed state; no later write or automatic rollback";break;}}
      const auto getter="get_"+call.name.substr(4);
      auto adopted=read_locked(op.get(),"readback-"+label,getter);
      const auto & record=adopted["reads"][getter];
      bool same=record["valid"].asBool();
      for (const auto & k:record["value"].getMemberNames())
        if (record["value"][k]!=request[k]) same=false;
      {std::lock_guard<std::mutex> lock(mutex_);
        if (!same) {op->failed_step=getter;op->result=ComplianceResult::Uncertain;
          op->reason="per-step readback failed or mismatched; remaining writes stopped";break;}
        op->failed_step.clear();
      }
    }
    auto after=read_locked(op.get(),"after");
    {std::lock_guard<std::mutex> lock(mutex_);op->actual=compliance_configuration(after);
      save_locked(*op,"actual-context.json",after);
      if (now_()-op->last_ns>maximum_gap_ns_) op->coverage_lost=true;
      op->ack_ns=now_();
      std::string mismatch;op->matched=compliance_matches(request,op->actual,mismatch);
      if((interrupt_counter_.load()!=op->interrupt_generation))conclude_locked(*op,ComplianceResult::Uncertain,"stop interrupted operation; no automatic rollback");
      else if(!op->diagnostics.empty() && op->matched && op->failed_step.empty())conclude_locked(*op,ComplianceResult::AdoptedWithDiagnostic,"configuration evidence plus observed diagnostic; physical effect unverified");
      else if(!op->failed_step.empty())conclude_locked(*op,op->result,op->reason);
      else if(!op->matched)conclude_locked(*op,ComplianceResult::Uncertain,mismatch);
      else {op->ack_ns=now_();
        conclude_locked(*op,ComplianceResult::Acknowledged,"SDK configuration acknowledged and readback matched; query this operation for finite observation result");}
      return response_locked(*op);}
  }catch(const std::exception & e) {
    // No setter retry or rollback. A bounded read-only inspection may determine
    // adopted fields after a write failure, but persistence failure forbids more I/O.
    if(op->writes_started && op->journal_error.empty()) {
      try {auto after=read_locked(op.get(),"failure_inspection");std::lock_guard<std::mutex> lock(mutex_);op->actual=compliance_configuration(after);}
      catch(const std::exception &) {}
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (op->writes_started) op->ack_ns=now_();
    conclude_locked(*op,op->writes_started?ComplianceResult::Uncertain:ComplianceResult::Rejected,e.what());
    if (!op->writes_started && op->reused_lease && previous) active_=previous;
    if(acquired && !op->writes_started && !op->reused_lease)release_control(owner_,ControlOwner::kConfiguration);
    return response_locked(*op);
  }
}
ComplianceJson ComplianceOperations::query(const std::string & id) {
  std::lock_guard<std::mutex> lock(mutex_);auto found=operations_.find(id);
  if(found==operations_.end())throw std::runtime_error("operation not found in this driver instance; inspect durable journal after restart");
  auto & op=*found->second;
  apply_interrupt_locked(op);
  if(op.ack_ns && !op.observation_end_ns && now_()-op.ack_ns>=observation_ns_) {
    if(op.last_ns-op.ack_ns<observation_ns_ && now_()-op.ack_ns<observation_ns_+maximum_gap_ns_)
      return response_locked(op);
    op.observation_end_ns=now_();
    if(!op.diagnostics.empty() && op.matched && op.failed_step.empty() && op.result!=ComplianceResult::Uncertain)conclude_locked(op,ComplianceResult::AdoptedWithDiagnostic,"diagnostic in operation scope; subsequent normal frames do not erase it");
    else if(op.result!=ComplianceResult::Acknowledged)conclude_locked(op,op.result,op.reason);
    else if(op.coverage_lost || op.frames.empty() || now_()-op.last_ns>maximum_gap_ns_ || op.last_ns-op.ack_ns<observation_ns_)
      conclude_locked(op,ComplianceResult::ObservationIncomplete,"finite observation coverage insufficient; no success inferred from endpoint state");
    else conclude_locked(op,ComplianceResult::Observed,"configuration readback plus specified finite host observation; not physical compensation calibration");
  }return response_locked(op);
}
ComplianceJson ComplianceOperations::ingest(ControllerDiagnostic f) {
  std::lock_guard<std::mutex> lock(mutex_);f.sequence=++sequence_;if(!f.session_epoch)f.session_epoch=epoch_;
  const bool overflow=history_.size()>=capacity_;if(overflow)history_.pop_front();history_.push_back(f);
  auto event=diagnostic_json(f);
  event["operation_id"]=(active_ && !active_->observation_end_ns && f.read_monotonic_ns>=active_->start_ns)?active_->id:"";
  if(active_) {
    auto & op=*active_;
    apply_interrupt_locked(op);
    if(f.read_monotonic_ns>=op.start_ns && (op.result==ComplianceResult::Preparing ||
      (op.ack_ns && !op.observation_end_ns && op.last_ns<op.ack_ns+observation_ns_))) {
      if(f.session_epoch!=op.epoch || !f.valid || f.sdk_read_error ||
        (op.last_ns && f.read_monotonic_ns-op.last_ns>maximum_gap_ns_) ||
        (overflow && history_.front().sequence>op.start_sequence+1))op.coverage_lost=true;
      if (op.frames.size()>=capacity_) op.coverage_lost=true;
      else op.frames.append(event);
      if (op.last_ns && f.read_monotonic_ns<=op.last_ns) op.coverage_lost=true;
      op.last_ns=f.read_monotonic_ns;
      if(diagnostic_fault(f)) {
        if (op.diagnostics.size()<capacity_) op.diagnostics.append(event);
        else op.coverage_lost=true;
        try {save_locked(op,"diagnostic-"+std::to_string(f.sequence)+".json",event);}catch(const std::exception &) {}
        if(op.ack_ns && op.matched && op.failed_step.empty() && op.result==ComplianceResult::Acknowledged)conclude_locked(op,ComplianceResult::AdoptedWithDiagnostic,"new controller diagnostic associated by time, not unique causation");
      }
    }
  }return event;
}
void ComplianceOperations::interrupt(const std::string & reason) {
  // STOP/disable never waits for the operation journal mutex or fsync. The
  // configuration worker observes the generation; query/ingest persists it.
  std::atomic_store(&interrupt_reason_,std::make_shared<const std::string>(reason));
  interrupt_counter_.fetch_add(1);
}
void ComplianceOperations::apply_interrupt_locked(Operation &op) {
  if(op.result==ComplianceResult::Acknowledged && interrupt_counter_.load()!=op.interrupt_generation) {
    const auto reason=std::atomic_load(&interrupt_reason_);
    conclude_locked(op,ComplianceResult::Uncertain,"stop/disable requested: "+(reason?*reason:"unknown"));
  }
}
void ComplianceOperations::new_session() {
  std::lock_guard<std::mutex> lock(mutex_);++epoch_;
  if(active_)active_->coverage_lost=true;
}
bool ComplianceOperations::blocks_configuration() const {return owner_.load()==ControlOwner::kConfiguration;}
}
