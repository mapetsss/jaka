#include "massage_task/press_trial_recorder.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <yaml-cpp/yaml.h>
#include <openssl/evp.h>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <atomic>
#include <iomanip>
#include <map>
#include <set>
#include <mutex>
#include <sstream>
#include <thread>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>

namespace massage_task
{
namespace
{
using namespace massage_msgs::host_clock;
std::string json_string(const std::string &s)
{
  std::ostringstream out; out << '"';
  for (unsigned char c:s) {
    if (c=='"' || c=='\\') out << '\\' << c;
    else if (c<32) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c);
    else out << c;
  }
  out << '"';return out.str();
}
std::string number(double n)
{
  if (!std::isfinite(n)) return "null";
  std::ostringstream out;out << std::setprecision(17) << n;return out.str();
}
std::string json(const YAML::Node &n)
{
  if (!n || n.IsNull()) return "null";
  if (n.IsMap()) {
    std::string out="{";
    for (const auto &item:n) {if(out.size()>1) out+=',';out+=json_string(item.first.as<std::string>())+":"+json(item.second);}
    return out+"}";
  }
  if (n.IsSequence()) {
    std::string out="[";for(const auto &item:n) {if(out.size()>1)out+=',';out+=json(item);}return out+"]";
  }
  const auto s=n.Scalar();
  if (n.Tag()!="!") {
    if(s=="true" || s=="false") return s;
    char *end=nullptr;errno=0;const double value=std::strtod(s.c_str(),&end);
    if (!s.empty() && end==s.c_str()+s.size() && errno==0) {
      // Keep integer nanoseconds exact; floating point values use finite JSON.
      if(s.find_first_of(".eE")==std::string::npos && s.find_first_not_of("-0123456789")==std::string::npos) return s;
      return number(value);
    }
    if(s==".nan" || s==".inf" || s=="-.inf")return "null";
  }
  return json_string(s);
}
template<class T> std::string ros_json(const T &value)
{return json(YAML::Load(rosidl_generator_traits::to_yaml(value)));}
std::string string_array(const std::vector<std::string> &values)
{std::string out="[";for(const auto &v:values){if(out.size()>1)out+=',';out+=json_string(v);}return out+"]";}
template<class Values> std::string array(const Values &values)
{std::string out="[";for(const auto &v:values){if(out.size()>1)out+=',';out+=number(v);}return out+"]";}
std::string sha256(const std::filesystem::path &path)
{
  std::ifstream in(path,std::ios::binary);if(!in)throw std::runtime_error("digest open failed");
  auto *ctx=EVP_MD_CTX_new();if(!ctx)throw std::runtime_error("digest allocation failed");
  EVP_DigestInit_ex(ctx,EVP_sha256(),nullptr);char bytes[8192];
  while(in){in.read(bytes,sizeof bytes);EVP_DigestUpdate(ctx,bytes,in.gcount());}
  unsigned char digest[EVP_MAX_MD_SIZE];unsigned int length=0;
  EVP_DigestFinal_ex(ctx,digest,&length);EVP_MD_CTX_free(ctx);
  if(!in.eof())throw std::runtime_error("digest read failed");
  std::ostringstream out;for(unsigned int i=0;i<length;++i)out<<std::hex<<std::setw(2)<<std::setfill('0')<<int(digest[i]);
  return out.str();
}
void write_all(int fd,const std::string &text,PressRecordingIo &io)
{
  std::size_t offset=0;while(offset<text.size()) {
    const auto n=io.write(fd,text.data()+offset,text.size()-offset);
    if(n<0 && errno==EINTR)continue;
    if(n<=0)throw std::runtime_error("write failed: "+std::string(std::strerror(errno)));
    offset+=static_cast<std::size_t>(n);
  }
}
std::string process_session()
{
  static const auto id="session-"+std::to_string(unix_ns())+"-"+std::to_string(::getpid());
  return id;
}
std::string optional_string(const std::optional<std::string> &value)
{
  return value ? json_string(*value) : "null";
}
const char *boolean(bool value) {return value ? "true" : "false";}
std::string result_json(const massage_motion::ComplianceResult &result)
{
  return std::string(R"({"success":)")+boolean(result.success)+
    R"(,"error":)"+std::to_string(static_cast<int>(result.error))+
    R"(,"backend_error_code":)"+std::to_string(result.backend_error_code)+
    R"(,"status":)"+std::to_string(static_cast<int>(result.status))+
    R"(,"message":)"+json_string(result.message)+
    R"(,"peak_absolute_wrench":)"+array(result.peak_absolute_wrench)+
    R"(,"peak_joint_displacement":)"+number(result.peak_joint_displacement)+
    R"(,"peak_selected_axis_translation":)"+number(result.peak_selected_axis_translation)+"}";
}
std::string snapshot_json(const massage_motion::ComplianceFeedback &sample)
{
  const bool available=!sample.feedback_source.empty() && sample.feedback_source!="unavailable";
  return std::string(R"({"available":)")+boolean(available)+
    R"(,"feedback_source":)"+json_string(sample.feedback_source)+
    R"(,"session_id":)"+(available ? json_string(sample.session_id) : "null")+
    R"(,"status":)"+std::to_string(static_cast<int>(sample.status))+
    R"(,"stale":)"+boolean(sample.stale)+R"(,"mode_valid":)"+boolean(sample.mode_valid)+
    R"(,"age":)"+number(sample.age)+R"(,"tcp_age":)"+number(sample.tcp_age)+
    R"(,"mode_age":)"+number(sample.mode_age)+
    R"(,"force_enabled":)"+boolean(sample.force_enabled)+
    R"(,"release_active":)"+boolean(sample.release_active)+
    R"(,"stop_confirmed":)"+boolean(sample.stop_confirmed)+
    R"(,"configuration_restored":)"+boolean(sample.configuration_restored)+
    R"(,"unloaded":)"+boolean(sample.unloaded)+R"(,"separated":)"+boolean(sample.separated)+
    R"(,"wrench":)"+array(sample.wrench)+R"(,"tcp_position":)"+array(sample.tcp_position)+
    R"(,"joint_names":)"+string_array(sample.joint_names)+
    R"(,"joint_positions":)"+array(sample.joint_positions)+
    R"(,"wrench_stamp_nanoseconds":)"+std::to_string(sample.wrench_stamp_nanoseconds)+
    R"(,"receive_monotonic_ns":)"+std::to_string(sample.receive_monotonic_ns)+
    R"(,"used_monotonic_ns":)"+std::to_string(sample.used_monotonic_ns)+
    R"(,"response_send_monotonic_ns":)"+std::to_string(sample.response_send_monotonic_ns)+
    R"(,"response_send_unix_ns":)"+std::to_string(sample.response_send_unix_ns)+
    R"(,"ros_clock_type":)"+std::to_string(sample.ros_clock_type)+
    R"(,"read_batch":)"+ros_json(sample.read_batch)+"}";
}
std::string command_json(const std::string &name,
  const massage_motion::ComplianceOperationResult &receipt,int64_t generated)
{
  const auto &result=receipt.result;
  const auto &evidence=receipt.evidence;
  const auto &identity=evidence.command_identity;
  const auto &sample=receipt.snapshot;
  const bool observed=!sample.feedback_source.empty() && sample.feedback_source!="unavailable";
  return std::string(R"({"event":)")+json_string(name)+
    R"(,"record_kind":"command_receipt","command_schema":"atomic_compliance_command_1","operation":)"+
    json_string(evidence.operation)+R"(,"generated_time_ns":)"+std::to_string(generated)+
    R"(,"success":)"+boolean(result.success)+
    R"(,"sdk_error":)"+std::to_string(result.backend_error_code)+
    R"(,"result":)"+result_json(result)+
    R"(,"command_identity":{"logical_request_id":)"+optional_string(identity.logical_request_id)+
    R"(,"target_session_id":)"+optional_string(identity.target_session_id)+"}"+
    R"(,"force_session_id":)"+optional_string(identity.target_session_id)+
    R"(,"force_session_id_source":"receipt.evidence.command_identity.target_session_id","owner_after":)"+
    (observed ? json_string(sample.session_id) : "null")+
    R"(,"owner_after_source":)"+(observed ?
      json_string("receipt.snapshot.session_id_cached_observation_not_control_owner") : "null")+
    R"(,"snapshot":)"+snapshot_json(sample)+
    R"(,"request_profile_ref":"manifest.json/profile_summary","reject_reason":)"+json_string(evidence.reason)+
    R"(,"recovery_required":)"+boolean(evidence.recovery_required)+
    R"(,"command_delivery":)"+std::to_string(static_cast<int>(evidence.delivery))+
    R"(,"command_outcome":)"+std::to_string(static_cast<int>(evidence.outcome))+
    R"(,"message":)"+json_string(result.message)+"}";
}
std::string preparation_json(const PressPreparationRecord &record,int64_t generated)
{
  std::string summary="null";
  if(record.summary)
  {
    const auto &result=*record.summary;
    // Aggregate preparation facts are not an SDK/command receipt.
    summary=std::string(R"({"success":)")+boolean(result.success)+
      R"(,"error":)"+std::to_string(static_cast<int>(result.error))+
      R"(,"status":)"+std::to_string(static_cast<int>(result.status))+
      R"(,"message":)"+json_string(result.message)+"}";
  }
  return std::string(R"({"event":"PREPARE_FORCE","record_kind":"preparation_summary","generated_time_ns":)")+
    std::to_string(generated)+R"(,"returned":)"+boolean(record.summary.has_value())+
    R"(,"result":)"+summary+R"(,"exception":)"+
    (record.exception.empty() ? "null" : json_string(record.exception))+
    R"(,"configuration_receipt":{"available":)"+boolean(record.configuration.has_value())+
    R"(,"status":)"+json_string(record.configuration ? "returned" : "not_returned")+"}}";
}
YAML::Node adopted_configuration(const MassageTaskRequest &r)
{
  YAML::Node n;
  const auto &p=r.press_force_profile;
  n["scope"]="this_trial";n["action"]="back_press";
  n["profile_id"]=p.id;n["profile_revision"]=p.revision;
  n["frame_id"]=r.contact_pose.header.frame_id;
  n["position_m"].push_back(r.contact_pose.pose.position.x);
  n["position_m"].push_back(r.contact_pose.pose.position.y);
  n["position_m"].push_back(r.contact_pose.pose.position.z);
  n["contact_pose"]=YAML::Load(rosidl_generator_traits::to_yaml(r.contact_pose));
  n["target_normal_force_N"]=r.press_force.target_normal_force;
  n["selected_force_component"]="Fz";n["selected_force_frame"]="world";
  n["target_selected_force_N"]=p.native_force_sign*r.press_force.target_normal_force;
  n["native_force_sign"]=p.native_force_sign;n["compressive_force_sign"]=p.compressive_force_sign;
  n["cycles"]=r.press.cycles;n["hold_s"]=r.press.hold_duration;
  n["waveform"]="native_constant_force_with_existing_load_hold_release";
#define CONFIG_FIELD(name) n["press_force"][#name]=p.name
  CONFIG_FIELD(ready);CONFIG_FIELD(mode_switch_confirmed);CONFIG_FIELD(sensor_frame_confirmed);
  CONFIG_FIELD(scene_confirmed);CONFIG_FIELD(no_contact_confirmed);CONFIG_FIELD(id);
  CONFIG_FIELD(revision);CONFIG_FIELD(point_id);CONFIG_FIELD(scene_object_id);CONFIG_FIELD(tool_id);
  CONFIG_FIELD(point_tolerance);CONFIG_FIELD(surface_uncertainty);CONFIG_FIELD(tcp_uncertainty);
  CONFIG_FIELD(margin);CONFIG_FIELD(clearance);CONFIG_FIELD(position_tolerance);CONFIG_FIELD(minimum_clearance);
  CONFIG_FIELD(maximum_depth);CONFIG_FIELD(maximum_lateral);CONFIG_FIELD(maximum_joint_displacement);
  CONFIG_FIELD(maximum_total_displacement);CONFIG_FIELD(maximum_release_distance);CONFIG_FIELD(minimum_force);
  CONFIG_FIELD(maximum_target_force);CONFIG_FIELD(maximum_normal_force);CONFIG_FIELD(contact_threshold);
  CONFIG_FIELD(release_threshold);CONFIG_FIELD(release_torque_threshold);CONFIG_FIELD(contact_duration);
  CONFIG_FIELD(stable_tolerance);CONFIG_FIELD(stable_duration);CONFIG_FIELD(hold_tolerance);
  CONFIG_FIELD(unstable_grace);CONFIG_FIELD(hold_wall_margin);CONFIG_FIELD(release_confirmation_duration);
  CONFIG_FIELD(search_timeout);CONFIG_FIELD(build_timeout);CONFIG_FIELD(release_timeout);
  CONFIG_FIELD(session_timeout);CONFIG_FIELD(feedback_timeout);CONFIG_FIELD(load_speed);
  CONFIG_FIELD(load_acceleration);CONFIG_FIELD(release_speed);CONFIG_FIELD(release_acceleration);
  CONFIG_FIELD(compliance_speed);CONFIG_FIELD(angular_speed);CONFIG_FIELD(damping);CONFIG_FIELD(rebound);
  CONFIG_FIELD(compressive_force_sign);CONFIG_FIELD(native_force_sign);CONFIG_FIELD(maximum_cycles);
  CONFIG_FIELD(return_to_standby);
#undef CONFIG_FIELD
  for(const auto x:p.surface)n["press_force"]["surface"].push_back(x);
  for(const auto x:p.fixture_center)n["press_force"]["fixture_center"].push_back(x);
  for(const auto x:p.fixture_size)n["press_force"]["fixture_size"].push_back(x);
  for(const auto x:p.maximum_wrench)n["press_force"]["maximum_wrench"].push_back(x);
  for(const auto x:p.maximum_sensor_wrench)n["press_force"]["maximum_sensor_wrench"].push_back(x);
  return n;
}
}
struct PressTrialRecorder::State
{
  explicit State(PressRecordingConfig c,std::shared_ptr<PressRecordingIo> i):config(std::move(c)),io(std::move(i)){}
  using Records=std::vector<std::pair<std::string,std::string>>;
  struct Entry {std::function<Records()> encode;int64_t enqueue_ns;std::size_t depth;};
  PressRecordingConfig config;
  std::shared_ptr<PressRecordingIo> io;
  std::string directory,error;
  std::vector<std::pair<std::string,std::string>> frozen_references;
  std::mutex mutex;
  std::condition_variable changed;
  std::deque<Entry> queue;
  bool ready{false},failed{false},closing{false},done{false},complete{false};
  uint64_t generated{0},written{0},overflow{0},record_sequence{0};
  std::atomic<uint64_t> observation_sequence{0};
  std::atomic<uint64_t> native_sequence{0};
  int64_t begin_ns{0},begin_unix_ns{0};
  int current_stage{-1};uint32_t current_cycle{0};
  std::string trial_id,task_id,session_id;
  struct StreamCounts {uint64_t received{0},written{0},dropped{0};};
  std::map<std::string,StreamCounts> streams;
  std::set<std::string> emitted_batches; // worker only; STATE polling is not hardware sampling.
  int64_t persist_ns{0};
  int64_t finalize_deadline_ns{0};
  void fail(const std::string &reason)
  {std::lock_guard<std::mutex> lock(mutex);failed=true;if(error.empty())error=reason;changed.notify_all();}
  void enqueue(std::function<Records()> encode)
  {
    std::lock_guard<std::mutex> lock(mutex);
    ++generated;
    if(failed || closing)return;
    if(queue.size()>=config.queue_capacity) {
      ++overflow;failed=true;error="bounded recorder queue overflow";
      changed.notify_all();return;
    }
    queue.push_back({std::move(encode),monotonic_ns(),queue.size()+1});
    changed.notify_all();
  }
  void work(std::string manifest)
  {
    int writer_lock = -1;
    std::map<std::string,int> files;
    std::vector<std::string> paths{"manifest.json","samples.jsonl","decisions.jsonl","events.jsonl","outcome.json","observations.jsonl"};
    for(const auto &reference:frozen_references)paths.push_back(reference.first);
    try {
      if(!std::filesystem::create_directory(directory))throw std::runtime_error("trial directory already exists");
      writer_lock = ::open((directory+"/WRITER.lock").c_str(),O_RDWR|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
      if(writer_lock<0 || ::flock(writer_lock,LOCK_EX|LOCK_NB)!=0)throw std::runtime_error("writer lock failed");
      for(const auto &name:paths) {
        const int fd=::open((directory+"/"+name).c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
        if(fd<0)throw std::runtime_error("open failed: "+name+": "+std::strerror(errno));
        files.emplace(name,fd);
      }
      write_all(files.at("manifest.json"),manifest+"\n",*io);
      for(const auto &reference:frozen_references)write_all(files.at(reference.first),reference.second,*io);
      {std::lock_guard<std::mutex> lock(mutex);ready=true;changed.notify_all();}
      for(;;) {
        Entry entry;
        {std::unique_lock<std::mutex> lock(mutex);changed.wait(lock,[&]{return closing||!queue.empty();});
          if(queue.empty() && closing)break;
          entry=std::move(queue.front());queue.pop_front();}
        const auto write_ns=monotonic_ns();
        for(auto record:entry.encode()) {
          record.second.pop_back();
          const auto record_id=std::filesystem::path(directory).filename().string()+"/record/"+std::to_string(++record_sequence);
          record.second+=",\"schema_version\":\"t1_record_1\",\"record_id\":"+json_string(record_id)+
            ",\"trial_id\":"+json_string(trial_id)+",\"task_id\":"+json_string(task_id)+",\"session_id\":"+json_string(session_id)+
            (record.first=="decisions.jsonl" ? ",\"decision_id\":"+json_string(record_id) : "")+
            ",\"enqueue_time_ns\":"+std::to_string(entry.enqueue_ns)+
            ",\"write_time_ns\":"+std::to_string(write_ns)+",\"queue_depth\":"+std::to_string(entry.depth)+"}\n";
          write_all(files.at(record.first),record.second,*io);
          if(record.first=="observations.jsonl") {
            const auto decoded=YAML::Load(record.second);
            std::lock_guard<std::mutex> lock(mutex);++streams[decoded["source_id"].as<std::string>()].written;
          }
        }
        {std::lock_guard<std::mutex> lock(mutex);++written;}
      }
      for(const auto &file:files)if(io->sync(file.second)!=0)
        throw std::runtime_error("fsync failed: "+file.first+": "+std::strerror(errno));
      {std::lock_guard<std::mutex> lock(mutex);persist_ns=monotonic_ns();}
      for(const auto &file:files)if(::close(file.second)!=0)throw std::runtime_error("close failed");
      files.clear();
      std::string quality,index;
      {std::lock_guard<std::mutex> lock(mutex);
        quality="{\"schema_version\":\"t1_quality_1\",\"complete\":"+std::string(failed?"false":"true")+
          ",\"log_error\":"+json_string(error)+",\"truncation\":"+(failed?"true":"false")+
          ",\"generated_count\":"+std::to_string(generated)+",\"written_count\":"+std::to_string(written)+
          ",\"overflow_count\":"+std::to_string(overflow)+",\"persist_time_ns\":"+std::to_string(persist_ns)+
          ",\"stream_counts\":{";
        for(const auto &stream:streams) {
          if(quality.back()!='{')quality+=',';
          quality+=json_string(stream.first)+":{\"received\":"+std::to_string(stream.second.received)+
            ",\"written\":"+std::to_string(stream.second.written)+",\"recorder_dropped\":"+std::to_string(stream.second.dropped)+
            ",\"transport_dropped\":null,\"hardware_samples\":null}";
        }
        quality+="},\"source_completeness_unknown\":true,\"sensor_age_ns\":null,\"valid_time_coverage\":null}";
      }
      const auto write_file=[&](const std::string &name,const std::string &text) {
        const int fd=::open((directory+"/"+name).c_str(),O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC,0600);
        if(fd<0)throw std::runtime_error("final file open failed");
        try {write_all(fd,text+"\n",*io);if(io->sync(fd)!=0)throw std::runtime_error("final file fsync failed");}
        catch(...){::close(fd);throw;}if(::close(fd)!=0)throw std::runtime_error("final file close failed");
      };
      write_file("quality.json",quality);
      index="{\"schema_version\":\"t1_evidence_index_1\",\"files\":[";
      paths.push_back("quality.json");
      for(const auto &name:paths) {
        if(index.back()!='[')index+=',';
        index+="{\"path\":"+json_string(name)+",\"sha256\":"+json_string(sha256(directory+"/"+name))+"}";
      }
      write_file("evidence_index.json",index+"]}");
      const int dir=::open(directory.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);
      if(dir<0)throw std::runtime_error("directory open failed");
      const int sync=io->sync(dir);::close(dir);if(sync!=0)throw std::runtime_error("directory fsync failed");
      bool can_finalize;
      {std::lock_guard<std::mutex> lock(mutex);can_finalize=!failed && finalize_deadline_ns>0 && monotonic_ns()<=finalize_deadline_ns;}
      if(can_finalize) {
        write_file("FINALIZED","{\"evidence_index_sha256\":"+json_string(sha256(directory+"/evidence_index.json"))+"}");
        const int final_dir=::open(directory.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);
        if(final_dir<0)throw std::runtime_error("final directory open failed");
        const int final_sync=io->sync(final_dir);::close(final_dir);
        if(final_sync!=0)throw std::runtime_error("final directory fsync failed");
      }
      {std::lock_guard<std::mutex> lock(mutex);
        complete=can_finalize && !failed && monotonic_ns()<=finalize_deadline_ns;
        if(!complete){failed=true;if(error.empty())error="finalization deadline exceeded or abandoned trial";}
      }
    } catch(const std::exception &e) {fail(e.what());}
    catch(...) {fail("unknown recorder exception");}
    for(const auto &file:files)::close(file.second);
    // A failure marker is best effort. Absence of the finalized index is also
    // an unconditional incomplete trial; never infer durability after a crash.
    bool finalized;std::string reason;
    {std::lock_guard<std::mutex> lock(mutex);finalized=complete;reason=error;}
    if(!finalized) {
      const int fd=::open((directory+"/INCOMPLETE").c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);
      if(fd>=0){const auto ignored=::write(fd,reason.data(),reason.size());(void)ignored;::close(fd);}
    }
    if(writer_lock>=0)::close(writer_lock);
    {std::lock_guard<std::mutex> lock(mutex);done=true;changed.notify_all();}
  }
};
ssize_t PressRecordingIo::write(int fd,const void *data,std::size_t size) {return ::write(fd,data,size);}
int PressRecordingIo::sync(int fd) {return ::fsync(fd);}
PressTrialRecorder::PressTrialRecorder(PressRecordingConfig config,std::shared_ptr<PressRecordingIo> io)
  :state_(std::make_shared<State>(std::move(config),std::move(io))){}
PressTrialRecorder::~PressTrialRecorder()
{std::lock_guard<std::mutex> lock(state_->mutex);state_->closing=true;state_->changed.notify_all();}
bool PressTrialRecorder::begin(const MassageTaskRequest &request,const std::string &parent)
{
  auto state=state_;
  try {
    if(state->config.root.empty() || !state->config.queue_capacity ||
      !std::isfinite(state->config.finalize_timeout_s) || state->config.finalize_timeout_s<=0 ||
      state->config.finalize_timeout_s>60)throw std::runtime_error("invalid recording root/capacity/deadline");
    std::filesystem::create_directories(state->config.root);
    state->directory=state->config.root+"/trial-"+std::to_string(unix_ns())+"-"+std::to_string(::getpid())+"-"+std::to_string(monotonic_ns());
    state->begin_ns=monotonic_ns();state->begin_unix_ns=unix_ns();
    state->trial_id=std::filesystem::path(state->directory).filename().string();
    state->task_id=request.root_task_id.empty() ? "task-"+state->trial_id : request.root_task_id;
    YAML::Node incoming,context(YAML::NodeType::Map);
    if(!state->config.context_file.empty())incoming=YAML::LoadFile(state->config.context_file);
    // Deliberate allowlist: legacy approval files, paths, populations and role
    // identities are neither opened nor copied into new recordings.
    for(const auto *key:{"person_id","session_id","requested_configuration","manual_correction","configuration_change","input_version"})
      if(incoming[key])context[key]=incoming[key];
    context["schema_version"]="t1_development_context_2";
    context["region_id"]="back";context["purpose"]="dev";
    context["institutional_matters"]="externally_managed_not_collected_or_reviewed";
    context["software_privacy_contract_verified"]=true;
    context["institutional_review_performed"]=false;
    state->session_id=context["session_id"].as<std::string>(state->config.session_id.empty() ? process_session() : state->config.session_id);
    context["session_id"]=state->session_id;
    const auto adopted=adopted_configuration(request);
    const auto minimum=state->config.selected_force_min_N,maximum=state->config.selected_force_max_N;
    if(!std::isfinite(minimum)||!std::isfinite(maximum)||minimum>maximum)
      throw std::runtime_error("invalid selected world Fz target interval");
    const auto signed_target=request.press_force_profile.native_force_sign*request.press_force.target_normal_force;
    if(request.press_force.enabled && (signed_target<minimum || signed_target>maximum))
      throw std::runtime_error("requested world Fz target outside configured experiment interval; measurements are not clipped");
    if(parent.empty() && incoming["requested_configuration"]) {
      const auto expected=incoming["requested_configuration"];
      for(const auto *key:{"profile_id","profile_revision","frame_id"})
        if(expected[key] && expected[key].as<std::string>()!=adopted[key].as<std::string>())
          throw std::runtime_error(std::string("input/request binding mismatch: ")+key);
      for(const auto *key:{"target_selected_force_N","cycles","hold_s"})
        if(expected[key] && std::abs(expected[key].as<double>()-adopted[key].as<double>())>1e-12)
          throw std::runtime_error(std::string("input/request binding mismatch: ")+key);
      if(expected["position_m"]) {
        if(expected["position_m"].size()!=3)throw std::runtime_error("input position must contain three values");
        for(std::size_t i=0;i<3;++i)
          if(std::abs(expected["position_m"][i].as<double>()-adopted["position_m"][i].as<double>())>1e-12)
            throw std::runtime_error("manual correction differs from adopted request position");
      }
      if(expected["task_id"] && expected["task_id"].as<std::string>()!=state->task_id)
        throw std::runtime_error("input task identity differs from adopted request");
      if(expected["press_force"]) {
        for(const auto &entry:expected["press_force"]) {
          const auto key=entry.first.as<std::string>();
          if(!adopted["press_force"][key] || json(entry.second)!=json(adopted["press_force"][key]))
            throw std::runtime_error("input profile differs from loaded request: "+key);
        }
      }
    }
    const std::string references="[]";
    for(const auto &source:state->config.wrench_topics)state->streams[source];
    const auto &p=request.press_force_profile;
    std::string manifest="{\"schema_version\":\"t1_trial_1\",\"trial_id\":"+json_string(std::filesystem::path(state->directory).filename().string())+
      ",\"parent_trial\":"+json_string(parent)+",\"task_id\":"+json_string(state->task_id)+",\"segment_task_id\":"+json_string(request.task_id)+
      ",\"task_revision\":"+std::to_string(request.task_revision)+",\"environment\":"+json_string(request.execution_environment)+
      ",\"recording_contract\":\"t1_back_press_2\",\"session_id\":"+json_string(state->session_id)+",\"purpose\":\"dev\",\"group_id\":\"G0/development\",\"controller_id\":\"A\",\"context\":"+json(context)+
      ",\"requested_configuration\":"+json(context["requested_configuration"])+",\"adopted_configuration\":"+json(adopted)+
      ",\"selected_force_interval\":{\"component\":\"Fz\",\"frame\":\"world\",\"unit\":\"N\",\"min\":"+number(minimum)+",\"max\":"+number(maximum)+",\"scope\":\"command_target_only\",\"measurement_clipping\":false}"+
      ",\"started_monotonic_ns\":"+std::to_string(state->begin_ns)+",\"frozen_references\":"+references+",\"running_executable_sha256\":"+json_string(sha256("/proc/self/exe"))+
      ",\"recovery_only\":"+(parent.empty()?"false":"true")+",\"profile_summary\":"+json_string(p.summary())+",\"profile_id\":"+json_string(p.id)+",\"profile_revision\":"+std::to_string(p.revision)+
      ",\"target_force_N\":"+number(request.press_force.target_normal_force)+",\"hold_requested_s\":"+number(request.press.hold_duration)+
      ",\"cycles_requested\":"+std::to_string(request.press.cycles)+",\"host_id\":"+json_string(host_id())+",\"boot_id\":"+json_string(boot_id())+
      ",\"clock_domain\":\"host_monotonic\",\"sensor_time_available\":false,\"sensor_sequence_available\":false,\"prediction\":null,\"personal_alpha\":null,\"created_unix_ns\":"+std::to_string(state->begin_unix_ns)+"}";
    std::thread([state,manifest]{state->work(manifest);}).detach();
    std::unique_lock<std::mutex> lock(state->mutex);
    if(!state->changed.wait_for(lock,std::chrono::duration<double>(state->config.finalize_timeout_s),[&]{return state->ready||state->failed;})) {
      state->failed=true;state->closing=true;state->error="recorder begin timeout";state->changed.notify_all();
    }
    const bool ready=state->ready && !state->failed;
    lock.unlock();
    if(ready) {
      event("configuration_adopted",json(adopted));
      if(parent.empty() && context["manual_correction"])event("manual_correction_adopted",json(context["manual_correction"]));
      if(parent.empty() && context["configuration_change"])event("configuration_change_adopted",json(context["configuration_change"]));
    }
    return ready;
  }catch(const std::exception &e){state->fail(e.what());std::lock_guard<std::mutex> lock(state->mutex);state->done=true;return false;}
}
bool PressTrialRecorder::healthy() const
{std::lock_guard<std::mutex> lock(state_->mutex);return state_->ready&&!state_->failed&&!state_->closing;}
std::string PressTrialRecorder::error() const
{std::lock_guard<std::mutex> lock(state_->mutex);return state_->error;}
bool PressTrialRecorder::append(const std::string &file,std::string object)
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  ++state_->generated;
  if(state_->failed || state_->closing)return false;
  if(state_->queue.size()>=state_->config.queue_capacity) {
    ++state_->overflow;state_->failed=true;state_->error="bounded recorder queue overflow";state_->changed.notify_all();return false;
  }
  state_->queue.push_back({[file,object=std::move(object)]{return State::Records{{file,object}};},monotonic_ns(),state_->queue.size()+1});state_->changed.notify_all();return true;
}
void PressTrialRecorder::observe(const massage_motion::ComplianceFeedback &sample,
  const massage_msgs::msg::PressContactState &contact,const std::string &check,const std::string &decision)
{
  const auto generated=monotonic_ns();
  const auto observation_id=std::filesystem::path(state_->directory).filename().string()+"/sample/"+std::to_string(++state_->observation_sequence);
  auto state=state_;
  auto encode=[state,sample,contact,check,decision,generated,observation_id] {
    const auto &b=sample.read_batch;
    const auto id=observation_id;
    const auto source_read_id=b.reader_instance_id+"/"+std::to_string(b.batch_id);
    const auto observed=generated;
    std::string object="{\"sample_id\":"+json_string(id)+",\"source_read_id\":"+json_string(source_read_id)+",\"generated_time_ns\":"+std::to_string(observed)+
      ",\"batch\":"+ros_json(b)+",\"sensor_sample_time\":null,\"sensor_sequence\":null,\"new_source_sample\":null,\"source_age_ns\":null"+
      ",\"feedback_source\":"+json_string(sample.feedback_source)+",\"receive_time_ns\":"+std::to_string(sample.receive_monotonic_ns)+
      ",\"response_send_monotonic_ns\":"+std::to_string(sample.response_send_monotonic_ns)+
      ",\"response_send_unix_ns\":"+std::to_string(sample.response_send_unix_ns)+
      ",\"ros_clock_type\":"+std::to_string(sample.ros_clock_type)+
      ",\"decision_time_ns\":"+std::to_string(sample.used_monotonic_ns)+",\"force_world_N_torque_tcp_Nm\":"+array(sample.wrench)+
      ",\"control_used_measurement_source\":"+json_string(sample.feedback_source)+
      ",\"target_normal_force_N\":"+number(contact.target_normal_force)+",\"cycle_index\":"+std::to_string(contact.current_cycle)+
      ",\"relative_time_s\":"+number((generated-state->begin_ns)*1e-9)+
      ",\"tcp_orientation_rad\":["+number(b.tcp_raw_mm_rad[3])+","+number(b.tcp_raw_mm_rad[4])+","+number(b.tcp_raw_mm_rad[5])+"]"+
      ",\"tcp_position_m\":"+array(sample.tcp_position)+",\"joint_names\":"+string_array(sample.joint_names)+",\"joint_position_rad\":"+array(sample.joint_positions)+
      ",\"stale\":"+(sample.stale?"true":"false")+",\"mode_valid\":"+(sample.mode_valid?"true":"false")+
      ",\"force_enabled\":"+(sample.force_enabled?"true":"false")+",\"release_active\":"+(sample.release_active?"true":"false")+
      ",\"host_read_age_ns\":"+number(sample.age*1e9)+",\"normal_depth_proxy_m\":"+number(contact.normal_displacement)+",\"tangential_offset_m\":"+number(contact.lateral_displacement)+
      ",\"gap_m\":"+number(-contact.normal_displacement)+",\"residual_force_norm_N\":"+number(std::hypot(std::hypot(sample.wrench[0],sample.wrench[1]),sample.wrench[2]))+
      ",\"residual_torque_norm_Nm\":"+number(std::hypot(std::hypot(sample.wrench[3],sample.wrench[4]),sample.wrench[5]))+
      ",\"conversion_version\":\"jaka_native_si_1\",\"contact\":"+ros_json(contact)+"}";
    const auto decision_object="{\"used_sample_ids\":["+json_string(id)+"],\"generated_time_ns\":"+std::to_string(observed)+
      ",\"decision_time_ns\":"+std::to_string(sample.used_monotonic_ns)+",\"check\":"+json_string(check)+",\"decision\":"+json_string(decision)+
      ",\"phase\":"+std::to_string(contact.stage)+",\"effective_hold_s\":"+number(contact.effective_hold_duration)+",\"prediction\":null}";
    State::Records records{{"samples.jsonl",std::move(object)},{"decisions.jsonl",decision_object}};
    const auto batch_key=b.host_id+"/"+b.boot_id+"/"+b.session_id+"/"+source_read_id;
    if(b.batch_id>0 && !b.reader_instance_id.empty() && state->emitted_batches.insert(batch_key).second) {
      const auto native=[&](const std::string &source,const std::string &processing,const auto &values,const std::string &frame) {
        {std::lock_guard<std::mutex> lock(state->mutex);++state->streams[source].received;}
        return "{\"source_id\":"+json_string(source)+",\"sensor_id\":\"jaka_ft\",\"processing\":"+json_string(processing)+
          ",\"components\":[\"Fx\",\"Fy\",\"Fz\",\"Tx\",\"Ty\",\"Tz\"],\"units\":[\"N\",\"N\",\"N\",\"N.m\",\"N.m\",\"N.m\"],\"values\":"+array(values)+
          ",\"frame_id\":"+json_string(frame)+",\"torque_reference\":"+std::to_string(b.torque_reference)+
          ",\"parent_source_id\":"+json_string(source=="state_sdk/type3" ? "" : "state_sdk/type3")+",\"source_read_id\":"+json_string(batch_key)+
          ",\"control_sample_id\":"+json_string(id)+",\"read_batch\":"+ros_json(b)+
          ",\"sensor_time_ns\":null,\"sensor_sequence\":null,\"new_hardware_sample\":null,\"source_header_stamp_ns\":null"+
          ",\"receive_monotonic_ns\":"+std::to_string(sample.receive_monotonic_ns)+",\"receive_unix_ns\":null,\"generated_time_ns\":"+std::to_string(generated)+
          ",\"phase\":"+std::to_string(contact.stage)+",\"cycle_index\":"+std::to_string(contact.current_cycle)+
          ",\"valid\":"+((source=="state_sdk/type3" ? b.valid : sample.mode_valid && !sample.stale)?"true":"false")+",\"relative_time_s\":"+number((generated-state->begin_ns)*1e-9)+"}";
      };
      records.emplace_back("observations.jsonl",native("state_sdk/type3","sdk_gravity_and_bias_compensated_type3",b.compensated_wrench_raw,
        b.force_frame==1 ? "world" : b.force_frame==0 ? "tool" : "unknown"));
      records.emplace_back("observations.jsonl",native("state_sdk/world_tcp","configured_wrench_at_tcp",sample.wrench,"world_tcp"));
      if(std::isfinite(sample.wrench[2]) && (sample.wrench[2]<state->config.selected_force_min_N || sample.wrench[2]>state->config.selected_force_max_N))
        records.emplace_back("events.jsonl","{\"event\":\"selected_force_measurement_outside_experiment_interval\",\"source_id\":\"state_sdk/world_tcp\",\"component\":\"Fz\",\"frame\":\"world\",\"unit\":\"N\",\"value\":"+number(sample.wrench[2])+",\"source_read_id\":"+json_string(batch_key)+",\"generated_time_ns\":"+std::to_string(generated)+",\"measurement_preserved\":true,\"changes_controller_protection\":false}");
    }
    return records;
  };
  std::lock_guard<std::mutex> lock(state_->mutex);++state_->generated;
  if(state_->failed || state_->closing)return;
  if(state_->queue.size()>=state_->config.queue_capacity) {
    ++state_->overflow;state_->failed=true;state_->error="bounded recorder queue overflow";state_->changed.notify_all();return;
  }
  state_->queue.push_back({std::move(encode),monotonic_ns(),state_->queue.size()+1});state_->changed.notify_all();
}
void PressTrialRecorder::command(const std::string &name,
  const massage_motion::ComplianceOperationResult &receipt)
{
  const auto generated=monotonic_ns();
  try
  {
    state_->enqueue([name,receipt,generated] {
      return State::Records{{"events.jsonl",command_json(name,receipt,generated)}};
    });
  }
  catch(const std::exception &error) {state_->fail(std::string("command enqueue failed: ")+error.what());}
  catch(...) {state_->fail("command enqueue failed");}
}
void PressTrialRecorder::preparation(const PressPreparationRecord &record)
{
  const auto generated=monotonic_ns();
  try
  {
    state_->enqueue([record,generated] {
      State::Records records;
      if(record.configuration)
        records.emplace_back("events.jsonl",command_json("CONFIGURE",*record.configuration,generated));
      records.emplace_back("events.jsonl",preparation_json(record,generated));
      return records;
    });
  }
  catch(const std::exception &error) {state_->fail(std::string("preparation enqueue failed: ")+error.what());}
  catch(...) {state_->fail("preparation enqueue failed");}
}
void PressTrialRecorder::event(const std::string &name,const std::string &detail)
{append("events.jsonl","{\"event\":"+json_string(name)+",\"detail\":"+json_string(detail)+",\"generated_time_ns\":"+std::to_string(monotonic_ns())+"}");}
void PressTrialRecorder::phase(const massage_msgs::msg::PressContactState &contact)
{
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if(state_->current_stage==contact.stage && state_->current_cycle==contact.current_cycle)return;
    state_->current_stage=contact.stage;state_->current_cycle=contact.current_cycle;
  }
  append("events.jsonl","{\"event\":\"phase_transition\",\"phase\":"+std::to_string(contact.stage)+
    ",\"cycle_index\":"+std::to_string(contact.current_cycle)+",\"contact\":"+ros_json(contact)+
    ",\"generated_time_ns\":"+std::to_string(monotonic_ns())+",\"unix_ns\":"+std::to_string(unix_ns())+"}");
}
void PressTrialRecorder::observe_wrench(const std::string &source,const std::string &processing,
  const std::string &parent,const geometry_msgs::msg::WrenchStamped &message,int64_t receive_ns,int64_t receive_unix_ns)
{
  const auto arrival=++state_->native_sequence;
  const auto generated=monotonic_ns();
  std::lock_guard<std::mutex> lock(state_->mutex);
  auto &counts=state_->streams[source];++counts.received;++state_->generated;
  if(state_->failed || state_->closing){++counts.dropped;return;}
  if(state_->queue.size()>=state_->config.queue_capacity) {
    ++counts.dropped;++state_->overflow;state_->failed=true;
    state_->error="bounded recorder queue overflow";state_->changed.notify_all();return;
  }
  const auto stage=state_->current_stage;const auto cycle=state_->current_cycle;const auto begin=state_->begin_ns;
  const auto minimum=state_->config.selected_force_min_N,maximum=state_->config.selected_force_max_N;
  auto encode=[source,processing,parent,message,receive_ns,receive_unix_ns,arrival,generated,stage,cycle,begin,minimum,maximum] {
    const std::array<double,6> values{message.wrench.force.x,message.wrench.force.y,message.wrench.force.z,
      message.wrench.torque.x,message.wrench.torque.y,message.wrench.torque.z};
    bool finite=true;for(auto value:values)finite=finite&&std::isfinite(value);
    const auto stamp=int64_t(message.header.stamp.sec)*1000000000LL+message.header.stamp.nanosec;
    const auto row="{\"source_id\":"+json_string(source)+",\"sensor_id\":\"jaka_ft\",\"processing\":"+json_string(processing)+
      ",\"parent_source_id\":"+json_string(parent)+",\"components\":[\"Fx\",\"Fy\",\"Fz\",\"Tx\",\"Ty\",\"Tz\"],\"units\":[\"N\",\"N\",\"N\",\"N.m\",\"N.m\",\"N.m\"],\"values\":"+array(values)+
      ",\"frame_id\":"+json_string(message.header.frame_id)+",\"source_header_stamp_ns\":"+std::to_string(stamp)+
      ",\"header_stamp_kind\":\"publisher_header_not_hardware_acquisition\",\"header_clock_domain\":\"publisher_ros_clock_unverified\""+
      ",\"sensor_time_ns\":null,\"sensor_sequence\":null,\"new_hardware_sample\":null,\"host_read_time_ns\":null"+
      ",\"receive_monotonic_ns\":"+std::to_string(receive_ns)+",\"receive_unix_ns\":"+std::to_string(receive_unix_ns)+
      ",\"arrival_sequence\":"+std::to_string(arrival)+",\"generated_time_ns\":"+std::to_string(generated)+
      ",\"phase\":"+std::to_string(stage)+",\"cycle_index\":"+std::to_string(cycle)+
      ",\"valid\":"+(finite?"true":"false")+",\"relative_time_s\":"+number((receive_ns-begin)*1e-9)+"}";
    State::Records records{{"observations.jsonl",row}};
    const bool world=message.header.frame_id=="world" || message.header.frame_id=="world_tcp" || message.header.frame_id=="massage_tool_tip_world_aligned";
    if(world && std::isfinite(values[2]) && (values[2]<minimum || values[2]>maximum))
      records.emplace_back("events.jsonl","{\"event\":\"selected_force_measurement_outside_experiment_interval\",\"source_id\":"+json_string(source)+",\"component\":\"Fz\",\"frame\":\"world\",\"unit\":\"N\",\"value\":"+number(values[2])+",\"arrival_sequence\":"+std::to_string(arrival)+",\"generated_time_ns\":"+std::to_string(generated)+",\"measurement_preserved\":true,\"changes_controller_protection\":false}");
    return records;
  };
  state_->queue.push_back({std::move(encode),generated,state_->queue.size()+1});state_->changed.notify_all();
}
PressRecordingResult PressTrialRecorder::finalize(const MassageTaskResult &result)
{
  auto state=state_;
  if(healthy())phase(result.contact);
  {std::lock_guard<std::mutex> lock(state->mutex);
    state->finalize_deadline_ns=monotonic_ns()+static_cast<int64_t>(state->config.finalize_timeout_s*1e9);
    // Terminal physical facts must survive a queue overflow; one fixed-size
    // boundary item is reserved outside the sample capacity.
    if(state->ready && !state->done) {
      ++state->generated;
      const auto outcome=
      "{\"physical_success\":"+std::string(result.success?"true":"false")+",\"failure_primary\":"+json_string(result.primary_message)+
      ",\"end_monotonic_ns\":"+std::to_string(monotonic_ns())+",\"end_unix_ns\":"+std::to_string(unix_ns())+
      ",\"total_duration_s\":"+number((monotonic_ns()-state->begin_ns)*1e-9)+
      ",\"message\":"+json_string(result.message)+",\"recovery_succeeded\":"+(result.recovery_succeeded?"true":"false")+
      ",\"trial_started\":"+(result.trial_started?"true":"false")+",\"trial_started_basis\":\"first_precontact_motion_submitted\",\"force_start_attempted\":"+(result.force_start_attempted?"true":"false")+",\"failure_error\":"+std::to_string(static_cast<int>(result.primary_error))+
      ",\"failure_phase\":"+(result.failure_contact_stage<0 ? "null" : std::to_string(result.failure_contact_stage))+",\"completed_cycles\":"+std::to_string(result.completed_technique_cycles)+",\"peak_normal_force_N\":"+number(result.peak_normal_force)+
      ",\"peak_normal_force_scope\":\"all_nonstale_numeric_decision_observations_including_failure_and_release\""+
      ",\"contact\":"+ros_json(result.contact)+"}";
      state->queue.push_back({[outcome]{return State::Records{{"outcome.json",outcome}};},monotonic_ns(),state->queue.size()+1});
    }
    state->closing=true;state->changed.notify_all();
  }
  std::unique_lock<std::mutex> lock(state->mutex);
  if(!state->changed.wait_for(lock,std::chrono::duration<double>(state->config.finalize_timeout_s),[&]{return state->done;})) {
    state->failed=true;state->complete=false;state->error="recorder finalize timeout";
  }
  return {state->complete,state->directory,state->error};
}
} // namespace massage_task
