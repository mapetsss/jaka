#include "legacy_tool_fixture.hpp"
#include "scripts/tests/isolated_ros_domain.hpp"
#include <filesystem>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

namespace fs=std::filesystem;
using namespace a2_callback;
namespace {
Json::Value counts(a2_owned::Counts c){Json::Value j;
  j["allocations"]=Json::UInt64(c.allocations);j["locks"]=Json::UInt64(c.locks);j["threads"]=Json::UInt64(c.threads);return j;}
void save(const fs::path&p,const Json::Value&j){std::ofstream out(p);require(bool(out),"output open failed");out<<j<<'\n';require(bool(out),"output write failed");}
struct Comparison {Json::Value json;bool exact{true},records_complete{true},nonmonitor_exact{true};unsigned omitted_monitor_slots{};};
Comparison compare(const Recorder&log,const a2_owned::Snapshot&snapshot,Mode mode,Backend backend){
  // Plain Record fields are read ONLY after client destructor, both owned
  // worker joins and fake executor join. Atomic entries is progress, not publication.
  Comparison out;const auto used=log.used.load(std::memory_order_acquire);
  if(snapshot.used>a2_owned::kSlots){out.exact=out.records_complete=false;return out;}
  if(used>kRecords){out.exact=out.records_complete=false;return out;}
  std::array<a2_owned::Counts,a2_owned::kSlots> expected{};
  std::array<std::uint64_t,a2_owned::kSlots> probes{};
  for(std::size_t i=0;i<used;++i){const auto&r=log.rows[i];Json::Value j;
    j["site"]=site_name(r.site);j["source"]=source_name(r);j["backend"]=backend_name(r.backend);
    j["owner"]=Json::UInt64(r.owner);j["epoch"]=Json::UInt64(r.epoch);j["actual_tid"]=Json::UInt64(r.tid);
    j["hook_thread_instance"]=Json::UInt64(r.instance);j["role"]=static_cast<int>(r.role);
    j["worker_registration_event"]=r.worker;j["registration_bound"]=r.registration_bound;
    j["full_measure_region_entered"]=r.region_entered;j["probe_region_entered"]=r.probe_counted;
    j["probe_DSO_return"]=r.probe_result;j["exited"]=r.exited;
    j["pause_entry_window_id"]=Json::UInt64(r.pause_entry_window_id);
    j["pause_exit_window_id"]=Json::UInt64(r.pause_exit_window_id);
    j["expected_probe_counts"]=counts({r.expected_allocations,r.expected_locks,r.expected_threads});
    if(!r.exited||r.probe_result||!r.registration_bound||!r.instance||!r.tid||
        r.owner!=snapshot.token.owner||r.epoch!=snapshot.token.epoch||r.backend!=backend)out.records_complete=false;
    if(mode!=Mode::Measure){
      const bool should_count=!(mode==Mode::OmitMonitorProbe&&r.role==Role::Monitor);
      if(r.probe_counted!=should_count)out.records_complete=false;
    }
    if(mode==Mode::Measure&&!r.worker&&!r.region_entered)out.records_complete=false;
    std::size_t slot=a2_owned::kSlots;unsigned matches=0;
    for(std::size_t k=0;k<snapshot.used;++k)if(snapshot.slots[k].tid==r.tid&&snapshot.slots[k].role==r.role){slot=k;++matches;}
    if(matches!=1){out.exact=out.records_complete=false;j["slot_mapping_error"]="actual TID+role must select exactly one quiescent core slot";}
    else{
      // Hook instance and core instance are DIFFERENT sequences, never equated.
      const auto&s=snapshot.slots[slot];
      const auto binding=r.role==Role::Monitor?a2_owned::Binding::Worker:a2_owned::Binding::Callback;
      if(s.binding!=binding)out.records_complete=false;
      j["core_slot"]=Json::UInt64(slot);
      j["core_thread_instance"]=Json::UInt64(s.thread_instance);
      j["observed_quiescent_SLOT_counts"]=counts(s.counts);
      j["per_site_observed_counter"]=Json::Value();
      j["observation_scope"]="per-site entry expected N; actual observer totals are per core TID/role slot, not fabricated per-site deltas";
      expected[slot].allocations+=r.expected_allocations;expected[slot].locks+=r.expected_locks;
      expected[slot].threads+=r.expected_threads;++probes[slot];
    }
    out.json["entries"].append(j);
  }
  for(std::size_t k=0;k<snapshot.used;++k){const auto&s=snapshot.slots[k];Json::Value row;
    row["core_slot"]=Json::UInt64(k);row["tid"]=Json::UInt64(s.tid);row["core_thread_instance"]=Json::UInt64(s.thread_instance);
    row["role"]=static_cast<int>(s.role);row["binding"]=static_cast<int>(s.binding);
    row["registrations"]=Json::UInt64(s.registrations);row["entries"]=Json::UInt64(s.entries);row["exits"]=Json::UInt64(s.exits);
    row["actual_site_probe_entries"]=Json::UInt64(probes[k]);row["expected"]=counts(expected[k]);row["observed"]=counts(s.counts);
    const bool exact=s.counts.allocations==expected[k].allocations&&s.counts.locks==expected[k].locks&&s.counts.threads==expected[k].threads;
    row["exact_probe_match"]=mode!=Mode::Measure?Json::Value(exact):Json::Value();
    if(mode!=Mode::Measure&&!exact)out.exact=false;
    if(s.role!=Role::Monitor&&!exact)out.nonmonitor_exact=false;
    if(s.role==Role::Monitor&&expected[k].allocations>0&&expected[k].locks>0&&expected[k].threads==0&&
        s.counts.allocations==0&&s.counts.locks==0&&s.counts.threads==0)++out.omitted_monitor_slots;
    if(s.entries!=s.exits||!s.thread_instance||!s.registrations||!probes[k])out.records_complete=false;
    for(std::size_t earlier=0;earlier<k;++earlier)if(snapshot.slots[earlier].thread_instance==s.thread_instance&&
        snapshot.slots[earlier].tid!=s.tid)out.records_complete=false;
    out.json["slots"].append(row);
  }
  out.json["core_errors"]=Json::UInt64(snapshot.errors);out.json["hook_errors"]=Json::UInt64(log.errors.load());
  out.json["closed_core_owner"]=Json::UInt64(snapshot.token.owner);out.json["closed_core_epoch"]=Json::UInt64(snapshot.token.epoch);
  out.json["quiescent"]=snapshot.quiescent;out.json["core_valid"]=snapshot.core_valid;
  out.json["external_closure_attested"]=snapshot.external_closure_attested;
  out.json["core_production_callback_coverage_complete"]=snapshot.production_callback_coverage_complete;
  out.json["workers_entered"]=Json::UInt64(log.workers_entered.load());out.json["workers_exited"]=Json::UInt64(log.workers_exited.load());
  return out;
}

Json::Value result_json(const massage_motion::ComplianceResult&r){Json::Value j;
  j["success"]=r.success;j["error"]=static_cast<int>(r.error);j["status"]=static_cast<int>(r.status);
  j["backend_error_code"]=r.backend_error_code;j["message"]=r.message;
  j["peak_absolute_wrench"]=array(r.peak_absolute_wrench);j["peak_joint_displacement"]=r.peak_joint_displacement;
  j["peak_selected_axis_translation"]=r.peak_selected_axis_translation;return j;}
template<class T,class=void> struct EvidenceIdentity : std::false_type {};
template<class T> struct EvidenceIdentity<T,std::void_t<decltype(std::declval<T>().command_identity)>> : std::true_type {};
template<class T> Json::Value evidence_json(const T & evidence) {
  Json::Value out; out["operation"] = evidence.operation;
  out["delivery"] = static_cast<int>(evidence.delivery); out["outcome"] = static_cast<int>(evidence.outcome);
  out["reason"] = evidence.reason; out["recovery_required"] = evidence.recovery_required;
  out["command_identity"]["logical_request_id"] = Json::Value();
  out["command_identity"]["target_session_id"] = Json::Value();
  if constexpr(EvidenceIdentity<T>::value) {
    if(evidence.command_identity.logical_request_id)
      out["command_identity"]["logical_request_id"] = *evidence.command_identity.logical_request_id;
    if(evidence.command_identity.target_session_id)
      out["command_identity"]["target_session_id"] = *evidence.command_identity.target_session_id;
  }
  return out;
}
Json::Value feedback_json(const massage_motion::ComplianceFeedback & f) {
  Json::Value out; out["read_batch"] = wire(f.read_batch); out["feedback_source"] = f.feedback_source;
  out["receive_monotonic_ns"] = Json::Int64(f.receive_monotonic_ns);
  out["used_monotonic_ns"] = Json::Int64(f.used_monotonic_ns);
  out["response_send_monotonic_ns"] = Json::Int64(f.response_send_monotonic_ns);
  out["response_send_unix_ns"] = Json::Int64(f.response_send_unix_ns);
  out["ros_clock_type"] = f.ros_clock_type; out["mode_valid"] = f.mode_valid;
  out["force_enabled"] = f.force_enabled; out["release_active"] = f.release_active;
  out["stop_confirmed"] = f.stop_confirmed; out["configuration_restored"] = f.configuration_restored;
  out["unloaded"] = f.unloaded; out["separated"] = f.separated; out["session_id"] = f.session_id;
  out["status"] = static_cast<int>(f.status); out["wrench"] = array(f.wrench);
  out["joint_names"] = array(f.joint_names); out["joint_positions"] = array(f.joint_positions);
  out["wrench_stamp_nanoseconds"] = Json::Int64(f.wrench_stamp_nanoseconds); out["stale"] = f.stale;
  // Preserve invalid infinities/NaNs without the JSON codec inventing finite physical values.
  const auto number = [](double value) -> Json::Value {
    return std::isfinite(value) ? Json::Value(value) : Json::Value(std::isnan(value) ? "NaN" :
        value > 0 ? "positive_infinity" : "negative_infinity");
  };
  for (double value : f.tcp_position) out["tcp_position"].append(number(value));
  out["age"] = number(f.age); out["tcp_age"] = number(f.tcp_age); out["mode_age"] = number(f.mode_age);
  return out;
}
template<class Function> Json::Value legacy_call(Json::Value&row,const char*name,Function function){
  row["operations"].append(Json::Value(Json::objectValue));auto &j=row["operations"][row["operations"].size()-1];j["name"]=name;
  try{
    const auto value=function();
    j["result"]=result_json(support_result(value));
    if constexpr(SupportAtomicReceipt<decltype(value)>::value){
      j["evidence"]=evidence_json(value.evidence);j["snapshot"]=feedback_json(value.snapshot);j["api"]="atomic_return";
    }else{
      j["evidence"]=Json::Value();j["snapshot"]=Json::Value();j["api"]="old_result_only";
    }
    j["returned"]=true;
  }catch(...){j["threw"]=true;throw;}return j;
}
template<class Function> Json::Value tool_call(Json::Value&row,const char*name,
    massage_jaka::JakaToolDriveClient&client,Function function){
  row["operations"].append(Json::Value(Json::objectValue));auto &j=row["operations"][row["operations"].size()-1];j["name"]=name;
  try{std::string message;const auto value=function(message);
    if constexpr(SupportAtomicReceipt<decltype(value)>::value){
      j["result"]=result_json(value.result);j["evidence"]=evidence_json(value.evidence);
      j["snapshot"]=tool_state_json(value.snapshot);j["success"]=value.result.success;
      j["message"]=value.result.message;j["api"]="atomic_return";
    }else{
      j["success"]=value;j["message"]=message;j["api"]="old_bool_message";
      j["evidence"]=Json::Value();j["snapshot"]=Json::Value();
    }
    j["recovery_required_after"]=client.recovery_required();j["returned"]=true;
    j["recovery_flag_scope"]="separate original inline atomic diagnostic after method return; not atomic result/snapshot or measured method";
  }catch(...){j["threw"]=true;throw;}return j;
}
bool sites_present(const Recorder&recorder,std::initializer_list<Site>sites,Json::Value&facts){
  bool complete=true;for(const auto site:sites){const auto n=recorder.entries[static_cast<std::size_t>(site)].load(std::memory_order_acquire);
    facts[site_name(site)]=Json::UInt64(n);complete=complete&&n>0;}return complete;
}
void legacy_success(LegacyOwnedFixture&fixture,Json::Value&row){
  const bool ready=fixture.ready();row["original_1s_feedback_precondition"]=ready;require(ready,"legacy original1s feedback precondition failed");
  std::this_thread::sleep_for(50ms);row["original_TF_receive_phase_ms"]=50;
  const auto request=legacy_request();row["request_id"]=request.request_id;
  auto configured=legacy_call(row,"CONFIGURE",[&]{return fixture.client->configure(request);});
  require(configured["result"]["success"].asBool(),"legacy configuration positive control failed");
  auto started=legacy_call(row,"START_success",[&]{return fixture.client->start(request);});
  require(started["result"]["success"].asBool(),"legacy true reply/start positive control failed");
  row["after_true_success"]=fixture.truth();
  const bool guard=fixture.wait_monitor_guard(row["actual_monitor_progress"]);
  require(guard,"original1s wait lacks actual monitor feedback/robot/TF/guard path");
  auto stopped=legacy_call(row,"public_STOP_join_monitor",[&]{return fixture.client->stop();});
  row["after_monitor_stop"]=fixture.truth();
  require(stopped["result"]["success"].asBool()&&stopped["result"]["error"].asInt()==static_cast<int>(massage_motion::ComplianceError::kNone),
    "legacy original monitor disable/verify stop failed");
  require(!row["after_monitor_stop"]["fake_backend_enabled"].asBool(),"legacy actual disable/readback failed");
  row["reset_bool_return"]=fixture.client->reset();require(row["reset_bool_return"].asBool(),"legacy reset failed");
  row["status_after_reset"]=static_cast<int>(fixture.client->status());
  row["functional_status"]="actual successful fresh monitor phase; no performance claim";
}
void legacy_unknown(LegacyOwnedFixture&fixture,Json::Value&row){
  row["fresh_controller_request_not_prefilled_by_success_phase"]=true;
  const bool ready=fixture.ready();row["original_1s_feedback_precondition"]=ready;require(ready,"legacy original1s feedback precondition failed");
  std::this_thread::sleep_for(50ms);row["original_TF_receive_phase_ms"]=50;
  auto configured=legacy_call(row,"CONFIGURE",[&]{return fixture.client->configure(legacy_request());});
  require(configured["result"]["success"].asBool(),"legacy unknown configuration positive control failed");
  auto first=legacy_call(row,"START_unknown",[&]{return fixture.client->start(legacy_request());});
  require(!first["result"]["success"].asBool(),"withheld legacy true unexpectedly succeeded");
  require(first["result"]["message"].asString().find("fake disable replied; earlier enable still unresolved")!=std::string::npos,
    "successful false response not consumed by original set_enabled path");
  row["before_rejection_probes"]=fixture.truth();
  require(row["before_rejection_probes"]["unresolved_enable_headers"].asUInt64()==1&&
    !row["before_rejection_probes"]["fake_backend_enabled"].asBool(),"legacy original controlled-order precondition");
  auto stopped=legacy_call(row,"STOP_while_original_true_unresolved",[&]{return fixture.client->stop();});
  auto reset=legacy_call(row,"RESET_while_original_true_unresolved",[&]{return fixture.client->reset_with_result();});
  auto next=legacy_request();next.request_id="unknown_enable_second_start";
  auto restart=legacy_call(row,"START_again_while_original_true_unresolved",[&]{return fixture.client->start(next);});
  row["after_rejection_probes"]=fixture.truth();
  auto health=fixture.client->feedback();row["explicit_health_feedback"]["stale"]=health.stale;
  row["explicit_health_feedback"]["wrench"]=array(health.wrench);
  row["explicit_health_feedback"]["joint_positions"]=array(health.joint_positions);
  fixture.late_first_enable();row["after_original_late_effect"]=fixture.truth();
  legacy_call(row,"STOP_after_original_late_effect",[&]{return fixture.client->stop();});
  row["after_explicit_cleanup"]=fixture.truth();
  row["observed_debt_facts"]["stop_reported_success_while_unresolved"]=stopped["result"]["success"];
  row["observed_debt_facts"]["reset_reported_success_while_unresolved"]=reset["result"]["success"];
  row["observed_debt_facts"]["restart_result"]=restart["result"];
  const bool atomic=first["api"].asString()=="atomic_return";
  row["original_true_future_consumed"]=atomic?Json::Value():Json::Value(false);
  row["late_reply_scope"]=atomic?
    "server apply/send_response only; retained original future get is not observed by fixture":
    "server apply/send_response only; original timed-out local future was discarded";
  row["work_comparable_for_performance"]=false;
  row["work_comparability_reason"]="correcting legacy debt changes actual configure/enable/disable trace";
  if(atomic){
    require(first["evidence"]["delivery"].asInt()==static_cast<int>(massage_motion::CommandDelivery::kUnknown)&&
      first["evidence"]["outcome"].asInt()==static_cast<int>(massage_motion::CommandOutcome::kUnknown)&&
      first["evidence"]["recovery_required"].asBool(),"atomic legacy START lost original uncertainty");
    require(!stopped["result"]["success"].asBool()&&stopped["evidence"]["recovery_required"].asBool()&&
      !reset["result"]["success"].asBool()&&reset["evidence"]["recovery_required"].asBool(),
      "atomic legacy STOP/RESET cleared unresolved true responsibility");
    require(!restart["result"]["success"].asBool()&&
      restart["evidence"]["delivery"].asInt()==static_cast<int>(massage_motion::CommandDelivery::kNotSent)&&
      restart["evidence"]["outcome"].asInt()==static_cast<int>(massage_motion::CommandOutcome::kRejected)&&
      restart["evidence"]["recovery_required"].asBool(),"atomic legacy repeated START must reject before send");
  }else{
    require(stopped["result"]["success"].asBool()&&reset["result"]["success"].asBool()&&!restart["result"]["success"].asBool()&&
      row["after_rejection_probes"]["unresolved_enable_headers"].asUInt64()==2&&
      row["after_original_late_effect"]["fake_backend_enabled"].asBool()&&
      row["after_explicit_cleanup"]["fake_backend_enabled"].asBool(),"original unsafe legacy debt facts changed");
  }
}
void tool_pending(ToolOwnedFixture&fixture,Json::Value&row){
  auto configured=tool_call(row,"CONFIGURE",*fixture.client,[&](std::string&m){return support_tool_configure(*fixture.client,m);});
  require(configured["success"].asBool(),"tool configure positive control failed");
  auto started=tool_call(row,"START_unknown",*fixture.client,[&](std::string&m){return support_tool_start(*fixture.client,m);});
  require(!started["success"].asBool()&&started["recovery_required_after"].asBool(),"tool existing pending debt lost");
  row["before_second_start"]=fixture.truth();
  require(!row["before_second_start"]["enabled"].asBool()&&row["before_second_start"]["unresolved_enable_headers"].asUInt64()==1,
    "tool original true effect/false readback controlled-order precondition failed");
  auto second=tool_call(row,"START_again_while_unknown",*fixture.client,[&](std::string&m){return support_tool_start(*fixture.client,m);});
  row["after_second_start"]=fixture.truth();
  require(!second["success"].asBool()&&second["recovery_required_after"].asBool()&&
    row["after_second_start"]["unresolved_enable_headers"].asUInt64()==1,"tool sent another true or dropped debt");
  fixture.late_first_reply();
  auto stopped=tool_call(row,"explicit_STOP_after_original_reply",*fixture.client,[&](std::string&m){return support_tool_stop(*fixture.client,m);});
  row["after_explicit_cleanup"]=fixture.truth();
  const bool settled=stopped["success"].asBool()&&!stopped["recovery_required_after"].asBool();fixture.mark_explicit_settlement(settled);
  row["original_true_reply_readiness_observed_by_stop"]=settled;
  row["original_true_future_get_called"]=false;row["new_false_response_get_scope"]="original stop consumes its new false response";
  require(settled&&!row["after_explicit_cleanup"]["enabled"].asBool(),"tool explicit original pending settlement failed");
  row["functional_status"]="existing Tool pending defense retained; no invented Tool worker or Legacy bug claim";
}
} // namespace

int main(int argc,char**argv){
  fs::path output;std::string control;Json::Value result;bool writable=false;
  try{
    for(int i=1;i<argc;++i){const std::string arg=argv[i];
      if(arg=="--control"&&i+1<argc)control=argv[++i];
      else if(arg=="--output"&&i+1<argc)output=fs::absolute(argv[++i]);else throw std::runtime_error("invalid argument");}
    const bool tool=control=="tool_probe_pending_defense"||control=="tool_measure_pending_defense";
    const bool unknown=control=="legacy_unknown_probe",omitted=control=="legacy_probe_omit_monitor";
    const bool measure=control=="legacy_measure_success_monitor"||control=="tool_measure_pending_defense";
    require(tool||unknown||omitted||measure||control=="legacy_probe_success_monitor","unknown control");
    require(!output.empty()&&!fs::exists(output),"fresh --output required");writable=true;
    {std::ifstream manifest(A2_LEGACY_TOOL_OVERLAY_MANIFEST);require(bool(manifest),"actual five-source overlay manifest absent");manifest>>result["source_overlay"];}
    require(a2_owned::prepare_interposer(),"interposer cold initialization failed");
    const auto domain=jaka::test::isolated_domain();rclcpp::InitOptions init;init.set_domain_id(domain);rclcpp::init(0,nullptr,init);
    result["control"]=control;result["scope"]="named Legacy/Tool project methods/callbacks/monitor only; not complete ROS causality/full P0/performance";
    result["excluded_boundaries"]="constructor initializers/TF listener library threads/ROS decode/RMW/DDS/fake transport are unowned; Tool recovery flag is separate diagnostic";
    result["required_full_P0_metrics"]=Json::Value();result["full_P0_pass"]=false;
    a2_owned::Measurement measurement;Recorder recorder;Trace trace;
    const auto token=measurement.begin(static_cast<std::uint64_t>(::getpid()));require(bool(token),"measurement begin failed");
    Context context{&measurement,token,&recorder,Role::Caller,measure?Mode::Measure:omitted?Mode::OmitMonitorProbe:Mode::ProbeOnly,
      tool?Backend::Tool:Backend::Legacy};
    bool external=false;std::string fixture_error;
    try{
      if(tool){ToolOwnedFixture fixture(trace,context);
        try{tool_pending(fixture,result["functional"]);}catch(const std::exception&e){fixture_error=e.what();}
        fixture.teardown();external=fixture.external_closed();result["closure"]=fixture.closure();
      }else{LegacyOwnedFixture fixture(trace,result["fixture_cleanup"],context,unknown);
        try{if(unknown)legacy_unknown(fixture,result["functional"]);else legacy_success(fixture,result["functional"]);}
        catch(const std::exception&e){fixture_error=e.what();}
        fixture.teardown();external=fixture.external_closed();result["closure"]=fixture.closure();
      }
    }catch(const std::exception&e){fixture_error=e.what();}
    // No plain records are read until controller, monitor, subscriptions, fake
    // executor, services and nodes have all closed. Error facts persist too.
    const bool closed=measurement.close(token,a2_owned::ExternalClosure{external});const auto snapshot=measurement.snapshot();
    const auto compared=compare(recorder,snapshot,context.mode,context.backend);result["measurement"]=compared.json;
    result["transport"]=trace.snapshot();result["fixture_error"]=fixture_error;
    result["external_closure_derived"]=external;result["close_return"]=closed;
    result["probe_exact"]=compared.exact;result["records_complete"]=compared.records_complete;
    bool mandatory=false;
    if(tool)mandatory=sites_present(recorder,{Site::ToolConstruct,Site::ToolSetAxis,Site::ToolConfigure,Site::ToolStart,
      Site::ToolStop,Site::ToolState,Site::ToolVerify},result["actual_mandatory_sites"]);
    else mandatory=sites_present(recorder,{Site::LegacyConstruct,Site::LegacyDestroy,Site::LegacyConfigure,Site::LegacyStart,
      Site::LegacyStop,Site::LegacyFeedback,Site::LegacyTranslation,Site::LegacyCapture,Site::LegacyResetResult,
      Site::LegacySoftLimits,Site::LegacyFrame,Site::LegacyAxes,Site::LegacyVerify,Site::LegacyRobotReady,Site::LegacyEnable,
      Site::LegacyResult,Site::LegacyJoint,Site::LegacyRobot,Site::LegacyWrench},result["actual_mandatory_sites"]);
    if(!tool&&!unknown)mandatory=sites_present(recorder,{Site::LegacyStatus,Site::LegacyReset,Site::LegacyMonitorLoop,Site::LegacyMonitorIteration,
      Site::LegacyMonitorGuardPassed,Site::MonitorWorker},result["actual_mandatory_sites"])&&mandatory;
    const auto workers=recorder.workers_entered.load(std::memory_order_acquire);
    const auto exits=recorder.workers_exited.load(std::memory_order_acquire);
    result["actual_project_worker_registrations"]=Json::UInt64(workers);
    result["cumulative_slot_limit"]=Json::UInt64(a2_owned::kSlots);result["max_expected_slots"]=tool?1:unknown?5:6;
    const bool workers_ok=workers==(tool||unknown?0U:1U)&&workers==exits;
    const bool closure_ok=external&&closed&&snapshot.quiescent&&snapshot.external_closure_attested&&
      result["closure"]["spin_error"].asString().empty()&&!result["closure"]["stop_threw"].asBool()&&
      !result["closure"]["cleanup_threw"].asBool()&&result["transport"]["transport_closed_after_all_nodes_services_and_executor"].asBool();
    const bool slots_ok=snapshot.used>0&&snapshot.used<=static_cast<std::size_t>(tool?1:unknown?5:6);
    const bool base_ok=fixture_error.empty()&&closure_ok&&slots_ok&&workers_ok&&mandatory&&snapshot.core_valid&&
      !snapshot.errors&&!recorder.errors.load()&&compared.records_complete&&!result["transport"]["overflow"].asBool()&&
      result["transport"]["unowned_real_DSO_calls"].asUInt64()>0&&result["transport"]["unowned_real_DSO_errors"].asUInt64()==0;
    result["named_scope_coverage_reached"]=mandatory;result["closure_checks_pass"]=closure_ok;
    result["slot_capacity_checks_pass"]=slots_ok;result["worker_checks_pass"]=workers_ok;result["base_checks_pass"]=base_ok;
    result["omitted_monitor_probe_only"]=omitted;
    const bool omission_only=compared.nonmonitor_exact&&compared.omitted_monitor_slots==1&&!compared.exact;
    result["omit_monitor_only_checks"]["nonmonitor_slots_exact"]=compared.nonmonitor_exact;
    result["omit_monitor_only_checks"]["missing_monitor_slots"]=compared.omitted_monitor_slots;
    const bool oracle=base_ok&&(measure||(omitted?omission_only:compared.exact));
    result["control_oracle_pass"]=oracle;result["production_callback_coverage_complete"]=false;
    if(unknown)result["unknown_additional_unexercised_sites"]="reset bool wrapper/status getter/all monitor sites; this fresh unknown controller never starts monitor";
    result["unexercised_legacy_methods"]="capabilities/update_reference/update_reference_with_result and inherited default release/session methods remain unexercised";
    result["counter_scope"]="real observer totals per closed TID/role slot; expected probes per site, no fabricated per-site observed delta";
    save(output,result); // preserve every reached fact BEFORE final verdict
    rclcpp::shutdown();return oracle?0:1;
  }catch(const std::exception&e){result["error"]=e.what();if(writable){try{save(output,result);}catch(...){}}
    if(rclcpp::ok())rclcpp::shutdown();std::cerr<<e.what()<<'\n';return 1;}
}
