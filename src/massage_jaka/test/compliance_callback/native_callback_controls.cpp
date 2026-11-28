#include "native_fixture.hpp"
#include "scripts/tests/isolated_ros_domain.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <algorithm>
#include <unistd.h>

namespace fs=std::filesystem;
using namespace a2_callback;
namespace {
Json::Value counts(a2_owned::Counts c){Json::Value j;
  j["allocations"]=Json::UInt64(c.allocations);j["locks"]=Json::UInt64(c.locks);j["threads"]=Json::UInt64(c.threads);return j;}
void save(const fs::path&p,const Json::Value&j){std::ofstream out(p);require(bool(out),"output open failed");out<<j<<'\n';require(bool(out),"output write failed");}
struct Comparison {Json::Value json;bool exact{true},records_complete{true};};
struct PauseWitness {
  std::uint64_t window_id{},timer_receipt{},tcp_receipt{};
  bool published{},completed{},cleared_inside_pause{};
};
class PauseWindow {
  Recorder &recorder_;
public:
  PauseWindow(Recorder &recorder,std::uint64_t id):recorder_(recorder){
    require(id!=0,"Pause window id must be nonzero");
    require(recorder.pause_timer_completed_record.load(std::memory_order_acquire)==0&&
      recorder.pause_tcp_completed_record.load(std::memory_order_acquire)==0,"single Pause window receipts already used");
    std::uint64_t empty=0;
    require(recorder.pause_window_id.compare_exchange_strong(empty,id,
      std::memory_order_release,std::memory_order_relaxed),"Pause window already open");
  }
  ~PauseWindow(){recorder_.pause_window_id.store(0,std::memory_order_release);}
  PauseWindow(const PauseWindow&)=delete;
};
Comparison compare(const Recorder&log,const a2_owned::Snapshot&snapshot,Mode mode){
  // Plain Record fields are read ONLY after client destructor, both owned
  // worker joins and fake executor join. Atomic entries is progress, not publication.
  Comparison out;const auto used=log.used.load(std::memory_order_acquire);
  if(used>kRecords){out.exact=out.records_complete=false;return out;}
  std::array<a2_owned::Counts,a2_owned::kSlots> expected{};
  std::array<std::uint64_t,a2_owned::kSlots> probes{};
  for(std::size_t i=0;i<used;++i){const auto&r=log.rows[i];Json::Value j;
    j["site"]=site_name(r.site);j["source"]=r.site==Site::Wrench?"wrench_subscriber.cpp":
      r.worker?"execution_callback_executor.hpp":"jaka_native_force_controller.cpp";
    j["owner"]=Json::UInt64(r.owner);j["epoch"]=Json::UInt64(r.epoch);j["actual_tid"]=Json::UInt64(r.tid);
    j["hook_thread_instance"]=Json::UInt64(r.instance);j["role"]=static_cast<int>(r.role);
    j["worker_registration_event"]=r.worker;j["registration_bound"]=r.registration_bound;
    j["full_measure_region_entered"]=r.region_entered;j["probe_region_entered"]=r.probe_counted;
    j["probe_DSO_return"]=r.probe_result;j["exited"]=r.exited;
    j["pause_entry_window_id"]=Json::UInt64(r.pause_entry_window_id);
    j["pause_exit_window_id"]=Json::UInt64(r.pause_exit_window_id);
    j["expected_probe_counts"]=counts({r.expected_allocations,r.expected_locks,r.expected_threads});
    if(!r.exited||r.probe_result||!r.registration_bound)out.records_complete=false;
    if(mode==Mode::Measure&&!r.worker&&!r.region_entered)out.records_complete=false;
    std::size_t slot=a2_owned::kSlots;unsigned matches=0;
    for(std::size_t k=0;k<snapshot.used;++k)if(snapshot.slots[k].tid==r.tid&&snapshot.slots[k].role==r.role){slot=k;++matches;}
    if(matches!=1){out.exact=false;j["slot_mapping_error"]="actual TID+role must select exactly one quiescent core slot";}
    else{
      // Hook instance and core instance are DIFFERENT sequences, never equated.
      const auto&s=snapshot.slots[slot];j["core_slot"]=Json::UInt64(slot);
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
    if(s.entries!=s.exits)out.records_complete=false;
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
bool pause_identity_window(const Record&r,const a2_owned::Token&token,
    std::uint64_t window,Json::Value&facts){
  facts["owner"]=Json::UInt64(r.owner);facts["epoch"]=Json::UInt64(r.epoch);
  facts["entry_window_id"]=Json::UInt64(r.pause_entry_window_id);
  facts["exit_window_id"]=Json::UInt64(r.pause_exit_window_id);
  const bool identity=r.owner==token.owner&&r.epoch==token.epoch;
  const bool same_window=window!=0&&r.pause_entry_window_id==window&&r.pause_exit_window_id==window;
  facts["owner_epoch_match"]=identity;facts["same_nonzero_window"]=same_window;
  return identity&&same_window;
}
bool pause_thread_site(const Record&r,Site expected_site,Role expected_role,
    const a2_owned::Snapshot&snapshot,Json::Value&facts){
  facts["site"]=site_name(r.site);facts["expected_site"]=site_name(expected_site);
  facts["role"]=static_cast<int>(r.role);facts["expected_role"]=static_cast<int>(expected_role);
  facts["actual_tid"]=Json::UInt64(r.tid);facts["hook_thread_instance"]=Json::UInt64(r.instance);
  const bool site_role=r.site==expected_site&&r.role==expected_role&&!r.worker;
  std::size_t slot=a2_owned::kSlots;unsigned matches=0;
  if(snapshot.used<=a2_owned::kSlots){
    for(std::size_t i=0;i<snapshot.used;++i){
      if(snapshot.slots[i].tid==r.tid&&snapshot.slots[i].role==r.role){slot=i;++matches;}
    }
  }
  const bool mapped=r.tid!=0&&r.instance!=0&&matches==1;
  bool worker_slot=false;
  if(mapped){const auto&s=snapshot.slots[slot];
    facts["core_slot"]=Json::UInt64(slot);facts["core_thread_instance"]=Json::UInt64(s.thread_instance);
    facts["core_binding"]=static_cast<int>(s.binding);
    worker_slot=s.binding==a2_owned::Binding::Worker&&s.thread_instance!=0;
  }
  facts["site_role_match"]=site_role;facts["unique_actual_tid_role_slot"]=mapped;
  facts["real_worker_slot"]=worker_slot;
  return site_role&&mapped&&worker_slot;
}
bool pause_probe_completed(const Record&r,Json::Value&facts){
  facts["registration_bound"]=r.registration_bound;facts["probe_counted"]=r.probe_counted;
  facts["DSO_return"]=r.probe_result;facts["exited"]=r.exited;
  facts["expected_probe_counts"]=counts({r.expected_allocations,r.expected_locks,r.expected_threads});
  facts["per_site_observed_counter"]=Json::Value();
  const bool bound_and_exited=r.registration_bound&&r.exited;
  const bool actual_probe_completed=r.probe_counted&&r.probe_result==0;
  const bool known_n=r.expected_allocations==1&&r.expected_locks==1&&r.expected_threads==0;
  facts["bound_and_exited"]=bound_and_exited;facts["actual_probe_completed"]=actual_probe_completed;
  facts["original_known_N"]=known_n;
  return bound_and_exited&&actual_probe_completed&&known_n;
}
bool pause_completion_check(const Recorder&log,const a2_owned::Snapshot&snapshot,
    const PauseWitness&witness,bool whole_slot_exact,Json::Value&facts){
  // The exact receipt rows are inspected only after all original workers joined.
  facts["window_id"]=Json::UInt64(witness.window_id);facts["published_after_Pause_constructor"]=witness.published;
  facts["both_receipts_acquired_inside_Pause"]=witness.completed;
  facts["window_cleared_inside_Pause"]=witness.cleared_inside_pause;
  facts["timer_first_completed_record_after_join"]=Json::UInt64(log.pause_timer_completed_record.load(std::memory_order_acquire));
  facts["tcp_first_completed_record_after_join"]=Json::UInt64(log.pause_tcp_completed_record.load(std::memory_order_acquire));
  const auto closed_window=log.pause_window_id.load(std::memory_order_acquire);
  facts["window_after_joined_teardown"]=Json::UInt64(closed_window);
  const bool window_closed=witness.published&&witness.completed&&witness.cleared_inside_pause&&closed_window==0;
  facts["window_lifetime_valid"]=window_closed;
  const auto used=log.used.load(std::memory_order_acquire);
  const std::uint64_t receipts[]={witness.timer_receipt,witness.tcp_receipt};
  const Site sites[]={Site::Timer,Site::Tcp};const Role roles[]={Role::Service,Role::Feedback};
  std::uint64_t tids[2]{};
  bool rows_valid=true;
  for(unsigned i=0;i<2;++i){Json::Value row;
    row["receipt_index_plus_one"]=Json::UInt64(receipts[i]);
    const bool valid_index=used<=kRecords&&receipts[i]!=0&&receipts[i]<=used;
    row["index_valid"]=valid_index;
    if(valid_index){const auto&r=log.rows[receipts[i]-1];tids[i]=r.tid;
      const bool identity=pause_identity_window(r,snapshot.token,witness.window_id,row["identity_window"]);
      const bool thread=pause_thread_site(r,sites[i],roles[i],snapshot,row["thread_site"]);
      const bool probe=pause_probe_completed(r,row["probe_completion"]);
      row["identity_window_valid"]=identity;row["thread_site_valid"]=thread;row["probe_completion_valid"]=probe;
      rows_valid=rows_valid&&identity&&thread&&probe;
    }else rows_valid=false;
    facts["witness_rows"].append(row);
  }
  const bool distinct_rows=receipts[0]!=0&&receipts[0]!=receipts[1];
  const bool distinct_workers=tids[0]!=0&&tids[1]!=0&&tids[0]!=tids[1];
  facts["distinct_rows"]=distinct_rows;facts["distinct_actual_worker_tids"]=distinct_workers;
  facts["whole_slot_expected_observed_exact"]=whole_slot_exact;
  facts["counter_boundary"]="known-N completed receipt plus original whole-slot exact counters; no measured per-site delta";
  const bool valid=window_closed&&rows_valid&&distinct_rows&&distinct_workers&&whole_slot_exact;
  facts["completion_oracle_pass"]=valid;return valid;
}
}
int main(int argc,char**argv){
  fs::path output;std::string control;Json::Value result;bool writable=false;
  try{
    for(int i=1;i<argc;++i){const std::string arg=argv[i];
      if(arg=="--control"&&i+1<argc)control=argv[++i];
      else if(arg=="--output"&&i+1<argc)output=fs::absolute(argv[++i]);else throw std::runtime_error("invalid argument");}
    const bool measure=control=="measure_native_scopes",omitted=control=="omitted_worker_probe_rejected";
    const bool bad_owner=control=="missing_owner_rejected",bad_epoch=control=="stale_epoch_rejected";
    const bool early=control=="nonquiescent_snapshot_rejected",pause=control=="caller_pause_worker_probe";
    const bool poison=control=="unowned_fixture_noncontamination",unknown=control=="unknown_START_transport_teardown";
    require(measure||omitted||bad_owner||bad_epoch||early||pause||poison||unknown||control=="actual_native_probe","unknown control");
    require(!output.empty()&&!fs::exists(output),"fresh --output required");writable=true;
    {std::ifstream manifest(A2_NATIVE_OVERLAY_MANIFEST);require(bool(manifest),"actual overlay manifest absent");
      manifest>>result["source_overlay"];}
    require(a2_owned::prepare_interposer(),"interposer cold initialization failed");
    const auto domain=jaka::test::isolated_domain();rclcpp::InitOptions init;init.set_domain_id(domain);rclcpp::init(0,nullptr,init);
    result["control"]=control;result["scope"]="Native three-source overlay callback integration only; legacy/Tool/complete A2 P0 OPEN";
    a2_owned::Measurement measurement;Recorder recorder;
    const auto token=measurement.begin(static_cast<std::uint64_t>(::getpid()));
    require(bool(token),"measurement begin failed");
    Context context{&measurement,token,&recorder,Role::Caller,measure?Mode::Measure:omitted?Mode::OmitWorkerProbe:Mode::ProbeOnly};
    if(bad_owner)context.token.owner=0;if(bad_epoch)++context.token.epoch;
    bool external=false;std::string fixture_error;PauseWitness pause_witness;
    {
      NativeFixture fixture(context,poison,unknown);
      try{
        fixture.exercise(result["functional"],unknown);
        if(pause){
          pause_witness.window_id=token.epoch; // unique within this owner/epoch's single window
          {
            a2_owned::Pause caller_pause;
            try{
              {PauseWindow window(recorder,pause_witness.window_id);pause_witness.published=true;
                const bool timer=fixture.wait_pause_completion(Site::Timer,pause_witness.timer_receipt);
                const bool tcp=fixture.wait_pause_completion(Site::Tcp,pause_witness.tcp_receipt);
                pause_witness.completed=timer&&tcp;
              } // metadata guard clears before Pause, including exception unwinding
              pause_witness.cleared_inside_pause=recorder.pause_window_id.load(std::memory_order_acquire)==0;
            }catch(...){
              pause_witness.cleared_inside_pause=recorder.pause_window_id.load(std::memory_order_acquire)==0;
              throw;
            }
          }
          require(pause_witness.completed,"caller Pause lacks complete real Timer/TCP probe receipts");
        }
        if(early){
          const auto live=measurement.snapshot();result["live_snapshot_errors"]=Json::UInt64(live.errors);
          result["live_snapshot_rejected"]=!live.quiescent;require(!live.quiescent,"snapshot unexpectedly quiescent while registered workers live");
        }
      }catch(const std::exception&e){fixture_error=e.what();}
      fixture.teardown();external=fixture.external_closed();result["transport"]=fixture.transport_json();
    } // Measurement and recorder outlive client, both workers and full fake transport teardown
    const bool closed=measurement.close(token,a2_owned::ExternalClosure{external});
    const auto snapshot=measurement.snapshot();auto compared=compare(recorder,snapshot,context.mode);
    bool pause_completion_valid=true;
    if(pause){
      result["caller_pause_actual_timer_and_TCP_progress"]=pause_witness.completed;
      pause_completion_valid=pause_completion_check(recorder,snapshot,pause_witness,compared.exact,
        result["caller_pause_completion_witness"]);
    }
    result["fixture_error"]=fixture_error;result["external_closure_derived"]=external;result["close_return"]=closed;
    result["measurement"]=compared.json;result["probe_exact"]=compared.exact;result["records_complete"]=compared.records_complete;
    bool mandatory=true;
    for(const auto site:{Site::Timer,Site::StateResponse,Site::Tcp,Site::Joint,Site::Wrench,Site::ServiceWorker,Site::FeedbackWorker}){
      const auto n=recorder.entries[static_cast<std::size_t>(site)].load();result["actual_mandatory_sites"][site_name(site)]=Json::UInt64(n);
      mandatory=mandatory&&n!=0;
    }
    if(!unknown){
      for(std::uint64_t i=static_cast<std::uint64_t>(Site::Report);i<=static_cast<std::uint64_t>(Site::Session);++i){
        const auto site=static_cast<Site>(i);
        const auto n=recorder.entries[static_cast<std::size_t>(site)].load();
        result["actual_required_method_sites"][site_name(site)]=Json::UInt64(n);mandatory=mandatory&&n!=0;
      }
    }
    const bool accepted=fixture_error.empty()&&external&&closed&&snapshot.core_valid&&snapshot.quiescent&&
      !snapshot.errors&&!recorder.errors.load()&&compared.records_complete&&mandatory&&
      !result["transport"]["stop_cleanup_threw"].asBool()&&!result["transport"]["overflow"].asBool()&&
      !result["transport"]["fake_enabled_at_transport_teardown"].asBool()&&
      result["transport"]["fake_unowned_probe_errors"].asUInt64()==0&&
      recorder.workers_entered.load()==2&&recorder.workers_exited.load()==2&&(measure||compared.exact);
    const bool negative=omitted||bad_owner||bad_epoch||early;
    const bool setup_closed=fixture_error.empty()&&external&&closed&&snapshot.quiescent&&mandatory&&
      recorder.workers_entered.load()==2&&recorder.workers_exited.load()==2&&
      !result["transport"]["stop_cleanup_threw"].asBool()&&!result["transport"]["overflow"].asBool()&&
      !result["transport"]["fake_enabled_at_transport_teardown"].asBool()&&
      result["transport"]["fake_unowned_probe_errors"].asUInt64()==0;
    bool oracle=setup_closed&&(negative?!accepted:accepted);
    if(omitted)oracle=oracle&&fixture_error.empty()&&external&&mandatory&&!compared.exact&&snapshot.core_valid&&!recorder.errors.load();
    if(bad_owner)oracle=oracle&&fixture_error.empty()&&mandatory&&bool(snapshot.errors&a2_owned::bit(a2_owned::Error::WrongOwner));
    if(bad_epoch)oracle=oracle&&fixture_error.empty()&&mandatory&&bool(snapshot.errors&a2_owned::bit(a2_owned::Error::StaleEpoch));
    if(early)oracle=oracle&&fixture_error.empty()&&mandatory&&bool(snapshot.errors&a2_owned::bit(a2_owned::Error::NotQuiescent));
    if(poison)oracle=oracle&&result["transport"]["fake_unowned_probe_calls"].asUInt64()!=0&&result["transport"]["fake_unowned_probe_errors"].asUInt64()==0;
    if(pause)oracle=oracle&&pause_completion_valid;
    result["native_control_accepted"]=accepted;result["finite_control_oracle_pass"]=oracle;
    result["status"]="OBSERVED_BEFORE_FINAL_ORACLE";save(output,result); // expected/observed/IDs/errors always precede final assertion
    require(oracle,"finite Native callback control oracle failed; preserve full observed output");
    result["status"]="FINITE_NATIVE_CONTROL_PASS_NOT_COMPLETE_P0_OR_PERFORMANCE";rclcpp::shutdown();save(output,result);return 0;
  }catch(const std::exception&e){result["status"]="FINITE_NATIVE_CONTROL_FAIL";result["error"]=e.what();
    if(rclcpp::ok())rclcpp::shutdown();if(writable)try{save(output,result);}catch(...){}
    std::cerr<<e.what()<<'\n';return 1;}
}
