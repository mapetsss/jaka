#include "production_hooks.hpp"
#include <sys/syscall.h>
#include <unistd.h>

extern "C" int a2_owned_dso_allocate_and_lock(unsigned) noexcept;
namespace a2_callback {
static_assert(std::atomic<std::uint64_t>::is_always_lock_free,"hook records must be lock-free");
static_assert(std::atomic<const void*>::is_always_lock_free,"object publication must be lock-free");
namespace {
thread_local Context building, current;
thread_local std::uint64_t instance;
std::atomic<std::uint64_t> next_instance{1};
struct Object {std::atomic<const void*> pointer{nullptr}; Context context;};
std::array<Object,8> objects;
void fail(Context c,std::uint64_t bit) noexcept {
  if(c.recorder)c.recorder->errors.fetch_or(bit,std::memory_order_relaxed);
}
std::size_t enter(Context c,Site site,bool worker) noexcept {
  if(!c.recorder)return kRecords;
  const auto index=c.recorder->used.fetch_add(1,std::memory_order_relaxed);
  if(index>=kRecords){fail(c,1);return kRecords;}
  if(!instance)instance=next_instance.fetch_add(1,std::memory_order_relaxed);
  auto &r=c.recorder->rows[index];
  r.owner=c.token.owner;r.epoch=c.token.epoch;r.tid=::syscall(SYS_gettid);
  r.instance=instance;r.site=site;r.role=c.role;r.worker=worker;r.backend=c.backend;
  if(c.mode!=Mode::Measure){r.expected_allocations=1;r.expected_locks=1;}
  c.recorder->entries[static_cast<std::size_t>(site)].fetch_add(1,std::memory_order_release);
  return index;
}
void probe(Context c,std::size_t index) noexcept {
  if(index>=kRecords || c.mode==Mode::Measure)return;
  auto &r=c.recorder->rows[index];
  if((c.mode==Mode::OmitWorkerProbe && c.role!=Role::Caller) ||
      (c.mode==Mode::OmitMonitorProbe && c.role==Role::Monitor)){
    // Actual production entry still performs N and its full original body.
    // This explicitly named negative intentionally omits ONLY its probe Region.
    r.probe_result=a2_owned_dso_allocate_and_lock(1);r.probe_counted=false;
  }else{
    a2_owned::Region region(*c.measurement,c.token);
    r.probe_counted=region.entered();r.probe_result=a2_owned_dso_allocate_and_lock(1);
  }
  if(r.probe_result)fail(c,2);
}
bool same(Context a,Context b) noexcept {
  return a.measurement==b.measurement && a.token.owner==b.token.owner && a.token.epoch==b.token.epoch;
}
}
ConstructionScope::ConstructionScope(Context c) noexcept:previous_(building){building=c;}
ConstructionScope::~ConstructionScope(){building=previous_;}
ConstructionRole::ConstructionRole(Role r) noexcept:previous_(building.role){building.role=r;}
ConstructionRole::~ConstructionRole(){building.role=previous_;}
Context construction() noexcept{return building;}
Context construction(Role r) noexcept{auto c=building;c.role=r;return c;}
void bind_object(const void*p,Context c) noexcept {
  if(!c.measurement)return;
  for(auto&o:objects){const void*empty=nullptr;
    // Publication is serial fixture setup before callbacks/public calls use this object.
    if(o.pointer.load(std::memory_order_acquire)==p){fail(c,4);return;}
    if(o.pointer.compare_exchange_strong(empty,reinterpret_cast<const void*>(1),std::memory_order_acq_rel)){
      o.context=c;o.pointer.store(p,std::memory_order_release);return;
    }
  }fail(c,8);
}
Context object_context(const void*p) noexcept {
  for(auto&o:objects)if(o.pointer.load(std::memory_order_acquire)==p)return o.context;
  return {};
}
void forget_object(const void*p) noexcept {
  for(auto&o:objects)if(o.pointer.load(std::memory_order_acquire)==p){
    o.pointer.store(nullptr,std::memory_order_release);return;
  }
}
void forget_failed_construction(Context c) noexcept {
  // Only invoked after make_shared unwound every original member. No slot is
  // reused while an original worker remains; unexpected constructor failure
  // is a failed child, never an accepted control or evidence of safe production.
  if(!c.recorder || c.recorder->workers_entered.load(std::memory_order_acquire)!=
      c.recorder->workers_exited.load(std::memory_order_acquire)){fail(c,512);return;}
  for(auto&o:objects){const auto p=o.pointer.load(std::memory_order_acquire);
    if(p && p!=reinterpret_cast<const void*>(1) && same(o.context,c))
      o.pointer.store(nullptr,std::memory_order_release);
  }
}
WorkerRegistration::WorkerRegistration(Context c) noexcept:context_(c){
  if(!c.measurement)return;
  if(current.measurement){fail(c,16);return;}
  registration_.emplace(*c.measurement,c.token,c.role,a2_owned::Binding::Worker);
  if(registration_->bound()){current=c;installed_=true;}
  else fail(c,32);
  Site site=Site::Count;
  if(c.role==Role::Service)site=Site::ServiceWorker;
  else if(c.role==Role::Feedback)site=Site::FeedbackWorker;
  else if(c.role==Role::Monitor)site=Site::MonitorWorker;
  else {fail(c,1024);return;}
  record_=enter(c,site,true);
  if(record_<kRecords)c.recorder->rows[record_].registration_bound=installed_;
  c.recorder->workers_entered.fetch_add(1,std::memory_order_release);
  probe(c,record_); // short actual worker-entry known-N, never whole spin/idle
}
WorkerRegistration::~WorkerRegistration(){
  if(!context_.measurement)return;
  if(record_<kRecords)context_.recorder->rows[record_].exited=true;
  if(installed_)current={};
  registration_.reset();
  context_.recorder->workers_exited.fetch_add(1,std::memory_order_release);
}
Scope::Scope(Context c,Site site) noexcept:context_(c){
  if(!c.measurement)return; // unrelated non-selected objects are not adopted
  // Shared Wrench overlay bytes stay identical; the captured object's explicit
  // backend selects this distinct metadata site, never a global active window.
  if(c.backend==Backend::Legacy && site==Site::Wrench)site=Site::LegacyWrench;
  if(current.measurement){
    if(!same(current,c) || (c.role!=Role::Caller && c.role!=current.role)){
      fail(c,64);record_=enter(c,site,false);return;
    }
    context_.role=current.role; // nested methods reuse the real worker binding
  }else{
    registration_.emplace(*c.measurement,c.token,c.role,a2_owned::Binding::Callback);
    if(registration_->bound()){current=c;temporary_=true;}else fail(c,128);
  }
  record_=enter(context_,site,false);
  if(record_<kRecords){
    auto &row=context_.recorder->rows[record_];
    row.registration_bound=bool(current.measurement)&&same(current,c);
    row.pause_entry_window_id=context_.recorder->pause_window_id.load(std::memory_order_acquire);
  }
  if(c.mode==Mode::Measure){region_.emplace(*c.measurement,c.token);
    if(record_<kRecords)context_.recorder->rows[record_].region_entered=region_->entered();
    if(!region_->entered())fail(c,256);
  }
  else probe(context_,record_); // probe ends BEFORE the complete original body runs
}
Scope::~Scope(){
  region_.reset(); // record/JSON work is outside the measured production Region
  if(record_<kRecords){
    auto &row=context_.recorder->rows[record_];
    row.exited=true;
    row.pause_exit_window_id=context_.recorder->pause_window_id.load(std::memory_order_acquire);
    const bool timer=row.site==Site::Timer&&row.role==Role::Service;
    const bool tcp=row.site==Site::Tcp&&row.role==Role::Feedback;
    const bool completed_probe=row.registration_bound&&row.probe_counted&&row.probe_result==0;
    const bool same_window=row.pause_entry_window_id!=0&&row.pause_entry_window_id==row.pause_exit_window_id;
    if((timer||tcp)&&completed_probe&&same_window){
      auto &receipt=timer?context_.recorder->pause_timer_completed_record:
        context_.recorder->pause_tcp_completed_record;
      std::uint64_t empty=0;
      // Publish the first fully exited record; caller never reads a live plain row.
      receipt.compare_exchange_strong(empty,record_+1,std::memory_order_release,std::memory_order_relaxed);
    }
  }
  if(temporary_)current={};
  registration_.reset();
}
const char *site_name(Site s) noexcept {
  static constexpr const char* names[]={"construct","destroy","report_operation","last_evidence",
    "call","call_mode","configure","start","commission","start_operation","stop","feedback",
    "wait_for_feedback","adopt_mode_locked","refresh_mode","release_command","begin_release",
    "complete_release","reset","reset_with_result","status","session_id","timer_callback",
    "STATE_response_callback","TCP_callback","joint_callback","wrench_callback","service_worker_entry",
    "feedback_worker_entry",
    "legacy_construct","legacy_destroy","legacy_capabilities","legacy_start","legacy_configure",
    "legacy_stop","legacy_update_reference","legacy_update_reference_with_result","legacy_feedback",
    "legacy_current_tool_translation","legacy_capture_initial_state","legacy_reset","legacy_reset_with_result",
    "legacy_status","legacy_set_soft_limits","legacy_set_force_control_frame","legacy_configure_axes",
    "legacy_verify_configuration","legacy_robot_ready","legacy_set_enabled","legacy_monitor_loop",
    "legacy_monitor_iteration","legacy_monitor_guard_passed","legacy_set_result","legacy_joint_callback",
    "legacy_robot_callback","legacy_wrench_callback","monitor_worker_entry",
    "tool_construct","tool_set_axis","tool_configure","tool_start","tool_stop","tool_state","tool_verify"};
  static_assert(sizeof(names)/sizeof(names[0])==static_cast<std::size_t>(Site::Count),"site names drift");
  const auto i=static_cast<std::size_t>(s);return i<static_cast<std::size_t>(Site::Count)?names[i]:"invalid_site";
}
const char *backend_name(Backend b) noexcept {
  switch(b){case Backend::Native:return "Native";case Backend::Legacy:return "Legacy";case Backend::Tool:return "Tool";}
  return "invalid_backend";
}
const char *source_name(const Record&r) noexcept {
  if(r.site==Site::Wrench||r.site==Site::LegacyWrench)return "wrench_subscriber.cpp";
  if(r.site==Site::ServiceWorker||r.site==Site::FeedbackWorker)return "execution_callback_executor.hpp";
  if(r.backend==Backend::Legacy)return "jaka_compliance_controller.cpp";
  if(r.backend==Backend::Tool)return "jaka_tool_drive_client.cpp";
  return "jaka_native_force_controller.cpp";
}
} // namespace a2_callback
