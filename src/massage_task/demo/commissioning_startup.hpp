#ifndef MASSAGE_TASK_DEMO_COMMISSIONING_STARTUP_HPP_
#define MASSAGE_TASK_DEMO_COMMISSIONING_STARTUP_HPP_

#include "../src/press/press_force_support.hpp"
#include "massage_jaka/feedback_source_registry.hpp"
#include "massage_msgs/robot_state_evidence.hpp"
#include <yaml-cpp/yaml.h>
#include <mutex>
#include <algorithm>
#include <condition_variable>

namespace massage_task::press_detail {
struct CommissioningSafetySnapshot {
  massage_msgs::msg::RobotMsg message;
  int64_t receive_ns{0};
  uint64_t received{0},accepted{0},valid{0},rejected{0};
  std::string fault,gid,last_rejected_gid,last_rejection;
};

// Only a delivery already accepted by the registry can change the safety cache.
class CommissioningSafetyCache {
 public:
  void receive(const massage_msgs::msg::RobotMsg &s,bool accepted,int64_t now,
               const std::string &gid,const std::string &rejection) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++snapshot_.received;
    changed_.notify_all();
    if(!accepted){++snapshot_.rejected;snapshot_.last_rejected_gid=gid;
      snapshot_.last_rejection=rejection;return;}
    auto &old=snapshot_.message;
    if(snapshot_.accepted && massage_msgs::robot_identity(old)!=massage_msgs::robot_identity(s))
      snapshot_.fault="safety_identity_changed";
    if(snapshot_.accepted && s.feedback_sequence<old.feedback_sequence)
      snapshot_.fault="safety_sequence_regressed";
    if(massage_msgs::robot_safety_fault(s) || s.power_state!=1 || s.servo_state!=1)
      snapshot_.fault="safety_fault_power_servo_or_sdk";
    snapshot_.message=s;snapshot_.receive_ns=now;snapshot_.gid=gid;++snapshot_.accepted;
    if(massage_msgs::robot_source_fresh(s,now,massage_msgs::FeedbackTimingPolicy::control_ns))
      ++snapshot_.valid;
  }
  CommissioningSafetySnapshot snapshot()const {
    std::lock_guard<std::mutex> lock(mutex_);return snapshot_;
  }
  void wait_for_change(uint64_t after,double maximum_wait_s) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait_for(lock,std::chrono::duration<double>(maximum_wait_s),
      [&]{return snapshot_.received!=after;});
  }
 private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  CommissioningSafetySnapshot snapshot_;
};

struct CommissioningObservation {
  massage_jaka::FeedbackSourceRegistry::Status sources;
  CommissioningSafetySnapshot safety;
  ComplianceFeedback force;
  int64_t use_ns{0};
};
struct CommissioningDecision {
  enum State {kWait,kReady,kReject,kTimeout} state{kWait};
  std::string reason;
  massage_msgs::RobotSourceCheck safety_source;
  std::optional<int64_t> safety_receive_age,state_source_age,state_receive_age;
};

// The startup deadline belongs to source construction, not to each wait stage.
// Runtime calls use the very same evidence checks, but never return kWait.
inline CommissioningDecision check_commissioning(const CommissioningObservation &o,
    const PressForceProfile &p,const std::string &reader_prefix,bool startup,
    int64_t deadline_ns,bool canceled=false) {
  CommissioningDecision d;
  const auto &s=o.safety.message;const auto &f=o.force;const auto &b=f.read_batch;
  const auto limit=massage_msgs::FeedbackTimingPolicy::control_ns;
  d.safety_source=massage_msgs::check_robot_source(s,o.use_ns,limit);
  if(o.safety.accepted && s.reader_instance_id.rfind(reader_prefix,0)!=0)
    d.safety_source={"reader_mismatch",{}};
  if(o.safety.fault=="safety_identity_changed" || o.safety.fault=="safety_sequence_regressed")
    d.safety_source={"identity_or_sequence_fault",{}};
  if(o.safety.accepted && o.safety.receive_ns>0 && o.safety.receive_ns<=o.use_ns)
    d.safety_receive_age=o.use_ns-o.safety.receive_ns;
  const bool batch_clock=b.host_id==massage_msgs::host_clock::host_id() &&
    b.boot_id==massage_msgs::host_clock::boot_id() && !b.reader_instance_id.empty();
  if(batch_clock && b.reader_instance_id.rfind(reader_prefix,0)==0 &&
      b.start_monotonic_ns>0 && b.end_monotonic_ns>=b.start_monotonic_ns && b.end_monotonic_ns<=o.use_ns)
    d.state_source_age=o.use_ns-b.start_monotonic_ns;
  if(f.receive_monotonic_ns>0 && f.receive_monotonic_ns<=o.use_ns)
    d.state_receive_age=o.use_ns-f.receive_monotonic_ns;
  auto fail=[&](const std::string &reason,bool fatal=false) {
    d.reason=reason;
    d.state=(!startup || fatal)?CommissioningDecision::kReject:
      (o.use_ns>=deadline_ns?CommissioningDecision::kTimeout:CommissioningDecision::kWait);
    return d;
  };
  if(canceled)return fail("canceled",true);
  if(o.sources.fault)return fail("source_fault:"+o.sources.reason,true);
  if(!o.safety.fault.empty())return fail(o.safety.fault,true);
  if(!o.sources.confirmed)return fail("source_pending:"+o.sources.reason);
  if(f.status==ComplianceStatus::kFault)return fail("strict_backend_fault",true);
  if(!o.safety.accepted)return fail("safety_missing");
  if(!d.safety_source) {
    const std::string reason=d.safety_source.reason;
    return fail(reason=="safety_invalid"?reason:"safety_"+reason,
      reason!="safety_invalid" && reason!="source_age_exceeded");
  }
  if(s.reader_instance_id.rfind(reader_prefix,0)!=0)return fail("safety_reader_mismatch",true);
  if(!d.safety_receive_age)return fail("safety_receive_time_invalid",true);
  if(!massage_msgs::FeedbackTimingPolicy::accepts(*d.safety_receive_age,limit))return fail("safety_receive_age_exceeded");
  if(b.batch_id==0)return fail("strict_batch_missing");
  if(!batch_clock)return fail("strict_host_boot_or_reader_invalid",true);
  // Safety and STATE are independent readers; each must belong to the bound driver.
  if(b.reader_instance_id.rfind(reader_prefix,0)!=0)return fail("strict_reader_mismatch",true);
  if(std::any_of(b.signal_error_codes.begin(),b.signal_error_codes.end(),[](auto e){return e!=0;}))
    return fail("strict_sdk_read_error",true);
  if(!d.state_source_age)return fail("strict_source_time_invalid",true);
  if(!massage_msgs::FeedbackTimingPolicy::accepts(*d.state_source_age,limit))return fail("strict_source_age_exceeded");
  if(!d.state_receive_age)return fail("strict_receive_time_invalid",true);
  if(!massage_msgs::FeedbackTimingPolicy::accepts(*d.state_receive_age,limit))return fail("strict_receive_age_exceeded");
  if(!b.valid || !b.mode_valid || !b.joints_valid || b.feedback_source!="state_sdk" || f.feedback_source!="state_sdk")
    return fail("strict_batch_invalid");
  const auto check=check_protected_sample(f,p);
  if(!check)return fail("strict_sample:"+check.message(),bool(check_fresh(f,p)));
  if(startup) {
    if(f.force_enabled || !f.session_id.empty() || f.release_active)
      return fail("startup_force_or_lease_active",true);
    if(s.motion_state!=0)return fail("startup_robot_not_stationary");
    const auto unloaded=check_no_contact(f,p,.0032);
    if(!unloaded)return fail("startup_precontact:"+unloaded.message(),true);
    if(o.use_ns>=deadline_ns)return fail("startup_deadline",false);
  }
  d.state=CommissioningDecision::kReady;d.reason="ready";return d;
}

inline std::string commissioning_diagnostic(const std::string &phase,
    const CommissioningObservation &o,const CommissioningDecision &d,int64_t deadline_ns) {
  YAML::Emitter e;const auto &s=o.safety.message;const auto &b=o.force.read_batch;
  auto age=[&](const char *key,const std::optional<int64_t> &v){e<<YAML::Key<<key<<YAML::Value;
    if(v)e<<*v;else e<<YAML::Null;};
  e<<YAML::Flow<<YAML::BeginMap<<YAML::Key<<"phase"<<YAML::Value<<phase
   <<YAML::Key<<"decision"<<YAML::Value<<static_cast<int>(d.state)
   <<YAML::Key<<"reason"<<YAML::Value<<d.reason
   <<YAML::Key<<"use_monotonic_ns"<<YAML::Value<<o.use_ns
   <<YAML::Key<<"deadline_ns"<<YAML::Value<<deadline_ns
   <<YAML::Key<<"limit_ns"<<YAML::Value<<massage_msgs::FeedbackTimingPolicy::control_ns
   <<YAML::Key<<"source_confirmed"<<YAML::Value<<o.sources.confirmed
   <<YAML::Key<<"source_fault"<<YAML::Value<<o.sources.fault
   <<YAML::Key<<"source_confirmed_ns"<<YAML::Value<<o.sources.confirmed_ns
   <<YAML::Key<<"source_reason"<<YAML::Value<<o.sources.reason
   <<YAML::Key<<"safety_received"<<YAML::Value<<o.safety.received
   <<YAML::Key<<"safety_accepted"<<YAML::Value<<o.safety.accepted
   <<YAML::Key<<"safety_valid_count"<<YAML::Value<<o.safety.valid
   <<YAML::Key<<"safety_source_rejected"<<YAML::Value<<o.safety.rejected
   <<YAML::Key<<"safety_gid"<<YAML::Value<<o.safety.gid
   <<YAML::Key<<"last_rejected_gid"<<YAML::Value<<o.safety.last_rejected_gid
   <<YAML::Key<<"last_source_rejection"<<YAML::Value<<o.safety.last_rejection
   <<YAML::Key<<"safety_host"<<YAML::Value<<s.host_id
   <<YAML::Key<<"safety_boot"<<YAML::Value<<s.boot_id
   <<YAML::Key<<"safety_reader"<<YAML::Value<<s.reader_instance_id
   <<YAML::Key<<"safety_epoch"<<YAML::Value<<s.session_epoch
   <<YAML::Key<<"safety_valid"<<YAML::Value<<s.safety_valid
   <<YAML::Key<<"safety_motion"<<YAML::Value<<s.motion_state
   <<YAML::Key<<"safety_power"<<YAML::Value<<s.power_state
   <<YAML::Key<<"safety_servo"<<YAML::Value<<s.servo_state
   <<YAML::Key<<"safety_collision"<<YAML::Value<<s.collision_state
   <<YAML::Key<<"safety_sdk_error"<<YAML::Value<<s.sdk_read_error
   <<YAML::Key<<"safety_sequence"<<YAML::Value<<s.feedback_sequence
   <<YAML::Key<<"safety_read_start_ns"<<YAML::Value<<s.read_start_monotonic_ns
   <<YAML::Key<<"safety_read_end_ns"<<YAML::Value<<s.read_end_monotonic_ns
   <<YAML::Key<<"safety_receive_ns"<<YAML::Value<<o.safety.receive_ns
   <<YAML::Key<<"safety_source_check"<<YAML::Value<<d.safety_source.reason;
  age("safety_source_age_ns",d.safety_source.source_age_ns);age("safety_receive_age_ns",d.safety_receive_age);
  e<<YAML::Key<<"state_host"<<YAML::Value<<b.host_id<<YAML::Key<<"state_boot"<<YAML::Value<<b.boot_id
   <<YAML::Key<<"state_reader"<<YAML::Value<<b.reader_instance_id
   <<YAML::Key<<"state_batch_id"<<YAML::Value<<b.batch_id
   <<YAML::Key<<"state_valid"<<YAML::Value<<b.valid
   <<YAML::Key<<"state_mode_valid"<<YAML::Value<<b.mode_valid
   <<YAML::Key<<"state_joints_valid"<<YAML::Value<<b.joints_valid
   <<YAML::Key<<"state_read_start_ns"<<YAML::Value<<b.start_monotonic_ns
   <<YAML::Key<<"state_read_end_ns"<<YAML::Value<<b.end_monotonic_ns
   <<YAML::Key<<"state_receive_ns"<<YAML::Value<<o.force.receive_monotonic_ns
   <<YAML::Key<<"force_enabled"<<YAML::Value<<o.force.force_enabled
   <<YAML::Key<<"force_session"<<YAML::Value<<o.force.session_id;
  age("state_source_age_ns",d.state_source_age);age("state_receive_age_ns",d.state_receive_age);
  e<<YAML::EndMap;return e.c_str();
}
}  // namespace massage_task::press_detail
#endif
