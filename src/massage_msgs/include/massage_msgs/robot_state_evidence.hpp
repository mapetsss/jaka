#ifndef MASSAGE_MSGS__ROBOT_STATE_EVIDENCE_HPP_
#define MASSAGE_MSGS__ROBOT_STATE_EVIDENCE_HPP_
#include "massage_msgs/msg/robot_msg.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include <optional>
#include <string_view>
namespace massage_msgs {
inline std::string robot_identity(const msg::RobotMsg &s) {
  return s.host_id+"/"+s.boot_id+"/"+s.reader_instance_id+"/"+std::to_string(s.session_epoch);
}
struct RobotSourceCheck {
  const char *reason{"ready"};
  std::optional<int64_t> source_age_ns;
  explicit operator bool() const {return std::string_view(reason)=="ready";}
};
// Age is meaningful only after host/boot, identity and source time are valid.
inline RobotSourceCheck check_robot_source(const msg::RobotMsg &s,int64_t now,int64_t limit) {
  if(!s.safety_valid)return {"safety_invalid",{}};
  if(s.host_id.empty() || s.host_id!=host_clock::host_id())return {"host_mismatch",{}};
  if(s.boot_id.empty() || s.boot_id!=host_clock::boot_id())return {"boot_mismatch",{}};
  if(s.reader_instance_id.empty())return {"reader_missing",{}};
  if(s.session_epoch==0)return {"epoch_missing",{}};
  if(s.feedback_sequence==0)return {"sequence_missing",{}};
  if(s.read_start_monotonic_ns<=0 || s.read_end_monotonic_ns<s.read_start_monotonic_ns)
    return {"source_time_invalid",{}};
  if(s.read_end_monotonic_ns>now)return {"source_time_future",{}};
  const auto age=now-s.read_start_monotonic_ns;
  if(!FeedbackTimingPolicy::accepts(age,limit))return {"source_age_exceeded",age};
  return {"ready",age};
}
inline bool robot_source_fresh(const msg::RobotMsg &s,int64_t now,int64_t limit) {
  return bool(check_robot_source(s,now,limit));
}
inline bool robot_safety_fault(const msg::RobotMsg &s) {
  return s.controller_code!=0 || s.sdk_read_error!=0 || s.collision_state!=0 ||
    (s.motion_state!=0 && s.motion_state!=3);
}
}
#endif
