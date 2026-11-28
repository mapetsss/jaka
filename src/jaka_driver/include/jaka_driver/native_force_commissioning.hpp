#ifndef JAKA_DRIVER__NATIVE_FORCE_COMMISSIONING_HPP_
#define JAKA_DRIVER__NATIVE_FORCE_COMMISSIONING_HPP_
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include "jaka_driver/native_force_geometry.hpp"
#include <utility>

namespace jaka_driver
{
// Authoritative driver envelope for the distinct commissioning operation. This
// validates permission to attempt a small test; it cannot certify its outcome.
inline bool commissioning_limits_valid(const massage_msgs::srv::NativeForceControl::Request &r)
{
  if (r.frame!=1 || !r.require_release_confirmation || r.mode_switch_confirmed ||
      !r.sensor_frame_confirmed || r.target_wrench[2]>-.5 || r.target_wrench[2]<-2)
    return false;
  for (const auto &v : {
      std::pair{r.compliance_speed_mm_s,1.0},std::pair{r.approach_speed_mm_s,2.0},
      std::pair{r.compliance_angular_speed_rad_s,.01},std::pair{r.approach_angular_speed_rad_s,.01},
      std::pair{r.maximum_displacement_mm,10.0},std::pair{r.timeout,25.0},
      std::pair{r.maximum_press_depth_mm,2.0},std::pair{r.maximum_lateral_displacement_mm,1.0},
      std::pair{r.maximum_release_distance_mm,12.0},std::pair{r.release_speed_mm_s,8.0},
      std::pair{r.release_acceleration_mm_s2,60.0},std::pair{r.release_force_threshold,1.0},
      std::pair{r.release_torque_threshold,.1},std::pair{r.release_timeout,5.0},
      std::pair{r.feedback_timeout,massage_msgs::FeedbackTimingPolicy::control_seconds}})
    if (!std::isfinite(v.first) || v.first<=0 || v.first>v.second) return false;
  if (!std::isfinite(r.surface_uncertainty_mm) || r.surface_uncertainty_mm<0 ||
      r.surface_uncertainty_mm>1.2+1e-9 || !std::isfinite(r.minimum_release_clearance_mm) ||
      r.minimum_release_clearance_mm<2 || r.minimum_release_clearance_mm>5 ||
      !std::isfinite(r.release_confirmation_duration) || r.release_confirmation_duration<.3 ||
      r.release_confirmation_duration>=r.release_timeout) return false;
  for (std::size_t i=0;i<6;++i) {
    if (r.enabled_axes[i]!=(i==2) || !std::isfinite(r.target_wrench[i]) ||
        (i!=2 && r.target_wrench[i]!=0)) return false;
    for (double v : {r.maximum_absolute_wrench[i],r.maximum_world_wrench[i]})
      if (!std::isfinite(v) || v<=std::abs(r.target_wrench[i]) || v>(i<3?5:1)) return false;
  }
  return true;
}

inline bool commissioning_origin_valid(const massage_msgs::srv::NativeForceControl::Request &r,
    const massage_msgs::msg::FeedbackReadBatch &b, const std::array<double,6> &world_wrench,
    int64_t now_ns)
{
  if (!b.valid || !b.joints_valid || !b.mode_valid || b.force_enabled || !b.session_id.empty() ||
      b.feedback_source!="state_sdk" ||
      b.host_id!=massage_msgs::host_clock::host_id() || b.boot_id!=massage_msgs::host_clock::boot_id() ||
      b.reader_instance_id.empty() || b.batch_id==0 || b.start_monotonic_ns<=0 ||
      b.end_monotonic_ns<b.start_monotonic_ns || b.end_monotonic_ns>now_ns ||
      !massage_msgs::FeedbackTimingPolicy::accepts(now_ns-b.start_monotonic_ns,
        massage_msgs::FeedbackTimingPolicy::nanoseconds(r.feedback_timeout))) return false;
  for (double v:r.surface_position_mm) if (!std::isfinite(v)) return false;
  for (double v:b.tcp_raw_mm_rad) if (!std::isfinite(v)) return false;
  for (double v:b.joint_position_rad) if (!std::isfinite(v)) return false;
  for (std::size_t i=0;i<6;++i)
    if (!std::isfinite(world_wrench[i]) || std::abs(world_wrench[i])>(i<3?1:.1)) return false;
  if (std::hypot(std::hypot(world_wrench[0],world_wrench[1]),world_wrench[2])>r.release_force_threshold ||
      std::hypot(std::hypot(world_wrench[3],world_wrench[4]),world_wrench[5])>r.release_torque_threshold)
    return false;
  const auto &p=b.tcp_raw_mm_rad;
  // Start at the already planned 5 mm precontact point. No automatic seeking
  // from an arbitrary pose, nor reinterpretation of current TCP as the surface.
  if (std::hypot(p[0]-r.surface_position_mm[0],p[1]-r.surface_position_mm[1])>.5 ||
      std::abs(p[2]-r.surface_position_mm[2]-5)>.5) return false;
  Rpy a{};a.rx=p[3];a.ry=p[4];a.rz=p[5];
  return rpy_rotation(a)[8]<=-std::cos(.05);
}
}
#endif
