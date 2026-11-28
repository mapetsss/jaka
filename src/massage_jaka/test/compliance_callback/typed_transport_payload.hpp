#pragma once
// Private fixture evidence only. These overloads preserve actual semantic fields;
// they neither normalize transport work nor decide parity/performance acceptance.
#include "massage_msgs/msg/feedback_read_batch.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_msgs/srv/set_torque_sensor_soft_limit.hpp"
#include "massage_msgs/srv/set_admittance_config.hpp"
#include "massage_msgs/srv/set_force_control_frame.hpp"
#include "massage_msgs/srv/get_admittance_state.hpp"
#include "massage_msgs/srv/set_tool_drive_config.hpp"
#include "massage_msgs/srv/set_tool_drive_frame.hpp"
#include "massage_msgs/srv/set_tool_drive_tuning.hpp"
#include "massage_msgs/srv/get_tool_drive_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include <jsoncpp/json/json.h>
#include <cmath>

namespace a2::transport {
namespace detail {
inline Json::Value number(double value) {
  if (std::isfinite(value)) return Json::Value(value);
  return Json::Value(std::isnan(value) ? "NaN" :
    value > 0 ? "positive_infinity" : "negative_infinity");
}
template<class Sequence> inline Json::Value numbers(const Sequence & values) {
  Json::Value out(Json::arrayValue);
  for (const auto value : values) out.append(number(value));
  return out;
}
template<class Sequence> inline Json::Value integers(const Sequence & values) {
  Json::Value out(Json::arrayValue);
  for (const auto value : values) out.append(Json::Int64(value));
  return out;
}
template<class Sequence> inline Json::Value booleans(const Sequence & values) {
  Json::Value out(Json::arrayValue);
  for (const auto value : values) out.append(bool(value));
  return out;
}
template<class Sequence> inline Json::Value strings(const Sequence & values) {
  Json::Value out(Json::arrayValue);
  for (const auto & value : values) out.append(value);
  return out;
}
} // namespace detail

inline Json::Value typed_payload(const massage_msgs::msg::FeedbackReadBatch & value) {
  Json::Value out(Json::objectValue);
  out["host_id"]=value.host_id;
  out["boot_id"]=value.boot_id;
  out["reader_instance_id"]=value.reader_instance_id;
  out["feedback_source"]=value.feedback_source;
  out["session_id"]=value.session_id;
  out["batch_id"]=Json::UInt64(value.batch_id);
  out["valid"]=value.valid;
  out["start_monotonic_ns"]=Json::Int64(value.start_monotonic_ns);
  out["end_monotonic_ns"]=Json::Int64(value.end_monotonic_ns);
  out["start_unix_ns"]=Json::Int64(value.start_unix_ns);
  out["end_unix_ns"]=Json::Int64(value.end_unix_ns);
  out["lock_wait_ns"]=Json::Int64(value.lock_wait_ns);
  out["signal_names"]=detail::strings(value.signal_names);
  out["signal_start_monotonic_ns"]=detail::integers(value.signal_start_monotonic_ns);
  out["signal_end_monotonic_ns"]=detail::integers(value.signal_end_monotonic_ns);
  out["signal_error_codes"]=detail::integers(value.signal_error_codes);
  out["mode_valid"]=value.mode_valid;
  out["force_enabled"]=value.force_enabled;
  out["force_frame"]=value.force_frame;
  out["torque_reference"]=value.torque_reference;
  out["compensated_wrench_raw"]=detail::numbers(value.compensated_wrench_raw);
  out["tcp_raw_mm_rad"]=detail::numbers(value.tcp_raw_mm_rad);
  out["joints_valid"]=value.joints_valid;
  out["joint_position_rad"]=detail::numbers(value.joint_position_rad);
  out["sensor_time_available"]=value.sensor_time_available;
  out["sensor_time_ns"]=Json::Int64(value.sensor_time_ns);
  out["sensor_clock_domain"]=value.sensor_clock_domain;
  out["sensor_sequence_available"]=value.sensor_sequence_available;
  out["sensor_sequence"]=Json::UInt64(value.sensor_sequence);
  return out;
}

inline Json::Value typed_payload(const massage_msgs::srv::NativeForceControl::Request & value) {
  Json::Value out(Json::objectValue);
  out["command"]=Json::UInt(value.command);
  out["session_id"]=value.session_id;
  out["frame"]=value.frame;
  out["enabled_axes"]=detail::booleans(value.enabled_axes);
  out["damping"]=detail::numbers(value.damping);
  out["rebound"]=detail::numbers(value.rebound);
  out["target_wrench"]=detail::numbers(value.target_wrench);
  out["maximum_world_wrench"]=detail::numbers(value.maximum_world_wrench);
  out["maximum_absolute_wrench"]=detail::numbers(value.maximum_absolute_wrench);
  out["compliance_speed_mm_s"]=detail::number(value.compliance_speed_mm_s);
  out["compliance_angular_speed_rad_s"]=detail::number(value.compliance_angular_speed_rad_s);
  out["approach_speed_mm_s"]=detail::number(value.approach_speed_mm_s);
  out["approach_angular_speed_rad_s"]=detail::number(value.approach_angular_speed_rad_s);
  out["maximum_displacement_mm"]=detail::number(value.maximum_displacement_mm);
  out["timeout"]=detail::number(value.timeout);
  out["require_release_confirmation"]=value.require_release_confirmation;
  out["mode_switch_confirmed"]=value.mode_switch_confirmed;
  out["sensor_frame_confirmed"]=value.sensor_frame_confirmed;
  out["expected_tool_id"]=value.expected_tool_id;
  out["surface_position_mm"]=detail::numbers(value.surface_position_mm);
  out["surface_uncertainty_mm"]=detail::number(value.surface_uncertainty_mm);
  out["minimum_release_clearance_mm"]=detail::number(value.minimum_release_clearance_mm);
  out["maximum_press_depth_mm"]=detail::number(value.maximum_press_depth_mm);
  out["maximum_lateral_displacement_mm"]=detail::number(value.maximum_lateral_displacement_mm);
  out["maximum_release_distance_mm"]=detail::number(value.maximum_release_distance_mm);
  out["release_speed_mm_s"]=detail::number(value.release_speed_mm_s);
  out["release_acceleration_mm_s2"]=detail::number(value.release_acceleration_mm_s2);
  out["release_force_threshold"]=detail::number(value.release_force_threshold);
  out["release_torque_threshold"]=detail::number(value.release_torque_threshold);
  out["release_confirmation_duration"]=detail::number(value.release_confirmation_duration);
  out["release_timeout"]=detail::number(value.release_timeout);
  out["feedback_timeout"]=detail::number(value.feedback_timeout);
  out["compressive_force_sign"]=detail::number(value.compressive_force_sign);
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::NativeForceControl::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  out["session_id"]=value.session_id;
  out["mode_valid"]=value.mode_valid;
  out["force_control_enabled"]=value.force_control_enabled;
  out["motion_active"]=value.motion_active;
  out["faulted"]=value.faulted;
  out["stopping"]=value.stopping;
  out["release_active"]=value.release_active;
  out["recovery_required"]=value.recovery_required;
  out["stop_confirmed"]=value.stop_confirmed;
  out["force_disabled"]=value.force_disabled;
  out["configuration_restored"]=value.configuration_restored;
  out["unloaded"]=value.unloaded;
  out["separated"]=value.separated;
  out["sampled_at_unix_ns"]=Json::Int64(value.sampled_at_unix_ns);
  out["read_batch"]=typed_payload(value.read_batch);
  out["response_send_monotonic_ns"]=Json::Int64(value.response_send_monotonic_ns);
  out["response_send_unix_ns"]=Json::Int64(value.response_send_unix_ns);
  out["tcp_position_mm"]=detail::numbers(value.tcp_position_mm);
  out["world_wrench"]=detail::numbers(value.world_wrench);
  return out;
}

inline Json::Value typed_payload(const massage_msgs::srv::SetTorqueSensorSoftLimit::Request & value) {
  Json::Value out(Json::objectValue);
  out["limits"]=detail::numbers(value.limits);
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetTorqueSensorSoftLimit::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetAdmittanceConfig::Request & value) {
  Json::Value out(Json::objectValue);
  out["axis"]=value.axis;
  out["option"]=value.option;
  out["maximum_speed_wrench"]=detail::number(value.maximum_speed_wrench);
  out["constant_wrench"]=detail::number(value.constant_wrench);
  out["normal_track"]=value.normal_track;
  out["rebound_wrench"]=detail::number(value.rebound_wrench);
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetAdmittanceConfig::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetForceControlFrame::Request & value) {
  Json::Value out(Json::objectValue);
  out["frame"]=value.frame;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetForceControlFrame::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::GetAdmittanceState::Request &) {
  return Json::Value(Json::objectValue);
}
inline Json::Value typed_payload(const massage_msgs::srv::GetAdmittanceState::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  out["force_control_enabled"]=value.force_control_enabled;
  out["manual_admittance_commanded"]=value.manual_admittance_commanded;
  out["control_idle"]=value.control_idle;
  out["force_control_frame"]=value.force_control_frame;
  out["sensor_compensation"]=value.sensor_compensation;
  out["compliance_type"]=value.compliance_type;
  out["compliance_linear_speed_limit_mm_s"]=detail::number(value.compliance_linear_speed_limit_mm_s);
  out["compliance_angular_speed_limit_rad_s"]=detail::number(value.compliance_angular_speed_limit_rad_s);
  out["approach_linear_speed_limit_mm_s"]=detail::number(value.approach_linear_speed_limit_mm_s);
  out["approach_angular_speed_limit_rad_s"]=detail::number(value.approach_angular_speed_limit_rad_s);
  out["control_owner"]=value.control_owner;
  out["soft_limits"]=detail::numbers(value.soft_limits);
  out["axis_options"]=detail::integers(value.axis_options);
  out["maximum_speed_wrench"]=detail::numbers(value.maximum_speed_wrench);
  out["constant_wrench"]=detail::numbers(value.constant_wrench);
  out["normal_track"]=detail::integers(value.normal_track);
  out["rebound_wrench"]=detail::numbers(value.rebound_wrench);
  return out;
}

inline Json::Value typed_payload(const massage_msgs::srv::SetToolDriveConfig::Request & value) {
  Json::Value out(Json::objectValue);
  out["axis"]=value.axis;
  out["option"]=value.option;
  out["rebound"]=detail::number(value.rebound);
  out["rigidity"]=detail::number(value.rigidity);
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetToolDriveConfig::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetToolDriveFrame::Request & value) {
  Json::Value out(Json::objectValue);
  out["frame"]=value.frame;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetToolDriveFrame::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetToolDriveTuning::Request & value) {
  Json::Value out(Json::objectValue);
  out["sensitivity_level"]=value.sensitivity_level;
  out["warning_range"]=value.warning_range;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::SetToolDriveTuning::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  return out;
}
inline Json::Value typed_payload(const massage_msgs::srv::GetToolDriveState::Request &) {
  return Json::Value(Json::objectValue);
}
inline Json::Value typed_payload(const massage_msgs::srv::GetToolDriveState::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["error_code"]=value.error_code;
  out["message"]=value.message;
  out["enabled"]=value.enabled;
  out["warning_state"]=value.warning_state;
  out["frame"]=value.frame;
  out["control_owner"]=value.control_owner;
  out["sensitivity_level"]=value.sensitivity_level;
  out["warning_range"]=value.warning_range;
  out["axis_options"]=detail::integers(value.axis_options);
  out["rebound"]=detail::numbers(value.rebound);
  out["rigidity"]=detail::numbers(value.rigidity);
  return out;
}

inline Json::Value typed_payload(const std_srvs::srv::SetBool::Request & value) {
  Json::Value out(Json::objectValue);
  out["data"]=value.data;
  return out;
}
inline Json::Value typed_payload(const std_srvs::srv::SetBool::Response & value) {
  Json::Value out(Json::objectValue);
  out["success"]=value.success;
  out["message"]=value.message;
  return out;
}
} // namespace a2::transport
