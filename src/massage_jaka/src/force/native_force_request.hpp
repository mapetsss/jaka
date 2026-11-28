#ifndef MASSAGE_JAKA__NATIVE_FORCE_REQUEST_HPP_
#define MASSAGE_JAKA__NATIVE_FORCE_REQUEST_HPP_

#include "massage_jaka/jaka_native_force_controller.hpp"

namespace massage_jaka::detail
{
// One SI-to-service mapping for CONFIGURE, START and COMMISSION. Command-specific ownership,
// readback and enable semantics stay in their respective operation methods.
inline JakaNativeForceController::Service::Request make_native_force_request(
    const massage_motion::ComplianceRequest &request, const JakaNativeForceConfig &config,
    uint8_t operation)
{
  using Service = JakaNativeForceController::Service;
  Service::Request command;
  command.command = operation;
  command.session_id = request.request_id;
  command.frame = 1;
  command.enabled_axes = request.enabled_axes;
  command.damping = config.damping;
  command.rebound = config.rebound;
  command.target_wrench = request.target_wrench;
  command.maximum_world_wrench = request.max_absolute_wrench;
  command.maximum_absolute_wrench = request.max_absolute_wrench;
  command.compliance_speed_mm_s = config.compliance_speed_mm_s;
  command.compliance_angular_speed_rad_s = config.angular_speed_rad_s;
  command.approach_speed_mm_s = config.approach_speed_mm_s;
  command.approach_angular_speed_rad_s = config.angular_speed_rad_s;
  command.maximum_displacement_mm = request.max_linear_displacement * 1000;
  command.timeout = request.timeout;
  command.require_release_confirmation = request.require_release_confirmation;
  command.mode_switch_confirmed = request.mode_switch_confirmed;
  command.sensor_frame_confirmed = request.sensor_frame_confirmed;
  command.expected_tool_id = request.expected_tool_id;
  for (std::size_t i = 0; i < 3; ++i)
    command.surface_position_mm[i] = request.surface_position[i] * 1000;
  command.surface_uncertainty_mm = request.surface_uncertainty * 1000;
  command.minimum_release_clearance_mm = request.minimum_release_clearance * 1000;
  command.maximum_press_depth_mm = request.maximum_press_depth * 1000;
  command.maximum_lateral_displacement_mm = request.maximum_lateral_displacement * 1000;
  command.maximum_release_distance_mm = request.maximum_release_distance * 1000;
  command.release_speed_mm_s = request.release_speed * 1000;
  command.release_acceleration_mm_s2 = request.release_acceleration * 1000;
  command.release_force_threshold = request.release_force_threshold;
  command.release_torque_threshold = request.release_torque_threshold;
  command.release_confirmation_duration = request.release_confirmation_duration;
  command.release_timeout = request.release_timeout;
  command.feedback_timeout = request.feedback_timeout;
  command.compressive_force_sign = request.compressive_force_sign;
  if (request.require_release_confirmation)
    command.maximum_absolute_wrench = request.maximum_sensor_wrench;
  return command;
}
} // namespace massage_jaka::detail
#endif
