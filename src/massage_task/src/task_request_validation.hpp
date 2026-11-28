#ifndef MASSAGE_TASK__TASK_REQUEST_VALIDATION_HPP_
#define MASSAGE_TASK__TASK_REQUEST_VALIDATION_HPP_

#include "massage_task/massage_task_state_machine.hpp"
#include "validation_support.hpp"
#include <algorithm>

namespace massage_task::detail
{
// 单段执行门禁返回首个失败原因，终态由状态机统一生成。
inline std::string validate_common_request(const MassageTaskRequest & request)
{
  if (request.task_id.empty())
    return "task_id 不能为空";
  if (request.execution_environment != "real" && request.execution_environment != "simulation")
    return "execution_environment 必须为 real 或 simulation: actual=" + request.execution_environment;
  const bool plan_only = request.execution_mode == MassageExecutionMode::kPlanOnly;
  if (!plan_only && request.execution_mode != MassageExecutionMode::kFreeSpace &&
    request.execution_mode != MassageExecutionMode::kCompliantContact)
    return "execution_mode 未知";
  if (!plan_only && !request.execute)
    return "execute 必须在执行模式下显式启用";
  auto error = positive_value_error("planning_timeout", request.planning_timeout, "s");
  if (!error.empty())
    return error;
  error = positive_value_error("free_space_velocity_scale", request.free_space_velocity_scale);
  if (!error.empty())
    return error;
  error = range_error("free_space_velocity_scale", request.free_space_velocity_scale, 0, 1);
  if (!error.empty())
    return error;
  error = positive_value_error("free_space_acceleration_scale", request.free_space_acceleration_scale);
  if (!error.empty())
    return error;
  error = range_error("free_space_acceleration_scale", request.free_space_acceleration_scale, 0, 1);
  if (!error.empty())
    return error;
  error = positive_value_error("maximum_tool_axis_error", request.maximum_tool_axis_error, "rad");
  if (!error.empty())
    return error;
  error = range_error("maximum_tool_axis_error", request.maximum_tool_axis_error, 0, M_PI, "rad");
  if (!error.empty())
    return error;
  if (request.press_force.enabled && request.root_task_id.empty())
    return "力控请求的 root_task_id 不能为空";
  if (request.press_force.enabled && request.task_revision == 0)
    return "力控请求的 task_revision 必须大于 0";
  return {};
}

inline std::string validate_position_request(
  const MassageTaskRequest & request, double normal_norm,
  const massage_motion::ToolOrientationResult & orientation)
{
  auto error = range_error("press.hold_duration", request.press.hold_duration, 0, 5, "s");
  if (!error.empty())
    return error;
  if (request.press.hold_duration != 0 && request.technique != massage_motion::TechniquePathType::kPress)
    return "press.hold_duration 仅在按法中允许非零";
  if (request.resume_after_operations != 0 &&
    (request.execution_mode != MassageExecutionMode::kPlanOnly || !request.plan_cache))
    return "resume_after_operations 非零时必须为 PlanOnly 且提供 plan_cache";
  if (!std::isfinite(normal_norm) || normal_norm <= 1.0e-9)
    return invalid_value("surface_normal.norm", normal_norm, "有限数且大于 1e-9");
  if (!orientation.valid)
    return "工具姿态参数无效: " + orientation.message;
  error = positive_value_error("precontact_distance", request.precontact_distance, "m");
  if (!error.empty())
    return error;
  error = positive_value_error("work_ready_clearance", request.work_ready_clearance, "m");
  if (!error.empty())
    return error;
  error = range_error("inter_segment_acceleration_scale", request.inter_segment_acceleration_scale, 0, 1);
  if (!error.empty())
    return error;
  error = range_error("push_repetitions", request.push_repetitions, 1, 100);
  if (!error.empty())
    return error;
  error = positive_value_error("safe_return_patient_margin", request.safe_return_patient_margin, "m");
  if (!error.empty())
    return error;
  error = positive_value_error("safe_return_exit_margin", request.safe_return_exit_margin, "m");
  if (!error.empty())
    return error;
  if (!std::isfinite(request.safe_return_minimum_tool_clearance) || request.safe_return_minimum_tool_clearance < 0)
    return invalid_value("safe_return_minimum_tool_clearance", request.safe_return_minimum_tool_clearance,
             "非负有限数", "m");
  if (!std::isfinite(request.safe_return_minimum_diagnostic_link_z))
    return invalid_value("safe_return_minimum_diagnostic_link_z", request.safe_return_minimum_diagnostic_link_z,
             "有限数", "m");
  return {};
}
inline std::string validate_force_request(const MassageTaskRequest & request)
{
  const auto & profile = request.press_force_profile;
  auto error = profile.validate(request.press_force.target_normal_force);
  if (!error.empty())
    return error;
  if (request.press_force.profile_id != profile.id)
    return "press_force.profile_id 不匹配: actual=" + request.press_force.profile_id + ", expected=" + profile.id;
  if (request.press_force.profile_revision != profile.revision)
    return "press_force.profile_revision 不匹配: actual=" + std::to_string(request.press_force.profile_revision) +
           ", expected=" + std::to_string(profile.revision);
  if (request.contact_pose.header.frame_id != "world")
    return "contact_pose.frame_id 必须为 world";
  if (request.technique != massage_motion::TechniquePathType::kPress)
    return "力控请求必须使用按法 kPress";
  if (request.surface_normal.x != 0 || request.surface_normal.y != 0 || request.surface_normal.z != 1)
    return "当前力控按压的 surface_normal 必须为 world [0,0,1]";
  error = range_error("press.cycles", request.press.cycles, 1, profile.maximum_cycles);
  if (!error.empty())
    return error;
  error = range_error("press.hold_duration", request.press.hold_duration, 0, 5, "s");
  if (!error.empty())
    return error;
  if (request.press.stroke != 0)
    return invalid_value("press.stroke", request.press.stroke, "力控时为 0", "m");
  if (request.press.cycle_duration != 0)
    return invalid_value("press.cycle_duration", request.press.cycle_duration, "力控时为 0", "s");
  if (request.press.sample_period != 0)
    return invalid_value("press.sample_period", request.press.sample_period, "力控时为 0", "s");
  if (request.press.maximum_speed != 0)
    return invalid_value("press.maximum_speed", request.press.maximum_speed, "力控时为 0", "m/s");
  const double speed = std::max(profile.load_speed, profile.release_speed);
  if (!std::isfinite(request.native_cartesian_max_speed) || request.native_cartesian_max_speed < speed)
    return invalid_value("native_cartesian_max_speed", request.native_cartesian_max_speed,
             "有限数且至少为 " + std::to_string(speed), "m/s");
  const double acceleration = std::max(profile.load_acceleration, profile.release_acceleration);
  if (!std::isfinite(request.native_cartesian_max_acceleration) || request.native_cartesian_max_acceleration < acceleration)
    return invalid_value("native_cartesian_max_acceleration", request.native_cartesian_max_acceleration,
             "有限数且至少为 " + std::to_string(acceleration), "m/s^2");
  const auto & point = request.contact_pose.pose.position;
  if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
    return "contact_pose.position 必须为有限数，单位 m";
  const double point_error = std::hypot(std::hypot(point.x - profile.surface[0], point.y - profile.surface[1]),
      point.z - profile.surface[2]);
  if (point_error > profile.point_tolerance)
    return relation_error("工作点与冻结表面基准误差 <= point_tolerance", point_error, profile.point_tolerance, "m");
  if (request.execution_mode != MassageExecutionMode::kPlanOnly)
  {
    if (request.execution_mode != MassageExecutionMode::kCompliantContact)
      return "力控执行必须为 CompliantContact";
    if (!request.execute)
      return "力控执行必须显式启用 execute";
    if (request.execution_environment == "real" && !request.parameters_confirmed)
      return "力控真机执行必须确认 parameters_confirmed";
  }
  return {};
}

}  // 命名空间 massage_task::detail
#endif
