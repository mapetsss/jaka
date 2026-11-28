#include "massage_motion/motion_validation.hpp"
#include "massage_motion/validation_checks.hpp"

namespace massage_motion
{
namespace
{
std::string check_pose(const geometry_msgs::msg::PoseStamped & pose, const std::string & field)
{
  if (pose.header.frame_id.empty()) return field + ".frame_id must not be empty";
  const auto & position = pose.pose.position;
  if (auto error = detail::check_numbers({position.x, position.y, position.z}, 3,
      field + ".position (m)"); !error.empty()) return error;
  return detail::check_quaternion(pose.pose.orientation, field + ".orientation");
}

std::string check_start_state(const moveit_msgs::msg::RobotState & state)
{
  const auto & joints = state.joint_state;
  if (auto error = detail::check_names(joints.name, "start_state.joint_names"); !error.empty())
    return error;
  return detail::check_numbers(joints.position, joints.name.size(), "start_state.positions (rad/m)");
}

ValidationResult check_target(const MotionRequest & request)
{
  const auto invalid = [](const std::string & message) {
    return ValidationResult{false, MotionError::kInvalidRequest, message};
  };
  const auto pose_result = [&](const geometry_msgs::msg::PoseStamped & pose, const std::string & field) {
    const auto error = check_pose(pose, field);
    return error.empty() ? ValidationResult{true, MotionError::kNone, "valid"} : invalid(error);
  };
  switch (request.motion_type) {
    case MotionType::kPtp:
      if (const auto * joints = std::get_if<JointTarget>(&request.target)) {
        if (joints->positions.empty()) return invalid("PTP joint target must not be empty");
        const auto error = detail::check_numbers(joints->positions, joints->positions.size(), "target.positions (rad/m)");
        return error.empty() ? ValidationResult{true, MotionError::kNone, "valid"} : invalid(error);
      }
      if (const auto * named = std::get_if<NamedJointTarget>(&request.target)) {
        if (named->name.empty()) return invalid("PTP named joint target must not be empty");
        return {true, MotionError::kNone, "valid"};
      }
      if (const auto * pose = std::get_if<PoseTarget>(&request.target)) {
        if (pose->linear_cycle_count != 0U)
          return invalid("PTP linear_cycle_count=" + std::to_string(pose->linear_cycle_count) + " required=0");
        if (pose->linear_hold_duration != 0.0)
          return invalid("PTP linear_hold_duration=" + detail::number(pose->linear_hold_duration) + " s required=0");
        return pose_result(pose->pose, "target.pose");
      }
      return {false, MotionError::kTargetTypeMismatch, "PTP requires JointTarget, NamedJointTarget or PoseTarget"};
    case MotionType::kLin:
      if (const auto * pose = std::get_if<PoseTarget>(&request.target)) {
        const auto validation = pose_result(pose->pose, "target.pose");
        if (!validation.valid) return validation;
        if (pose->linear_cycle_count > 20U)
          return invalid("linear_cycle_count=" + std::to_string(pose->linear_cycle_count) + " required<=20");
        if (!std::isfinite(pose->linear_hold_duration) || pose->linear_hold_duration < 0.0 || pose->linear_hold_duration > 5.0)
          return invalid("linear_hold_duration=" + detail::number(pose->linear_hold_duration) + " s required finite [0,5]");
        if (pose->linear_hold_duration > 0.0 && pose->linear_cycle_count == 0U)
          return invalid("positive linear_hold_duration requires linear_cycle_count in [1,20]");
        return {true, MotionError::kNone, "valid"};
      }
      return {false, MotionError::kTargetTypeMismatch, "LIN requires PoseTarget"};
    case MotionType::kCirc:
      if (const auto * circle = std::get_if<CircularTarget>(&request.target)) {
        auto validation = pose_result(circle->interim_pose, "target.interim_pose");
        if (!validation.valid) return validation;
        validation = pose_result(circle->goal_pose, "target.goal_pose");
        if (!validation.valid) return validation;
        if (circle->interim_pose.header.frame_id != circle->goal_pose.header.frame_id)
          return invalid("CIRC frame mismatch: interim=" + circle->interim_pose.header.frame_id + " goal=" + circle->goal_pose.header.frame_id);
        if (circle->circle_count > 20U)
          return invalid("circle_count=" + std::to_string(circle->circle_count) + " required<=20");
        return {true, MotionError::kNone, "valid"};
      }
      return {false, MotionError::kTargetTypeMismatch, "CIRC requires CircularTarget"};
    default:
      return {false, MotionError::kUnsupportedMotion, "unsupported motion type"};
  }
}
}  // namespace

ValidationResult validate_motion_request(const MotionRequest & request)
{
  // 公共参数与动作目标分别校验；只返回首个错误，调用者据错误码决定后续动作。
  const auto invalid = [&](const std::string & message) {
    return ValidationResult{false, MotionError::kInvalidRequest, "request=" + request.request_id + " stage=validation " + message};
  };
  for (const auto & field : {std::pair{"velocity_scale", request.velocity_scale},
      std::pair{"acceleration_scale", request.acceleration_scale}}) {
    if (!std::isfinite(field.second) || field.second <= 0.0 || field.second > 1.0)
      return invalid(std::string(field.first) + "=" + detail::number(field.second) + " required finite (0,1]");
  }
  if (!std::isfinite(request.planning_timeout) || request.planning_timeout <= 0.0)
    return invalid("planning_timeout=" + detail::number(request.planning_timeout) + " s required finite >0");
  if (request.start_state) {
    if (auto error = check_start_state(*request.start_state); !error.empty()) return invalid(error);
  }
  auto result = check_target(request);
  if (!result.valid) result.message = "request=" + request.request_id + " stage=validation " + result.message;
  return result;
}
}  // namespace massage_motion
