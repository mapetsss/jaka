#include "massage_motion/execution_validation.hpp"
#include "massage_motion/validation_checks.hpp"

namespace massage_motion
{
namespace
{
// 保留非递减时间契约，允许已经到位的单点或零时长静止轨迹。
// 实际执行后端仍负责运动语义、起点误差和硬件可执行性的检查。
std::string check_time(const builtin_interfaces::msg::Duration & time, std::int64_t & previous,
  const std::string & field)
{
  if (time.sec < 0 || time.nanosec >= 1000000000U)
    return field + " sec=" + std::to_string(time.sec) + " nanosec=" + std::to_string(time.nanosec) +
      " required sec>=0 and nanosec<1000000000";
  const auto nanoseconds = static_cast<std::int64_t>(time.sec) * 1000000000 + time.nanosec;
  if (nanoseconds < previous)
    return field + "=" + std::to_string(nanoseconds) + " ns required>=" + std::to_string(previous) + " ns";
  previous = nanoseconds;
  return {};
}

std::string check_joint_trajectory(const trajectory_msgs::msg::JointTrajectory & trajectory)
{
  if (trajectory.points.empty()) return {};
  if (auto error = detail::check_names(trajectory.joint_names, "joint_trajectory.joint_names"); !error.empty()) return error;
  std::int64_t previous = 0;
  for (std::size_t index = 0; index < trajectory.points.size(); ++index) {
    const auto & point = trajectory.points[index];
    const auto field = "joint_trajectory.point[" + std::to_string(index) + "]";
    const auto count = trajectory.joint_names.size();
    if (auto error = detail::check_numbers(point.positions, count, field + ".positions"); !error.empty()) return error;
    if (auto error = detail::check_numbers(point.velocities, count, field + ".velocities", true); !error.empty()) return error;
    if (auto error = detail::check_numbers(point.accelerations, count, field + ".accelerations", true); !error.empty()) return error;
    if (auto error = detail::check_numbers(point.effort, count, field + ".effort", true); !error.empty()) return error;
    if (auto error = check_time(point.time_from_start, previous, field + ".time_from_start"); !error.empty()) return error;
  }
  return {};
}

std::string check_twists(const std::vector<geometry_msgs::msg::Twist> & twists,
  std::size_t count, const std::string & field)
{
  if (twists.empty()) return {};
  if (twists.size() != count)
    return field + " size=" + std::to_string(twists.size()) + " required=" + std::to_string(count);
  for (std::size_t index = 0; index < twists.size(); ++index) {
    const auto & twist = twists[index];
    if (auto error = detail::check_numbers({twist.linear.x, twist.linear.y, twist.linear.z,
        twist.angular.x, twist.angular.y, twist.angular.z}, 6,
        field + "[" + std::to_string(index) + "]"); !error.empty()) return error;
  }
  return {};
}

std::string check_multi_dof_trajectory(const trajectory_msgs::msg::MultiDOFJointTrajectory & trajectory)
{
  if (trajectory.points.empty()) return {};
  if (auto error = detail::check_names(trajectory.joint_names, "multi_dof_joint_trajectory.joint_names"); !error.empty()) return error;
  const auto count = trajectory.joint_names.size();
  std::int64_t previous = 0;
  for (std::size_t index = 0; index < trajectory.points.size(); ++index) {
    const auto & point = trajectory.points[index];
    const auto field = "multi_dof_joint_trajectory.point[" + std::to_string(index) + "]";
    if (point.transforms.size() != count)
      return field + ".transforms size=" + std::to_string(point.transforms.size()) + " required=" + std::to_string(count);
    for (std::size_t joint = 0; joint < count; ++joint) {
      const auto & transform = point.transforms[joint];
      const auto location = field + ".transform[" + std::to_string(joint) + "]";
      if (auto error = detail::check_numbers({transform.translation.x, transform.translation.y,
          transform.translation.z}, 3, location + ".translation (m)"); !error.empty()) return error;
      if (auto error = detail::check_quaternion(transform.rotation, location + ".rotation"); !error.empty()) return error;
    }
    if (auto error = check_twists(point.velocities, count, field + ".velocities"); !error.empty()) return error;
    if (auto error = check_twists(point.accelerations, count, field + ".accelerations"); !error.empty()) return error;
    if (auto error = check_time(point.time_from_start, previous, field + ".time_from_start"); !error.empty()) return error;
  }
  return {};
}
}  // namespace

ExecutionValidationResult validate_execution_request(const ExecutionRequest & request)
{
  const auto invalid = [&](const std::string & message) {
    return ExecutionValidationResult{false, ExecutionError::kInvalidRequest,
      "request=" + request.request_id + " stage=execution_validation " + message};
  };
  if (!std::isfinite(request.timeout) || request.timeout <= 0.0)
    return invalid("timeout=" + detail::number(request.timeout) + " s required finite >0");
  const auto & trajectory = request.robot_trajectory;
  if (trajectory.joint_trajectory.points.empty() && trajectory.multi_dof_joint_trajectory.points.empty())
    return {false, ExecutionError::kEmptyTrajectory, "request=" + request.request_id + " stage=execution_validation robot_trajectory is empty"};
  if (auto error = check_joint_trajectory(trajectory.joint_trajectory); !error.empty()) return invalid(error);
  if (auto error = check_multi_dof_trajectory(trajectory.multi_dof_joint_trajectory); !error.empty()) return invalid(error);
  return {true, ExecutionError::kNone, "请求有效"};
}
}  // namespace massage_motion
