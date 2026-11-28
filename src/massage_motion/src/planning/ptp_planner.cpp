#include "massage_motion/ptp_planner.hpp"
#include "massage_motion/motion_validation.hpp"
#include "massage_motion/planning_budget.hpp"
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/ptp_profile.hpp"
#include "massage_motion/validation_checks.hpp"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/robot_state/conversions.h"
#include <stdexcept>

namespace massage_motion
{
namespace
{
ValidationResult resolve_target(const MotionRequest & request, const PlannerConfig & config,
  const moveit::core::JointModelGroup * group, const moveit::core::RobotState & start,
  double ik_timeout, moveit::core::RobotState & target)
{
  const auto invalid = [](const std::string & message) {
    return ValidationResult{false, MotionError::kInvalidRequest, message};
  };
  if (const auto * joints = std::get_if<JointTarget>(&request.target)) {
    if (joints->positions.size() != group->getVariableCount())
      return invalid("target.positions size=" + std::to_string(joints->positions.size()) +
        " required=" + std::to_string(group->getVariableCount()));
    target.setJointGroupPositions(group, joints->positions);
  } else if (const auto * named = std::get_if<NamedJointTarget>(&request.target)) {
    if (!target.setToDefaultValues(group, named->name))
      return invalid("named target not found: " + named->name);
  } else if (const auto * pose = std::get_if<PoseTarget>(&request.target)) {
    const auto & position = pose->pose.pose.position;
    const auto & orientation = pose->pose.pose.orientation;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(position.x, position.y, position.z);
    // 公共校验已拒绝非单位或非有限四元数，仅归一化容差内的舍入误差。
    transform.linear() = Eigen::Quaterniond(orientation.w, orientation.x, orientation.y,
      orientation.z).normalized().toRotationMatrix();
    const auto & frame = pose->pose.header.frame_id;
    if (frame != start.getRobotModel()->getModelFrame()) {
      if (!start.knowsFrameTransform(frame)) return invalid("unknown target frame=" + frame);
      transform = start.getFrameTransform(frame) * transform;
    }
    if (!target.setFromIK(group, transform, config.end_effector_link, ik_timeout))
      return {false, MotionError::kPlanningFailed, "target IK failed; timeout=" + detail::number(ik_timeout) + " s"};
  } else {
    return {false, MotionError::kTargetTypeMismatch, "PTP target type unsupported"};
  }
  target.update();
  return {true, MotionError::kNone, "valid"};
}

trajectory_msgs::msg::JointTrajectoryPoint timed_point(
  const PtpProfile & profile, const std::vector<double> & from,
  const std::vector<double> & to, std::size_t index)
{
  const double time = profile.duration * index / profile.intervals;
  const double remaining = std::max(0.0, profile.duration - time);
  double distance = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
  if (time < profile.ramp_duration) {
    distance = 0.5 * profile.acceleration * time * time;
    velocity = profile.acceleration * time;
    acceleration = profile.acceleration;
  } else if (time < profile.ramp_duration + profile.cruise_duration) {
    distance = 0.5 * profile.peak_speed * profile.ramp_duration +
      profile.peak_speed * (time - profile.ramp_duration);
    velocity = profile.peak_speed;
  } else {
    distance = profile.length - 0.5 * profile.acceleration * remaining * remaining;
    velocity = profile.acceleration * remaining;
    acceleration = -profile.acceleration;
  }
  trajectory_msgs::msg::JointTrajectoryPoint point;
  for (std::size_t joint = 0; joint < from.size(); ++joint) {
    const double direction = profile.length > 0.0 ? (to[joint] - from[joint]) / profile.length : 0.0;
    point.positions.push_back(from[joint] + direction * distance);
    point.velocities.push_back(direction * velocity);
    point.accelerations.push_back(index == 0 || index == profile.intervals ? 0.0 : direction * acceleration);
  }
  // 已检查 ROS Duration 与采样上界，此处不会产生越界浮点到整数转换。
  const auto nanoseconds = static_cast<std::int64_t>(std::llround(time * 1e9));
  point.time_from_start.sec = static_cast<std::int32_t>(nanoseconds / 1000000000);
  point.time_from_start.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000);
  return point;
}
}  // namespace

PtpPlanner::PtpPlanner(const rclcpp::Node::SharedPtr & node, const PlannerConfig & config)
: node_(node), config_(config)
{
  if (!node_) throw std::invalid_argument("PTP planner node must not be null");
  if (config_.planning_group.empty()) throw std::invalid_argument("planning_group must not be empty");
  if (config_.end_effector_link.empty()) throw std::invalid_argument("end_effector_link must not be empty");
  move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(node_, config_.planning_group);
  scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  if (!node_->has_parameter("native_ptp_optimize_scene_checks"))
    node_->declare_parameter("native_ptp_optimize_scene_checks", true);
}

PlanResult PtpPlanner::plan(const MotionRequest & request)
{
  PlanningBudget budget(request.planning_timeout);
  std::lock_guard<std::mutex> lock(plan_mutex_);
  PlanningTimer timing(node_->get_logger(), request.request_id + "/native_ptp");
  std::string stage = "validation";
  const auto fail = [&](MotionError error, const std::string & message) {
    PlanResult result;
    result.error = error;
    result.planner_id = "native_joint_ptp";
    result.planning_time = budget.elapsed();
    result.message = "request=" + request.request_id + " planner=" + result.planner_id + " stage=" + stage + " " + message;
    return result;
  };
  const auto stopped = [&]() {
    return fail(budget.remaining() <= 0.0 || PlanningReuseScope::expired() ? MotionError::kTimeout : MotionError::kCanceled,
      "planning budget exhausted or enclosing planning scope stopped; budget=" + detail::number(request.planning_timeout) + " s");
  };
  const auto validation = validate_motion_request(request);
  if (!validation.valid) return fail(validation.error, validation.message);
  if (request.motion_type != MotionType::kPtp)
    return fail(MotionError::kUnsupportedMotion, "required PTP, actual=" + to_string(request.motion_type));
  if (budget.stopped()) return stopped();
  try {
    double speed = 0.20;
    double acceleration = 0.50;
    node_->get_parameter_or("native_ptp_max_speed", speed, speed);
    node_->get_parameter_or("native_ptp_max_acceleration", acceleration, acceleration);
    PtpProfile profile;
    auto profile_validation = make_ptp_profile(0.0, speed, acceleration, profile);
    if (!profile_validation.valid) return fail(profile_validation.error, profile_validation.message);
    speed *= request.velocity_scale;
    acceleration *= request.acceleration_scale;

    stage = "scene";
    if (!budget.wait_for_service(scene_client_)) return stopped();
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    query->components.components = 1023;
    auto future = scene_client_->async_send_request(query);
    if (!budget.wait_for_response(scene_client_, future)) return stopped();
    const auto response = future.get();
    if (!response) return fail(MotionError::kBackendUnavailable, "null planning scene response");
    timing.mark("scene_request");
    const auto model = move_group_->getRobotModel();
    if (!model) return fail(MotionError::kBackendUnavailable, "robot model unavailable");
    const auto * group = model->getJointModelGroup(config_.planning_group);
    if (!group) return fail(MotionError::kInvalidRequest, "unknown planning_group=" + config_.planning_group);
    bool optimize_scene_checks = true;
    node_->get_parameter_or("native_ptp_optimize_scene_checks", optimize_scene_checks, true);
    auto & scene = scene_cache_.update(model, response->scene, optimize_scene_checks);
    PlanningTimer::event(node_->get_logger(), request.request_id + "/native_ptp", "scene_geometry",
      std::string("optimized=") + (optimize_scene_checks ? "true" : "false") + " reused=" + (scene_cache_.reused() ? "true" : "false"));

    stage = "start_state";
    if (budget.stopped()) return stopped();
    moveit::core::RobotState start(scene.getCurrentState());
    if (request.start_state) {
      for (const auto & name : group->getVariableNames()) {
        const auto & joints = request.start_state->joint_state;
        if (std::find(joints.name.begin(), joints.name.end(), name) == joints.name.end())
          return fail(MotionError::kInvalidRequest, "start_state missing joint=" + name);
      }
      moveit::core::robotStateMsgToRobotState(*request.start_state, start);
    } else {
      // 保留原来最多 1 秒的反馈等待，但不超过本次剩余预算。
      const auto current = move_group_->getCurrentState(std::min(1.0, budget.remaining()));
      if (budget.stopped()) return stopped();
      if (!current) return fail(MotionError::kBackendUnavailable, "current joint feedback unavailable");
      start = *current;
    }
    start.update();
    timing.mark("scene_and_start_state");

    stage = "target_and_profile";
    if (budget.stopped()) return stopped();
    auto target = start;
    const auto target_validation = resolve_target(request, config_, group, start,
      std::min(0.1, budget.remaining()), target);
    if (budget.stopped()) return stopped();
    if (!target_validation.valid) return fail(target_validation.error, target_validation.message);
    if (!start.satisfiesBounds(group)) return fail(MotionError::kInvalidRequest, "start_state exceeds joint bounds");
    if (!target.satisfiesBounds(group)) return fail(MotionError::kInvalidRequest, "target exceeds joint bounds");
    std::vector<double> from;
    std::vector<double> to;
    start.copyJointGroupPositions(group, from);
    target.copyJointGroupPositions(group, to);
    double length = 0.0;
    for (std::size_t joint = 0; joint < from.size(); ++joint) {
      const auto & name = group->getVariableNames()[joint];
      if (!std::isfinite(from[joint]) || !std::isfinite(to[joint]))
        return fail(MotionError::kInvalidRequest, "non-finite joint=" + name + " from=" + detail::number(from[joint]) + " to=" + detail::number(to[joint]));
      length = std::max(length, std::abs(to[joint] - from[joint]));
      const auto & bounds = model->getVariableBounds(name);
      if (bounds.velocity_bounded_) speed = std::min(speed, bounds.max_velocity_ * request.velocity_scale);
      if (bounds.acceleration_bounded_) acceleration = std::min(acceleration, bounds.max_acceleration_ * request.acceleration_scale);
    }
    profile_validation = make_ptp_profile(length, speed, acceleration, profile);
    if (!profile_validation.valid) return fail(profile_validation.error, profile_validation.message);
    timing.mark("target_and_profile");

    stage = "collision_check";
    // 均匀关节空间采样独立于时间曲线；禁止以绕障路径替代原生 joint_move 直线。
    for (std::size_t sample = 0; sample <= profile.intervals; ++sample) {
      if (budget.stopped()) return stopped();
      std::vector<double> positions(from.size());
      const double ratio = static_cast<double>(sample) / profile.intervals;
      for (std::size_t joint = 0; joint < from.size(); ++joint)
        positions[joint] = from[joint] + (to[joint] - from[joint]) * ratio;
      target.setJointGroupPositions(group, positions);
      target.update();
      const auto location = "sample=" + std::to_string(sample) + "/" + std::to_string(profile.intervals);
      if (!target.satisfiesBounds(group)) return fail(MotionError::kPlanningFailed, "joint path exceeds bounds " + location);
      const auto collision = check_ptp_collision(scene, target, config_.planning_group, optimize_scene_checks);
      if (collision.collision) {
        std::string pairs;
        for (const auto & contact : collision.contacts)
          pairs += " [" + contact.first.first + " <-> " + contact.first.second + "]";
        return fail(MotionError::kPlanningFailed, "joint path collision " + location + pairs);
      }
    }
    timing.mark("collision_check");

    stage = "time_parameterization";
    PlanResult result;
    auto & trajectory = result.trajectory.joint_trajectory;
    trajectory.joint_names = group->getVariableNames();
    trajectory.points.reserve(profile.intervals + 1);
    for (std::size_t sample = 0; sample <= profile.intervals; ++sample) {
      if (budget.stopped()) return stopped();
      trajectory.points.push_back(timed_point(profile, from, to, sample));
    }
    if (budget.stopped()) return stopped();
    result.success = true;
    result.planner_id = "native_joint_ptp";
    result.moveit_error_code = 1;
    result.planning_time = budget.elapsed();
    result.message = "原生PTP同步关节轨迹与场景检查通过";
    RCLCPP_INFO(node_->get_logger(), "PTP REQUEST PROFILE: speed=%.6f rad/s acceleration=%.6f rad/s2 duration=%.3f s; command parameters, not hardware limits",
      profile.peak_speed, profile.acceleration, profile.duration);
    return result;
  } catch (const std::exception & error) {
    return fail(MotionError::kPlanningFailed, std::string("backend exception: ") + error.what());
  }
}
}  // namespace massage_motion
