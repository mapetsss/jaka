/**
 * @file cycle_template_reuse.cpp
 * @brief 核对周期模板输入、场景几何及时序/运动学约束，决定模板是否可安全复用。
 */

#include "massage_task/cycle_template_reuse.hpp"
#include "massage_motion/pose_ik_candidate_generator.hpp"
#include "massage_motion/planning_reuse_scope.hpp"
#include "moveit/robot_state/conversions.h"
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include "../joint_trajectory_sampling.hpp"

namespace massage_task
{
namespace
{
bool same_pose(const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b)
{
  if (a.header.frame_id != b.header.frame_id) return false;
  const std::vector<double> differences{a.pose.position.x-b.pose.position.x,
    a.pose.position.y-b.pose.position.y, a.pose.position.z-b.pose.position.z,
    a.pose.orientation.x-b.pose.orientation.x, a.pose.orientation.y-b.pose.orientation.y,
    a.pose.orientation.z-b.pose.orientation.z, a.pose.orientation.w-b.pose.orientation.w};
  return std::all_of(differences.begin(), differences.end(), [](double d) {
      return std::isfinite(d) && std::abs(d) <= 1.0e-10;});
}
double seconds(const builtin_interfaces::msg::Duration & d)
{return d.sec + d.nanosec * 1.0e-9;}
}

bool same_cycle_template_request(const massage_motion::MotionRequest & a,
  const massage_motion::MotionRequest & b)
{
  // 请求新的场景快照前，先拒绝起点不兼容的模板。
  if (!a.start_state || !b.start_state) return false;
  const auto & names = a.start_state->joint_state.name;
  const auto x_start = massage_motion::order_joint_state_positions(names, a.start_state->joint_state);
  const auto y_start = massage_motion::order_joint_state_positions(names, b.start_state->joint_state);
  if (!x_start.valid || !y_start.valid || x_start.positions != y_start.positions) return false;
  if (a.motion_type != b.motion_type || a.velocity_scale != b.velocity_scale ||
    a.acceleration_scale != b.acceleration_scale || a.avoid_collisions != b.avoid_collisions)
    return false;
  if (a.motion_type == massage_motion::MotionType::kLin)
  {
    const auto * x = std::get_if<massage_motion::PoseTarget>(&a.target);
    const auto * y = std::get_if<massage_motion::PoseTarget>(&b.target);
    return x && y && x->linear_hold_duration == y->linear_hold_duration &&
      x->linear_cycle_count == y->linear_cycle_count && same_pose(x->pose, y->pose);
  }
  if (a.motion_type == massage_motion::MotionType::kCirc)
  {
    const auto * x = std::get_if<massage_motion::CircularTarget>(&a.target);
    const auto * y = std::get_if<massage_motion::CircularTarget>(&b.target);
    return x && y && x->circle_count == y->circle_count &&
      same_pose(x->interim_pose, y->interim_pose) && same_pose(x->goal_pose, y->goal_pose);
  }
  return false;
}

bool fixed_cycle_scene(const moveit_msgs::msg::PlanningScene & s, const std::string & frame)
{
  if (s.is_diff || s.robot_state.is_diff) return false;
  for (const auto & o : s.world.collision_objects) if (o.header.frame_id != frame) return false;
  for (const auto & t : s.fixed_frame_transforms) if (t.header.frame_id != frame) return false;
  return s.world.octomap.octomap.data.empty() || s.world.octomap.header.frame_id == frame;
}

moveit_msgs::msg::PlanningScene cycle_scene_geometry(moveit_msgs::msg::PlanningScene s)
{
  s.robot_state.joint_state = sensor_msgs::msg::JointState{};
  s.robot_state.multi_dof_joint_state = sensor_msgs::msg::MultiDOFJointState{};
  return s;
}

bool validate_cycle_template(const planning_scene::PlanningScene & scene,
  const massage_motion::MotionRequest & request,
  const moveit_msgs::msg::RobotTrajectory & trajectory,
  const std::string & group_name, const std::string & tip)
{
  const auto begun = std::chrono::steady_clock::now();
  const auto model = scene.getRobotModel();
  const auto * group = model->getJointModelGroup(group_name);
  const auto & path = trajectory.joint_trajectory;
  if (!group || !model->getLinkModel(tip) || !request.start_state || path.points.empty() ||
    !trajectory.multi_dof_joint_trajectory.points.empty() ||
    path.joint_names.size() != group->getVariableCount() ||
    !std::isfinite(request.planning_timeout) || request.planning_timeout <= 0) return false;
  const std::unordered_set<std::string> names(path.joint_names.begin(), path.joint_names.end());
  if (names.size() != path.joint_names.size()) return false;
  for (const auto & name : group->getVariableNames()) if (!names.count(name)) return false;
  const auto ordered = massage_motion::order_joint_state_positions(path.joint_names,
    request.start_state->joint_state);
  if (!ordered.valid || path.points.front().positions.size() != path.joint_names.size()) return false;
  for (std::size_t j = 0; j < ordered.positions.size(); ++j)
    // 拼接时会保留时间戳相同的两个边界点。
    // 若此处允许起点容差，就会在同一时刻引入两个不同的位置。
    if (ordered.positions[j] != path.points.front().positions[j]) return false;
  auto state = scene.getCurrentState();
  moveit::core::robotStateMsgToRobotState(*request.start_state, state);
  const auto inspect = [&](const std::vector<double> & q) {
      if (massage_motion::PlanningReuseScope::stopped() ||
        std::chrono::duration<double>(std::chrono::steady_clock::now()-begun).count() > request.planning_timeout)
        return false;
      for (double v : q) if (!std::isfinite(v)) return false;
      state.setVariablePositions(path.joint_names, q);
      state.update();
      return state.satisfiesBounds(group) && !scene.isStateColliding(state, group_name);
    };
  double previous_time = -1;
  std::vector<double> previous;
  std::size_t budget = detail::kTrajectorySampleBudget;
  for (const auto & point : path.points)
  {
    const double time = seconds(point.time_from_start);
    if (point.positions.size() != path.joint_names.size() || !std::isfinite(time) || time < 0 ||
      (!previous.empty() && time <= previous_time)) return false;
    for (const auto * derivative : {&point.velocities, &point.accelerations})
      if (!derivative->empty() && derivative->size() != path.joint_names.size()) return false;
    for (std::size_t j = 0; j < point.positions.size(); ++j)
    {
      if (!std::isfinite(point.positions[j])) return false;
      const auto & bound = model->getVariableBounds(path.joint_names[j]);
      if (!point.velocities.empty() && (!std::isfinite(point.velocities[j]) ||
        (bound.velocity_bounded_ && std::abs(point.velocities[j]) > bound.max_velocity_ + 1.0e-6)))
        return false;
      if (!point.accelerations.empty() && (!std::isfinite(point.accelerations[j]) ||
        (bound.acceleration_bounded_ && std::abs(point.accelerations[j]) > bound.max_acceleration_ + 1.0e-6)))
        return false;
    }
    if (!previous.empty())
    {
      if (!detail::inspect_joint_interval(
          previous, point.positions, time - previous_time, inspect, budget)) return false;
    }
    if (budget == 0U) return false;
    --budget;
    if (!inspect(point.positions)) return false;
    previous = point.positions;
    previous_time = time;
  }
  const geometry_msgs::msg::PoseStamped * goal = nullptr;
  if (const auto * target = std::get_if<massage_motion::PoseTarget>(&request.target)) goal = &target->pose;
  if (const auto * target = std::get_if<massage_motion::CircularTarget>(&request.target)) goal = &target->goal_pose;
  if (!goal || goal->header.frame_id != model->getModelFrame()) return false;
  const auto & p = goal->pose;
  const Eigen::Quaterniond rotation(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (!rotation.coeffs().allFinite() || rotation.norm() < 1.0e-12) return false;
  const auto & actual = state.getGlobalLinkTransform(tip);
  return (actual.translation()-Eigen::Vector3d(p.position.x,p.position.y,p.position.z)).norm() <= 1.0e-5 &&
    Eigen::AngleAxisd(actual.linear().transpose()*rotation.normalized().toRotationMatrix()).angle() <= 1.0e-4;
}
}  // 命名空间 massage_task
