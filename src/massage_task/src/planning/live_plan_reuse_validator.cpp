/**
 * @file live_plan_reuse_validator.cpp
 * @brief 基于当前规划场景和新鲜关节反馈，检查预规划路径在执行前是否仍可复用。
 */

#include "massage_task/live_plan_reuse_validator.hpp"
#include "moveit/planning_scene/planning_scene.h"
#include <algorithm>
#include <cmath>
#include <future>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include "../joint_trajectory_sampling.hpp"
#include "massage_motion/planning_reuse_scope.hpp"
#include "massage_motion/planning_timer.hpp"
namespace massage_task {
LivePlanReuseValidator::LivePlanReuseValidator(rclcpp::Node::SharedPtr node,
  moveit::core::RobotModelConstPtr model, double state_timeout)
  : node_(std::move(node)), model_(std::move(model)), timeout_(state_timeout)
{
  if (!node_ || !model_ || !model_->getJointModelGroup("jaka_s5") ||
    !std::isfinite(timeout_) || timeout_ <= 0.0)
    throw std::invalid_argument("缓存复检依赖或反馈时效无效");
  subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = *msg;
      received_ = std::chrono::steady_clock::now();
    });
  scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
}
PlanReuseCheck LivePlanReuseValidator::check(const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  return check_paths({trajectory}, true);
}
PlanReuseCheck LivePlanReuseValidator::check_suffix(
  const std::vector<moveit_msgs::msg::RobotTrajectory> & trajectories)
{
  return check_paths(trajectories, false);
}
PlanReuseCheck LivePlanReuseValidator::check_paths(
  const std::vector<moveit_msgs::msg::RobotTrajectory> & trajectories, bool check_start)
{
  massage_motion::PlanningTimer timing(node_->get_logger(), check_start ? "live_cache_check" : "suffix_scene_check");
  const auto started = std::chrono::steady_clock::now();
  const auto reject = [](const std::string & msg) {
    return PlanReuseCheck{ReuseDecision::kReject, msg};
  };
  if (trajectories.empty())
    return reject("剩余轨迹为空");
  const auto & joint = trajectories.front().joint_trajectory;
  if (joint.points.empty() || joint.joint_names.empty())
    return reject("缓存轨迹为空");
  const auto * group = model_->getJointModelGroup("jaka_s5");
  const std::unordered_set<std::string> names(joint.joint_names.begin(), joint.joint_names.end());
  if (names.size() != joint.joint_names.size() || names.size() != group->getVariableCount())
    return reject("缓存轨迹关节集合无效");
  for (const auto & name : group->getVariableNames())
    if (!names.count(name))
      return reject("缓存轨迹缺少机械臂关节");
  // 先获取当前场景，再读取反馈，避免场景服务的延迟使反馈快照过期。
  if (!scene_client_->wait_for_service(std::chrono::seconds(2)))
    return reject("缓存检查场景服务不可用");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  using Components = moveit_msgs::msg::PlanningSceneComponents;
  request->components.components = Components::SCENE_SETTINGS | Components::ROBOT_STATE |
    Components::ROBOT_STATE_ATTACHED_OBJECTS | Components::WORLD_OBJECT_GEOMETRY |
    Components::OCTOMAP | Components::TRANSFORMS | Components::ALLOWED_COLLISION_MATRIX;
  auto future = scene_client_->async_send_request(request);
  const auto scene_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready) {
    if (massage_motion::PlanningReuseScope::stopped() ||
      !rclcpp::ok(node_->get_node_base_interface()->get_context()) ||
      std::chrono::steady_clock::now() >= scene_deadline)
    {
      scene_client_->remove_pending_request(future);
      if (massage_motion::PlanningReuseScope::stopped())
        return reject("缓存检查场景读取已取消");
      if (!rclcpp::ok(node_->get_node_base_interface()->get_context()))
        return reject("缓存检查 ROS 上下文已退出");
      return reject("缓存检查场景读取超过 3 s 期限");
    }
  }
  planning_scene::PlanningScene scene(model_);
  scene.setPlanningSceneMsg(future.get()->scene);
  timing.mark("scene_request");
  sensor_msgs::msg::JointState current;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (received_ == std::chrono::steady_clock::time_point{} ||
      std::chrono::duration<double>(std::chrono::steady_clock::now() - received_).count() > timeout_)
      return reject("缓存检查缺少新鲜 joint_states；拒绝执行");
    current = state_;
  }
  if (joint.points.front().positions.size() != joint.joint_names.size())
    return reject("缓存起点尺寸无效");
  double error = 0;
  auto actual = scene.getCurrentState();
  for (size_t j = 0; j < joint.joint_names.size(); ++j)
  {
    const auto found = std::find(current.name.begin(), current.name.end(), joint.joint_names[j]);
    if (found == current.name.end())
      return reject("缓存检查缺少关节反馈");
    const auto i = static_cast<size_t>(found - current.name.begin());
    if (i >= current.position.size() || !std::isfinite(current.position[i]))
      return reject("缓存检查关节反馈无效");
    error = std::max(error, std::abs(current.position[i] - joint.points.front().positions[j]));
    actual.setVariablePosition(joint.joint_names[j], current.position[i]);
  }
  actual.update();
  if (!actual.satisfiesBounds())
    return reject("实际关节状态超出限位");
  if (scene.isStateColliding(actual, "jaka_s5"))
    return reject("实际状态与当前场景发生碰撞");
  if (check_start && error > 0.002)
    return {ReuseDecision::kReplan, "start_error=" + std::to_string(error) + " rad > 0.002 rad"};
  timing.mark("fresh_start_state");
  // 当前场景可能在原规划后变化，必须重新检查点间路径，不能依赖旧场景的规划结果。
  std::size_t budget = detail::kTrajectorySampleBudget;
  const auto inspection_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  for (std::size_t index = 0; index < trajectories.size(); ++index)
  {
    const auto & trajectory = trajectories[index];
    const auto & path = trajectory.joint_trajectory;
    if (path.joint_names != joint.joint_names || path.points.empty() ||
      !trajectory.multi_dof_joint_trajectory.points.empty())
      return reject("后缀轨迹关节顺序不同、为空或含未支持轨迹");
    auto state = actual;
    std::string inspection_fault;
    const auto inspect = [&](const std::vector<double> & positions) {
      if (massage_motion::PlanningReuseScope::stopped())
      {
        inspection_fault = "复检已取消";
        return false;
      }
      if (std::chrono::steady_clock::now() >= inspection_deadline)
      {
        inspection_fault = "复检超过 3 s 期限";
        return false;
      }
      state.setVariablePositions(path.joint_names, positions);
      state.update();
      if (!state.satisfiesBounds(group))
      {
        inspection_fault = "采样关节状态超出限位";
        return false;
      }
      if (scene.isStateColliding(state, "jaka_s5"))
      {
        inspection_fault = "采样状态与当前场景发生碰撞";
        return false;
      }
      return true;
    };
    std::string sampling_fault;
    if (!detail::inspect_joint_path(path, inspect, budget, &sampling_fault))
      return reject("缓存 trajectory=" + std::to_string(index) + ": " + sampling_fault +
               (inspection_fault.empty() ? "" : "; " + inspection_fault));
  }
  return {ReuseDecision::kReuse, "fresh feedback, start_error=" + std::to_string(error) + " rad, current scene PASS, check_ms=" +
          std::to_string(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count())};
}
}
