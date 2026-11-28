/**
 * @file live_plan_reuse_validator.hpp
 * @brief 基于当前规划场景和新鲜关节反馈，检查预规划路径在执行前是否仍可复用。
 */

#ifndef MASSAGE_TASK__LIVE_PLAN_REUSE_VALIDATOR_HPP_
#define MASSAGE_TASK__LIVE_PLAN_REUSE_VALIDATOR_HPP_
#include "massage_task/plan_reuse.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "moveit/robot_model/robot_model.h"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include <mutex>
namespace massage_task {
// 执行前获取当前规划场景与新鲜 joint_states，检查缓存起点及点间采样的限位/碰撞。
// ROS 回调需由外部执行器持续处理；本类不启动节点线程或下发运动。
class LivePlanReuseValidator {
public:
  LivePlanReuseValidator(rclcpp::Node::SharedPtr node,
    moveit::core::RobotModelConstPtr model, double state_timeout);
  // 实际状态不安全时拒绝；最大关节起点偏差超过 0.002 rad 时要求重规划。
  PlanReuseCheck check(const moveit_msgs::msg::RobotTrajectory & trajectory);
  // 仅检查剩余路径与场景，不要求后缀第一点等于此刻实际起点。
  PlanReuseCheck check_suffix(const std::vector<moveit_msgs::msg::RobotTrajectory> & trajectories);
private:
  PlanReuseCheck check_paths(const std::vector<moveit_msgs::msg::RobotTrajectory> &, bool);
  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelConstPtr model_;
  double timeout_;
  std::mutex mutex_;
  sensor_msgs::msg::JointState state_;
  std::chrono::steady_clock::time_point received_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
};
}
#endif
