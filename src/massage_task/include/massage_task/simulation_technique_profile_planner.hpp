#ifndef MASSAGE_TASK__SIMULATION_TECHNIQUE_PROFILE_PLANNER_HPP_
#define MASSAGE_TASK__SIMULATION_TECHNIQUE_PROFILE_PLANNER_HPP_

#include "massage_task/massage_task_state_machine.hpp"
#include "moveit/robot_model/robot_model.h"
#include "rclcpp/rclcpp.hpp"

namespace massage_task
{
// Shared profile checker for native planning and simulation; no executor/SDK calls.
std::shared_ptr<ITechniqueTrajectoryPlanner> make_checked_technique_profile_planner(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<massage_motion::IMotionPlanner> planner,
  moveit::core::RobotModelConstPtr robot_model, double timeout,
  std::string tool_link = "massage_tool_tip");

// 仿真轨迹生成组件：整合手法规划、稠密圆 IK/场景复检及保持感知时序调整。
// 返回可供 MoveIt 执行的计划；不创建运动执行器或力控会话。
std::shared_ptr<ITechniqueTrajectoryPlanner> make_simulation_technique_profile_planner(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<massage_motion::IMotionPlanner> planner,
  moveit::core::RobotModelConstPtr robot_model, double timeout,
  std::string tool_link = "massage_tool_tip");
}  // 命名空间 massage_task
#endif
