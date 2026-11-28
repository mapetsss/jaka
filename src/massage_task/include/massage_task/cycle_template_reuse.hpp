/**
 * @file cycle_template_reuse.hpp
 * @brief 核对周期模板输入、场景几何及时序/运动学约束，决定模板是否可安全复用。
 */

#pragma once
#include "massage_motion/motion_types.hpp"
#include "moveit/planning_scene/planning_scene.h"

namespace massage_task
{
// 周期模板要求起点关节严格一致，并匹配速度、保持和 LIN/CIRC 几何语义。
bool same_cycle_template_request(const massage_motion::MotionRequest & lhs,
  const massage_motion::MotionRequest & rhs);
// 检查时序、导数、FK 几何及点间插值的限位/碰撞；失败时不可复用该模板。
bool validate_cycle_template(const planning_scene::PlanningScene & scene,
  const massage_motion::MotionRequest & request,
  const moveit_msgs::msg::RobotTrajectory & trajectory,
  const std::string & group, const std::string & tip);
// 仅接受完整场景及指定坐标系中的固定几何，避免混用差量场景或不同参考系。
bool fixed_cycle_scene(const moveit_msgs::msg::PlanningScene &, const std::string & frame);
// 移除随运动变化的关节状态，保留附着物、碰撞矩阵等场景信息用于几何比较。
moveit_msgs::msg::PlanningScene cycle_scene_geometry(moveit_msgs::msg::PlanningScene scene);
}  // 命名空间 massage_task
