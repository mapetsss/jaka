#ifndef MASSAGE_MOTION__PTP_PLANNER_HPP_
#define MASSAGE_MOTION__PTP_PLANNER_HPP_

#include <memory>
#include <mutex>
#include "rclcpp/rclcpp.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "massage_motion/motion_planner.hpp"
#include "massage_motion/ptp_scene_checks.hpp"

namespace massage_motion
{
// 生成原生 joint_move 可复现的同步关节直线路径，并逐点检查场景。
// MoveGroup 仅用于模型与当前反馈；不再继承 Pilz 目标设置和规划服务路径。
// 同一实例串行规划，scene_cache_ 及 MoveGroup 状态由 plan_mutex_ 保护。
class PtpPlanner : public IMotionPlanner
{
public:
  PtpPlanner(const rclcpp::Node::SharedPtr & node, const PlannerConfig & config);
  PlanResult plan(const MotionRequest & request) override;
private:
  rclcpp::Node::SharedPtr node_;
  PlannerConfig config_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  std::mutex plan_mutex_;
  PtpSceneCache scene_cache_;
};
}  // namespace massage_motion
#endif  // MASSAGE_MOTION__PTP_PLANNER_HPP_
