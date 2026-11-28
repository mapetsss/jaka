#ifndef MASSAGE_MOTION__MOVEIT_PLANNER_BASE_HPP_
#define MASSAGE_MOTION__MOVEIT_PLANNER_BASE_HPP_

#include <memory>
#include <mutex>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "massage_motion/motion_planner.hpp"
#include "massage_motion/motion_validation.hpp"
#include "moveit_msgs/srv/get_motion_plan.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"

namespace massage_motion
{
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

// LIN/CIRC 共用的 Pilz 规划流程。plan_mutex_ 串行保护 MoveGroup 的目标、
// 起点和约束；调用线程等待服务时，节点须由另一个可调度的线程驱动回调。
class MoveItPlannerBase : public IMotionPlanner
{
public:
  MoveItPlannerBase(const rclcpp::Node::SharedPtr & node, PlannerConfig planner_config);
  PlanResult plan(const MotionRequest & request) override;
protected:
  virtual MotionType supported_motion_type() const = 0;
  virtual std::string planner_id() const = 0;
  // 公共校验通过后配置目标；只在持有 plan_mutex_ 时调用。
  virtual ValidationResult configure_target(const MotionRequest & request) = 0;
  MoveGroupInterface & move_group() {return *move_group_;}
private:
  std::shared_ptr<MoveGroupInterface> move_group_;
  PlannerConfig planner_config_;
  rclcpp::Logger logger_;
  std::mutex plan_mutex_;
  rclcpp::Client<moveit_msgs::srv::GetMotionPlan>::SharedPtr plan_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr state_scene_client_;
};
}  // namespace massage_motion
#endif  // MASSAGE_MOTION__MOVEIT_PLANNER_BASE_HPP_
