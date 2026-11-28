/**
 * @file moveit_technique_trajectory_planner.hpp
 * @brief 将推、位置按压及揉法路径转换为 LIN/CIRC 规划，并保留保持与周期语义。
 */

#ifndef MASSAGE_TASK__MOVEIT_TECHNIQUE_TRAJECTORY_PLANNER_HPP_
#define MASSAGE_TASK__MOVEIT_TECHNIQUE_TRAJECTORY_PLANNER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "moveit_msgs/srv/get_planning_scene.hpp"

#include "massage_motion/motion_planner.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_motion/ptp_scene_checks.hpp"

namespace massage_task
{

// 将推、按、揉的采样路径转换为连续的 Pilz LIN/CIRC 运动段。
// 仿真和真机任务装配共用此组件。
class MoveItTechniqueTrajectoryPlanner final :
  public ITechniqueTrajectoryPlanner
{
public:
  MoveItTechniqueTrajectoryPlanner(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<massage_motion::IMotionPlanner> planner,
    double velocity_scale, double acceleration_scale, double timeout,
    std::string tool_frame = "massage_tool_tip",
    moveit::core::RobotModelConstPtr model = {});

  // 保留原生 LIN/CIRC 语义并拼接轨迹；按法显式插入保持元数据。
  // align_to_current_tcp 控制是否按实际 TCP 平移对齐手法路径，不表示执行运动；
  // 开启时拒绝缺失时间戳、超过 150 ms 或来自未来的动态工具 TF。
  massage_motion::PlanResult plan(
    const massage_motion::TechniquePath & path,
    const moveit_msgs::msg::RobotState & start_state,
    bool align_to_current_tcp = true) override;

private:
  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelConstPtr model_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  rclcpp::Logger logger_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<massage_motion::IMotionPlanner> planner_;
  double velocity_scale_;
  double acceleration_scale_;
  double timeout_;
  std::string tool_frame_;
};

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__MOVEIT_TECHNIQUE_TRAJECTORY_PLANNER_HPP_
