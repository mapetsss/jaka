/**
 * @file technique_task_ros_conversions.hpp
 * @brief 在 massage_msgs 消息与内部任务类型之间转换请求、反馈和结果。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TASK_ROS_CONVERSIONS_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_ROS_CONVERSIONS_HPP_

#include <string>

#include "massage_task/technique_task_types.hpp"
#include "massage_msgs/action/execute_technique_task.hpp"
#include "massage_msgs/msg/technique_segment.hpp"

namespace massage_task
{

// 转换 ROS 枚举/载荷为内部类型；失败返回 false 并通过 error 描述原因。
// 业务参数约束仍须交给 validate_technique_task() 检查。
bool from_ros(
  const massage_msgs::msg::TechniqueSegment & message,
  TechniqueSegment * segment, std::string * error);

bool from_ros(
  const massage_msgs::action::ExecuteTechniqueTask::Goal & message,
  TechniqueTaskRequest * request, std::string * error);

massage_msgs::msg::TechniqueSegment to_ros(const TechniqueSegment & segment);

massage_msgs::action::ExecuteTechniqueTask::Feedback to_ros(
  const TechniqueTaskFeedback & feedback);

massage_msgs::action::ExecuteTechniqueTask::Result to_ros(
  const TechniqueTaskResult & result);

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_ROS_CONVERSIONS_HPP_
