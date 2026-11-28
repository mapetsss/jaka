#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "moveit/robot_state/conversions.h"

namespace massage_motion
{
// 用当前场景补齐预测段起点的其他关节及附着物；完整合并后才可设置 is_diff=false。
inline moveit_msgs::msg::RobotState complete_planning_start(
  const moveit::core::RobotModelConstPtr & model, const std::string & group_name,
  const moveit_msgs::msg::RobotState & scene, const moveit_msgs::msg::RobotState & start)
{
  const auto * group = model->getJointModelGroup(group_name);
  if (!group) throw std::invalid_argument("指定规划组不存在");
  const auto & joints = start.joint_state;
  for (const auto & name : group->getVariableNames()) {
    const auto found = std::find(joints.name.begin(), joints.name.end(), name);
    const auto index = static_cast<std::size_t>(found - joints.name.begin());
    if (found == joints.name.end() || index >= joints.position.size() ||
      !std::isfinite(joints.position[index]))
      throw std::invalid_argument("指定规划起点缺少有限关节: " + name);
  }
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  moveit::core::robotStateMsgToRobotState(scene, state);
  moveit::core::robotStateMsgToRobotState(start, state);
  state.update();
  moveit_msgs::msg::RobotState result;
  moveit::core::robotStateToRobotStateMsg(state, result);
  result.is_diff = false;
  return result;
}
}
