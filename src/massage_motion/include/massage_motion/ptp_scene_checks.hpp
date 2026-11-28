#pragma once

#include "moveit/planning_scene/planning_scene.h"
#include "moveit_msgs/msg/planning_scene.hpp"

namespace massage_motion
{

// 每次规划必须提供新读取的完整场景，只复用几何构造，不复用关节反馈、碰撞结果或轨迹。
// 返回引用由本实例持有；调用方必须串行更新场景及使用该引用进行碰撞检查。
class PtpSceneCache
{
public:
  planning_scene::PlanningScene & update(
    const moveit::core::RobotModelConstPtr & model,
    const moveit_msgs::msg::PlanningScene & message, bool allow_reuse);
  bool reused() const {return reused_;}

private:
  planning_scene::PlanningScenePtr scene_;
  moveit_msgs::msg::PlanningScene geometry_;
  bool reused_{false};
};

// 快速查询保留相同碰撞判据；发生碰撞时在同一状态补查接触对用于排错。
collision_detection::CollisionResult check_ptp_collision(
  const planning_scene::PlanningScene & scene, const moveit::core::RobotState & state,
  const std::string & group, bool fast_check);

}  // namespace massage_motion
