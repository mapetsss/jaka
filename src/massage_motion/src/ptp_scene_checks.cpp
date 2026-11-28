#include "massage_motion/ptp_scene_checks.hpp"

#include <stdexcept>

namespace massage_motion
{
namespace
{
bool world_is_in_model_frame(
  const moveit::core::RobotModelConstPtr & model,
  const moveit_msgs::msg::PlanningScene & scene)
{
  // 随动连杆系中的物体局部位姿不变，也可能因关节变化改变 world 位姿，必须重建。
  const auto & frame = model->getModelFrame();
  for (const auto & object : scene.world.collision_objects)
  {
    if (object.header.frame_id != frame) {return false;}
  }
  if (!scene.world.octomap.octomap.data.empty() && scene.world.octomap.header.frame_id != frame)
  {
    return false;
  }
  for (const auto & transform : scene.fixed_frame_transforms)
  {
    if (transform.header.frame_id != frame) {return false;}
  }
  return true;
}

bool same_geometry(
  const moveit_msgs::msg::PlanningScene & lhs,
  const moveit_msgs::msg::PlanningScene & rhs)
{
  // 逐字段比较几何、附着物、octomap、变换、padding 和碰撞权限，不猜测场景版本。
  return lhs.name == rhs.name && lhs.robot_model_name == rhs.robot_model_name &&
         lhs.world == rhs.world && lhs.fixed_frame_transforms == rhs.fixed_frame_transforms &&
         lhs.allowed_collision_matrix == rhs.allowed_collision_matrix &&
         lhs.link_padding == rhs.link_padding && lhs.link_scale == rhs.link_scale &&
         lhs.object_colors == rhs.object_colors &&
         lhs.robot_state.attached_collision_objects == rhs.robot_state.attached_collision_objects;
}
}  // namespace

planning_scene::PlanningScene & PtpSceneCache::update(
  const moveit::core::RobotModelConstPtr & model,
  const moveit_msgs::msg::PlanningScene & message, bool allow_reuse)
{
  reused_ = allow_reuse && scene_ && scene_->getRobotModel() == model &&
    !message.is_diff && !message.robot_state.is_diff &&
    !geometry_.is_diff && !geometry_.robot_state.is_diff &&
    world_is_in_model_frame(model, message) && same_geometry(geometry_, message);
  if (!reused_)
  {
    auto next = std::make_shared<planning_scene::PlanningScene>(model);
    if (!next->setPlanningSceneMsg(message))
    {
      throw std::runtime_error("PTP场景消息无法完整构造");
    }
    // 仅保存几何元数据；后续规划不使用缓存关节反馈。
    if (allow_reuse)
    {
      geometry_ = message;
      geometry_.robot_state.joint_state = sensor_msgs::msg::JointState{};
      geometry_.robot_state.multi_dof_joint_state = sensor_msgs::msg::MultiDOFJointState{};
    }
    else
    {
      geometry_ = moveit_msgs::msg::PlanningScene{};
    }
    scene_ = std::move(next);
  }
  else
  {
    // 与新建 PlanningScene 一致从默认值起合并最新状态，避免沿用上次关节位置。
    moveit::core::RobotState clean(model);
    clean.setToDefaultValues();
    scene_->setCurrentState(clean);
    scene_->setCurrentState(message.robot_state);
  }
  return *scene_;
}

collision_detection::CollisionResult check_ptp_collision(
  const planning_scene::PlanningScene & scene, const moveit::core::RobotState & state,
  const std::string & group, bool fast_check)
{
  collision_detection::CollisionRequest request;
  request.group_name = group;
  request.contacts = !fast_check;
  request.max_contacts = 10;
  collision_detection::CollisionResult result;
  scene.checkCollision(request, result, state);
  if (fast_check && result.collision)
  {
    request.contacts = true;
    collision_detection::CollisionResult details;
    scene.checkCollision(request, details, state);
    // 补诊断未返回接触对时仍保留首次碰撞拒绝。
    details.collision = true;
    return details;
  }
  return result;
}
}  // namespace massage_motion
