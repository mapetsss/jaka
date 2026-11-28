#ifndef MASSAGE_TASK__REAL_TECHNIQUE_MODEL_FRAME_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_MODEL_FRAME_HPP_
#include <limits>
#include <string>
#include "moveit/robot_model/robot_model.h"

namespace massage_task::realtech
{
// The JAKA model names its controller base Link_00. Derive the world/base alias
// from the loaded fixed chain rather than assuming a missing operator flag.
// Runtime user-frame=0, measured TCP and FK checks remain in PositionBackend.
inline std::string base_frame_model_error(const moveit::core::RobotModel &model)
{
  if(model.getModelFrame()!="world" || !model.getLinkModel("world"))
    return "loaded model does not define the world reference frame";
  auto link=model.getLinkModel("Link_00");
  if(!link)return "loaded model has no JAKA base Link_00";
  Eigen::Isometry3d world_to_base=Eigen::Isometry3d::Identity();
  while(link && link->getName()!="world")
  {
    const auto joint=link->getParentJointModel();
    if(!joint || joint->getType()!=moveit::core::JointModel::FIXED)
      return "world to JAKA base contains a movable joint";
    world_to_base=link->getJointOriginTransform()*world_to_base;
    link=link->getParentLinkModel();
  }
  if(!link)return "JAKA base is not connected to the model world link";
  // Floating-point identity check, not a physical or clinical tolerance.
  if(!world_to_base.matrix().isApprox(Eigen::Matrix4d::Identity(),
      64*std::numeric_limits<double>::epsilon()))
    return "world and JAKA base have different origins or axes";
  return {};
}
}
#endif
