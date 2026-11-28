#pragma once
#include "massage_motion/execution_types.hpp"

namespace massage_bringup {
// Both transfer legs retain explicit PTP semantics when crossing the executor API.
inline massage_motion::ExecutionRequest make_knead_ptp_request(
  const moveit_msgs::msg::RobotTrajectory & plan,
  const std::vector<double> & target, const std::string & name)
{
  massage_motion::ExecutionRequest request;
  request.request_id = name;
  request.robot_trajectory = plan;
  request.timeout = 120.0;
  request.has_motion_semantics = true;
  request.motion_type = massage_motion::MotionType::kPtp;
  request.velocity_scale = 1.0;
  request.acceleration_scale = 1.0;
  request.planner_id = "native_joint_ptp";
  request.motion_target = massage_motion::JointTarget{target};
  return request;
}
}  // namespace massage_bringup
