#ifndef MASSAGE_TASK__REAL_TASK_NODE_CONFIG_HPP_
#define MASSAGE_TASK__REAL_TASK_NODE_CONFIG_HPP_

#include "node_parameter_validation.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include <string>

namespace rclcpp
{
class Node;
}

namespace massage_task::real
{
// Free-space startup settings. PressForceProfile retains separate physical
// confirmations and invalid defaults; this configuration cannot arm contact.
struct RealTaskNodeConfig
{
  bool use_massage_head = true;
  int planning_attempts = 5;
  bool deduplicate_deterministic_ptp = true;
  double planning_timeout = 60.0;
  double execution_timeout_margin = 15.0;
  double robot_state_timeout = massage_msgs::FeedbackTimingPolicy::control_seconds;
  double native_ptp_max_speed = 1.0;
  double native_ptp_max_acceleration = 0.60;
  double free_space_velocity_scale = 1.0;
  double free_space_acceleration_scale = 0.60;
  double inter_segment_acceleration_scale = 0.40;
  bool enable_whole_task_preplanning = false;
  double whole_task_planning_timeout = 600.0;
  double native_cartesian_max_speed = 500.0;
  double native_cartesian_max_acceleration = 500.0;
  double native_cartesian_orientation_speed = 0.5;
  double native_cartesian_orientation_acceleration = 1.0;
  double native_cartesian_translation_tolerance = 1.0;
  double native_cartesian_rotation_tolerance = 0.01;
  double readiness_timeout = 5.0;
  double work_ready_clearance = 0.05;
  // Legacy base-request inputs. The composite dispatcher overrides these using
  // task.execution_mode and segment.transition_policy (force profile for contact).
  bool direct_joint_transfer = true;
  bool return_to_standby = true;
  std::string validate() const
  {
    return detail::validate_node_parameters(
        planning_attempts,
        {{"planning_timeout", planning_timeout, "s"},
         {"execution_timeout_margin", execution_timeout_margin, "s"},
         {"robot_state_timeout", robot_state_timeout, "s"},
         {"readiness_timeout", readiness_timeout, "s"},
         {"whole_task_planning_timeout", whole_task_planning_timeout, "s", 86400.0},
         {"work_ready_clearance", work_ready_clearance, "m"},
         {"native_ptp_max_speed", native_ptp_max_speed, "rad/s", 1.0},
         {"native_ptp_max_acceleration", native_ptp_max_acceleration, "rad/s^2"},
         {"free_space_velocity_scale", free_space_velocity_scale, "倍率", 1.0},
         {"free_space_acceleration_scale", free_space_acceleration_scale, "倍率", 1.0},
         {"inter_segment_acceleration_scale", inter_segment_acceleration_scale, "倍率", 1.0},
         {"native_cartesian_max_speed", native_cartesian_max_speed, "mm/s", 500.0},
         {"native_cartesian_max_acceleration", native_cartesian_max_acceleration, "mm/s^2", 500.0},
         {"native_cartesian_orientation_speed_rad_s", native_cartesian_orientation_speed, "rad/s"},
         {"native_cartesian_orientation_acceleration_rad_s2",
          native_cartesian_orientation_acceleration, "rad/s^2"},
         {"native_cartesian_translation_tolerance_mm", native_cartesian_translation_tolerance,
          "mm"},
         {"native_cartesian_rotation_tolerance_rad", native_cartesian_rotation_tolerance, "rad"}});
  }
};

RealTaskNodeConfig load_real_task_node_config(const rclcpp::Node &node);
} // namespace massage_task::real

#endif
