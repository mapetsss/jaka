#include "real_task_node_config.hpp"
#include "rclcpp/rclcpp.hpp"

namespace massage_task::real
{
RealTaskNodeConfig load_real_task_node_config(const rclcpp::Node &node)
{
  RealTaskNodeConfig config;
  node.get_parameter_or("use_massage_head", config.use_massage_head, config.use_massage_head);
  node.get_parameter_or("planning_attempts", config.planning_attempts, config.planning_attempts);
  node.get_parameter_or("deduplicate_deterministic_ptp", config.deduplicate_deterministic_ptp,
                        config.deduplicate_deterministic_ptp);
  node.get_parameter_or("planning_timeout", config.planning_timeout, config.planning_timeout);
  node.get_parameter_or("execution_timeout_margin", config.execution_timeout_margin,
                        config.execution_timeout_margin);
  node.get_parameter_or("robot_state_timeout", config.robot_state_timeout,
                        config.robot_state_timeout);
  node.get_parameter_or("native_ptp_max_speed", config.native_ptp_max_speed,
                        config.native_ptp_max_speed);
  node.get_parameter_or("native_ptp_max_acceleration", config.native_ptp_max_acceleration,
                        config.native_ptp_max_acceleration);
  node.get_parameter_or("free_space_velocity_scale", config.free_space_velocity_scale,
                        config.free_space_velocity_scale);
  node.get_parameter_or("free_space_acceleration_scale", config.free_space_acceleration_scale,
                        config.free_space_acceleration_scale);
  node.get_parameter_or("inter_segment_acceleration_scale", config.inter_segment_acceleration_scale,
                        config.inter_segment_acceleration_scale);
  node.get_parameter_or("enable_whole_task_preplanning", config.enable_whole_task_preplanning,
                        config.enable_whole_task_preplanning);
  node.get_parameter_or("whole_task_planning_timeout", config.whole_task_planning_timeout,
                        config.whole_task_planning_timeout);
  node.get_parameter_or("native_cartesian_max_speed_mm_s", config.native_cartesian_max_speed,
                        config.native_cartesian_max_speed);
  node.get_parameter_or("native_cartesian_max_acceleration_mm_s2",
                        config.native_cartesian_max_acceleration,
                        config.native_cartesian_max_acceleration);
  node.get_parameter_or("native_cartesian_orientation_speed_rad_s",
                        config.native_cartesian_orientation_speed,
                        config.native_cartesian_orientation_speed);
  node.get_parameter_or("native_cartesian_orientation_acceleration_rad_s2",
                        config.native_cartesian_orientation_acceleration,
                        config.native_cartesian_orientation_acceleration);
  node.get_parameter_or("native_cartesian_translation_tolerance_mm",
                        config.native_cartesian_translation_tolerance,
                        config.native_cartesian_translation_tolerance);
  node.get_parameter_or("native_cartesian_rotation_tolerance_rad",
                        config.native_cartesian_rotation_tolerance,
                        config.native_cartesian_rotation_tolerance);
  node.get_parameter_or("readiness_timeout", config.readiness_timeout, config.readiness_timeout);
  node.get_parameter_or("work_ready_clearance", config.work_ready_clearance,
                        config.work_ready_clearance);
  node.get_parameter_or("direct_joint_transfer", config.direct_joint_transfer,
                        config.direct_joint_transfer);
  node.get_parameter_or("return_to_standby", config.return_to_standby, config.return_to_standby);
  return config;
}
} // namespace massage_task::real
