#ifndef MASSAGE_TASK__FORCE_APPROACH_HPP_
#define MASSAGE_TASK__FORCE_APPROACH_HPP_

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <set>

#include "massage_motion/compliance_types.hpp"
#include "massage_task/contact_motion_executor.hpp"
#include "massage_task/motion_flow.hpp"

namespace massage_task
{
struct ForceApproachConfig
{
  std::string profile_id;
  uint64_t profile_revision{0};
  // Inject contact_defaults.target_force_n. Zero means unconfigured.
  double target_force_n{0};
  double maximum_target_force_n{0};
  double maximum_speed_mm_s{0};
  double maximum_distance_mm{0};
  double maximum_timeout_s{0};
  double maximum_feedback_age_s{0};
  double maximum_batch_gap_s{0};
  double maximum_lateral_displacement_mm{0};
  std::array<double, 6> maximum_world_wrench{};
  std::array<double, 6> maximum_sensor_wrench{};
  double velocity_scale{0};
  double acceleration_scale{0};
  double acceleration_mm_s2{0};
  double planning_timeout_s{0};

  double release_speed_mm_s{0};
  double release_acceleration_mm_s2{0};
  double release_timeout_s{0};
  double release_clearance_mm{0};
  double release_maximum_distance_mm{0};
  double release_force_threshold_n{0};
  double release_torque_threshold_nm{0};
  double release_confirmation_duration_s{0};
  double release_pose_tolerance_mm{0};
  double rotation_tolerance_rad{0};

  bool setup_confirmed{false};
  bool initial_no_contact_confirmed{false};
  bool zero_bias_confirmed{false};
  bool compensation_confirmed{false};
  bool sensor_frame_confirmed{false};
  bool reference_point_confirmed{false};
  bool tool_transform_confirmed{false};
  int expected_tool_id{-1};
  int expected_user_frame_id{-1};
  std::array<double, 6> expected_tool_tcp_mm_rad{};
};

struct ForceApproachRequest
{
  std::string task_id;
  uint64_t revision{0};
  std::string motion_frame;
  int z_direction{0};
  double target_force_n{0};
  double speed_mm_s{0};
  double maximum_distance_mm{0};
  double timeout_s{0};
  int force_sign{0};
  double tolerance_n{0};
  double stable_duration_s{0};
};

struct ForceApproachProgress
{
  std::string stage;
  double projected_force_n{0};
  double travel_mm{0};
  double elapsed_s{0};
};

struct ForceApproachResult
{
  bool success{false};
  std::string message;
  bool stop_confirmed{false};
  bool target_reached{false};
  bool contact_possible{false};
  bool recovery_required{false};
  std::optional<geometry_msgs::msg::PoseStamped> actual_pose;
};

// Retained across failed/canceled attempts. This is task responsibility, not a force-session receipt.
struct ForceApproachPending
{
  std::string task_id;
  uint64_t revision{0};
  geometry_msgs::msg::PoseStamped original_pose;
  std::array<double, 3> axis_world{};
  int z_direction{0};
  std::string reader_instance_id;
  std::vector<std::string> joint_names;
  double release_origin_travel_mm{NAN};
  bool guarded_clearance_observed{false};
  bool recovery_stop_confirmed{false};
};

struct ForceApproachRecoveryRequest
{
  std::string task_id;
  uint64_t revision{0};
  std::string recovery_id;
};

struct ForceApproachRecoveryResult
{
  bool success{false};
  std::string message;
  bool stop_confirmed{false};
  bool unloaded{false};
  bool separated{false};
  bool blocked{true};
  std::optional<geometry_msgs::msg::PoseStamped> actual_pose;
};

class ForceApproachRunner
{
public:
  using Observe = std::function<massage_motion::ComplianceFeedback()>;
  using ResolveAxis = std::function<std::optional<std::array<double, 3>>(
    const std::string &, const geometry_msgs::msg::PoseStamped &)>;
  using Progress = std::function<void(const ForceApproachProgress &)>;

  ForceApproachRunner(ForceApproachConfig, std::shared_ptr<MotionFlow>,
    std::shared_ptr<massage_motion::IMotionPlanner>, std::shared_ptr<IContactMotionExecutor>,
    Observe, ResolveAxis = {});
  ForceApproachResult run(const ForceApproachRequest &, Progress = {},
    std::shared_ptr<massage_motion::ExecutionCancellation> = {});
  ForceApproachRecoveryResult recover(const ForceApproachRecoveryRequest &, Progress = {},
    std::shared_ptr<massage_motion::ExecutionCancellation> = {});
  std::optional<ForceApproachPending> pending_contact() const;
  void cancel();

private:
  ForceApproachConfig config_;
  std::shared_ptr<MotionFlow> flow_;
  std::shared_ptr<massage_motion::IMotionPlanner> planner_;
  std::shared_ptr<IContactMotionExecutor> executor_;
  Observe observe_;
  ResolveAxis resolve_;
  mutable std::mutex responsibility_mutex_;
  std::optional<ForceApproachPending> pending_;
  std::set<std::string> recovery_ids_;
  std::mutex active_mutex_;
  std::weak_ptr<massage_motion::ExecutionCancellation> active_cancel_;
};
} // namespace massage_task
#endif
