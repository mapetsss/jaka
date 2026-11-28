#ifndef MASSAGE_TASK_TEST__CURRENT_TECHNIQUE_TEST_SUPPORT_HPP_
#define MASSAGE_TASK_TEST__CURRENT_TECHNIQUE_TEST_SUPPORT_HPP_

#include "massage_task/current_technique.hpp"
#include "motion_flow_test_support.hpp"
#include "massage_msgs/host_read_clock.hpp"

namespace current_test
{
// 全部几何、力与时间预算均为离线替身数据，不是实机 profile。
inline massage_task::PressForceProfile profile()
{
  massage_task::PressForceProfile p;
  p.ready = p.scene_confirmed = p.no_contact_confirmed = true;
  p.mode_switch_confirmed = p.sensor_frame_confirmed = true;
  p.id = "offline";
  p.point_id = "offline_point";
  p.scene_object_id = "offline_fixture";
  p.revision = 1U;
  p.tool_id = 1;
  p.surface = {0.0, 0.0, 0.0};
  p.fixture_center = {0.0, 0.0, -0.05};
  p.fixture_size = {0.2, 0.2, 0.1};
  p.point_tolerance = 0.001;
  p.margin = 0.001;
  p.clearance = 0.02;
  p.position_tolerance = 0.0005;
  p.minimum_clearance = 0.005;
  p.maximum_depth = 0.005;
  p.maximum_lateral = 0.05;
  p.maximum_joint_displacement = 0.5;
  p.maximum_total_displacement = p.maximum_release_distance = 0.03;
  p.minimum_force = 0.5;
  p.maximum_target_force = 3.0;
  p.maximum_normal_force = 5.0;
  p.maximum_wrench = p.maximum_sensor_wrench = {5.0, 5.0, 5.0, 1.0, 1.0, 1.0};
  p.contact_threshold = 0.3;
  p.release_threshold = p.release_torque_threshold = 0.1;
  p.contact_duration = 0.005;
  p.stable_duration = 0.01;
  p.stable_tolerance = 0.1;
  p.hold_tolerance = 0.2;
  p.unstable_grace = 0.2;
  p.hold_wall_margin = 0.5;
  p.release_confirmation_duration = 0.01;
  p.search_timeout = p.build_timeout = p.release_timeout = 0.5;
  p.session_timeout = 10.0;
  p.feedback_timeout = 0.1;
  p.load_speed = p.release_speed = p.compliance_speed = 0.01;
  p.load_acceleration = p.release_acceleration = 0.1;
  p.angular_speed = 0.1;
  p.damping = 10.0;
  p.native_force_sign = -1.0;
  p.compressive_force_sign = 1.0;
  p.maximum_cycles = 20U;
  return p;
}

inline massage_task::CurrentTechniqueConfig config()
{
  massage_task::CurrentTechniqueConfig c;
  c.frame_id = "world";
  c.normal = {0.0, 0.0, 1.0};
  c.tangent = {1.0, 0.0, 0.0};
  c.push_length_m = 0.003;
  c.spiral_turns = 2.0;
  c.press_zero_bias_confirmed = c.press_compensation_confirmed = true;
  c.press_maximum_travel_m = 0.01;
  c.press_contact_threshold_n = 0.5;
  c.lift_m = 0.006;
  c.return_speed_m_s = 0.01;
  c.acceleration_m_s2 = 0.1;
  c.sample_period_s = 0.02;
  c.limits = {50.0, 25.0, 0.5, 0.05, 300.0, 300.0};
  c.force_profile = profile();
  return c;
}

inline massage_task::CurrentTechniqueRequest request(massage_motion::TechniquePathType type)
{
  return {"offline_current", 1U, type, 2U, 1.0, 5.0, 0.01,
          type == massage_motion::TechniquePathType::kKnead ? 0.001 : 0.0,
          static_cast<std::uint8_t>(type == massage_motion::TechniquePathType::kPress ? 1U : 0U)};
}

class Backend final : public massage_task::ICurrentTechniqueBackend
{
public:
  explicit Backend(flow_test::Rig &rig) : rig(rig) {}
  std::string preflight(const massage_task::CurrentTechniqueRequest &,
      const massage_task::CurrentTechniqueConfig &,
      const massage_task::CurrentTechniquePlan &plan) const override
  {
    if (on_prepare && plan.origin.tcp)
      on_prepare();
    return unsupported ? "offline unsupported" : "";
  }
  massage_task::CurrentStageReceipt execute(const massage_task::CurrentTechniqueRequest &request,
      const massage_task::CurrentTechniqueConfig &config,
      const massage_task::CurrentTechniquePlan &plan, const massage_task::CurrentStagePlan &stage,
      const std::shared_ptr<massage_motion::ExecutionCancellation> &token,
      std::chrono::steady_clock::time_point deadline) override
  {
    stages.push_back(stage.stage);
    requests.push_back(request);
    configs.push_back(config);
    origins.push_back(*plan.origin.tcp);
    if (on_execute)
      on_execute(stage, token, deadline);
    if (!stage.references.empty())
    {
      rig.actual.tcp = stage.references.back().pose;
      rig.actual.state.joint_state.position = {
          rig.actual.tcp->pose.position.x, rig.actual.tcp->pose.position.y};
    }
    const bool press_wait = stage.stage == massage_task::CurrentTechniqueStage::kCadenceWait &&
        request.technique == massage_motion::TechniquePathType::kPress;
    if (stage.stage == massage_task::CurrentTechniqueStage::kPressRoundTrip || press_wait)
    {
      rig.actual.tcp = *plan.origin.tcp;
      rig.actual.tcp->pose.position.z -= .002;
    }
    if (stage.stage == massage_task::CurrentTechniqueStage::kFinalRelease && request.press_mode == 1U)
      rig.actual.tcp = *plan.origin.tcp;
    massage_task::CurrentStageReceipt receipt;
    receipt.success = receipt.feedback_valid = receipt.motion_ended = true;
    receipt.stop_confirmed = true;
    receipt.force_target_confirmed = true;
    receipt.control_released = receipt.mode_exited = receipt.configuration_restored = true;
    receipt.unloaded = receipt.separated = true;
    receipt.recovery_required = false;
    const auto lower_observation = rig.observe();
    receipt.actual = rig.observe();
    const bool active = stage.stage == massage_task::CurrentTechniqueStage::kLoad ||
        stage.stage == massage_task::CurrentTechniqueStage::kHold ||
        stage.stage == massage_task::CurrentTechniqueStage::kPush ||
        stage.stage == massage_task::CurrentTechniqueStage::kSpiral;
    if (active)
    {
      receipt.actual.force_disabled = false;
      receipt.actual.recovery_required = true;
      receipt.control_released = receipt.mode_exited = receipt.configuration_restored = false;
      receipt.unloaded = receipt.separated = false;
      receipt.recovery_required = true;
    }
    receipt.actual_duration_s = std::max(0.01, stage.requested_duration_s);
    if (stage.stage == massage_task::CurrentTechniqueStage::kHold ||
        stage.stage == massage_task::CurrentTechniqueStage::kPush ||
        stage.stage == massage_task::CurrentTechniqueStage::kSpiral)
      receipt.effective_duration_s = stage.requested_duration_s;
    massage_motion::ComplianceFeedback force;
    force.feedback_source = "state_sdk";
    force.session_id = "offline_native_lease";
    force.stale = false;
    force.mode_valid = force.force_enabled = true;
    force.status = massage_motion::ComplianceStatus::kActive;
    force.age = force.tcp_age = force.mode_age = 0.0;
    force.wrench_stamp_nanoseconds = 1;
    force.joint_names = receipt.actual.state.joint_state.name;
    force.joint_positions = receipt.actual.state.joint_state.position;
    const auto &p = receipt.actual.tcp->pose.position;
    force.tcp_position = {p.x, p.y, p.z};
    auto &batch = force.read_batch;
    batch.valid = batch.mode_valid = batch.force_enabled = true;
    batch.force_frame = 1;
    batch.torque_reference = 1;
    batch.feedback_source = "state_sdk";
    batch.host_id = massage_msgs::host_clock::host_id();
    batch.boot_id = massage_msgs::host_clock::boot_id();
    batch.reader_instance_id = "offline_reader";
    batch.session_id = force.session_id;
    batch.batch_id = receipt.actual.sequence;
    batch.start_monotonic_ns = batch.end_monotonic_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            receipt.actual.sampled_at.time_since_epoch()).count();
    for (std::size_t axis = 0U; axis < 3U; ++axis)
      force.wrench[axis] = (*config.normal)[axis] * request.force_n /
          config.force_profile.compressive_force_sign;
    batch.compensated_wrench_raw = force.wrench;
    if (active)
      receipt.force_feedback = force;
    if (stage.stage == massage_task::CurrentTechniqueStage::kPressRoundTrip || press_wait)
    {
      receipt.actual.force_disabled = true;
      receipt.actual.recovery_required = true;
      receipt.recovery_required = true;
      receipt.control_released = false;
      receipt.unloaded = receipt.separated = false;
      receipt.actual_duration_s = .01;
      receipt.position_guard_id = "offline_position_guard";
      receipt.press_positions_learned = true;
      receipt.press_upper_pose = *receipt.actual.tcp;
      receipt.press_lower_pose = *plan.origin.tcp;
      receipt.press_lower_pose.pose.position.z -= .004;
      receipt.maximum_travel_m = .004;
      receipt.maximum_force_n = request.force_n;
      force.force_enabled = batch.force_enabled = false;
      force.session_id.clear(); batch.session_id.clear();
      force.status = massage_motion::ComplianceStatus::kStopped;
      batch.sensor_health_available = batch.sensor_healthy = true;
      batch.robot_state_valid = batch.robot_powered = batch.robot_enabled = true;
      batch.robot_motion_allowed = batch.robot_idle = true;
      batch.tool_valid = batch.joints_valid = true;
      batch.tool_id = config.force_profile.tool_id;
      batch.user_frame_id = 0;
      batch.tool_tcp_mm_rad = plan.origin.tool_tcp_mm_rad;
      receipt.force_feedback = force;
      auto trigger = force;
      trigger.read_batch.batch_id = lower_observation.sequence;
      trigger.read_batch.start_monotonic_ns = trigger.read_batch.end_monotonic_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(lower_observation.sampled_at.time_since_epoch()).count();
      trigger.tcp_position[2] = receipt.press_lower_pose.pose.position.z;
      receipt.force_trigger_feedback = trigger;
      receipt.press_lower_feedback = trigger;
    }
    if (amend)
      amend(stage.stage, receipt);
    return receipt;
  }
  massage_task::CurrentStageReceipt abort() override
  {
    ++aborts;
    if (on_abort)
      return on_abort();
    return massage_task::CurrentStageReceipt();  // 替身故障默认保持停止/恢复未知。
  }
  flow_test::Rig &rig;
  bool unsupported{false};
  std::size_t aborts{0U};
  std::function<void()> on_prepare;
  std::function<massage_task::CurrentStageReceipt()> on_abort;
  std::function<void(const massage_task::CurrentStagePlan &,
      const std::shared_ptr<massage_motion::ExecutionCancellation> &,
      std::chrono::steady_clock::time_point)> on_execute;
  std::function<void(massage_task::CurrentTechniqueStage,
                     massage_task::CurrentStageReceipt &)> amend;
  std::vector<massage_task::CurrentTechniqueStage> stages;
  std::vector<massage_task::CurrentTechniqueRequest> requests;
  std::vector<massage_task::CurrentTechniqueConfig> configs;
  std::vector<geometry_msgs::msg::PoseStamped> origins;
};

inline void identify(flow_test::Rig &rig)
{
  rig.actual.tool_valid = true;
  rig.actual.tool_id = 1;
  rig.actual.user_frame_id = 0;
  rig.actual.source = massage_msgs::host_clock::host_id() + "/" +
      massage_msgs::host_clock::boot_id() + "/offline_reader/offline_safety";
}
}  // namespace current_test
#endif  // MASSAGE_TASK_TEST__CURRENT_TECHNIQUE_TEST_SUPPORT_HPP_
