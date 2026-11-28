#include "current_technique_test_support.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/guarded_press_cycle.hpp"
#include <atomic>
#include <future>
#include <gtest/gtest.h>
#include <thread>

using namespace massage_task;
using namespace massage_motion;
namespace
{
using Clock = std::chrono::steady_clock;
struct Rig
{
  struct Guard final : IGuardedPositionController
  {
    mutable std::uint64_t batch{0};
    mutable GuardedPositionState previous;
    double z{.02}, force{0};
    bool active{false}, idle{true}, unhealthy{false}, stale{false}, duplicate{false};
    bool start_unknown{false}, complete_unknown{false}, restore_flag{true};
    bool register_unknown{false}, block_complete_state{false}, historic_fault{false};
    double historic_target_force{0};
    bool raw_exceeded{false}, world_exceeded{false};
    std::string id, completed;
    GuardedPositionPurpose purpose{GuardedPositionPurpose::kDown};
    int starts{0}, stops{0}, completes{0};
    std::function<void()> on_state;
    std::function<void()> on_register_upper;
    std::function<void(ComplianceFeedback &)> amend;
    GuardedPositionRequest request;
    std::optional<ComplianceFeedback> upper, lower, pending_upper, pending_lower;
    GuardedPositionState state() const override
    {
      if (on_state)
        on_state();
      if (duplicate && previous.feedback.read_batch.batch_id)
        return previous;
      GuardedPositionState s;
      s.upper_registered = upper.has_value();
      s.lower_registered = lower.has_value();
      if (upper)
        s.upper_feedback = *upper;
      else if (pending_upper)
        s.upper_feedback = *pending_upper;
      if (lower)
        s.lower_feedback = *lower;
      else if (pending_lower)
        s.lower_feedback = *pending_lower;
      s.success = true;
      s.active = active;
      s.motion_stopped = idle;
      s.completion_confirmed = !completed.empty();
      s.guard_id = id;
      s.completed_guard_id = completed;
      auto &f = s.feedback;
      auto &b = f.read_batch;
      const auto ns = massage_msgs::host_clock::monotonic_ns();
      f.feedback_source = b.feedback_source = "state_sdk";
      b.host_id = massage_msgs::host_clock::host_id();
      b.boot_id = massage_msgs::host_clock::boot_id();
      b.reader_instance_id = "roundtrip_fake";
      b.batch_id = ++batch;
      b.start_monotonic_ns = b.end_monotonic_ns = ns - (stale ? 1000000000 : 0);
      b.start_unix_ns = b.end_unix_ns = massage_msgs::host_clock::unix_ns();
      b.valid = b.mode_valid = b.tool_valid = b.joints_valid = true;
      b.sensor_health_available = true;
      b.sensor_healthy = !unhealthy;
      b.robot_state_valid = b.robot_powered = b.robot_enabled = b.robot_motion_allowed = true;
      b.robot_idle = idle;
      b.tool_id = 1;
      b.user_frame_id = 0;
      b.force_frame = 1;
      b.torque_reference = 1;
      b.tool_tcp_mm_rad = {0, 0, 50, 0, 0, 0};
      b.tcp_raw_mm_rad = {0, 0, z * 1000, 0, 0, 0};
      f.mode_valid = true;
      f.stale = false;
      f.age = f.mode_age = f.tcp_age = 0;
      f.tcp_position = {0, 0, z};
      f.stop_confirmed = idle;
      f.configuration_restored = restore_flag;
      f.wrench = {world_exceeded ? 6.0 : 0, 0, force, 0, 0, 0};
      b.compensated_wrench_raw = f.wrench;
      if (raw_exceeded)
        b.compensated_wrench_raw[0] = 6;
      f.status = historic_fault ? ComplianceStatus::kFault : ComplianceStatus::kIdle;
      for (int j = 0; j < 6; ++j)
      {
        f.joint_names.push_back("joint_" + std::to_string(j + 1));
        f.joint_positions.push_back(0);
      }
      for (const auto *name :
           {"mode", "get_tcp_position", "get_torque_sensor_data", "get_ft_ctrl_frame",
            "get_torque_ref_point", "get_joint_position", "get_tool_id", "get_tool_data",
            "get_user_frame_id", "get_robot_status_simple", "get_motion_status",
            "get_program_state", "is_in_drag_mode"})
      {
        b.signal_names.push_back(name);
        b.signal_error_codes.push_back(0);
        b.signal_start_monotonic_ns.push_back(b.start_monotonic_ns);
        b.signal_end_monotonic_ns.push_back(b.end_monotonic_ns);
      }
      if (block_complete_state && !completed.empty())
        f.stale = true;
      if (amend)
        amend(f);
      previous = s;
      return s;
    }
    GuardedPositionOperation operation(const std::string &name, bool unknown = false) const
    {
      GuardedPositionOperation op;
      op.success = !unknown;
      op.state = state();
      op.evidence.operation = name;
      op.evidence.delivery = unknown ? CommandDelivery::kUnknown : CommandDelivery::kReplyReceived;
      op.evidence.outcome = unknown ? CommandOutcome::kUnknown : CommandOutcome::kSucceeded;
      return op;
    }
    GuardedPositionOperation start(const GuardedPositionRequest &r) override
    {
      ++starts;
      request = r;
      id = r.guard_id;
      active = true;
      return operation("START", start_unknown);
    }
    GuardedPositionOperation stop() override
    {
      ++stops;
      idle = true;
      return operation("STOP");
    }
    GuardedPositionOperation complete() override
    {
      ++completes;
      completed = id;
      id.clear();
      active = false;
      return operation("COMPLETE", complete_unknown);
    }
    GuardedPositionOperation register_upper(const ComplianceFeedback &f) override
    {
      upper = pending_upper ? *pending_upper : f;
      if (on_register_upper)
        on_register_upper();
      return operation("REGISTER_UPPER", register_unknown);
    }
    GuardedPositionOperation register_lower(const ComplianceFeedback &f) override
    {
      lower = pending_lower ? *pending_lower : f;
      if (historic_target_force > 0)
      {
        lower->wrench[2] = historic_target_force;
        lower->read_batch.compensated_wrench_raw = lower->wrench;
        auto &b = lower->read_batch;
        --b.batch_id;
        --b.start_monotonic_ns;
        --b.end_monotonic_ns;
        for (auto &value : b.signal_start_monotonic_ns)
          --value;
        for (auto &value : b.signal_end_monotonic_ns)
          --value;
      }
      return operation("REGISTER_LOWER", register_unknown);
    }
    std::string guard_id() const override
    {
      return id;
    }
    void set_motion_purpose(GuardedPositionPurpose v) override
    {
      purpose = v;
    }
    std::pair<std::string, std::uint8_t> motion_identity() const override
    {
      return {id, static_cast<std::uint8_t>(purpose)};
    }
  };
  struct Planner final : IMotionPlanner
  {
    std::vector<MotionRequest> requests;
    PlanResult plan(const MotionRequest &r) override
    {
      requests.push_back(r);
      PlanResult p;
      p.success = true;
      p.planner_id = "offline_roundtrip";
      auto &t = p.trajectory.joint_trajectory;
      t.joint_names = r.start_state->joint_state.name;
      t.points.resize(2);
      for (auto &point : t.points)
        point.positions = r.start_state->joint_state.position;
      t.points.back().time_from_start.nanosec = 1000000;
      return p;
    }
  };
  struct Contact final : IContactMotionExecutor
  {
    Guard &guard;
    int calls{0}, down_samples{0}, cancels{0};
    bool no_target{false}, overshoot{false}, execution_unknown{false}, freeze_stop{false};
    bool force_exact_threshold{false}, force_changes_at_turn{false}, skip_repeated_monitor{false};
    std::function<void(int)> on_down;
    std::vector<std::pair<GuardedPositionPurpose, PlannedMotionSegment>> segments;
    explicit Contact(Guard &g) : guard(g) {}
    ContactMotionResult execute(const PlanResult &p,
                                const std::function<ContactMotionDecision()> &monitor,
                                std::shared_ptr<ContactMotionContinuation>) override
    {
      ++calls;
      ContactMotionResult r;
      r.success = true;
      r.stop_confirmed = true;
      r.execution_evidence = {MotionSubmission::Submitted, StopEvidence::Confirmed};
      EXPECT_EQ(p.execution_segments.size(), 1u);
      EXPECT_EQ(p.execution_segments[0].motion_type, MotionType::kLin);
      segments.emplace_back(guard.purpose, p.execution_segments.front());
      EXPECT_FALSE(guard.motion_identity().first.empty());
      guard.idle = false;
      if (guard.purpose == GuardedPositionPurpose::kDown)
      {
        if (guard.lower)
        {
          guard.z = std::get<PoseTarget>(p.execution_segments[0].target).pose.pose.position.z;
          guard.force = .9;
          ++down_samples;
          r.success = skip_repeated_monitor || monitor() != ContactMotionDecision::kFault;
        }
        else
          for (int j = 1; j <= 5; ++j)
          {
            ++down_samples;
            guard.z = guard.request.origin.tcp_position[2] - j * .0006;
            guard.force = no_target ? .2 : (j >= 3 ? (overshoot ? 6. : 1.) : j * .3);
            if (force_exact_threshold && j == 1)
              guard.force = .5;
            if (on_down)
              on_down(j);
            const auto decision = monitor();
            if (decision != ContactMotionDecision::kContinue)
            {
              r.success = decision == ContactMotionDecision::kStop;
              break;
            }
          }
      }
      else
      {
        guard.z = std::get<PoseTarget>(p.execution_segments[0].target).pose.pose.position.z;
        guard.force = guard.purpose == GuardedPositionPurpose::kFinalRelease ? 0 : .6;
        r.success = monitor() != ContactMotionDecision::kFault;
      }
      guard.idle = true;
      if (force_changes_at_turn && guard.purpose == GuardedPositionPurpose::kDown)
        guard.force = .7;
      if (freeze_stop)
        guard.duplicate = true;
      if (execution_unknown)
      {
        r.success = false;
        r.stop_confirmed = false;
        r.execution_evidence = {MotionSubmission::Unknown, StopEvidence::Unconfirmed};
        r.execution_responsibility = ExecutionResponsibility::Pending;
      }
      return r;
    }
    ExecutionResponsibility execution_responsibility() const override
    {
      return execution_unknown ? ExecutionResponsibility::Pending : ExecutionResponsibility::None;
    }
    void cancel() override
    {
      ++cancels;
    }
  };
  struct Scene final : IContactSceneManager
  {
    int prepares{0}, allows{0}, restores{0};
    bool fail_restore{false}, fail_prepare{false}, throw_prepare{false};
    bool prepare() override
    {
      ++prepares;
      if (throw_prepare)
        throw std::runtime_error("unknown partial scene write");
      return !fail_prepare;
    }
    bool allow_tool_contact(bool) override
    {
      ++allows;
      return true;
    }
    bool restore() override
    {
      ++restores;
      return !fail_restore;
    }
  };
  std::shared_ptr<Guard> guard = std::make_shared<Guard>();
  std::shared_ptr<Planner> planner = std::make_shared<Planner>();
  std::shared_ptr<Contact> contact = std::make_shared<Contact>(*guard);
  std::shared_ptr<Scene> scene = std::make_shared<Scene>();
  CurrentTechniqueRequest request = current_test::request(TechniquePathType::kPress);
  CurrentTechniqueConfig config = current_test::config();
  CurrentTechniquePlan plan;
  std::shared_ptr<IGuardedPressCycle> core;
  Rig()
  {
    request.press_mode = 1;
    request.cycles = 1;
    config.press_maximum_travel_m = .003;
    config.press_contact_threshold_n = .5;
    config.press_zero_bias_confirmed = config.press_compensation_confirmed = true;
    config.translation_tolerance_m = .0002;
    config.force_profile.stable_duration = .003;
    config.force_profile.release_confirmation_duration = .003;
    plan.origin.valid = plan.origin.powered = plan.origin.enabled = plan.origin.motion_allowed =
        plan.origin.idle = true;
    plan.origin.mode_valid = plan.origin.force_disabled = plan.origin.tool_valid = true;
    plan.origin.recovery_required = false;
    plan.origin.tool_id = 1;
    plan.origin.user_frame_id = 0;
    plan.origin.tool_tcp_mm_rad = {0, 0, 50, 0, 0, 0};
    plan.origin.source = massage_msgs::host_clock::host_id() + "/" +
                         massage_msgs::host_clock::boot_id() + "/roundtrip_fake/safety";
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "world";
    pose.pose.position.z = .02;
    pose.pose.orientation.w = 1;
    plan.origin.tcp = pose;
    for (int j = 0; j < 6; ++j)
    {
      plan.origin.state.joint_state.name.push_back("joint_" + std::to_string(j + 1));
      plan.origin.state.joint_state.position.push_back(0);
    }
    core = make_guarded_press_cycle(guard, planner, contact, scene);
  }
  CurrentStageReceipt cycle(std::shared_ptr<ExecutionCancellation> token = {})
  {
    return core->execute_cycle(request, config, plan, token,
                               Clock::now() + std::chrono::seconds(6));
  }
};
} // namespace

TEST(GuardedPressCycle, FactoryBuildsProductionCore)
{
  // Dependencies are validated by preflight, so construction is available to assembly tests.
  EXPECT_NE(massage_task::make_guarded_press_cycle({}, {}, {}, {}), nullptr);
}

TEST(GuardedPressCycle, AdaptiveProfileIntersectionReachesGuardStartAndFinalRelease)
{
  Rig r;
  r.config.force_profile.load_acceleration = .05;
  r.config.force_profile.release_acceleration = .025;
  r.config.force_profile.release_speed = .004;
  flow_test::Rig motion;
  auto backend = std::make_shared<current_test::Backend>(motion);
  CurrentTechniqueRunner resolver(motion.flow(), r.config, backend);
  massage_msgs::msg::CurrentTechniqueParameters parameters;
  parameters.frequency_per_min = 12;
  parameters.run_duration_s = 5;
  parameters.force_n = 1;
  r.request = resolver.resolve_request(current_request("mixed_caps", 1,
      TechniquePathType::kPress, parameters));
  const auto cycle = r.cycle();
  ASSERT_TRUE(cycle.success) << cycle.message;
  EXPECT_LE(r.guard->request.down_acceleration_m_s2, .05);
  EXPECT_LE(r.guard->request.return_acceleration_m_s2, .025);
  EXPECT_LE(r.guard->request.return_speed_m_s, .004);
  EXPECT_LE(r.guard->request.protection.release_speed, .004);
  EXPECT_LE(r.guard->request.protection.release_acceleration, .025);
  const auto finish = r.core->finish(Clock::now() + std::chrono::seconds(2));
  ASSERT_TRUE(finish.success) << finish.message;
  bool final_release = false;
  for (const auto &[purpose, segment] : r.contact->segments)
  {
    const bool down = purpose == GuardedPositionPurpose::kDown;
    EXPECT_LE(segment.desired_cartesian_speed_m_s, down ? .01 : .004);
    EXPECT_LE(segment.desired_cartesian_acceleration_m_s2, down ? .05 : .025);
    final_release |= purpose == GuardedPositionPurpose::kFinalRelease;
  }
  EXPECT_TRUE(final_release);
  // Legacy explicit profiles retain their strict rejection behavior.
  r.request = current_test::request(TechniquePathType::kPress);
  EXPECT_FALSE(r.core->preflight(r.request, r.config, r.plan).empty());
}

TEST(GuardedPressCycle, CadenceWaitKeepsOriginalGuardAndFrozenUpperWithoutAnotherMotion)
{
  Rig r;
  ASSERT_TRUE(r.cycle().success);
  const auto before = r.contact->calls;
  const auto began = Clock::now();
  const auto waited = r.core->wait_until(began + std::chrono::milliseconds(30), {},
                                         began + std::chrono::seconds(1));
  ASSERT_TRUE(waited.success) << waited.message;
  EXPECT_GE(Clock::now() - began, std::chrono::milliseconds(30));
  EXPECT_EQ(r.contact->calls, before);
  EXPECT_TRUE(r.core->pending_identity().pending);
  EXPECT_DOUBLE_EQ(waited.effective_duration_s, 0.0);
  EXPECT_GE(waited.actual.sampled_at, began + std::chrono::milliseconds(30));
  const auto finished = r.core->finish(Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(finished.success) << finished.message;
}

TEST(GuardedPressCycle, CancelOrSensorFaultDuringCadenceWaitRetainsIdentityWithoutReturn)
{
  for (bool cancel : {false, true})
  {
    Rig r;
    ASSERT_TRUE(r.cycle().success);
    const auto original = r.core->pending_identity().position_guard_id;
    const auto calls = r.contact->calls;
    auto token = std::make_shared<ExecutionCancellation>();
    const auto began = Clock::now();
    r.guard->on_state = [&] {
      if (Clock::now() - began < std::chrono::milliseconds(10)) return;
      if (cancel) token->cancel();
      else r.guard->unhealthy = true;
    };
    const auto waited = r.core->wait_until(began + std::chrono::milliseconds(50), token,
                                           began + std::chrono::seconds(1));
    EXPECT_FALSE(waited.success);
    EXPECT_EQ(r.contact->calls, calls);
    EXPECT_GT(r.guard->stops, 0);
    EXPECT_EQ(r.core->pending_identity().position_guard_id, original);
    EXPECT_TRUE(r.core->pending_identity().pending);
  }
}

TEST(GuardedPressCycle, TeachesThresholdAndTargetThenReturnsUpperAndReleasesP0Separately)
{
  Rig r;
  ASSERT_TRUE(r.core);
  auto result = r.cycle();
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(r.contact->down_samples, 3);
  EXPECT_EQ(r.contact->calls, 2);
  EXPECT_EQ(r.guard->starts, 1);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_FALSE(result.control_released);
  ASSERT_TRUE(result.force_trigger_feedback);
  ASSERT_TRUE(result.force_feedback);
  EXPECT_LT(result.force_trigger_feedback->read_batch.batch_id,
            result.force_feedback->read_batch.batch_id);
  EXPECT_FALSE(result.force_feedback->force_enabled);
  EXPECT_GT(result.maximum_travel_m, .0002);
  EXPECT_TRUE(result.press_positions_learned);
  EXPECT_NEAR(result.press_upper_pose.pose.position.z, .0188, 1e-12);
  EXPECT_NEAR(result.press_lower_pose.pose.position.z, .0182, 1e-12);
  EXPECT_NEAR(result.actual.tcp->pose.position.z, .0188, 1e-12);
  EXPECT_EQ(r.guard->completes, 0);
  auto end = r.core->finish();
  EXPECT_TRUE(end.success) << end.message;
  EXPECT_FALSE(end.recovery_required);
  EXPECT_EQ(r.guard->completes, 1);
  EXPECT_EQ(r.scene->restores, 1);
  EXPECT_EQ(r.contact->calls, 3);
  EXPECT_NEAR(end.actual.tcp->pose.position.z, .02, 1e-12);
}
TEST(GuardedPressCycle, RepeatsKeepFrozenOriginAndGuardIdentity)
{
  Rig r;
  auto a = r.cycle();
  ASSERT_TRUE(a.success) << a.message;
  auto b = r.cycle();
  ASSERT_TRUE(b.success) << b.message;
  EXPECT_EQ(a.position_guard_id, b.position_guard_id);
  EXPECT_EQ(r.guard->starts, 1);
  EXPECT_EQ(r.scene->prepares, 1);
  EXPECT_EQ(r.contact->calls, 4);
  EXPECT_TRUE(r.core->finish().success);
}
TEST(GuardedPressCycle, NoTargetNeverReturnsAndRetainsOriginalIdentity)
{
  Rig r;
  r.contact->no_target = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.contact->calls, 1);
  EXPECT_TRUE(r.core->pending_identity().pending);
  auto replay = r.cycle();
  EXPECT_FALSE(replay.success);
  EXPECT_EQ(r.contact->calls, 1);
}
TEST(GuardedPressCycle, IndependentStoppedBatchIsRequired)
{
  Rig r;
  r.contact->freeze_stop = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.contact->calls, 1);
}
TEST(GuardedPressCycle, HardOvershootNeverEntersOrdinaryReturn)
{
  Rig r;
  r.contact->overshoot = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.contact->calls, 1);
}
TEST(GuardedPressCycle, CancelDoesNotAutomaticallyReturn)
{
  Rig r;
  auto token = std::make_shared<ExecutionCancellation>();
  r.contact->on_down = [&](int j)
  {
    if (j == 2)
      token->cancel();
  };
  auto a = r.cycle(token);
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.contact->calls, 1);
}
TEST(GuardedPressCycle, UnknownExecutionRetainsAndRecoveryUsesOnlyReversePath)
{
  Rig r;
  r.contact->execution_unknown = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  auto id = r.core->pending_identity();
  EXPECT_FALSE(id.position_guard_id.empty());
  EXPECT_FALSE(
      r.core->recover("wrong", id.revision, {}, Clock::now() + std::chrono::seconds(2)).success);
  r.contact->execution_unknown = false;
  auto recovered =
      r.core->recover(id.task_id, id.revision, {}, Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(recovered.success) << recovered.message;
  EXPECT_EQ(r.contact->calls, 2);
  EXPECT_EQ(r.guard->starts, 1);
}
TEST(GuardedPressCycle, UnhealthyStaleRawAndWorldSamplesFailBeforeMotion)
{
  for (int type = 0; type < 4; ++type)
  {
    Rig r;
    if (type == 0)
      r.guard->unhealthy = true;
    if (type == 1)
      r.guard->stale = true;
    if (type == 2)
      r.guard->raw_exceeded = true;
    if (type == 3)
      r.guard->world_exceeded = true;
    auto a = r.cycle();
    EXPECT_FALSE(a.success) << type;
    EXPECT_EQ(r.contact->calls, 0) << type;
    EXPECT_EQ(r.guard->starts, 0) << type;
  }
}
TEST(GuardedPressCycle, StartUnknownKeepsExactIdAndProhibitsNormalReplay)
{
  Rig r;
  r.guard->start_unknown = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.contact->calls, 0);
  EXPECT_EQ(r.core->pending_identity().position_guard_id, r.guard->id);
  r.cycle();
  EXPECT_EQ(r.guard->starts, 1);
}
TEST(GuardedPressCycle, LateCompleteReconcilesSameIdAndDoesNotReplayMotion)
{
  Rig r;
  ASSERT_TRUE(r.cycle().success);
  r.guard->complete_unknown = true;
  auto end = r.core->finish();
  // A lost reply can be reconciled by an independent STATE carrying this exact completed ID.
  if (!end.success)
    end = r.core->finish();
  EXPECT_TRUE(end.success) << end.message;
  EXPECT_EQ(r.guard->completes, 1);
  EXPECT_EQ(r.contact->calls, 3);
  EXPECT_FALSE(r.core->pending_identity().pending);
}
TEST(GuardedPressCycle, ScenePartialFailureRequiresMeasuredCleanup)
{
  Rig r;
  r.scene->fail_prepare = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.guard->starts, 0);
  auto id = r.core->pending_identity();
  ASSERT_TRUE(id.pending);
  auto cleanup =
      r.core->recover(id.task_id, id.revision, {}, Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(cleanup.success) << cleanup.message;
  EXPECT_EQ(r.guard->completes, 0);
  EXPECT_EQ(r.contact->calls, 0);
}
TEST(GuardedPressCycle, ContactThresholdIsStrictAndTargetDoesNotRequireStableHold)
{
  Rig r;
  r.contact->force_exact_threshold = true;
  r.contact->force_changes_at_turn = true;
  auto a = r.cycle();
  ASSERT_TRUE(a.success) << a.message;
  EXPECT_NEAR(a.press_upper_pose.pose.position.z, .0188, 1e-12);
  EXPECT_EQ(r.contact->down_samples, 3);
  EXPECT_EQ(r.contact->calls, 2);
}
TEST(GuardedPressCycle, EveryRepeatedLowerEndpointHasNewPhysicalBatchEvenBelowTarget)
{
  Rig r;
  auto first = r.cycle();
  ASSERT_TRUE(first.success) << first.message;
  auto second = r.cycle();
  ASSERT_TRUE(second.success) << second.message;
  ASSERT_TRUE(first.press_lower_feedback);
  ASSERT_TRUE(second.press_lower_feedback);
  EXPECT_GT(second.press_lower_feedback->read_batch.batch_id,
            first.force_feedback->read_batch.batch_id);
  EXPECT_LT(second.press_lower_feedback->wrench[2], r.request.force_n);
  EXPECT_EQ(first.force_trigger_feedback->read_batch.batch_id,
            second.force_trigger_feedback->read_batch.batch_id);
  EXPECT_EQ(first.press_upper_pose, second.press_upper_pose);
  EXPECT_EQ(first.press_lower_pose, second.press_lower_pose);
}
TEST(GuardedPressCycle, ActiveHealthClockToolIdentityAndDisplacementFaultsRetainWithoutReturn)
{
  for (int type = 0; type < 8; ++type)
  {
    Rig r;
    r.contact->on_down = [&](int step)
    {
      if (step != 2)
        return;
      if (type == 0)
        r.guard->unhealthy = true;
      if (type == 1)
        r.guard->stale = true;
      if (type == 2)
        r.guard->raw_exceeded = true;
      if (type == 3)
        r.guard->world_exceeded = true;
      if (type == 4)
        r.guard->amend = [](ComplianceFeedback &f) { f.read_batch.reader_instance_id = "foreign"; };
      if (type == 5)
        r.guard->amend = [](ComplianceFeedback &f) { f.read_batch.tool_id = 9; };
      if (type == 6)
        r.guard->amend = [](ComplianceFeedback &f)
        { f.read_batch.signal_end_monotonic_ns[0] = f.read_batch.end_monotonic_ns + 1; };
      if (type == 7)
        r.guard->z = .015;
    };
    auto failed = r.cycle();
    EXPECT_FALSE(failed.success) << type;
    EXPECT_TRUE(failed.recovery_required) << type;
    EXPECT_EQ(r.contact->calls, 1) << type;
    EXPECT_GT(r.guard->stops, 0) << type;
  }
}
TEST(GuardedPressCycle, MissingBiasOrCompensationAndInsufficientBudgetRejectBeforeStart)
{
  for (int type = 0; type < 5; ++type)
  {
    Rig r;
    if (type == 0)
      r.config.press_zero_bias_confirmed = false;
    if (type == 1)
      r.config.press_compensation_confirmed = false;
    if (type == 2)
      r.request.duration_s = .2;
    if (type == 3)
      r.config.press_contact_threshold_n = r.request.force_n;
    if (type == 4)
      r.request.press_mode = 0;
    auto a = r.cycle();
    EXPECT_FALSE(a.success) << type;
    EXPECT_EQ(r.guard->starts, 0) << type;
    EXPECT_EQ(r.scene->prepares, 0) << type;
  }
}
TEST(GuardedPressCycle, UnknownEndpointRegistrationDoesNotAutoReturn)
{
  Rig r;
  r.guard->register_unknown = true;
  auto a = r.cycle();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  EXPECT_EQ(r.contact->calls, 1);
  EXPECT_EQ(r.guard->starts, 1);
}
TEST(GuardedPressCycle, SceneRestoreFailureKeepsOriginalIdAfterCompletedGuard)
{
  Rig r;
  ASSERT_TRUE(r.cycle().success);
  r.scene->fail_restore = true;
  auto a = r.core->finish();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  auto identity = r.core->pending_identity();
  EXPECT_TRUE(identity.pending);
  EXPECT_FALSE(identity.position_guard_id.empty());
  EXPECT_EQ(r.guard->completes, 1);
  EXPECT_EQ(r.contact->calls, 3);
  r.scene->fail_restore = false;
  auto b = r.core->finish();
  EXPECT_TRUE(b.success) << b.message;
  EXPECT_EQ(r.guard->completes, 1);
  EXPECT_EQ(r.contact->calls, 3);
}
TEST(GuardedPressCycle, LateCompletePhysicalBatchReconcilesWithoutAnotherCompleteOrMotion)
{
  Rig r;
  ASSERT_TRUE(r.cycle().success);
  r.guard->block_complete_state = true;
  auto a = r.core->finish();
  EXPECT_FALSE(a.success);
  EXPECT_TRUE(a.recovery_required);
  auto identity = r.core->pending_identity();
  r.guard->block_complete_state = false;
  auto b = r.core->recover(identity.task_id, identity.revision, {},
                           Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(b.success) << b.message;
  EXPECT_EQ(r.guard->completes, 1);
  EXPECT_EQ(r.contact->calls, 3);
}
TEST(GuardedPressCycle, ExplicitRecoveryMayHandleHistoricFaultWithFreshHealthyPhysicalFeedback)
{
  Rig r;
  r.contact->execution_unknown = true;
  auto a = r.cycle();
  ASSERT_FALSE(a.success);
  auto identity = r.core->pending_identity();
  r.contact->execution_unknown = false;
  r.guard->historic_fault = true;
  auto b = r.core->recover(identity.task_id, identity.revision, {},
                           Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(b.success) << b.message;
  EXPECT_EQ(r.contact->calls, 2);
  EXPECT_EQ(r.guard->starts, 1);
}
TEST(GuardedPressCycle, CompletedHandoffDebtRetainsOriginalIdentityWithoutReplayingMotion)
{
  Rig r;
  ASSERT_TRUE(r.cycle().success);
  auto released = r.core->finish();
  ASSERT_TRUE(released.success) << released.message;
  r.core->retain_recovery_identity();
  auto debt = r.core->pending_identity();
  ASSERT_TRUE(debt.pending);
  EXPECT_EQ(debt.position_guard_id, released.position_guard_id);
  r.core->abort();
  EXPECT_TRUE(r.core->pending_identity().pending);
  auto reconciled =
      r.core->recover(debt.task_id, debt.revision, {}, Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(reconciled.success) << reconciled.message;
  EXPECT_EQ(r.contact->calls, 3);
  EXPECT_EQ(r.guard->completes, 1);
  EXPECT_EQ(r.guard->starts, 1);
}
TEST(GuardedPressCycle, IdentityQueryDoesNotWaitForBlockingExecution)
{
  Rig r;
  std::atomic<bool> blocked{false}, release{false};
  r.contact->on_down = [&](int step)
  {
    if (step == 1)
    {
      blocked.store(true);
      while (!release.load())
        std::this_thread::yield();
    }
  };
  auto work = std::async(std::launch::async, [&] { return r.cycle(); });
  while (!blocked.load())
    std::this_thread::yield();
  auto query = std::async(std::launch::async, [&] { return r.core->pending_identity(); });
  EXPECT_EQ(query.wait_for(std::chrono::milliseconds(20)), std::future_status::ready);
  release.store(true);
  EXPECT_TRUE(query.get().pending);
  EXPECT_TRUE(work.get().success);
}

TEST(GuardedPressCycle, NonzeroClearanceUncertaintyIsAppliedExactlyOnce)
{
  Rig r;
  r.config.force_profile.surface_uncertainty = .0005;
  r.config.force_profile.tcp_uncertainty = .0005;
  r.guard->z = .006;
  r.plan.origin.tcp->pose.position.z = .006;
  auto result = r.cycle();
  ASSERT_TRUE(result.success) << result.message;
  const auto &protection = r.guard->request.protection;
  EXPECT_DOUBLE_EQ(protection.minimum_release_clearance, .005);
  EXPECT_DOUBLE_EQ(protection.surface_uncertainty, .001);
  EXPECT_DOUBLE_EQ(protection.minimum_release_clearance + protection.surface_uncertainty,
                   r.guard->request.origin.tcp_position[2]);
}

TEST(GuardedPressCycle, FastRepeatedLinUsesIndependentStoppedLowerEndpointBatch)
{
  Rig r;
  auto first = r.cycle();
  ASSERT_TRUE(first.success) << first.message;
  r.contact->skip_repeated_monitor = true;
  auto repeated = r.cycle();
  ASSERT_TRUE(repeated.success) << repeated.message;
  ASSERT_TRUE(repeated.press_lower_feedback);
  EXPECT_GT(repeated.press_lower_feedback->read_batch.batch_id,
            first.force_feedback->read_batch.batch_id);
  EXPECT_LT(repeated.press_lower_feedback->read_batch.batch_id,
            repeated.force_feedback->read_batch.batch_id);
}

TEST(GuardedPressCycle, RegisteredHistoricalTargetWitnessContributesToMeasuredPeak)
{
  Rig r;
  r.guard->historic_target_force = 1.1;
  auto result = r.cycle();
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_TRUE(result.force_trigger_feedback);
  EXPECT_DOUBLE_EQ(result.force_trigger_feedback->wrench[2], 1.1);
  EXPECT_GE(result.maximum_force_n, 1.1);
}

TEST(GuardedPressCycle, SceneExceptionRetainsPartialResponsibilityForMeasuredCleanup)
{
  Rig r;
  r.scene->throw_prepare = true;
  auto failed = r.cycle();
  EXPECT_FALSE(failed.success);
  EXPECT_TRUE(failed.recovery_required);
  auto identity = r.core->pending_identity();
  EXPECT_TRUE(identity.pending);
  EXPECT_EQ(r.guard->starts, 0);
  r.scene->throw_prepare = false;
  auto restored = r.core->recover(identity.task_id, identity.revision, {},
                                  Clock::now() + std::chrono::seconds(2));
  EXPECT_TRUE(restored.success) << restored.message;
}

TEST(GuardedPressCycle, SceneOnlyCleanupProvesUnchangedConfigurationWithoutFakingDriverFlags)
{
  Rig r;
  r.scene->fail_prepare = true;
  r.guard->restore_flag = false;
  auto failed = r.cycle();
  ASSERT_FALSE(failed.success);
  auto identity = r.core->pending_identity();
  auto restored = r.core->recover(identity.task_id, identity.revision, {},
                                  Clock::now() + std::chrono::seconds(2));
  ASSERT_TRUE(restored.success) << restored.message;
  EXPECT_TRUE(restored.configuration_restored);
  ASSERT_TRUE(restored.force_feedback);
  EXPECT_FALSE(restored.force_feedback->configuration_restored);
  EXPECT_EQ(r.guard->starts, 0);
  EXPECT_EQ(r.guard->completes, 0);
  EXPECT_FALSE(r.core->pending_identity().pending);
}

TEST(GuardedPressCycle, WatchdogTargetCandidateReversesWhenCurrentStateForceAlreadyDropped)
{
  Rig r;
  r.contact->on_down = [&](int step)
  {
    if (step == 3)
    {
      r.guard->force = 1.1;
      r.guard->pending_lower = r.guard->state().feedback;
      r.guard->force = .8;
    }
  };
  auto result = r.cycle();
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(r.contact->down_samples, 3);
  EXPECT_EQ(r.contact->calls, 2);
  ASSERT_TRUE(result.force_trigger_feedback);
  EXPECT_DOUBLE_EQ(result.force_trigger_feedback->wrench[2], 1.1);
  EXPECT_GE(result.maximum_force_n, 1.1);
}

TEST(GuardedPressCycle, WatchdogUpperCandidateRegistersAfterCurrentForceFallsBelowContactThreshold)
{
  Rig r;
  r.contact->on_down = [&](int step)
  {
    if (step == 2)
    {
      r.guard->force = .6;
      r.guard->pending_upper = r.guard->state().feedback;
      r.guard->force = .2;
    }
    if (step == 3)
    {
      EXPECT_TRUE(r.guard->upper.has_value());
    }
  };
  auto result = r.cycle();
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(r.contact->down_samples, 3);
  EXPECT_NEAR(result.press_upper_pose.pose.position.z, .0188, 1e-12);
}

TEST(GuardedPressCycle, ExpiredWatchdogTargetCandidateFaultsImmediatelyWithoutFurtherDescent)
{
  Rig r;
  r.contact->on_down = [&](int step)
  {
    if (step == 3)
    {
      r.guard->force = 1.1;
      auto witness = r.guard->state().feedback;
      witness.read_batch.start_monotonic_ns -= 1000000000;
      witness.read_batch.end_monotonic_ns -= 1000000000;
      for (auto &value : witness.read_batch.signal_start_monotonic_ns)
        value -= 1000000000;
      for (auto &value : witness.read_batch.signal_end_monotonic_ns)
        value -= 1000000000;
      r.guard->pending_lower = witness;
      r.guard->force = .8;
    }
  };
  auto result = r.cycle();
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_EQ(r.contact->down_samples, 3);
  EXPECT_EQ(r.contact->calls, 1);
  EXPECT_TRUE(r.core->pending_identity().pending);
}

TEST(GuardedPressCycle, TargetCandidateDuringUpperRegistrationIsConsumedInSameMonitorTurn)
{
  Rig r;
  r.guard->on_register_upper = [&]
  {
    r.guard->z = .0182;
    r.guard->force = 1.1;
    r.guard->pending_lower = r.guard->state().feedback;
    r.guard->force = .8;
  };
  auto result = r.cycle();
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(r.contact->down_samples, 2);
  EXPECT_EQ(r.contact->calls, 2);
  EXPECT_NEAR(result.press_upper_pose.pose.position.z, .0188, 1e-12);
  EXPECT_NEAR(result.press_lower_pose.pose.position.z, .0182, 1e-12);
  ASSERT_TRUE(result.force_trigger_feedback);
  EXPECT_DOUBLE_EQ(result.force_trigger_feedback->wrench[2], 1.1);
}
