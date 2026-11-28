#ifndef MASSAGE_TASK_TEST__NATIVE_CURRENT_BACKEND_TEST_SUPPORT_HPP_
#define MASSAGE_TASK_TEST__NATIVE_CURRENT_BACKEND_TEST_SUPPORT_HPP_
#include "current_technique_test_support.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/current_native_backend.hpp"
#include <thread>
using namespace std::chrono_literals;
using namespace massage_task;
using namespace massage_motion;
namespace native_current_test
{
struct NativeRig
{
  struct Force : IComplianceController
  {
    mutable uint64_t batch = 0;
    mutable ComplianceFeedback previous;
    bool active = false, released = false, configured = true, unloaded = false, separated = false;
    int feedback_delay_ms = 0;
    int drop_force_on_delayed_read = 0;
    mutable int delayed_feedback_reads = 0;
    int late_closing_delay_ms = 0;
    double timed_reference_duration_s = 0;
    mutable int64_t timed_seed_read_ns = 0, late_closing_read_ns = 0;
    mutable int64_t late_closing_previous_read_ns = 0;
    mutable bool late_closing_delay_applied = false;
    bool healthy = true, stale = false, duplicate = false, fail_start = false, fail_stop = false,
         fail_begin = false;
    bool cached_complete_snapshot = false, block_post_complete_state = false,
         after_complete = false;
    double force = 1, joint_shift = 0;
    std::string id;
    int starts = 0, stops = 0, begins = 0, completes = 0, resets = 0;
    geometry_msgs::msg::PoseStamped pose;
    std::vector<std::string> ids;
    std::function<void()> on_begin;
    ComplianceCapabilities capabilities() const override
    {
      return {false, true};
    }
    ComplianceOperationResult result(bool success, const char *op) const
    {
      ComplianceOperationResult r;
      r.result.success = success;
      r.result.message = success ? "ok" : "fixture operation unknown";
      r.result.backend_error_code = success ? 0 : -3;
      r.snapshot = feedback();
      if (cached_complete_snapshot && std::string(op) == "COMPLETE_RELEASE")
      {
        r.snapshot.feedback_source = "native_mode_cache";
        r.snapshot.stale = true;
        r.snapshot.age = r.snapshot.tcp_age = r.snapshot.mode_age =
            std::numeric_limits<double>::infinity();
      }
      r.evidence = {op,
                    success ? CommandDelivery::kReplyReceived : CommandDelivery::kUnknown,
                    success ? CommandOutcome::kSucceeded : CommandOutcome::kUnknown,
                    {},
                    !id.empty(),
                    {}};
      return r;
    }
    ComplianceOperationResult start(const ComplianceRequest &r) override
    {
      ++starts;
      ids.push_back(r.request_id);
      id = r.request_id;
      active = true;
      configured = false;
      return result(!fail_start, "START");
    }
    ComplianceOperationResult stop() override
    {
      ++stops;
      if (!fail_stop)
        active = false;
      return result(!fail_stop, "STOP");
    }
    ComplianceOperationResult begin_release() override
    {
      ++begins;
      if (on_begin)
        on_begin();
      if (!fail_begin)
      {
        active = false;
        released = true;
      }
      return result(!fail_begin, "BEGIN_RELEASE");
    }
    ComplianceOperationResult complete_release() override
    {
      ++completes;
      const bool ok = unloaded && separated && released;
      if (ok)
      {
        id.clear();
        configured = true;
        after_complete = true;
      }
      return result(ok, "COMPLETE_RELEASE");
    }
    ComplianceOperationResult reset_with_result() override
    {
      ++resets;
      return result(id.empty(), "RESET");
    }
    std::string force_session_id() const override
    {
      return id;
    }
    ComplianceStatus status() const override
    {
      return active ? ComplianceStatus::kActive : ComplianceStatus::kStopped;
    }
    ComplianceFeedback feedback() const override
    {
      if (feedback_delay_ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(feedback_delay_ms));
      bool closing_read = false;
      if (late_closing_delay_ms > 0 && timed_seed_read_ns > 0 && !late_closing_delay_applied &&
          massage_msgs::host_clock::monotonic_ns() >= timed_seed_read_ns +
              static_cast<int64_t>(timed_reference_duration_s * 1e9))
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(late_closing_delay_ms));
        late_closing_delay_applied = closing_read = true;
      }
      if (duplicate && previous.read_batch.batch_id)
        return previous;
      ComplianceFeedback f;
      auto &b = f.read_batch;
      const auto ns = massage_msgs::host_clock::monotonic_ns();
      if (closing_read)
      {
        late_closing_read_ns = ns;
        late_closing_previous_read_ns = previous.read_batch.start_monotonic_ns;
      }
      b.valid = b.mode_valid = b.joints_valid = b.tool_valid = true;
      b.sensor_health_available = b.sensor_healthy = healthy;
      b.robot_state_valid = b.robot_powered = b.robot_enabled = b.robot_motion_allowed =
          b.robot_idle = true;
      b.host_id = massage_msgs::host_clock::host_id();
      b.boot_id = massage_msgs::host_clock::boot_id();
      b.reader_instance_id = "native_fake";
      b.feedback_source = "state_sdk";
      b.batch_id = ++batch;
      b.session_id = id;
      b.start_monotonic_ns = ns - (stale ? 1000000000 : 0);
      b.end_monotonic_ns = b.start_monotonic_ns;
      b.start_unix_ns = massage_msgs::host_clock::unix_ns();
      b.end_unix_ns = b.start_unix_ns;
      b.tool_id = 1;
      b.user_frame_id = 0;
      b.torque_reference = 1;
      b.force_frame = 1;
      b.force_enabled = active;
      b.tcp_raw_mm_rad = {pose.pose.position.x * 1000,
                          pose.pose.position.y * 1000,
                          pose.pose.position.z * 1000,
                          0,
                          0,
                          0};
      b.tool_tcp_mm_rad = {0, 0, 50, 0, 0, 0};
      b.joint_position_rad = {joint_shift, 0, 0, 0, 0, 0};
      f.read_batch = b;
      f.feedback_source = "state_sdk";
      f.mode_valid = true;
      f.force_enabled = active;
      f.stale = false;
      f.age = f.tcp_age = f.mode_age = 0;
      f.wrench_stamp_nanoseconds = b.start_unix_ns;
      f.used_monotonic_ns = ns;
      f.session_id = id;
      f.status = status();
      f.stop_confirmed = true;
      f.configuration_restored = configured;
      f.unloaded = unloaded;
      f.separated = separated;
      f.release_active = released;
      f.tcp_position = {pose.pose.position.x, pose.pose.position.y, pose.pose.position.z};
      f.wrench = {0, 0, active ? force : 0, 0, 0, 0};
      if (feedback_delay_ms > 0)
      {
        ++delayed_feedback_reads;
        if (delayed_feedback_reads == 2) timed_seed_read_ns = ns;
        if (delayed_feedback_reads == drop_force_on_delayed_read) f.wrench[2] = 0;
      }
      f.read_batch.compensated_wrench_raw = f.wrench;
      for (int i = 0; i < 6; ++i)
      {
        f.joint_names.push_back("joint_" + std::to_string(i + 1));
        f.joint_positions.push_back(b.joint_position_rad[i]);
      }
      if (after_complete && block_post_complete_state)
      {
        f.stale = true;
        f.read_batch.valid = false;
      }
      previous = f;
      return f;
    }
    void wait_for_feedback(int64_t, double) const override
    {
      std::this_thread::sleep_for(1ms);
    }
  };
  struct Planner : IMotionPlanner
  {
    int calls = 0;
    std::vector<MotionRequest> requests;
    PlanResult plan(const MotionRequest &r) override
    {
      ++calls;
      requests.push_back(r);
      PlanResult p;
      p.success = true;
      p.planner_id = "pure_fake";
      auto &t = p.trajectory.joint_trajectory;
      t.joint_names = r.start_state->joint_state.name;
      t.points.resize(2);
      for (auto &q : t.points)
        q.positions = r.start_state->joint_state.position;
      t.points.back().time_from_start.nanosec = 1000000;
      return p;
    }
  };
  struct Contact : IContactMotionExecutor
  {
    Force &f;
    int calls = 0, cancels = 0, reference_delay_ms = 0, reference_motion_ms = 0;
    std::vector<PlannedMotionSegment> reference_segments;
    bool freeze_after_stop = false;
    std::function<void()> on_reference;
    explicit Contact(Force &f) : f(f) {}
    ContactMotionResult execute(const PlanResult &path,
                                const std::function<ContactMotionDecision()> &m,
                                std::shared_ptr<ContactMotionContinuation>) override
    {
      ++calls;
      if (path.execution_segments.front().request_id.find("/reference/") != std::string::npos)
      {
        reference_segments.push_back(path.execution_segments.front());
        if (reference_delay_ms)
          std::this_thread::sleep_for(std::chrono::milliseconds(reference_delay_ms));
        const auto end = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(reference_motion_ms);
        while (std::chrono::steady_clock::now() < end)
        {
          if (m() == ContactMotionDecision::kFault)
            return {false, "slow monitored reference fault", nullptr, true};
          std::this_thread::sleep_for(1ms);
        }
        f.pose = std::get<PoseTarget>(path.execution_segments.front().target).pose;
        if (on_reference)
          on_reference();
        return {m() != ContactMotionDecision::kFault, "reference fixture", nullptr, true};
      }
      for (int i = 0; i < 200; ++i)
      {
        auto d = m();
        if (d != ContactMotionDecision::kContinue)
        {
          if (freeze_after_stop)
            f.duplicate = true;
          return {d == ContactMotionDecision::kStop, "fixture", nullptr, true};
        }
        std::this_thread::sleep_for(1ms);
      }
      return {false, "fixture monitor deadline", nullptr, true};
    }
    ContactMotionResult execute_release(const PlanResult &p,
                                        const std::function<ContactMotionDecision()> &m) override
    {
      ++calls;
      if (m() == ContactMotionDecision::kFault)
        return {false, "release guard", nullptr, true};
      f.pose = std::get<PoseTarget>(p.execution_segments.back().target).pose;
      f.unloaded = f.separated = true;
      return {m() != ContactMotionDecision::kFault, "release fixture", nullptr, true};
    }
    ExecutionResponsibility execution_responsibility() const override
    {
      return ExecutionResponsibility::None;
    }
    void cancel() override
    {
      ++cancels;
    }
  };
  struct Free : ITrajectoryExecutor
  {
    Force &f;
    int calls = 0;
    explicit Free(Force &f) : f(f) {}
    ExecutionResult execute(const ExecutionRequest &r) override
    {
      ++calls;
      f.pose = std::get<PoseTarget>(r.motion_target).pose;
      ExecutionResult v;
      v.success = true;
      v.evidence = {MotionSubmission::Submitted, StopEvidence::Confirmed};
      return v;
    }
    CancelRequestResult request_cancel() override
    {
      return {};
    }
    ExecutionResponsibility execution_responsibility() const override
    {
      return ExecutionResponsibility::None;
    }
    ExecutionStatus status() const override
    {
      return ExecutionStatus::kIdle;
    }
  };
  struct Scene : IContactSceneManager
  {
    int prepares = 0, allows = 0, restores = 0;
    bool restore_ok = true, prepare_ok = true, allow_ok = true;
    std::function<void()> on_restore;
    bool prepare() override
    {
      ++prepares;
      return prepare_ok;
    }
    bool allow_tool_contact(bool) override
    {
      ++allows;
      return allow_ok;
    }
    bool restore() override
    {
      ++restores;
      if (on_restore)
        on_restore();
      return restore_ok;
    }
  };
  std::shared_ptr<Force> force = std::make_shared<Force>();
  std::shared_ptr<Planner> planner = std::make_shared<Planner>();
  std::shared_ptr<Contact> contact = std::make_shared<Contact>(*force);
  std::shared_ptr<Free> free = std::make_shared<Free>(*force);
  std::shared_ptr<Scene> scene = std::make_shared<Scene>();
  std::shared_ptr<NativeCurrentTechniqueBackend> backend;
  CurrentTechniqueRequest request = current_test::request(TechniquePathType::kPush);
  CurrentTechniqueConfig config = current_test::config();
  CurrentTechniquePlan plan;
  NativeRig()
  {
    request.duration_s = .02;
    config.sample_period_s = .005;
    config.force_profile.contact_duration = .002;
    config.force_profile.stable_duration = .003;
    config.force_profile.search_timeout = .02;
    config.force_profile.build_timeout = .02;
    config.force_profile.hold_wall_margin = .04;
    force->pose.header.frame_id = "world";
    force->pose.pose.orientation.w = 1;
    force->pose.pose.position.z = .02;
    plan.origin.valid = true;
    plan.origin.tcp = force->pose;
    plan.origin.source = massage_msgs::host_clock::host_id() + "/" +
                         massage_msgs::host_clock::boot_id() + "/native_fake/safety";
    plan.origin.tool_valid = true;
    plan.origin.tool_id = 1;
    plan.origin.user_frame_id = 0;
    plan.origin.tool_tcp_mm_rad = {0, 0, 50, 0, 0, 0};
    for (int i = 0; i < 6; ++i)
    {
      plan.origin.state.joint_state.name.push_back("joint_" + std::to_string(i + 1));
      plan.origin.state.joint_state.position.push_back(0);
    }
    backend = std::make_shared<NativeCurrentTechniqueBackend>(force, planner, contact, free, scene,
                                                              [this] { return plan.origin; });
  }
  // Full runner tests need a timed PUSH that satisfies the real pure-path gate.
  // 0.5 mm / 0.2 s gives quintic peak speed .0046875 m/s and accel .072175 m/s².
  // Stage-unit tests retain their separate .02 s hand-built reference fixtures.
  void configure_timed_push_runner()
  {
    request.duration_s = .2;
    config.push_length_m = .0005;
    config.sample_period_s = .05;
  }
  FlowObservation observe() const
  {
    const auto f = force->feedback();
    const auto &b = f.read_batch;
    auto o = plan.origin;
    o.valid = b.valid && !f.stale && b.sensor_health_available && b.sensor_healthy;
    o.powered = b.robot_powered;
    o.enabled = b.robot_enabled;
    o.motion_allowed = b.robot_motion_allowed;
    o.idle = b.robot_idle;
    o.mode_valid = b.mode_valid;
    o.force_disabled = !b.force_enabled;
    o.recovery_required = !b.session_id.empty();
    o.sequence = b.batch_id;
    o.sampled_at =
        std::chrono::steady_clock::time_point(std::chrono::nanoseconds(b.start_monotonic_ns));
    o.tcp = force->pose;
    o.state.is_diff = false;
    o.state.joint_state.name = f.joint_names;
    o.state.joint_state.position = f.joint_positions;
    return o;
  }
  std::shared_ptr<MotionFlow> flow(std::function<FlowObservation()> observe_override = {})
  {
    MotionFlowConfig c;
    c.initial_target = JointTarget{{0, 0, 0, 0, 0, 0}};
    c.ready_target = c.initial_target;
    c.joint_names = plan.origin.state.joint_state.name;
    return std::make_shared<MotionFlow>(
        c, planner, free, observe_override ? observe_override : [this] { return observe(); });
  }
  CurrentStageReceipt run(CurrentTechniqueStage type,
                          std::shared_ptr<ExecutionCancellation> cancel = {})
  {
    CurrentStagePlan s;
    s.stage = type;
    s.requested_duration_s = request.duration_s;
    s.speed_limit_m_s = .01;
    if (type == CurrentTechniqueStage::kReleaseLift || type == CurrentTechniqueStage::kFinalRelease)
    {
      auto pose = force->pose;
      pose.pose.position.z += .006;
      s.references = {{force->pose, 0, .01}, {pose, .2, .01}};
    }
    return backend->execute(request, config, plan, s, cancel,
                            std::chrono::steady_clock::now() + 1s);
  }
};
} // namespace native_current_test
#endif
