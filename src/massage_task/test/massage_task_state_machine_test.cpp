#include <algorithm>
#include <atomic>
#include <chrono>
#include <deque>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "motion_flow_test_support.hpp"

#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_task/technique_task_orchestrator.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

namespace
{

massage_motion::PlanResult plan_result(double duration = 0.0)
{
  massage_motion::PlanResult result;
  result.success = true;
  result.message = "planned";
  result.trajectory.joint_trajectory.joint_names = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = std::vector<double>(6, 0.0);
  point.velocities = std::vector<double>(6, 0.0);
  point.time_from_start.sec = static_cast<std::int32_t>(duration);
  point.time_from_start.nanosec = static_cast<std::uint32_t>(
    (duration - static_cast<double>(point.time_from_start.sec)) * 1.0e9);
  result.trajectory.joint_trajectory.points.push_back(point);
  return result;
}

class FakeMotionPlanner final : public massage_motion::IMotionPlanner
{
public:
  std::deque<massage_motion::PlanResult> results;
  std::vector<massage_motion::MotionRequest> requests;
  std::function<void()> on_plan;

  massage_motion::PlanResult plan(
    const massage_motion::MotionRequest & request) override
  {
    requests.push_back(request);
    if (on_plan) on_plan();
    if (results.empty())
    {
      return plan_result();
    }
    auto result = results.front();
    results.pop_front();
    return result;
  }
};

class FakeTechniquePlanner final : public massage_task::ITechniqueTrajectoryPlanner
{
public:
  massage_motion::PlanResult result{plan_result()};
  std::vector<massage_motion::TechniquePath> paths;
  std::vector<bool> align_to_current_tcp;
  std::function<massage_motion::PlanResult(const massage_motion::TechniquePath &)> on_plan;

  massage_motion::PlanResult plan(
    const massage_motion::TechniquePath & path,
    const moveit_msgs::msg::RobotState &,
    bool align_to_current) override
  {
    paths.push_back(path);
    align_to_current_tcp.push_back(align_to_current);
    return on_plan ? on_plan(path) : result;
  }
};

class FakeAlignmentValidator final :
  public massage_task::IToolAlignmentValidator
{
public:
  std::deque<massage_motion::ToolAlignmentMetrics> trajectory_results;
  std::deque<massage_motion::ToolAlignmentMetrics> current_results;
  std::vector<massage_motion::ToolAlignmentGateConfig> trajectory_configs;
  std::vector<massage_motion::ToolAlignmentGateConfig> current_configs;

  static massage_motion::ToolAlignmentMetrics accepted()
  {
    massage_motion::ToolAlignmentMetrics result;
    result.valid = true;
    result.accepted = true;
    result.message = "aligned";
    result.sample_count = 1U;
    result.minimum_signed_alignment = 1.0;
    return result;
  }

  massage_motion::ToolAlignmentMetrics validate_trajectory(
    const moveit_msgs::msg::RobotTrajectory &,
    const massage_motion::ToolAlignmentGateConfig & config) override
  {
    trajectory_configs.push_back(config);
    if (trajectory_results.empty()) return accepted();
    auto result = trajectory_results.front();
    trajectory_results.pop_front();
    return result;
  }

  massage_motion::ToolAlignmentMetrics validate_current(
    const std::string &,
    const massage_motion::ToolAlignmentGateConfig & config) override
  {
    current_configs.push_back(config);
    if (current_results.empty()) return accepted();
    auto result = current_results.front();
    current_results.pop_front();
    return result;
  }
};

class FakeReturnSafetyValidator final :
  public massage_task::IReturnTrajectorySafetyValidator
{
public:
  massage_task::ReturnTrajectorySafetyResult result{
    true, true, "safe", 0.5, 0.5};
  std::vector<massage_task::ReturnTrajectorySafetyConfig> configs;
  int calls{0};

  massage_task::ReturnTrajectorySafetyResult validate(
    const moveit_msgs::msg::RobotTrajectory &,
    const massage_task::ReturnTrajectorySafetyConfig & config) override
  {
    ++calls;
    configs.push_back(config);
    return result;
  }
};

class FakeExecutor final : public massage_motion::ITrajectoryExecutor
{
public:
  std::deque<massage_motion::ExecutionResult> results;
  massage_motion::ExecutionResponsibility responsibility{massage_motion::ExecutionResponsibility::None};
  massage_motion::ExecutionResponsibility execution_responsibility() const override {return responsibility;}
  int execute_calls{0};
  int cancel_calls{0};
  std::function<std::optional<massage_motion::ExecutionResult>(const massage_motion::ExecutionRequest &)> intercept;

  massage_motion::ExecutionResult execute(
    const massage_motion::ExecutionRequest & request) override
  {
    ++execute_calls;
    if (intercept) {
      auto intercepted = intercept(request);
      if (intercepted) {responsibility = intercepted->responsibility; return *intercepted;}
    }
    if (!results.empty())
    {
      auto result = results.front();
      results.pop_front();
      responsibility = result.responsibility;
      return result;
    }
    massage_motion::ExecutionResult result;
    result.success = true;
    result.status = massage_motion::ExecutionStatus::kSucceeded;
    result.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
    responsibility = result.responsibility;
    return result;
  }

  massage_motion::CancelRequestResult request_cancel() override
  {
    ++cancel_calls;
    return {massage_motion::CancelPropagation::Requested, massage_motion::ExecutionError::kNone, 0, "fake cancel requested"};
  }

  massage_motion::ExecutionStatus status() const override
  {
    return massage_motion::ExecutionStatus::kIdle;
  }
};

class FakeCompliance final : public massage_motion::IComplianceController
{
public:
  massage_motion::ComplianceCapabilities supported{true, true};
  massage_motion::ComplianceResult start_result{
    true, massage_motion::ComplianceError::kNone, 0, "started",
    massage_motion::ComplianceStatus::kActive};
  massage_motion::ComplianceResult stop_result{
    true, massage_motion::ComplianceError::kNone, 0, "stopped",
    massage_motion::ComplianceStatus::kStopped};
  std::atomic<massage_motion::ComplianceStatus> current{
    massage_motion::ComplianceStatus::kIdle};
  double normal_force{1.0};
  int start_calls{0};
  int stop_calls{0};
  int update_calls{0};
  int reset_calls{0};

  massage_motion::ComplianceCapabilities capabilities() const override
  {
    return supported;
  }

  massage_motion::ComplianceOperationResult start(
    const massage_motion::ComplianceRequest &) override
  {
    ++start_calls;
    current.store(start_result.status);
    return local_operation("START", start_result);
  }

  massage_motion::ComplianceOperationResult stop() override
  {
    ++stop_calls;
    current.store(stop_result.status);
    return local_operation("STOP", stop_result);
  }

  bool update_reference(const massage_motion::ComplianceReference & reference) override
  {return update_reference_with_result(reference).result.success;}

  massage_motion::ComplianceOperationResult update_reference_with_result(
    const massage_motion::ComplianceReference &) override
  {
    ++update_calls;
    return local_operation("REFERENCE", {true});
  }

  massage_motion::ComplianceFeedback feedback() const override
  {
    massage_motion::ComplianceFeedback feedback;
    feedback.status = current.load();
    feedback.stale = false;
    feedback.wrench[2] = normal_force;
    feedback.joint_names = {
      "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
    feedback.joint_positions = std::vector<double>(6, 0.0);
    return feedback;
  }

  bool reset() override {return reset_with_result().result.success;}

  massage_motion::ComplianceOperationResult reset_with_result() override
  {
    ++reset_calls;
    current.store(massage_motion::ComplianceStatus::kIdle);
    return local_operation("RESET", {true});
  }

  massage_motion::ComplianceStatus status() const override
  {
    return current.load();
  }

private:
  static massage_motion::ComplianceOperationResult local_operation(
    const char * operation, massage_motion::ComplianceResult result)
  {
    massage_motion::ComplianceOperationResult value;
    value.result = std::move(result);
    value.evidence = {operation, massage_motion::CommandDelivery::kNotSent,
      massage_motion::CommandOutcome::kNotAttempted,
      "fixture-local simulation; no transport command or feedback capture", false, {}};
    // This fake did not capture feedback during the operation. Its independent
    // feedback() behavior remains available to the original task consumers.
    return value;
  }
};

class FakeFtManager final : public massage_task::IForceTorqueManager
{
public:
  massage_task::ForceTorqueResult result{true, "zeroed", 0.01};
  int calls{0};

  massage_task::ForceTorqueResult zero_and_validate() override
  {
    ++calls;
    return result;
  }
};

class FakeSceneManager final : public massage_task::IContactSceneManager
{
public:
  bool prepare_result{true};
  bool allow_result{true};
  bool restore_result{true};
  int prepare_calls{0};
  int allow_calls{0};
  int restore_calls{0};

  bool prepare() override
  {
    ++prepare_calls;
    return prepare_result;
  }

  bool allow_tool_contact(bool) override
  {
    ++allow_calls;
    return allow_result;
  }

  bool restore() override
  {
    ++restore_calls;
    return restore_result;
  }
};

massage_task::MassageTaskRequest valid_request(
  massage_motion::TechniquePathType type)
{
  massage_task::MassageTaskRequest request;
  request.task_id = "massage_test";
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.technique = type;
  request.standby_target = massage_motion::JointTarget{
    std::vector<double>(6, 0.0)};
  request.contact_pose.header.frame_id = "world";
  request.contact_pose.pose.position.z = 0.3;
  request.contact_pose.pose.orientation.w = 1.0;
  request.surface_normal.z = 1.0;
  request.surface_tangent.y = 1.0;
  request.execute = true;






  request.push.direction_y = 1.0;
  request.push.length = 0.05;
  request.push.speed = 0.01;
  request.push.sample_period = 0.1;
  request.push.maximum_speed = 0.02;
  request.press.stroke = 0.004;
  request.press.cycle_duration = 1.0;
  request.press.cycles = 1U;
  request.press.sample_period = 0.1;
  request.press.maximum_speed = 0.02;
  request.knead.radius = 0.01;
  request.knead.cycle_duration = 4.0;
  request.knead.cycles = 1U;
  request.knead.sample_period = 0.1;
  request.knead.maximum_speed = 0.02;
  return request;
}

struct Fixture
{
  std::shared_ptr<FakeMotionPlanner> motion{
    std::make_shared<FakeMotionPlanner>()};
  std::shared_ptr<FakeTechniquePlanner> technique{
    std::make_shared<FakeTechniquePlanner>()};
  std::shared_ptr<FakeAlignmentValidator> alignment{
    std::make_shared<FakeAlignmentValidator>()};
  std::shared_ptr<FakeReturnSafetyValidator> return_safety{
    std::make_shared<FakeReturnSafetyValidator>()};
  std::shared_ptr<FakeExecutor> executor{std::make_shared<FakeExecutor>()};
  std::shared_ptr<FakeCompliance> compliance{
    std::make_shared<FakeCompliance>()};
  std::shared_ptr<FakeFtManager> ft{std::make_shared<FakeFtManager>()};
  std::shared_ptr<FakeSceneManager> scene{
    std::make_shared<FakeSceneManager>()};

  massage_task::MassageTaskStateMachine machine(
    std::shared_ptr<massage_task::IContactMotionExecutor> contact = nullptr)
  {
    return massage_task::MassageTaskStateMachine(
      motion, technique, alignment, return_safety, executor, compliance, ft, scene,
      contact);
  }
};

}  // 匿名命名空间

TEST(MassageTaskStateMachineTest, CancelDuringPlanningNeverSubmitsAndResetWaitsForRun)
{
  Fixture fixture;
  auto machine = fixture.machine();
  std::promise<void> entered, release;
  auto ready = entered.get_future();
  auto proceed = release.get_future().share();
  fixture.motion->on_plan = [&] {entered.set_value(); proceed.wait();};
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  auto future = std::async(std::launch::async, [&] {return machine.run(request);});
  const bool planning = ready.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  if (planning) {
    EXPECT_TRUE(machine.cancel());
    EXPECT_TRUE(machine.cancel());
    EXPECT_FALSE(machine.reset());
  }
  release.set_value();
  const auto result = future.get();
  ASSERT_TRUE(planning);
  EXPECT_EQ(result.primary_error, massage_task::MassageTaskError::kCanceled);
  EXPECT_EQ(fixture.executor->execute_calls, 0);
  EXPECT_TRUE(result.recovery_succeeded);
  EXPECT_TRUE(machine.reset());
  fixture.motion->on_plan = {};
  EXPECT_TRUE(machine.run(request).success);
}

TEST(MassageTaskStateMachineTest, CancelDuringFreeSpaceExecutionDoesNotReturnToStandby)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  request.direct_joint_transfer = true;
  int calls = 0;
  fixture.executor->intercept = [&](const massage_motion::ExecutionRequest & execution)
    -> std::optional<massage_motion::ExecutionResult> {
    EXPECT_TRUE(execution.cancellation);
    if (++calls == 3) {
      EXPECT_TRUE(machine.cancel());
      return massage_motion::ExecutionResult{false, massage_motion::ExecutionError::kCanceled,
        0, "stopped", massage_motion::ExecutionStatus::kCanceled,
        {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed}};
    }
    return std::nullopt;
  };
  const auto result = machine.run(request);
  EXPECT_EQ(result.final_state, massage_task::MassageTaskState::kCanceled);
  EXPECT_EQ(calls, 3);
  EXPECT_TRUE(result.recovery_succeeded);
  EXPECT_TRUE(machine.reset());
}

TEST(MassageTaskStateMachineTest, UnknownStopBlocksRecoveryResetAndNextRun)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  fixture.executor->intercept = [](const massage_motion::ExecutionRequest &)
    -> std::optional<massage_motion::ExecutionResult> {
    return massage_motion::ExecutionResult{false, massage_motion::ExecutionError::kTimeout,
      0, "stop unknown", massage_motion::ExecutionStatus::kTimedOut,
      {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Unconfirmed},
      massage_motion::ExecutionResponsibility::Pending};
  };
  const auto result = machine.run(request);
  EXPECT_EQ(fixture.executor->execute_calls, 1);
  EXPECT_FALSE(result.recovery_succeeded);
  EXPECT_EQ(result.error, massage_task::MassageTaskError::kRecoveryFailed);
  EXPECT_FALSE(machine.reset());
  EXPECT_EQ(machine.run(request).error, massage_task::MassageTaskError::kBusy);
}

TEST(MassageTaskStateMachineTest, InvalidRequestWithoutSideEffectsCanReset)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPress);
  request.task_id.clear();
  EXPECT_FALSE(machine.run(request).success);
  EXPECT_EQ(fixture.executor->execute_calls, 0);
  EXPECT_TRUE(machine.reset());
}

TEST(MassageTaskStateMachineTest, ExecutesRequiredStateOrder)
{
  Fixture fixture;
  auto machine = fixture.machine();
  const auto result = machine.run(valid_request(
    massage_motion::TechniquePathType::kPush));

  EXPECT_TRUE(result.success);
  EXPECT_FALSE(result.contact_detected);
  EXPECT_FALSE(result.target_force_reached);
  EXPECT_TRUE(result.recovery_succeeded);
  const std::vector<massage_task::MassageTaskState> expected{
    massage_task::MassageTaskState::kReady,
    massage_task::MassageTaskState::kMoveStandby,
    massage_task::MassageTaskState::kMoveWorkReady,
    massage_task::MassageTaskState::kVerifyToolAlignment,
    massage_task::MassageTaskState::kMovePreContact,
    massage_task::MassageTaskState::kMoveTechniqueStart,
    massage_task::MassageTaskState::kExecuteTechnique,
    massage_task::MassageTaskState::kRetreat,
    massage_task::MassageTaskState::kReturnOverhead,
    massage_task::MassageTaskState::kMoveSafeReturnExit,
    massage_task::MassageTaskState::kComplete};
  EXPECT_EQ(result.state_trace, expected);
}

TEST(MassageTaskStateMachineTest, EstablishesDownwardPoseBeforeLinearApproach)
{
  Fixture fixture;
  auto machine = fixture.machine();
  const auto result = machine.run(valid_request(
    massage_motion::TechniquePathType::kPush));

  ASSERT_TRUE(result.success) << result.message;
  ASSERT_GE(fixture.motion->requests.size(), 5U);
  EXPECT_EQ(fixture.motion->requests[0].motion_type, massage_motion::MotionType::kPtp);
  EXPECT_EQ(fixture.motion->requests[1].motion_type, massage_motion::MotionType::kPtp);
  EXPECT_EQ(fixture.motion->requests[2].motion_type, massage_motion::MotionType::kLin);
  const auto & ready = std::get<massage_motion::PoseTarget>(
    fixture.motion->requests[1].target).pose.pose;
  const auto & precontact = std::get<massage_motion::PoseTarget>(
    fixture.motion->requests[2].target).pose.pose;
  EXPECT_NEAR(ready.position.z - precontact.position.z, 0.05, 1.0e-12);
  EXPECT_DOUBLE_EQ(ready.orientation.x, precontact.orientation.x);
  EXPECT_DOUBLE_EQ(ready.orientation.y, precontact.orientation.y);
  EXPECT_DOUBLE_EQ(ready.orientation.z, precontact.orientation.z);
  EXPECT_DOUBLE_EQ(ready.orientation.w, precontact.orientation.w);
  ASSERT_FALSE(fixture.alignment->trajectory_configs.empty());
  EXPECT_FALSE(fixture.alignment->trajectory_configs.front().inspect_all_samples);
  ASSERT_FALSE(fixture.alignment->current_configs.empty());
  EXPECT_NEAR(
    fixture.alignment->current_configs.front().desired_tool_z_world[2],
    -1.0, 1.0e-12);
}

TEST(MassageTaskStateMachineTest, RejectsCurrentToolMisalignmentBeforePrecontact)
{
  Fixture fixture;
  auto rejected = FakeAlignmentValidator::accepted();
  rejected.accepted = false;
  rejected.message = "points upward";
  fixture.alignment->current_results.push_back(rejected);
  auto machine = fixture.machine();

  const auto result = machine.run(valid_request(
    massage_motion::TechniquePathType::kPush));

  EXPECT_FALSE(result.success);
  EXPECT_EQ(
    result.primary_error,
    massage_task::MassageTaskError::kToolAlignmentFailed);
  EXPECT_EQ(fixture.ft->calls, 0);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  ASSERT_GE(fixture.motion->requests.size(), 2U);
  EXPECT_EQ(fixture.motion->requests[1].request_id, "massage_test_work_ready");
}

TEST(MassageTaskStateMachineTest, DispatchesAllTechniqueGenerators)
{
  for (const auto type : {
      massage_motion::TechniquePathType::kPush,
      massage_motion::TechniquePathType::kPress,
      massage_motion::TechniquePathType::kKnead})
  {
    Fixture fixture;
    auto machine = fixture.machine();
    const auto result = machine.run(valid_request(type));
    ASSERT_TRUE(result.success) << static_cast<int>(type);
    ASSERT_EQ(fixture.technique->paths.size(), 1U);
    EXPECT_EQ(fixture.technique->paths.front().type, type);
    EXPECT_FALSE(fixture.technique->paths.front().points.empty());
  }
}

TEST(MassageTaskStateMachineTest, PushRepeatsThreeTimesViaPrecontact)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.push_repetitions = 3U;
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_repetitions, 3U);
  EXPECT_EQ(result.completed_technique_cycles, 3U);
  EXPECT_EQ(fixture.technique->paths.size(), 3U);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  EXPECT_EQ(fixture.compliance->stop_calls, 0);
  EXPECT_EQ(
    std::count(
      result.state_trace.begin(), result.state_trace.end(),
      massage_task::MassageTaskState::kExecuteTechnique),
    3);
  EXPECT_EQ(
    std::count(
      result.state_trace.begin(), result.state_trace.end(),
      massage_task::MassageTaskState::kInterCycleRetreat),
    2);
  EXPECT_EQ(
    std::count(
      result.state_trace.begin(), result.state_trace.end(),
      massage_task::MassageTaskState::kInterCycleReturn),
    2);

  std::size_t return_requests = 0U;
  for (const auto & motion : fixture.motion->requests)
  {
    if (motion.request_id.find("inter_cycle_return") != std::string::npos)
    {
      ++return_requests;
      const auto & pose = std::get<massage_motion::PoseTarget>(motion.target).pose;
      EXPECT_NEAR(pose.pose.position.x, request.contact_pose.pose.position.x, 1.0e-12);
      EXPECT_NEAR(pose.pose.position.y, request.contact_pose.pose.position.y, 1.0e-12);
      EXPECT_NEAR(
        pose.pose.position.z,
        request.contact_pose.pose.position.z + request.precontact_distance,
        1.0e-12);
    }
  }
  EXPECT_EQ(return_requests, 2U);
}



TEST(MassageTaskStateMachineTest, RejectsUnsafeReturnBeforeStandbyExecution)
{
  Fixture fixture;
  fixture.return_safety->result = {
    true, false, "below patient surface", 0.29, 0.1};
  auto machine = fixture.machine();
  const auto result = machine.run(valid_request(
    massage_motion::TechniquePathType::kPush));

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_task::MassageTaskError::kRecoveryFailed);
  EXPECT_EQ(result.primary_error, massage_task::MassageTaskError::kExecutionFailed);
  EXPECT_EQ(fixture.return_safety->calls, 1);
  EXPECT_EQ(fixture.executor->execute_calls, 8);
  ASSERT_EQ(fixture.return_safety->configs.size(), 1U);
  EXPECT_NEAR(fixture.return_safety->configs.front().minimum_tool_z, 0.0, 1.0e-12);
  EXPECT_NEAR(
    fixture.return_safety->configs.front().minimum_surface_clearance,
    0.005, 1.0e-12);
}

TEST(MassageTaskStateMachineTest, RealExecutionRequiresConfirmationBeforeAnyAction)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_environment = "real";
  request.parameters_confirmed = false;

  const auto result = machine.run(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_task::MassageTaskError::kAuthorizationRequired);
  EXPECT_TRUE(fixture.motion->requests.empty());
  EXPECT_TRUE(fixture.technique->paths.empty());
  EXPECT_EQ(fixture.executor->execute_calls, 0);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  EXPECT_EQ(fixture.ft->calls, 0);
  EXPECT_EQ(fixture.scene->prepare_calls, 0);
}



TEST(MassageTaskStateMachineTest, FreeSpaceUsesOnlyNormalTrajectoryExecution)
{
  for (const auto type : {
      massage_motion::TechniquePathType::kPush,
      massage_motion::TechniquePathType::kPress,
      massage_motion::TechniquePathType::kKnead})
  {
    Fixture fixture;
    auto request = valid_request(type);
    request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    auto machine = fixture.machine();

    const auto result = machine.run(request);

    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(fixture.ft->calls, 0);
    EXPECT_EQ(fixture.scene->prepare_calls, 0);
    EXPECT_EQ(fixture.scene->allow_calls, 0);
    EXPECT_EQ(fixture.scene->restore_calls, 0);
    EXPECT_EQ(fixture.compliance->start_calls, 0);
    EXPECT_EQ(fixture.compliance->stop_calls, 0);
    EXPECT_EQ(fixture.compliance->update_calls, 0);
    ASSERT_EQ(fixture.technique->paths.size(), 1U);
    ASSERT_EQ(fixture.technique->align_to_current_tcp.size(), 1U);
    EXPECT_TRUE(fixture.technique->align_to_current_tcp.front());
    EXPECT_GT(fixture.executor->execute_calls, 0);
  }
}

TEST(MassageTaskStateMachineTest, RealTechniqueTimeoutCoversNominalCartesianDuration)
{
  for (const auto type : {
      massage_motion::TechniquePathType::kPush,
      massage_motion::TechniquePathType::kPress,
      massage_motion::TechniquePathType::kKnead})
  {
    Fixture fixture;
    fixture.technique->result = plan_result(1.244);
    auto request = valid_request(type);
    request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    request.execution_environment = "real";
    request.parameters_confirmed = true;
    request.direct_joint_transfer = true;
    request.execution_timing.margin = 15.0;
    request.push.length = 0.08;
    request.push.speed = 0.005;
    request.push.maximum_speed = 0.01;
    double technique_timeout = 0.0;
    fixture.executor->intercept = [&](const massage_motion::ExecutionRequest & execution)
      -> std::optional<massage_motion::ExecutionResult> {
      if (execution.request_id.find("execute_technique_") != std::string::npos)
        technique_timeout = execution.timeout;
      return std::nullopt;
    };
    auto machine = fixture.machine();
    const auto result = machine.run(request);
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_GT(technique_timeout, 0.0);
    EXPECT_GE(technique_timeout, result.path_result.path.duration + 15.0);
    if (type == massage_motion::TechniquePathType::kPush)
    {
      EXPECT_NEAR(technique_timeout, 31.0, 1.0e-6);
    }
  }
}

TEST(MassageTaskStateMachineTest, SimulationPushRefreshKeepsTechniqueTiming)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  request.direct_joint_transfer = true;
  request.return_to_standby = false;
  fixture.technique->result = plan_result(2.0);
  massage_motion::PlannedMotionSegment segment;
  segment.request_id = "technique_push";
  segment.motion_type = massage_motion::MotionType::kLin;
  segment.target = massage_motion::PoseTarget{request.contact_pose};
  segment.trajectory = plan_result(2.0).trajectory;
  segment.planner_id = "LIN";
  fixture.technique->result.execution_segments.push_back(segment);
  double sent_duration = 0.0;
  fixture.executor->intercept = [&](const massage_motion::ExecutionRequest & execution)
    -> std::optional<massage_motion::ExecutionResult> {
      if (execution.request_id.find("execute_technique_") != std::string::npos)
      {
        EXPECT_DOUBLE_EQ(execution.maximum_cartesian_speed_m_s, 0.5);
        EXPECT_DOUBLE_EQ(execution.maximum_cartesian_acceleration_m_s2, 0.5);
        const auto & end = execution.robot_trajectory.joint_trajectory.points.back().time_from_start;
        sent_duration = static_cast<double>(end.sec) +
          static_cast<double>(end.nanosec) * 1.0e-9;
      }
      return std::nullopt;
    };
  auto machine = fixture.machine();
  const auto result = machine.run(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(fixture.technique->paths.size(), 2U);
  EXPECT_NEAR(sent_duration, 2.0, 1.0e-9);
  for (const auto & motion : fixture.motion->requests)
    EXPECT_EQ(motion.motion_type, massage_motion::MotionType::kPtp);
}

TEST(MassageTaskStateMachineTest, FreeSpacePushPreservesThreeRepetitions)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  request.push_repetitions = 3U;
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_repetitions, 3U);
  EXPECT_EQ(result.completed_technique_cycles, 3U);
  EXPECT_EQ(fixture.technique->paths.size(), 3U);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  EXPECT_EQ(
    std::count(
      result.state_trace.begin(), result.state_trace.end(),
      massage_task::MassageTaskState::kMoveTechniqueStart),
    3);
}

TEST(MassageTaskStateMachineTest, FreeSpacePressAndKneadPreserveThreeCycles)
{
  for (const auto type : {
      massage_motion::TechniquePathType::kPress,
      massage_motion::TechniquePathType::kKnead})
  {
    Fixture fixture;
    auto request = valid_request(type);
    request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    request.press.cycles = 3U;
    request.knead.cycles = 3U;
    auto machine = fixture.machine();

    const auto result = machine.run(request);

    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.completed_repetitions, 1U);
    EXPECT_EQ(result.completed_technique_cycles, 3U);
    EXPECT_EQ(fixture.technique->paths.size(), 1U);
    EXPECT_EQ(fixture.compliance->start_calls, 0);
  }
}

TEST(MassageTaskStateMachineTest, FreeSpaceTechniqueFailureRunsSafeReturn)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  for (int index = 0; index < 4; ++index)
  {
    massage_motion::ExecutionResult success;
    success.success = true;
    success.status = massage_motion::ExecutionStatus::kSucceeded;
    success.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
    fixture.executor->results.push_back(success);
  }
  massage_motion::ExecutionResult failed;
  failed.status = massage_motion::ExecutionStatus::kFailed;
    failed.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
  failed.message = "technique controller failed";
  fixture.executor->results.push_back(failed);
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.primary_error, massage_task::MassageTaskError::kExecutionFailed);
  EXPECT_TRUE(result.recovery_attempted);
  EXPECT_TRUE(result.recovery_succeeded);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  EXPECT_EQ(fixture.ft->calls, 0);
  EXPECT_GT(fixture.executor->execute_calls, 5);
}

TEST(MassageTaskStateMachineTest, FreeSpaceExecutionFailureStillUsesSafeReturn)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  for (int index = 0; index < 4; ++index)
  {
    massage_motion::ExecutionResult success;
    success.success = true;
    success.status = massage_motion::ExecutionStatus::kSucceeded;
    success.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
    fixture.executor->results.push_back(success);
  }
  massage_motion::ExecutionResult failure;
  failure.status = massage_motion::ExecutionStatus::kFailed;
  failure.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
  failure.message = "technique execution failed";
  fixture.executor->results.push_back(failure);
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.primary_error, massage_task::MassageTaskError::kExecutionFailed);
  EXPECT_TRUE(result.recovery_attempted);
  EXPECT_TRUE(result.recovery_succeeded);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  EXPECT_GT(fixture.return_safety->calls, 0);
  EXPECT_GT(fixture.executor->execute_calls, 5);
}

TEST(MassageTaskStateMachineTest, PlanOnlyChainsRouteWithoutRuntimeDependencies)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kKnead);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.execution_environment = "real";
  request.execute = false;
  request.parameters_confirmed = false;
  massage_task::MassageTaskStateMachine machine(
    fixture.motion, fixture.technique, fixture.alignment,
    fixture.return_safety, nullptr, nullptr, nullptr, nullptr);

  const auto result = machine.run(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(fixture.executor->execute_calls, 0);
  EXPECT_EQ(fixture.ft->calls, 0);
  EXPECT_EQ(fixture.scene->prepare_calls, 0);
  EXPECT_EQ(fixture.compliance->start_calls, 0);
  ASSERT_EQ(fixture.technique->align_to_current_tcp.size(), 1U);
  EXPECT_FALSE(fixture.technique->align_to_current_tcp.front());
  ASSERT_GT(fixture.motion->requests.size(), 1U);
  EXPECT_FALSE(fixture.motion->requests.front().start_state.has_value());
  for (std::size_t index = 1U; index < fixture.motion->requests.size(); ++index)
  {
    EXPECT_TRUE(fixture.motion->requests[index].start_state.has_value());
  }
}

TEST(MassageTaskStateMachineTest, WholeTaskPlanAcceptsPreviousTerminalAndKeepsCache)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.direct_joint_transfer = true;
  request.skip_initial_standby = true;
  request.return_to_standby = false;
  request.execute = false;
  request.plan_cache = std::make_shared<massage_task::TaskPlanCache>();
  moveit_msgs::msg::RobotState previous;
  previous.joint_state.name = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
  previous.joint_state.position = std::vector<double>(6, 0.25);
  request.initial_planning_start = previous;
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  ASSERT_TRUE(result.success) << result.message;
  ASSERT_FALSE(fixture.motion->requests.empty());
  ASSERT_TRUE(fixture.motion->requests.front().start_state);
  EXPECT_EQ(fixture.motion->requests.front().start_state->joint_state.position,
    previous.joint_state.position);
  ASSERT_TRUE(result.planned_terminal_state);
  EXPECT_EQ(result.planned_terminal_state->joint_state.position,
    std::vector<double>(6, 0.0));
  EXPECT_FALSE(request.plan_cache->motions.empty());
  EXPECT_EQ(request.plan_cache->techniques.size(), 1U);
  EXPECT_EQ(fixture.executor->execute_calls, 0);
}

TEST(MassageTaskStateMachineTest, WholeTaskDispatcherChainsPredictedTerminalAcrossSegments)
{
  Fixture fixture;
  fixture.technique->result.trajectory.joint_trajectory.points.back().positions =
    std::vector<double>(6, 0.7);
  auto machine = std::make_shared<massage_task::MassageTaskStateMachine>(
    fixture.motion, fixture.technique, fixture.alignment,
    fixture.return_safety, fixture.executor, fixture.compliance,
    fixture.ft, fixture.scene);
  massage_task::TechniqueTaskDispatcherConfig config;
  config.base_request = valid_request(massage_motion::TechniquePathType::kPush);
  massage_task::TechniqueTaskDispatcher dispatcher(machine, config);
  massage_task::TechniqueTaskRequest task;
  task.task_id = "whole_task_chain";
  task.revision = 3U;
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  task.execute = true;
  for (const auto & id : {"first", "second"})
  {
    massage_task::TechniqueSegment segment;
    segment.segment_id = id;
    segment.technique = massage_motion::TechniquePathType::kPush;
    segment.work_point.target_id = id;
    segment.work_point.frame_id = "world";
    segment.work_point.position.z = 0.3;
    segment.direction.profile = "world_z_y";
    segment.direction.surface_normal.z = 1.0;
    segment.direction.tangent_direction.y = 1.0;
    segment.parameters = config.base_request.push;
    if (segment.segment_id == "first") segment.push_cycles = 3U;
    task.segments.push_back(segment);
  }

  const auto prepared = dispatcher.plan_remaining(task, 0U, 0U,
    []() {return false;});

  ASSERT_TRUE(prepared.accepted) << prepared.message;
  ASSERT_EQ(prepared.segments.size(), 2U);
  EXPECT_EQ(prepared.segments.at({0U, 0U})->revision, 3U);
  EXPECT_FALSE(prepared.segments.at({0U, 0U})->motions.empty());
  EXPECT_EQ(prepared.segments.at({0U, 0U})->techniques.size(), 3U);
  EXPECT_EQ(prepared.segments.at({0U, 0U})->motions.size(), 4U);
  const auto second_start = std::find_if(
    fixture.motion->requests.begin(), fixture.motion->requests.end(),
    [](const auto & motion) {
      return motion.request_id.find("/segment/second/repeat/1_technique_start_1") !=
        std::string::npos;
    });
  ASSERT_NE(second_start, fixture.motion->requests.end());
  ASSERT_TRUE(second_start->start_state);
  EXPECT_EQ(second_start->start_state->joint_state.position,
    std::vector<double>(6, 0.7));
  EXPECT_EQ(fixture.executor->execute_calls, 0);
}

TEST(MassageTaskStateMachineTest, ExpiredWholeTaskPlanNeverSubmitsMotion)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.execute = false;
  request.planning_deadline = std::chrono::steady_clock::now() -
    std::chrono::milliseconds(1);
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("期限"), std::string::npos);
  EXPECT_TRUE(fixture.motion->requests.empty());
  EXPECT_EQ(fixture.executor->execute_calls, 0);
}

TEST(MassageTaskStateMachineTest, RealFreeSpaceStillRequiresConfirmation)
{
  Fixture fixture;
  auto request = valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  request.execution_environment = "real";
  request.parameters_confirmed = false;
  auto machine = fixture.machine();

  const auto result = machine.run(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_task::MassageTaskError::kAuthorizationRequired);
  EXPECT_TRUE(fixture.motion->requests.empty());
  EXPECT_EQ(fixture.executor->execute_calls, 0);
}







TEST(MassageTaskStateMachineTest, ReportsPlanningAndExecutionFailures)
{
  {
    Fixture fixture;
    massage_motion::PlanResult failed;
    failed.message = "no plan";
    fixture.motion->results.push_back(failed);
    auto machine = fixture.machine();
    const auto result = machine.run(valid_request(
      massage_motion::TechniquePathType::kPush));
    EXPECT_EQ(result.primary_error, massage_task::MassageTaskError::kPlanningFailed);
    EXPECT_EQ(fixture.executor->execute_calls, 0);
  }
  {
    Fixture fixture;
    massage_motion::ExecutionResult failed;
    failed.status = massage_motion::ExecutionStatus::kFailed;
    failed.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
    failed.message = "controller failed";
    fixture.executor->results.push_back(failed);
    auto machine = fixture.machine();
    const auto result = machine.run(valid_request(
      massage_motion::TechniquePathType::kPush));
    EXPECT_EQ(result.primary_error, massage_task::MassageTaskError::kExecutionFailed);
  }
}







TEST(MassageTaskStateMachineTest, BareFlangeReturnUsesRequestedToolLink)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.tool_link = "Link_06";
  const auto result = machine.run(request);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_FALSE(fixture.return_safety->configs.empty());
  for (const auto & config : fixture.return_safety->configs)
  {
    EXPECT_EQ(config.tool_link, "Link_06");
  }
}





namespace {
std::shared_ptr<massage_task::TaskPlanCache> reusable_cache() {
  auto cache=std::make_shared<massage_task::TaskPlanCache>();
  cache->check=[](const moveit_msgs::msg::RobotTrajectory &) {
    return massage_task::PlanReuseCheck{massage_task::ReuseDecision::kReuse,"test start match"};
  };
  return cache;
}
void add_semantic_segments(Fixture & fixture) {
  for(int i=0;i<20;++i) {
    massage_motion::PlannedMotionSegment segment;
    segment.request_id="technique_segment_"+std::to_string(i+1);
    segment.motion_type=massage_motion::MotionType::kLin;
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id="world";pose.pose.orientation.w=1.;
    pose.pose.position.z=(i%2==0)?0.296:0.3;
    segment.target=massage_motion::PoseTarget{pose};
    segment.trajectory=plan_result(1.).trajectory;
    segment.planner_id="LIN";
    segment.desired_cartesian_speed_m_s=0.008;
    fixture.technique->result.execution_segments.push_back(segment);
  }
}
void preflight_cached(Fixture & fixture, massage_task::MassageTaskStateMachine & machine,
  const massage_task::MassageTaskRequest & request) {
  auto preflight=request;
  preflight.task_id+="_preflight";
  preflight.execution_mode=massage_task::MassageExecutionMode::kPlanOnly;
  preflight.execute=false;
  ASSERT_TRUE(machine.run(preflight).success);
  EXPECT_EQ(fixture.executor->execute_calls,0);
  ASSERT_TRUE(machine.reset());
}
}
TEST(MassageTaskStateMachineTest, PreflightPlansAreReusedForRouteAndTwentyLinSegments) {
  Fixture f;add_semantic_segments(f);
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.press.cycles=10;
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  const auto motion_calls=f.motion->requests.size();
  const auto technique_calls=f.technique->paths.size();
  size_t lin_calls=0;
  f.executor->intercept=[&](const massage_motion::ExecutionRequest & e)
    ->std::optional<massage_motion::ExecutionResult> {
    if(e.request_id.find("_segment_")!=std::string::npos) {
      ++lin_calls;EXPECT_DOUBLE_EQ(e.desired_cartesian_speed_m_s,0.008);
      EXPECT_EQ(e.motion_type,massage_motion::MotionType::kLin);
      EXPECT_DOUBLE_EQ(e.maximum_cartesian_speed_m_s,0.05);
      EXPECT_DOUBLE_EQ(e.maximum_cartesian_acceleration_m_s2,0.2);
    }
    return std::nullopt;
  };
  const auto result=machine.run(request);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.completed_technique_cycles,10U);
  EXPECT_EQ(f.motion->requests.size(),motion_calls);
  EXPECT_EQ(f.technique->paths.size(),technique_calls);
  EXPECT_EQ(lin_calls,20U);
}
TEST(MassageTaskStateMachineTest, CacheStartDeviationReplansOnlyAffectedMotion) {
  Fixture f;add_semantic_segments(f);
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  const auto before=f.motion->requests.size();
  size_t checks=0;
  request.plan_cache->check=[&](const moveit_msgs::msg::RobotTrajectory &) {
    return massage_task::PlanReuseCheck{++checks==1?massage_task::ReuseDecision::kReplan:
      massage_task::ReuseDecision::kReuse,"test deviation"};
  };
  ASSERT_TRUE(machine.run(request).success);
  EXPECT_EQ(f.motion->requests.size(),before+1);
}
TEST(MassageTaskStateMachineTest, StaleFeedbackRejectsCacheWithoutMotionOrReplanning) {
  Fixture f;
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  auto before=f.motion->requests.size();
  request.plan_cache->check=[](const moveit_msgs::msg::RobotTrajectory &) {
    return massage_task::PlanReuseCheck{massage_task::ReuseDecision::kReject,"stale feedback"};
  };
  EXPECT_FALSE(machine.run(request).success);
  EXPECT_EQ(f.executor->execute_calls,0);
  EXPECT_EQ(f.motion->requests.size(),before);
}
TEST(MassageTaskStateMachineTest, SegmentStartRaceReplansOnceWithoutRepeatingCompletedSegments) {
  Fixture f;add_semantic_segments(f);
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  auto before=f.motion->requests.size();size_t segment_calls=0;
  f.executor->intercept=[&](const massage_motion::ExecutionRequest & e)
    ->std::optional<massage_motion::ExecutionResult> {
    if(e.request_id.find("_segment_")!=std::string::npos && ++segment_calls==1) {
      massage_motion::ExecutionResult rejected;
      rejected.error=massage_motion::ExecutionError::kRejected;
      rejected.backend_error_code =
        moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
      rejected.message="MoveIt trajectory failed or stop unconfirmed";
      return rejected;
    }
    return std::nullopt;
  };
  const auto result=machine.run(request);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(f.motion->requests.size(),before+1);
  EXPECT_EQ(segment_calls,21U);
}
TEST(PlanReuseTest, GeometryAndSpeedChangesInvalidateReuseButTimestampDoesNot) {
  massage_motion::MotionRequest a;
  geometry_msgs::msg::PoseStamped pose;pose.header.frame_id="world";
  a.target=massage_motion::PoseTarget{pose};
  auto b=a;std::get<massage_motion::PoseTarget>(b.target).pose.header.stamp.sec=10;
  EXPECT_TRUE(massage_task::same_motion_geometry(a,b));
  std::get<massage_motion::PoseTarget>(b.target).pose.pose.position.z=0.01;
  EXPECT_FALSE(massage_task::same_motion_geometry(a,b));
  b=a;b.velocity_scale=0.2;
  EXPECT_FALSE(massage_task::same_motion_geometry(a,b));
}

TEST(MassageTaskStateMachineTest, TechniqueStartDeviationRegeneratesTechniqueOnce) {
  Fixture f;add_semantic_segments(f);
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  const auto before=f.technique->paths.size();
  size_t checks=0;
  // 完整手法起点检查之前，先执行四次路径运动。
  request.plan_cache->check=[&](const moveit_msgs::msg::RobotTrajectory &) {
    return massage_task::PlanReuseCheck{++checks==5?massage_task::ReuseDecision::kReplan:
      massage_task::ReuseDecision::kReuse,"test technique start deviation"};
  };
  ASSERT_TRUE(machine.run(request).success);
  EXPECT_EQ(f.technique->paths.size(),before+1);
}
TEST(MassageTaskStateMachineTest, NonStartExecutionFailureIsNotRetried) {
  Fixture f;add_semantic_segments(f);
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  size_t segment_calls=0;
  f.executor->intercept=[&](const massage_motion::ExecutionRequest & e)
    ->std::optional<massage_motion::ExecutionResult> {
    if(e.request_id.find("_segment_")!=std::string::npos) {
      ++segment_calls;
      massage_motion::ExecutionResult rejected;
      rejected.error=massage_motion::ExecutionError::kRejected;
      rejected.message="robot not ready";
      return rejected;
    }
    return std::nullopt;
  };
  EXPECT_FALSE(machine.run(request).success);
  EXPECT_EQ(segment_calls,1U);
}

TEST(MassageTaskStateMachineTest, DirectJointTransferUsesInputPoseAndReturnsWithoutLinearApproach)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
  request.direct_joint_transfer = true;
  request.contact_pose.pose.position.x = -0.42;
  request.contact_pose.pose.position.y = 0.17;
  const auto result = machine.run(request);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(fixture.motion->requests.size(), 3U);
  for (const auto & motion : fixture.motion->requests)
    EXPECT_EQ(motion.motion_type, massage_motion::MotionType::kPtp);
  const auto & start = std::get<massage_motion::PoseTarget>(fixture.motion->requests[1].target).pose.pose;
  EXPECT_DOUBLE_EQ(start.position.x, request.contact_pose.pose.position.x);
  EXPECT_DOUBLE_EQ(start.position.y, request.contact_pose.pose.position.y);
  EXPECT_EQ(fixture.motion->requests.back().request_id, "massage_test_standby");
  EXPECT_EQ(fixture.ft->calls, 0);
  EXPECT_TRUE(result.recovery_succeeded);
}

TEST(MassageTaskStateMachineTest, InterSegmentAccelerationOnlyAppliesToLaterJointStart)
{
  for (const bool later_segment : {false, true}) {
    Fixture fixture;
    auto machine = fixture.machine();
    auto request = valid_request(massage_motion::TechniquePathType::kPress);
    request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    request.direct_joint_transfer = true;
    request.skip_initial_standby = later_segment;
    request.free_space_velocity_scale = 0.8;
    request.free_space_acceleration_scale = 0.6;
    request.inter_segment_acceleration_scale = 0.4;

    const auto result = machine.run(request);
    ASSERT_TRUE(result.success) << result.message;
    ASSERT_EQ(fixture.motion->requests.size(), later_segment ? 2U : 3U);
    for (const auto & motion : fixture.motion->requests) {
      EXPECT_DOUBLE_EQ(motion.velocity_scale, 0.8);
      const bool later_start = later_segment &&
        motion.request_id == "massage_test_technique_start_1";
      EXPECT_DOUBLE_EQ(motion.acceleration_scale, later_start ? 0.4 : 0.6);
    }
  }
}

TEST(MassageTaskStateMachineTest, SinglePushStopsAtEndpointWithoutReturnOrRepetition)
{
  for (const auto mode : {massage_task::MassageExecutionMode::kPlanOnly,
    massage_task::MassageExecutionMode::kFreeSpace}) {
    Fixture fixture;
    auto machine = fixture.machine();
    auto request = valid_request(massage_motion::TechniquePathType::kPush);
    request.execution_mode = mode;
    request.direct_joint_transfer = true;
    request.return_to_standby = false;
    request.push_repetitions = 1U;
    request.push.length = 0.5;
    request.push.speed = 0.5;
    request.push.maximum_speed = 0.5;
    const auto result = machine.run(request);
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(fixture.motion->requests.size(), 2U);
    EXPECT_EQ(fixture.technique->paths.size(), 1U);
    EXPECT_EQ(result.completed_technique_cycles, 1U);
    EXPECT_TRUE(result.return_safety_results.empty());
    ASSERT_FALSE(result.path_result.path.points.empty());
    const auto & points = result.path_result.path.points;
    EXPECT_NEAR(points.back().pose.position.y - points.front().pose.position.y, 0.5, 1e-9);
  }
}

TEST(MassageTaskStateMachineTest, DirectPushRepeatsFromSameStartAndFinishesAtWork)
{
  for (const auto mode : {massage_task::MassageExecutionMode::kPlanOnly,
    massage_task::MassageExecutionMode::kFreeSpace}) {
    Fixture fixture;
    auto machine = fixture.machine();
    auto request = valid_request(massage_motion::TechniquePathType::kPush);
    request.execution_mode = mode;
    request.direct_joint_transfer = true;
    request.return_to_standby = true;
    request.push_repetitions = 3U;
    request.free_space_acceleration_scale = 0.60;
    request.inter_segment_acceleration_scale = 0.40;
    std::vector<std::size_t> reported_cycles;
    request.on_cycle_completed = [&](std::size_t completed) {
        reported_cycles.push_back(completed);
      };
    const auto result = machine.run(request);
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.completed_technique_cycles, 3U);
    EXPECT_EQ(fixture.technique->paths.size(), 3U);
    ASSERT_EQ(fixture.motion->requests.size(), 5U);
    for (const auto & motion : fixture.motion->requests)
      EXPECT_EQ(motion.motion_type, massage_motion::MotionType::kPtp);
    for (std::size_t i = 1; i <= 3; ++i) {
      const auto & motion = fixture.motion->requests[i];
      EXPECT_EQ(motion.request_id, "massage_test_technique_start_" + std::to_string(i));
      const auto & pose = std::get<massage_motion::PoseTarget>(motion.target).pose.pose;
      EXPECT_DOUBLE_EQ(pose.position.x, request.contact_pose.pose.position.x);
      EXPECT_DOUBLE_EQ(pose.position.y, request.contact_pose.pose.position.y);
      EXPECT_DOUBLE_EQ(pose.position.z, request.contact_pose.pose.position.z);
      EXPECT_DOUBLE_EQ(motion.acceleration_scale, i == 1U ? 0.60 : 0.40);
    }
    if (mode == massage_task::MassageExecutionMode::kFreeSpace) {
      EXPECT_EQ(reported_cycles, (std::vector<std::size_t>{1U, 2U, 3U}));
    } else {
      EXPECT_TRUE(reported_cycles.empty());
    }
    EXPECT_EQ(fixture.motion->requests.back().request_id, "massage_test_standby");
    EXPECT_TRUE(result.recovery_succeeded);
    if (mode == massage_task::MassageExecutionMode::kPlanOnly) {
      EXPECT_EQ(fixture.executor->execute_calls, 0);
    }
  }
}

TEST(MassageTaskStateMachineTest, LastPushDoesNotReturnToStart)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.direct_joint_transfer = true;
  request.return_to_standby = false;
  request.push_repetitions = 3U;

  const auto result = machine.run(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_technique_cycles, 3U);
  ASSERT_EQ(fixture.motion->requests.size(), 4U);
  EXPECT_EQ(fixture.motion->requests[2].request_id, "massage_test_technique_start_2");
  EXPECT_EQ(fixture.motion->requests[3].request_id, "massage_test_technique_start_3");
  EXPECT_TRUE(result.return_safety_results.empty());
  EXPECT_EQ(fixture.executor->execute_calls, 0);
}

TEST(MassageTaskStateMachineTest, DirectTransferStillBlocksFailedReturnPreflight)
{
  Fixture fixture;
  fixture.return_safety->result.accepted = false;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPress);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.direct_joint_transfer = true;
  const auto result = machine.run(request);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(fixture.executor->execute_calls, 0);
  ASSERT_EQ(fixture.return_safety->configs.size(), 1U);
  EXPECT_FALSE(fixture.return_safety->configs.front().enforce_surface_clearance);
}

TEST(MassageTaskStateMachineTest, WholeCircleStartRaceRechecksWholeTechniqueBeforeRetry) {
  Fixture f;
  massage_motion::PlannedMotionSegment segment;
  segment.request_id="technique_circle";
  segment.motion_type=massage_motion::MotionType::kCirc;
  geometry_msgs::msg::PoseStamped mid, end;
  mid.header.frame_id=end.header.frame_id="world";
  mid.pose.orientation.w=end.pose.orientation.w=1.;
  segment.target=massage_motion::CircularTarget{mid,end,10U};
  segment.trajectory=plan_result(10.).trajectory;
  segment.planner_id="CIRC";
  segment.desired_cartesian_speed_m_s=.3141592653589793;
  f.technique->result.execution_segments={segment};
  auto request=valid_request(massage_motion::TechniquePathType::kKnead);
  request.knead.cycles=10;
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  const auto technique_before=f.technique->paths.size();
  size_t circle_calls=0;
  f.executor->intercept=[&](const massage_motion::ExecutionRequest & e)
    ->std::optional<massage_motion::ExecutionResult> {
    if(e.request_id.find("_segment_")!=std::string::npos) {
      EXPECT_EQ(std::get<massage_motion::CircularTarget>(e.motion_target).circle_count,10U);
      EXPECT_DOUBLE_EQ(e.maximum_cartesian_speed_m_s,0.5);
      EXPECT_DOUBLE_EQ(e.maximum_cartesian_acceleration_m_s2,0.5);
      if(++circle_calls==1) {
        massage_motion::ExecutionResult rejected;
        rejected.error=massage_motion::ExecutionError::kRejected;
        rejected.backend_error_code=moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
        rejected.message="后端文案可修改，起点重试只依据错误码";
        return rejected;
      }
    }
    return std::nullopt;
  };
  const auto result=machine.run(request);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.completed_technique_cycles,10U);
  EXPECT_EQ(circle_calls,2U);
  EXPECT_EQ(f.technique->paths.size(),technique_before+1U);
  for(const auto & r:f.motion->requests) {
    if(auto target=std::get_if<massage_motion::CircularTarget>(&r.target)) {
      EXPECT_EQ(target->circle_count,0U);
    }
  }
}

TEST(MassageTaskStateMachineTest, WholePressStartRaceRechecksWholeTechniqueBeforeRetry) {
  Fixture f;
  massage_motion::PlannedMotionSegment segment;
  segment.request_id="technique_press_cycles";
  segment.motion_type=massage_motion::MotionType::kLin;
  geometry_msgs::msg::PoseStamped mid, end;
  mid.header.frame_id=end.header.frame_id="world";
  mid.pose.orientation.w=end.pose.orientation.w=1.;
  segment.target=massage_motion::PoseTarget{end,10U};
  segment.trajectory=plan_result(10.).trajectory;
  segment.planner_id="LIN";
  segment.desired_cartesian_speed_m_s=.008;
  f.technique->result.execution_segments={segment};
  auto request=valid_request(massage_motion::TechniquePathType::kPress);
  request.press.cycles=10;
  request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;
  request.plan_cache=reusable_cache();
  auto machine=f.machine();preflight_cached(f,machine,request);
  const auto technique_before=f.technique->paths.size();
  size_t circle_calls=0;
  f.executor->intercept=[&](const massage_motion::ExecutionRequest & e)
    ->std::optional<massage_motion::ExecutionResult> {
    if(e.request_id.find("_segment_")!=std::string::npos) {
      EXPECT_EQ(std::get<massage_motion::PoseTarget>(e.motion_target).linear_cycle_count,10U);
      if(++circle_calls==1) {
        massage_motion::ExecutionResult rejected;
        rejected.error=massage_motion::ExecutionError::kRejected;
        rejected.backend_error_code=moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
        rejected.message="后端文案可修改，起点重试只依据错误码";
        return rejected;
      }
    }
    return std::nullopt;
  };
  const auto result=machine.run(request);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.completed_technique_cycles,10U);
  EXPECT_EQ(circle_calls,2U);
  EXPECT_EQ(f.technique->paths.size(),technique_before+1U);
  for(const auto & r:f.motion->requests) {
    if(auto target=std::get_if<massage_motion::PoseTarget>(&r.target)) {
      EXPECT_EQ(target->linear_cycle_count,0U);
    }
  }
}

namespace {
struct FullSuffixFixture {
  Fixture f;
  massage_task::TechniqueTaskRequest task;
  std::shared_ptr<massage_task::TechniqueTaskDispatcher> dispatcher;
  bool trigger_deviation{true}, rebuilding{false};
  bool scene_valid{true};
  std::size_t suffix_paths{0U};
  FullSuffixFixture() {
    auto machine=std::make_shared<massage_task::MassageTaskStateMachine>(
      f.motion,f.technique,f.alignment,f.return_safety,f.executor,f.compliance,f.ft,f.scene);
    massage_task::TechniqueTaskDispatcherConfig config;
    config.base_request=valid_request(massage_motion::TechniquePathType::kPush);
    config.base_request.plan_cache=reusable_cache();
    config.base_request.plan_cache->check=[this](const auto &) {
      if(trigger_deviation && !rebuilding && f.executor->execute_calls==3) {
        rebuilding=true;
        return massage_task::PlanReuseCheck{massage_task::ReuseDecision::kReplan,"boundary drift"};
      }
      return massage_task::PlanReuseCheck{massage_task::ReuseDecision::kReuse,"fresh start"};
    };
    config.base_request.plan_cache->check_suffix=[this](const auto & paths) {
      suffix_paths=paths.size();
      return massage_task::PlanReuseCheck{scene_valid ? massage_task::ReuseDecision::kReuse :
        massage_task::ReuseDecision::kReject,"latest suffix scene"};
    };
    dispatcher=std::make_shared<massage_task::TechniqueTaskDispatcher>(machine,config);
    task.task_id="full_suffix";task.revision=1;
    task.execution_mode=massage_task::TechniqueTaskExecutionMode::kFreeSpace;task.execute=true;
    for(const auto & id:{"push","press"}) {
      massage_task::TechniqueSegment segment;
      segment.segment_id=id;segment.work_point.target_id=id;
      segment.work_point.frame_id="world";segment.work_point.position.z=.3;
      segment.direction.profile="world_z_y";segment.direction.surface_normal.z=1.;
      segment.direction.tangent_direction.y=1.;
      if(segment.segment_id=="push") {
        segment.technique=massage_motion::TechniquePathType::kPush;
        segment.parameters=config.base_request.push;segment.push_cycles=3;
      } else {
        segment.technique=massage_motion::TechniquePathType::kPress;
        segment.parameters=config.base_request.press;
      }
      task.segments.push_back(segment);
    }
  }
  massage_task::TechniqueTaskResult run(massage_task::TechniqueTaskOrchestrator & orchestrator) {
    massage_task::TechniqueTaskResult result;
    EXPECT_TRUE(orchestrator.start(task,{},[&](const auto & value){result=value;}).accepted);
    orchestrator.wait();return result;
  }
};
}

TEST(FullSuffixTest, RebuildsAllDependenciesBeforeNextGoalWithoutReplayingPush) {
  FullSuffixFixture fixture;
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  fixture.f.executor->intercept=[&](const auto &)->std::optional<massage_motion::ExecutionResult> {
    if(fixture.f.executor->execute_calls==4) {
      EXPECT_EQ(fixture.suffix_paths,7U);
      EXPECT_EQ(fixture.f.motion->requests.size(),10U);
      EXPECT_EQ(fixture.f.technique->paths.size(),7U);
      EXPECT_FALSE(fixture.f.motion->requests[6].start_state.has_value());
    }
    return std::nullopt;
  };
  const auto result=fixture.run(orchestrator);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.completed_cycles,4U);
  EXPECT_EQ(fixture.f.executor->execute_calls,10);
  EXPECT_EQ(fixture.f.motion->requests.size(),10U);
  EXPECT_EQ(fixture.f.technique->paths.size(),7U);
}

TEST(FullSuffixTest, LatestPendingVersionIsIncludedDuringMidSegmentRebuild) {
  FullSuffixFixture fixture;
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  fixture.f.executor->intercept=[&](const auto &)->std::optional<massage_motion::ExecutionResult> {
    if(fixture.f.executor->execute_calls==3) {
      massage_task::TechniqueTaskUpdateRequest update;
      update.task_id=fixture.task.task_id;update.expected_revision=1;
      update.first_replaced_segment=1;update.replacement_segments={fixture.task.segments[1]};
      update.replacement_segments[0].work_point.position.x=.02;
      EXPECT_TRUE(orchestrator.update(update,nullptr));
    }
    return std::nullopt;
  };
  const auto result=fixture.run(orchestrator);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.task_revision,2U);
  EXPECT_EQ(fixture.f.motion->requests.size(),10U);
  const auto & last_start=fixture.f.motion->requests[8];
  ASSERT_TRUE(std::holds_alternative<massage_motion::PoseTarget>(last_start.target));
  EXPECT_DOUBLE_EQ(std::get<massage_motion::PoseTarget>(last_start.target).pose.pose.position.x,.02);
  EXPECT_EQ(fixture.f.executor->execute_calls,10);
}

TEST(FullSuffixTest, ChangedSceneRejectsReplacementBeforeAnyNextGoal) {
  FullSuffixFixture fixture;fixture.scene_valid=false;
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  const auto result=fixture.run(orchestrator);
  EXPECT_FALSE(result.success);EXPECT_EQ(fixture.suffix_paths,7U);
  EXPECT_EQ(fixture.f.executor->execute_calls,3);
  EXPECT_EQ(result.completed_cycles,1U);
}

TEST(FullSuffixTest, ReplanFailureDoesNotFallBackToOldSuffix) {
  FullSuffixFixture fixture;
  fixture.f.motion->on_plan=[&]() {
    if(fixture.rebuilding) {
      massage_motion::PlanResult failed;failed.message="suffix unreachable";
      fixture.f.motion->results.push_back(failed);
    }
  };
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  const auto result=fixture.run(orchestrator);
  EXPECT_FALSE(result.success);EXPECT_EQ(fixture.f.executor->execute_calls,3);
  EXPECT_EQ(result.completed_cycles,1U);EXPECT_EQ(fixture.suffix_paths,0U);
}

TEST(FullSuffixTest, CancellationDuringRebuildNeverResumesMotion) {
  FullSuffixFixture fixture;
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  fixture.f.motion->on_plan=[&]() {if(fixture.rebuilding) EXPECT_TRUE(orchestrator.cancel());};
  const auto result=fixture.run(orchestrator);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(fixture.f.executor->execute_calls,3);
  EXPECT_EQ(result.completed_cycles,1U);
  EXPECT_NE(result.message.find("取消"),std::string::npos);
  EXPECT_EQ(result.final_phase,massage_task::TechniqueTaskPhase::kCanceled);
}

TEST(FullSuffixTest, ExecutorStartRaceRebuildsSuffixInsteadOfRetryingSinglePtp) {
  FullSuffixFixture fixture;fixture.trigger_deviation=false;
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  fixture.f.executor->intercept=[&](const auto &)->std::optional<massage_motion::ExecutionResult> {
    if(fixture.f.executor->execute_calls==4) {
      fixture.rebuilding=true;
      massage_motion::ExecutionResult rejected;
      rejected.error=massage_motion::ExecutionError::kRejected;
      rejected.backend_error_code=moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
      return rejected;
    }
    if(fixture.f.executor->execute_calls==5) EXPECT_EQ(fixture.suffix_paths,7U);
    return std::nullopt;
  };
  const auto result=fixture.run(orchestrator);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(fixture.f.executor->execute_calls,11);
  EXPECT_EQ(result.completed_cycles,4U);
  EXPECT_EQ(fixture.f.motion->requests.size(),10U);
}

TEST(FullSuffixTest, UnconfirmedPartialTechniqueIsBlockedWithoutGuessingCycles) {
  FullSuffixFixture fixture;
  for(int i=0;i<2;++i) {
    massage_motion::PlannedMotionSegment part;
    part.motion_type=massage_motion::MotionType::kLin;part.target=massage_motion::PoseTarget{};
    part.trajectory=plan_result().trajectory;
    fixture.f.technique->result.execution_segments.push_back(part);
  }
  massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher,true);
  const auto result=fixture.run(orchestrator);
  EXPECT_FALSE(result.success);EXPECT_EQ(fixture.f.executor->execute_calls,3);
  EXPECT_EQ(result.completed_cycles,0U);EXPECT_EQ(fixture.suffix_paths,0U);
  EXPECT_NE(result.message.find("无法确认"),std::string::npos);
}

TEST(FullSuffixTest, DeletePendingSuffixReplansFinalReturnWithoutReplayingCompletedOperations)
{
  for (const bool whole_task : {false, true})
  {
    FullSuffixFixture fixture;
    fixture.trigger_deviation = false;
    massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher, whole_task);
    fixture.f.executor->intercept = [&](const auto & execution)
      -> std::optional<massage_motion::ExecutionResult> {
      if (fixture.f.executor->execute_calls == 3)
      {
        massage_task::TechniqueTaskUpdateRequest update;
        update.task_id = fixture.task.task_id;
        update.expected_revision = fixture.task.revision;
        update.first_replaced_segment = 1U;
        EXPECT_TRUE(orchestrator.update(update, nullptr));
      }
      if (execution.request_id.find("return_standby") != std::string::npos)
      {
        massage_task::TechniqueTaskUpdateRequest update;
        update.task_id = fixture.task.task_id;
        update.expected_revision = fixture.task.revision + 1U;
        update.first_replaced_segment = 1U;
        update.replacement_segments = {fixture.task.segments.back()};
        EXPECT_FALSE(orchestrator.update(update, nullptr));
      }
      return std::nullopt;
    };
    const auto result = fixture.run(orchestrator);
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.task_revision, 2U);
    EXPECT_EQ(result.completed_segments, 1U);
    EXPECT_EQ(result.completed_cycles, 3U);
    EXPECT_EQ(fixture.f.executor->execute_calls, 8);
    EXPECT_EQ(fixture.f.return_safety->calls, whole_task ? 3 : 1);
    EXPECT_EQ(fixture.f.technique->paths.size(), whole_task ? 4U : 3U);
    EXPECT_EQ(fixture.suffix_paths, whole_task ? 1U : 0U);
  }
}

TEST(FullSuffixTest, RealPreflightChainsFutureStartsAndLeavesStateMachineReady)
{
  FullSuffixFixture fixture;
  fixture.trigger_deviation = false;
  fixture.task.environment = massage_task::TechniqueTaskEnvironment::kReal;
  fixture.task.parameters_confirmed = true;
  fixture.f.technique->result.trajectory.joint_trajectory.points.back().positions =
    std::vector<double>(6, 0.7);
  const auto checked = fixture.dispatcher->preflight(fixture.task, 0U, [] {return false;});
  ASSERT_TRUE(checked.accepted) << checked.message;
  EXPECT_EQ(fixture.f.executor->execute_calls, 0);
  const auto second_start = std::find_if(fixture.f.motion->requests.begin(),
    fixture.f.motion->requests.end(), [](const auto & motion) {
      return motion.request_id.find("/segment/press/repeat/1_technique_start_1") != std::string::npos;
    });
  ASSERT_NE(second_start, fixture.f.motion->requests.end());
  ASSERT_TRUE(second_start->start_state);
  EXPECT_EQ(second_start->start_state->joint_state.position, std::vector<double>(6, 0.7));
  EXPECT_TRUE(fixture.dispatcher->reset_after_segment());
}

TEST(FullSuffixTest, FailedRealPreflightCanBeRetriedWithoutFaultedPlanningState)
{
  FullSuffixFixture fixture;
  fixture.task.environment = massage_task::TechniqueTaskEnvironment::kReal;
  fixture.task.parameters_confirmed = true;
  massage_motion::PlanResult failed;
  failed.message = "不可达的预检点";
  fixture.f.motion->results.push_back(failed);
  EXPECT_FALSE(fixture.dispatcher->preflight(fixture.task, 0U, [] {return false;}).accepted);
  const auto retried = fixture.dispatcher->preflight(fixture.task, 0U, [] {return false;});
  EXPECT_TRUE(retried.accepted) << retried.message;
  EXPECT_EQ(fixture.f.executor->execute_calls, 0);
}

TEST(MassageTaskStateMachineTest, RetiredContactModeCannotReachAnyBackend)
{
  for (const auto type:{massage_motion::TechniquePathType::kPush,
    massage_motion::TechniquePathType::kPress,massage_motion::TechniquePathType::kKnead}) {
    Fixture f;auto machine=f.machine();auto request=valid_request(type);
    request.execution_mode=massage_task::MassageExecutionMode::kCompliantContact;
    const auto result=machine.run(request);
    EXPECT_EQ(result.error,massage_task::MassageTaskError::kUnsupportedComplianceMode);
    EXPECT_TRUE(result.recovery_succeeded);EXPECT_TRUE(machine.reset());
    EXPECT_EQ(f.motion->requests.size(),0U);EXPECT_EQ(f.executor->execute_calls,0);
    EXPECT_EQ(f.ft->calls,0);EXPECT_EQ(f.compliance->start_calls,0);EXPECT_EQ(f.scene->prepare_calls,0);
  }
}

TEST(MassageTaskStateMachineTest, WholeKneadConfirmsAllCirclesOnlyAfterStoppedSuccess)
{
  // 0: success; 1: cancel; 2: stopped failure; 3: unknown stop;
  // 4: success without stopped proof; 5: post-submission start-like error;
  // 6: backend-only cancellation, without the upper Action cancel flag.
  for (int stop_mode : {0, 1, 2, 3, 4, 5, 6}) {
    Fixture f;
    auto machine = f.machine();
    auto request = valid_request(massage_motion::TechniquePathType::kKnead);
    request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    request.direct_joint_transfer = true;
    request.knead.radius = .0125;
    request.knead.peak_speed_m_s = .05;
    request.knead.ramp_duration_s = .2;
    request.knead.profile_version = massage_msgs::knead::kWholeAction;
    request.knead.cycle_duration = 0;
    request.knead.cycles = 3;
    request.knead.maximum_speed = .5;
    massage_motion::PlannedMotionSegment segment;
    segment.motion_type = massage_motion::MotionType::kCirc;
    geometry_msgs::msg::PoseStamped mid, end;
    mid.header.frame_id = end.header.frame_id = "world";
    mid.pose.orientation.w = end.pose.orientation.w = 1;
    segment.target = massage_motion::CircularTarget{mid, end, 3};
    segment.trajectory = plan_result(4.91238898038469).trajectory;
    segment.desired_cartesian_speed_m_s = .05;
    segment.desired_cartesian_acceleration_m_s2 = .25;
    f.technique->result.trajectory = segment.trajectory;
    f.technique->result.execution_segments = {segment};
    std::vector<std::size_t> progress;
    int circle_commands = 0;
    int commands_after_circle = 0;
    request.on_cycle_completed = [&](auto completed) {progress.push_back(completed);};
    f.executor->intercept = [&](const auto & execution) -> std::optional<massage_motion::ExecutionResult> {
      if (execution.motion_type != massage_motion::MotionType::kCirc) {
        if (circle_commands != 0) ++commands_after_circle;
        return {};
      }
      ++circle_commands;
      EXPECT_EQ(std::get<massage_motion::CircularTarget>(execution.motion_target).circle_count, 3U);
      EXPECT_EQ(execution.knead_profile_version, massage_msgs::knead::kWholeAction);
      EXPECT_DOUBLE_EQ(execution.desired_cartesian_speed_m_s, .05);
      EXPECT_DOUBLE_EQ(execution.desired_cartesian_acceleration_m_s2, .25);
      EXPECT_TRUE(progress.empty());  // No trusted 1/2-circle intermediate progress.
      if (stop_mode == 0) return {};
      if (stop_mode == 1) machine.cancel();
      return massage_motion::ExecutionResult{
        stop_mode == 4,
        (stop_mode == 1 || stop_mode == 6) ? massage_motion::ExecutionError::kCanceled :
          massage_motion::ExecutionError::kExecutionFailed,
        stop_mode == 5 ? moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE : 0,
        "submitted action interrupted",
        (stop_mode == 1 || stop_mode == 6) ? massage_motion::ExecutionStatus::kCanceled :
          massage_motion::ExecutionStatus::kFailed,
        {massage_motion::MotionSubmission::Submitted,
          stop_mode != 3 && stop_mode != 4 ? massage_motion::StopEvidence::Confirmed : massage_motion::StopEvidence::Unconfirmed},
        stop_mode != 3 && stop_mode != 4 ? massage_motion::ExecutionResponsibility::None : massage_motion::ExecutionResponsibility::Pending};
    };
    const auto result = machine.run(request);
    EXPECT_EQ(circle_commands, 1);
    if (stop_mode == 1 || stop_mode == 6) {
      EXPECT_EQ(commands_after_circle, 0);
      EXPECT_EQ(result.error, massage_task::MassageTaskError::kCanceled);
    }
    EXPECT_EQ(result.success, stop_mode == 0) << result.message;
    EXPECT_EQ(result.completed_technique_cycles, stop_mode == 0 ? 3U : 0U);
    EXPECT_EQ(progress, stop_mode == 0 ? std::vector<std::size_t>{3} : std::vector<std::size_t>{});
    for (const auto & path : f.technique->paths) {
      EXPECT_EQ(path.knead_circle_points.size(), 3U);
      EXPECT_NEAR(path.duration, 4.91238898038469, 1e-12);
    }
    if (stop_mode == 3 || stop_mode == 4) {
      EXPECT_FALSE(machine.reset());
      EXPECT_FALSE(machine.run(request).success);
      EXPECT_EQ(circle_commands, 1);
    } else {
      EXPECT_TRUE(result.recovery_succeeded);
      EXPECT_TRUE(machine.reset());
    }
  }
}

TEST(MassageTaskStateMachineTest, WholeKneadPlanOnlyReportsPlannedCirclesWithoutMotion)
{
  Fixture f;
  auto machine = f.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kKnead);
  request.execution_mode = massage_task::MassageExecutionMode::kPlanOnly;
  request.direct_joint_transfer = true;
  request.knead.radius = .0125;
  request.knead.peak_speed_m_s = .05;
  request.knead.ramp_duration_s = .2;
  request.knead.profile_version = massage_msgs::knead::kWholeAction;
  request.knead.cycle_duration = 0;
  request.knead.cycles = 3;
  request.knead.maximum_speed = .5;
  std::vector<std::size_t> progress;
  request.on_cycle_completed = [&](auto completed) {progress.push_back(completed);};
  const auto result = machine.run(request);
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.planned_technique_cycles, 3U);
  EXPECT_EQ(result.completed_technique_cycles, 0U);
  EXPECT_EQ(result.completed_repetitions, 0U);
  EXPECT_EQ(f.executor->execute_calls, 0);
  EXPECT_TRUE(progress.empty());
}

TEST(FullSuffixTest, PlanOnlyReportsValidatedCirclesThroughTheFormalDispatcher)
{
  for (const bool fail_knead_planning : {false, true})
  {
    FullSuffixFixture fixture;
    fixture.trigger_deviation = false;
    fixture.task.execution_mode = massage_task::TechniqueTaskExecutionMode::kPlanOnly;
    fixture.task.execute = false;
    auto & segment = fixture.task.segments.back();
    segment.segment_id = "knead";
    segment.technique = massage_motion::TechniquePathType::kKnead;
    auto knead = valid_request(massage_motion::TechniquePathType::kKnead).knead;
    knead.radius = .0125;
    knead.peak_speed_m_s = .05;
    knead.ramp_duration_s = .2;
    knead.profile_version = massage_msgs::knead::kWholeAction;
    knead.cycle_duration = 0;
    knead.cycles = 3U;
    knead.maximum_speed = .5;
    segment.parameters = knead;
    fixture.f.technique->on_plan = [fail_knead_planning](const auto & path) {
      if (fail_knead_planning && path.type == massage_motion::TechniquePathType::kKnead)
      {
        massage_motion::PlanResult failed;
        failed.message = "whole knead plan rejected";
        return failed;
      }
      return plan_result();
    };
    massage_task::TechniqueTaskOrchestrator orchestrator(fixture.dispatcher);
    massage_task::TechniqueTaskResult result;
    std::vector<massage_task::TechniqueTaskFeedback> feedback;
    ASSERT_TRUE(orchestrator.start(fixture.task,
      [&](const auto & value) {feedback.push_back(value);},
      [&](const auto & value) {result = value;}).accepted);
    orchestrator.wait();

    EXPECT_EQ(result.success, !fail_knead_planning) << result.message;
    // Only the successful push plans count when the subsequent knead plan fails.
    EXPECT_EQ(result.planned_cycles, fail_knead_planning ? 3U : 6U);
    EXPECT_EQ(result.completed_cycles, 0U);
    EXPECT_EQ(result.completed_repetitions, 0U);
    EXPECT_EQ(result.completed_segments, 0U);
    EXPECT_EQ(fixture.f.executor->execute_calls, 0);
    ASSERT_FALSE(feedback.empty());
    for (const auto & value : feedback)
    {
      EXPECT_EQ(value.completed_cycles, 0U);
      EXPECT_EQ(value.completed_segments, 0U);
      EXPECT_FALSE(value.cycle_progress_known);
      EXPECT_NE(value.phase, massage_task::TechniqueTaskPhase::kRunning);
    }
    if (!fail_knead_planning)
      EXPECT_NE(result.message.find("仅规划完成"), std::string::npos);
  }
}

TEST(MassageTaskStateMachineTest, FlowManagedPositionExecutesOnlyLocalTechnique)
{
  Fixture fixture;
  auto machine = fixture.machine();
  auto request = valid_request(massage_motion::TechniquePathType::kPush);
  request.flow_managed = true;
  const auto result = machine.run(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(fixture.executor->execute_calls, 1);
  EXPECT_TRUE(fixture.motion->requests.empty());
  EXPECT_EQ(fixture.technique->paths.size(), 1U);
  EXPECT_TRUE(result.recovery_succeeded);
  EXPECT_TRUE(result.last_execution_result.stop_confirmed());
}

TEST(MassageTaskStateMachineTest, LegacyFlowHandoffRequiresActualEndpointAndConfirmedStop)
{
  for (int condition = 0; condition < 3; ++condition)
  {
  SCOPED_TRACE(condition);
  Fixture fixture;
  flow_test::Rig rig;
  rig.config.joint_names = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
  rig.config.initial_target = massage_motion::JointTarget{std::vector<double>(6, 0.0)};
  rig.actual.state.joint_state.name = rig.config.joint_names;
  rig.actual.state.joint_state.position = std::vector<double>(6, 0.0);
  auto machine = std::make_shared<massage_task::MassageTaskStateMachine>(
      fixture.motion, fixture.technique, fixture.alignment, fixture.return_safety,
      fixture.executor, fixture.compliance, fixture.ft, fixture.scene);
  massage_task::TechniqueTaskDispatcherConfig config;
  config.base_request = valid_request(massage_motion::TechniquePathType::kPush);
  massage_task::TechniqueTaskDispatcher dispatcher(machine, config);
  auto flow = rig.flow();
  dispatcher.set_flow_adapter(flow, *rig.config.initial_target);
  massage_task::TechniqueTaskRequest task;
  task.task_id = "legacy_local_endpoint";
  task.revision = 1U;
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  task.execute = true;
  massage_task::TechniqueSegment segment;
  segment.segment_id = "local_push";
  segment.work_point.target_id = "offline";
  segment.work_point.position.z = 0.3;
  segment.direction.surface_normal.z = 1.0;
  segment.direction.tangent_direction.y = 1.0;
  segment.parameters = config.base_request.push;
  task.segments = {segment};
  const auto contract = dispatcher.flow_contract(task, 0U, 0U);
  ASSERT_TRUE(contract.supported) << contract.message;
  rig.actual.tcp = std::get<massage_motion::PoseTarget>(*contract.entry_target).pose;
  fixture.executor->intercept = [&](const auto &) -> std::optional<massage_motion::ExecutionResult> {
    if (condition != 0)
      rig.actual.tcp->pose = fixture.technique->paths.back().points.back().pose;
    if (condition == 2)
    {
      massage_motion::ExecutionResult result;
      result.success = true;
      result.evidence = {massage_motion::MotionSubmission::Submitted,
                        massage_motion::StopEvidence::Unconfirmed};
      return result;
    }
    return {};
  };
  auto owner = flow->acquire();
  massage_task::TechniqueSegmentExecutionOptions options;
  options.flow_managed = true;
  options.motion_owner = owner.get();
  const auto result = dispatcher.execute(task, segment, 0U, options);
  EXPECT_EQ(result.accepted, condition == 1) << result.message;
  EXPECT_EQ(result.handoff.has_value(), condition == 1);
  EXPECT_EQ(fixture.executor->execute_calls, 1);
  EXPECT_TRUE(fixture.motion->requests.empty());
  if (result.handoff)
  {
    EXPECT_EQ(result.handoff->task_id, task.task_id);
    EXPECT_EQ(result.handoff->revision, task.revision);
    EXPECT_EQ(result.handoff->segment_id, segment.segment_id);
    EXPECT_TRUE(result.handoff->stop_confirmed);
    EXPECT_TRUE(result.handoff->configuration_restored);
    EXPECT_FALSE(result.handoff->release_required);
    EXPECT_EQ(result.handoff->actual_exit.tcp->pose,
              fixture.technique->paths.back().points.back().pose);
  }
  }
}
