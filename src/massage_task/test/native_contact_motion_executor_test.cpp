#include <gtest/gtest.h>
#include <atomic>
#include <thread>
#include <utility>
#include "massage_task/native_contact_motion_executor.hpp"

using namespace massage_motion;
using namespace massage_task;
namespace
{
class Backend : public ITrajectoryExecutor
{
public:
  std::atomic<bool> running{false}, canceled{false}, pending{false};
  bool wait_cancel{false}, fail_stop{false}, throw_execute{false};
  std::vector<ExecutionRequest> requests;
  ExecutionResult execute(const ExecutionRequest & request) override
  {
    requests.push_back(request); running = true;
    if (throw_execute) {running = false; pending = true; throw std::runtime_error("dispatch outcome unknown");}
    if (wait_cancel) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (!canceled && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      running = false; pending = fail_stop;
      return {false, fail_stop ? ExecutionError::kExecutionFailed : ExecutionError::kCanceled,
        0, "stop result", fail_stop ? ExecutionStatus::kFailed : ExecutionStatus::kCanceled,
        {MotionSubmission::Submitted, fail_stop ? StopEvidence::Unconfirmed : StopEvidence::Confirmed},
        fail_stop ? ExecutionResponsibility::Pending : ExecutionResponsibility::None};
    }
    running = false;
    return {true, ExecutionError::kNone, 0, "done", ExecutionStatus::kSucceeded, {MotionSubmission::Submitted, StopEvidence::Confirmed}};
  }
  CancelRequestResult request_cancel() override
  {canceled = true; return {CancelPropagation::Requested, ExecutionError::kNone, 0, "fake cancel requested"};}
  ExecutionResponsibility execution_responsibility() const override
  {return running || pending ? ExecutionResponsibility::Pending : ExecutionResponsibility::None;}
  ExecutionStatus status() const override {return ExecutionStatus::kIdle;}
};
class Planner : public IMotionPlanner
{
public:
  MotionRequest received;
  bool accept{true};
  PlanResult plan(const MotionRequest & request) override
  {
    received = request;
    PlanResult result; result.success = accept;
    result.trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.2}; result.trajectory.joint_trajectory.points.push_back(point);
    return result;
  }
};
class Force : public IComplianceController
{
public:
  ComplianceCapabilities capabilities() const override {return {false, true};}
  ComplianceOperationResult start(const ComplianceRequest &) override
  {return local_operation("START", {});}
  ComplianceOperationResult stop() override {return local_operation("STOP", {});}
  bool update_reference(const ComplianceReference & reference) override
  {return update_reference_with_result(reference).result.success;}
  ComplianceOperationResult update_reference_with_result(const ComplianceReference &) override
  {
    ADD_FAILURE();
    return local_operation("REFERENCE", {});
  }
  ComplianceFeedback feedback() const override
  {
    ComplianceFeedback result; result.stale = false; result.status = ComplianceStatus::kActive;
    result.joint_names = {"joint_1"}; result.joint_positions = {0.2}; return result;
  }
  bool reset() override {return reset_with_result().result.success;}
  ComplianceOperationResult reset_with_result() override
  {
    ComplianceResult result;
    result.success = true;
    return local_operation("RESET", result);
  }
  ComplianceStatus status() const override {return ComplianceStatus::kActive;}
private:
  static ComplianceOperationResult local_operation(const char * operation, ComplianceResult result)
  {
    ComplianceOperationResult value; value.result = std::move(result);
    value.evidence = {operation, CommandDelivery::kNotSent, CommandOutcome::kNotAttempted,
      "fixture-local simulation; no transport command or feedback capture", false, {}};
    return value;
  }
};
PlanResult make_plan(MotionType type = MotionType::kLin)
{
  PlanResult p; p.success = true;
  PlannedMotionSegment segment; segment.motion_type = type; segment.request_id = "search";
  segment.trajectory.joint_trajectory.joint_names = {"joint_1"};
  trajectory_msgs::msg::JointTrajectoryPoint point; point.positions = {0.0};
  segment.trajectory.joint_trajectory.points.push_back(point);
  PoseTarget target; target.pose.header.frame_id = "world"; target.pose.pose.position.z = .1;
  target.pose.pose.orientation.w = 1;
  segment.target = target;
  if (type == MotionType::kCirc) {CircularTarget circle; circle.circle_count = 2; segment.target = circle;}
  p.execution_segments.push_back(segment); p.trajectory = segment.trajectory;
  return p;
}
}

TEST(NativeContactExecutor, KeepsCompleteCircleGeometryWithoutReferenceStreaming)
{
  auto backend = std::make_shared<Backend>();
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  auto result = executor.execute(make_plan(MotionType::kCirc), [] {return ContactMotionDecision::kContinue;});
  ASSERT_TRUE(result.success); ASSERT_EQ(backend->requests.size(), 1U);
  EXPECT_EQ(std::get<CircularTarget>(backend->requests[0].motion_target).circle_count, 2U);
  EXPECT_TRUE(backend->requests[0].has_motion_semantics);
}

TEST(NativeContactExecutor, StopsAtContactAndReplansBoundedLinFromFreshJoints)
{
  auto backend = std::make_shared<Backend>(); backend->wait_cancel = true;
  auto planner = std::make_shared<Planner>();
  NativeContactMotionExecutor executor(backend, planner, std::make_shared<Force>());
  auto p = make_plan();
  auto stopped = executor.execute(p, [&] {return backend->running ? ContactMotionDecision::kStop : ContactMotionDecision::kContinue;});
  ASSERT_TRUE(stopped.success); ASSERT_TRUE(stopped.continuation); EXPECT_FALSE(backend->running);
  backend->wait_cancel = false;
  auto resumed = executor.execute(p, [] {return ContactMotionDecision::kContinue;}, stopped.continuation);
  ASSERT_TRUE(resumed.success); ASSERT_TRUE(planner->received.start_state);
  EXPECT_DOUBLE_EQ(planner->received.start_state->joint_state.position[0], .2);
  EXPECT_DOUBLE_EQ(std::get<PoseTarget>(planner->received.target).pose.pose.position.z, .1);
  EXPECT_DOUBLE_EQ(backend->requests.back().robot_trajectory.joint_trajectory.points[0].positions[0], .2);
}

TEST(NativeContactExecutor, RejectsAnotherExecutorsContinuationBeforeSubmission)
{
  auto backend = std::make_shared<Backend>();
  auto planner = std::make_shared<Planner>();
  NativeContactMotionExecutor owner(backend, planner, nullptr);
  const auto plan = make_plan();
  const auto stopped = owner.execute(plan, [] {return ContactMotionDecision::kStop;});
  ASSERT_TRUE(stopped.success);
  ASSERT_TRUE(stopped.continuation);

  NativeContactMotionExecutor other(backend, planner, nullptr);
  const auto result = other.execute(
    plan, [] {return ContactMotionDecision::kContinue;}, stopped.continuation);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "foreign native continuation");
  EXPECT_TRUE(backend->requests.empty());
}

TEST(NativeContactExecutor, FailedStopIsNeverASuccessfulContactGate)
{
  auto backend = std::make_shared<Backend>(); backend->wait_cancel = backend->fail_stop = true;
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  const auto result = executor.execute(make_plan(), [&] {
    return backend->running ? ContactMotionDecision::kStop : ContactMotionDecision::kContinue;
  });
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.stop_confirmed);
}

TEST(NativeContactExecutor, RejectsMissingGeometryAndPtpBeforeAnyCommand)
{
  auto backend = std::make_shared<Backend>();
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  auto p = make_plan(); p.execution_segments.clear();
  EXPECT_FALSE(executor.execute(p, [] {return ContactMotionDecision::kContinue;}).success);
  EXPECT_FALSE(executor.execute(make_plan(MotionType::kPtp), [] {return ContactMotionDecision::kContinue;}).success);
  EXPECT_TRUE(backend->requests.empty());
}

TEST(NativeContactExecutor, FeedbackFaultWaitsForReferenceWorker)
{
  auto backend = std::make_shared<Backend>(); backend->wait_cancel = true;
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  EXPECT_FALSE(executor.execute(make_plan(), [&] {return backend->running ? ContactMotionDecision::kFault : ContactMotionDecision::kContinue;}).success);
  EXPECT_FALSE(backend->running); EXPECT_TRUE(backend->canceled);
}

TEST(NativeContactExecutor, ThrowingMonitorCancelsWorkerAndWaitsForStop)
{
 auto backend=std::make_shared<Backend>();backend->wait_cancel=true;
 NativeContactMotionExecutor executor(backend,std::make_shared<Planner>(),std::make_shared<Force>());
 const auto result=executor.execute(make_plan(),[&] {
  if(backend->running) throw std::runtime_error("monitor exception");
  return ContactMotionDecision::kContinue;
 });
 EXPECT_FALSE(result.success);EXPECT_TRUE(result.stop_confirmed);
 EXPECT_TRUE(backend->canceled);EXPECT_FALSE(backend->running);
 EXPECT_NE(result.message.find("monitor exception"),std::string::npos);
}

TEST(NativeContactExecutor, ZeroGoalGateDoesNotInventSubmissionOrStop)
{
  auto backend = std::make_shared<Backend>();
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  const auto result = executor.execute(make_plan(), [] {return ContactMotionDecision::kStop;});
  EXPECT_TRUE(result.success); EXPECT_TRUE(backend->requests.empty());
  EXPECT_EQ(result.execution_evidence.submission, MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.execution_evidence.stop, StopEvidence::Unobserved);
  EXPECT_EQ(result.execution_responsibility, ExecutionResponsibility::None);
}

TEST(NativeContactExecutor, LaterPreSendFailureRetainsEarlierSegmentEvidence)
{
  auto backend = std::make_shared<Backend>();
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  auto plan = make_plan();
  auto invalid = plan.execution_segments.front();
  invalid.trajectory.joint_trajectory.points.clear();
  plan.execution_segments.push_back(invalid);
  const auto result = executor.execute(plan, [] {return ContactMotionDecision::kContinue;});
  EXPECT_FALSE(result.success); ASSERT_EQ(backend->requests.size(), 1U);
  EXPECT_EQ(result.execution_evidence.submission, MotionSubmission::Submitted);
  EXPECT_EQ(result.execution_evidence.stop, StopEvidence::Confirmed);
  EXPECT_EQ(result.execution_responsibility, ExecutionResponsibility::None);
}

TEST(NativeContactExecutor, FutureExceptionRetainsUnknownResponsibilityUntilDelegateClears)
{
  auto backend = std::make_shared<Backend>(); backend->throw_execute = true;
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  const auto result = executor.execute(make_plan(), [] {return ContactMotionDecision::kContinue;});
  EXPECT_FALSE(result.success); EXPECT_FALSE(result.stop_confirmed);
  EXPECT_EQ(result.execution_evidence.submission, MotionSubmission::Unknown);
  EXPECT_EQ(result.execution_evidence.stop, StopEvidence::Unconfirmed);
  EXPECT_EQ(result.execution_responsibility, ExecutionResponsibility::Pending);
  EXPECT_EQ(executor.execution_responsibility(), ExecutionResponsibility::Pending);
  backend->pending = false;
  EXPECT_EQ(executor.execution_responsibility(), ExecutionResponsibility::None);
}

TEST(NativeContactExecutor, PropagatesExplicitAccelerationAndReleaseLimit)
{
  auto backend = std::make_shared<Backend>();
  NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), std::make_shared<Force>());
  auto plan = make_plan();
  plan.execution_segments.front().translation_tolerance_m = .00002;
  plan.execution_segments.front().desired_cartesian_speed_m_s = .001;
  plan.execution_segments.front().desired_cartesian_acceleration_m_s2 = .006;
  ASSERT_TRUE(executor.execute_release(plan, [] {return ContactMotionDecision::kContinue;}).success);
  ASSERT_EQ(backend->requests.size(), 1U);
  EXPECT_DOUBLE_EQ(backend->requests[0].desired_cartesian_acceleration_m_s2, .006);
  EXPECT_DOUBLE_EQ(backend->requests[0].translation_tolerance_m, .00002);
  EXPECT_DOUBLE_EQ(backend->requests[0].maximum_cartesian_acceleration_m_s2, .006);
}

TEST(NativeContactExecutor, PositionMonitorNeedsNoForceLeaseButCannotResumeContact)
{
  auto backend = std::make_shared<Backend>();
  ASSERT_NO_THROW({
    NativeContactMotionExecutor executor(backend, std::make_shared<Planner>(), nullptr);
    auto plan = make_plan();
    ASSERT_TRUE(executor.execute(plan, [] {return ContactMotionDecision::kContinue;}).success);
    backend->wait_cancel = true;
    auto stopped = executor.execute(plan, [&] {return backend->running ? ContactMotionDecision::kStop : ContactMotionDecision::kContinue;});
    ASSERT_TRUE(stopped.continuation);
    const auto count = backend->requests.size();
    const auto resumed = executor.execute(plan, [] {return ContactMotionDecision::kContinue;}, stopped.continuation);
    EXPECT_FALSE(resumed.success);
    EXPECT_NE(resumed.message.find("compliance"), std::string::npos);
    EXPECT_EQ(backend->requests.size(), count);
  });
}
