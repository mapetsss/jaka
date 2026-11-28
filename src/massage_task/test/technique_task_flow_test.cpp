#include <thread>

#include "gtest/gtest.h"
#include "massage_task/technique_task_orchestrator.hpp"
#include "motion_flow_test_support.hpp"

namespace
{
massage_task::TechniqueSegment segment(const std::string &id, double entry)
{
  massage_task::TechniqueSegment value;
  value.segment_id = id;
  value.work_point.target_id = id + "_fixture";
  value.work_point.position.x = entry;
  value.work_point.position.y = 0.1;
  value.work_point.position.z = 0.2;
  value.direction.surface_normal.z = 1.0;
  value.direction.tangent_direction.y = 1.0;
  massage_motion::PushPathRequest push;
  push.direction_y = 1.0;
  push.length = 0.08;
  push.speed = 0.005;
  push.sample_period = 0.02;
  push.maximum_speed = 0.01;
  value.parameters = push;
  return value;
}

massage_task::TechniqueTaskRequest task()
{
  massage_task::TechniqueTaskRequest value;
  value.task_id = "offline_motion_flow";
  value.revision = 1U;
  value.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  value.execute = true;
  value.segments = {segment("push", 0.5), segment("next", 0.8)};
  return value;
}

class Dispatcher final : public massage_task::ITechniqueSegmentDispatcher
{
public:
  explicit Dispatcher(flow_test::Rig &rig) : rig_(rig) {}
  massage_task::TechniqueFlowContract flow_contract(
      const massage_task::TechniqueTaskRequest &request, std::size_t index,
      std::size_t repetition) const override
  {
    if (unsupported)
      return {};
    const double entry = request.segments.at(index).work_point.position.x;
    const bool repeated = repetition + 1U < request.segments.at(index).repetitions;
    const bool following = repeated || index + 1U < request.segments.size();
    const double next = repeated ? entry : following ?
        request.segments.at(index + 1U).work_point.position.x : 0.1;
    auto contract = rig_.contract(entry, entry + 0.1, next, following ? next + 0.1 : 0.2);
    if (missing_path)
      contract.exit_route.path.reset();
    if (wrong_destination)
      contract.exit_route.path = std::vector<massage_motion::MotionRequest>{flow_test::leg(9.0, 9.1)};
    return contract;
  }

  massage_task::TechniqueSegmentDispatchResult execute(
      const massage_task::TechniqueTaskRequest &request,
      const massage_task::TechniqueSegment &current, std::size_t repetition,
      massage_task::TechniqueSegmentExecutionOptions options) override
  {
    EXPECT_TRUE(options.flow_managed);
    EXPECT_FALSE(options.decide_return_to_standby());
    const double entry = current.work_point.position.x;
    EXPECT_NEAR(rig_.actual.state.joint_state.position[0], entry, 1.0e-9);
    calls.push_back(current.segment_id);
    revisions.push_back(request.revision);
    // 模拟已完成手法的实测出口，不用旧起点作为出口。
    rig_.actual.state.joint_state.position = {entry + 0.05, entry + 0.15};
    rig_.actual.tcp->pose.position.x = entry + 0.05;
    rig_.actual.tcp->pose.position.y = entry + 0.15;
    if (during_execute)
      during_execute();
    massage_task::TechniqueSegmentDispatchResult result;
    result.accepted = result.raw_result.success = result.raw_result.recovery_succeeded = true;
    if (!missing_handoff)
    {
      auto handoff = rig_.handoff();
      handoff.task_id = request.task_id;
      handoff.revision = wrong_revision ? request.revision + 1U : request.revision;
      handoff.segment_id = current.segment_id;
      handoff.repetition = repetition;
      if (missing_release)
      {
        handoff.release_required = true;
        handoff.unloaded = false;
        handoff.separated = false;
      }
      result.handoff = handoff;
    }
    return result;
  }
  massage_task::PreparedTechniqueTask plan_flow_remaining(
      const massage_task::TechniqueTaskRequest &request, std::size_t index, std::size_t,
      const std::function<bool()> &) override
  {
    planned_from.push_back(index);
    massage_task::PreparedTechniqueTask result;
    result.accepted = !planning_fails;
    result.revision = request.revision;
    result.message = "offline whole-flow preplanning";
    return result;
  }
  bool cancel() override
  {
    ++cancel_calls;
    return true;
  }
  bool reset_after_segment() override
  {
    return true;
  }
  flow_test::Rig &rig_;
  bool planning_fails{false};
  std::vector<std::size_t> planned_from;
  bool unsupported{false};
  bool missing_path{false};
  bool wrong_destination{false};
  bool missing_handoff{false};
  bool wrong_revision{false};
  bool missing_release{false};
  std::size_t cancel_calls{0U};
  std::vector<std::string> calls;
  std::vector<std::uint64_t> revisions;
  std::function<void()> during_execute;
};

massage_task::TechniqueTaskResult run(massage_task::TechniqueTaskOrchestrator &orchestrator,
                                      const massage_task::TechniqueTaskRequest &request)
{
  massage_task::TechniqueTaskResult result;
  const auto started = orchestrator.start(request, {}, [&](const auto &value) { result = value; });
  EXPECT_TRUE(started.accepted) << started.message;
  orchestrator.wait();
  return result;
}
}  // namespace

TEST(TechniqueTaskFlow, CompleteSequenceTransitionsFromActualExitAndReturnsInitial)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  const auto result = run(orchestrator, task());
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_segments, 2U);
  EXPECT_TRUE(result.stop_confirmed);
  ASSERT_EQ(rig.plans.size(), 5U);
  const std::vector<double> expected{0.1, 0.3, 0.5, 0.8, 0.1};
  for (std::size_t index = 0U; index < expected.size(); ++index)
    EXPECT_DOUBLE_EQ(std::get<massage_motion::JointTarget>(rig.plans[index].target).positions[0],
                     expected[index]);
  EXPECT_DOUBLE_EQ(rig.plans[3].start_state->joint_state.position[0], 0.55);
}

TEST(TechniqueTaskFlow, FinalReturnFailureCannotComplete)
{
  flow_test::Rig rig;
  rig.on_execute = [&](const auto &request) {
    if (rig.executions.size() > 1U &&
        std::get<massage_motion::JointTarget>(request.motion_target).positions[0] == 0.1)
      rig.execution_fails = true;
  };
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  const auto result = run(orchestrator, task());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.completed_segments, 2U);
  EXPECT_NE(result.final_phase, massage_task::TechniqueTaskPhase::kCompleted);
}

TEST(TechniqueTaskFlow, EmptyTaskOnlyInitialAndConfirmation)
{
  flow_test::Rig rig;
  rig.config.ready_target.reset();
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  auto request = task();
  request.segments.clear();
  const auto result = run(orchestrator, request);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(rig.executions.size(), 1U);
  EXPECT_TRUE(result.stop_confirmed);
  EXPECT_EQ(std::get<massage_motion::JointTarget>(rig.executions[0].motion_target).positions,
            (std::vector<double>{0.1, 0.2}));
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST(TechniqueTaskFlow, EmptyTaskAlreadyInitialDoesNotMove)
{
  flow_test::Rig rig;
  rig.actual.state.joint_state.position = {0.1, 0.2};
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  auto request = task();
  request.segments.clear();
  const auto result = run(orchestrator, request);
  EXPECT_TRUE(result.success);
  EXPECT_FALSE(result.stop_confirmed);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(TechniqueTaskFlow, MissingCapabilityOrPathRejectedBeforeAnyMotion)
{
  for (bool capability : {false, true})
  {
    flow_test::Rig rig;
    auto dispatcher = std::make_shared<Dispatcher>(rig);
    dispatcher->unsupported = capability;
    dispatcher->missing_path = !capability;
    massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
    EXPECT_FALSE(run(orchestrator, task()).success);
    EXPECT_TRUE(rig.executions.empty());
    EXPECT_TRUE(dispatcher->calls.empty());
  }
}

TEST(TechniqueTaskFlow, MissingOrMismatchedHandoffBlocksTransitionAndReturn)
{
  for (int missing = 0; missing < 3; ++missing)
  {
    flow_test::Rig rig;
    auto dispatcher = std::make_shared<Dispatcher>(rig);
    dispatcher->missing_handoff = missing == 0;
    dispatcher->wrong_revision = missing == 1;
    dispatcher->missing_release = missing == 2;
    auto flow = rig.flow();
    massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
    const auto result = run(orchestrator, task());
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.recovery_required);
    EXPECT_TRUE(flow->blocked());
    EXPECT_EQ(dispatcher->calls.size(), 1U);
    EXPECT_EQ(rig.executions.size(), 3U);
  }
}

TEST(TechniqueTaskFlow, CancellationAfterTechniqueNeverStartsOrdinaryReturn)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  dispatcher->during_execute = [&] { EXPECT_TRUE(orchestrator.cancel()); };
  const auto result = run(orchestrator, task());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCanceled);
  EXPECT_EQ(dispatcher->calls.size(), 1U);
  EXPECT_EQ(rig.executions.size(), 3U);
}

TEST(TechniqueTaskFlow, InitialCancellationDoesNotMove)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  massage_task::TechniqueTaskResult result;
  ASSERT_TRUE(orchestrator.start(task(), {}, [&](const auto &value) { result = value; }, true).accepted);
  orchestrator.wait();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCanceled);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(TechniqueTaskFlow, TransitionTimeoutCannotRunNextTechniqueOrFinalReturn)
{
  flow_test::Rig rig;
  rig.config.operation_timeout_s = 0.01;
  rig.on_plan = [&](const auto &request) {
    if (std::get<massage_motion::JointTarget>(request.target).positions[0] == 0.8)
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
  };
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  const auto result = run(orchestrator, task());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(dispatcher->calls.size(), 1U);
  EXPECT_EQ(rig.executions.size(), 3U);
}

TEST(TechniqueTaskFlow, UpdatedNextSegmentUsesOneRevisionAndLocksDestination)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  bool updated = false;
  bool locked_check = false;
  massage_task::TechniqueTaskUpdateRequest update;
  update.task_id = task().task_id;
  update.expected_revision = 1U;
  update.first_replaced_segment = 1U;
  update.replacement_segments = {segment("replacement", 1.1)};
  dispatcher->during_execute = [&] {
    if (!updated)
    {
      std::string message;
      EXPECT_TRUE(orchestrator.update(update, &message)) << message;
      updated = true;
    }
  };
  rig.on_plan = [&](const auto &request) {
    if (std::get<massage_motion::JointTarget>(request.target).positions[0] == 1.1)
    {
      update.expected_revision = 2U;
      std::string message;
      EXPECT_FALSE(orchestrator.update(update, &message));
      EXPECT_NE(message.find("锁定"), std::string::npos);
      locked_check = true;
    }
  };
  const auto result = run(orchestrator, task());
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_TRUE(updated);
  EXPECT_TRUE(locked_check);
  EXPECT_EQ(result.task_revision, 2U);
  EXPECT_EQ(dispatcher->calls, (std::vector<std::string>{"push", "replacement"}));
  EXPECT_EQ(dispatcher->revisions, (std::vector<std::uint64_t>{1U, 2U}));
}

TEST(TechniqueTaskFlow, RemovingFollowingSegmentChoosesInitialAndLocksFinish)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  massage_task::TechniqueTaskUpdateRequest update;
  update.task_id = task().task_id;
  update.expected_revision = 1U;
  update.first_replaced_segment = 1U;
  dispatcher->during_execute = [&] {
    std::string message;
    EXPECT_TRUE(orchestrator.update(update, &message)) << message;
  };
  bool finish_locked = false;
  rig.on_plan = [&](const auto &request) {
    if (rig.plans.size() > 1U &&
        std::get<massage_motion::JointTarget>(request.target).positions[0] == 0.1)
    {
      update.expected_revision = 2U;
      update.replacement_segments = {segment("too_late", 1.1)};
      EXPECT_FALSE(orchestrator.update(update, nullptr));
      finish_locked = true;
    }
  };
  EXPECT_TRUE(run(orchestrator, task()).success);
  EXPECT_TRUE(finish_locked);
  EXPECT_EQ(dispatcher->calls.size(), 1U);
  EXPECT_EQ(rig.executions.size(), 4U);
}

TEST(TechniqueTaskFlow, SharedOwnerRejectsConcurrentManualMotion)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
  dispatcher->during_execute = [&] { EXPECT_FALSE(flow->acquire()); };
  EXPECT_TRUE(run(orchestrator, task()).success);
}

TEST(TechniqueTaskFlow, MissingReadyRejectsBeforeMovingToInitial)
{
  flow_test::Rig rig;
  rig.config.ready_target.reset();
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  EXPECT_FALSE(run(orchestrator, task()).success);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(TechniqueTaskFlow, CancellationFromEntryFeedbackDoesNotDispatchTechnique)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  massage_task::TechniqueTaskResult result;
  ASSERT_TRUE(orchestrator.start(task(), [&](const auto &value) {
    if (value.phase == massage_task::TechniqueTaskPhase::kRunning)
      EXPECT_TRUE(orchestrator.cancel());
  }, [&](const auto &value) { result = value; }).accepted);
  orchestrator.wait();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCanceled);
  EXPECT_TRUE(dispatcher->calls.empty());
  EXPECT_EQ(rig.executions.size(), 3U);
}

TEST(TechniqueTaskFlow, EnabledWholeTaskPreplanningRejectsBeforeFirstMotion)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  dispatcher->planning_fails = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true, {}, rig.flow());
  const auto result = run(orchestrator, task());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(dispatcher->planned_from, (std::vector<std::size_t>{0U}));
  EXPECT_TRUE(rig.plans.empty());
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST(TechniqueTaskFlow, InvalidLaterTransferRejectsWholeTaskBeforeInitialMovement)
{
  flow_test::Rig rig;
  rig.on_plan = [&](const auto &motion) {
    if (std::get<massage_motion::JointTarget>(motion.target).positions[0] == 0.8)
      rig.planning_fails = true;
  };
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true, {}, rig.flow());
  const auto result = run(orchestrator, task());
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST(TechniqueTaskFlow, WholeTaskPreplanningSucceedsAndKeepsOrderedExecution)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true, {}, rig.flow());
  const auto result = run(orchestrator, task());
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(dispatcher->planned_from, (std::vector<std::size_t>{0U}));
  EXPECT_EQ(dispatcher->calls, (std::vector<std::string>{"push", "next"}));
  EXPECT_EQ(rig.executions.size(), 5U);
  EXPECT_GT(rig.plans.size(), rig.executions.size());
}

TEST(TechniqueTaskFlow, IncompatibleTransferRejectsBeforeAnyMotionWithoutPreplanningFlag)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  dispatcher->wrong_destination = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, rig.flow());
  const auto result = run(orchestrator, task());
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST(TechniqueTaskFlow, WholeTaskUpdateReplansOnlyUnexecutedSuffix)
{
  flow_test::Rig rig;
  auto dispatcher = std::make_shared<Dispatcher>(rig);
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true, {}, rig.flow());
  bool updated = false;
  dispatcher->during_execute = [&] {
    if (updated)
      return;
    massage_task::TechniqueTaskUpdateRequest update;
    update.task_id = task().task_id;
    update.expected_revision = 1U;
    update.first_replaced_segment = 1U;
    update.replacement_segments = {segment("replacement", 1.1)};
    std::string message;
    ASSERT_TRUE(orchestrator.update(update, &message)) << message;
    updated = true;
  };
  const auto result = run(orchestrator, task());
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_segments, 2U);
  EXPECT_EQ(result.task_revision, 2U);
  EXPECT_EQ(dispatcher->planned_from, (std::vector<std::size_t>{0U, 1U}));
  EXPECT_EQ(dispatcher->calls, (std::vector<std::string>{"push", "replacement"}));
}
