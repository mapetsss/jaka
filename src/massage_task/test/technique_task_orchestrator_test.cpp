#include <condition_variable>
#include <deque>
#include <future>
#include <limits>
#include <mutex>
#include <thread>
#include <stdexcept>

#include "gtest/gtest.h"

#include "massage_task/technique_task_orchestrator.hpp"

namespace
{

massage_task::TechniqueSegment segment(
  const std::string & id, massage_motion::TechniquePathType type)
{
  massage_task::TechniqueSegment value;
  value.segment_id = id;
  value.technique = type;
  value.work_point.target_id = id + "_target";
  value.work_point.frame_id = "world";
  value.work_point.position.x = 0.75;
  value.work_point.position.y = -0.02;
  value.work_point.position.z = 0.106382015840;
  value.direction.profile = "world_z_y";
  value.direction.surface_normal.z = 1.0;
  value.direction.tangent_direction.y = 1.0;

  if (type == massage_motion::TechniquePathType::kPush)
  {
    massage_motion::PushPathRequest parameters;
    parameters.direction_y = 1.0;
    parameters.length = 0.08;
    parameters.speed = 0.005;
    parameters.sample_period = 0.02;
    parameters.maximum_speed = 0.01;
    value.parameters = parameters;
  }
  else if (type == massage_motion::TechniquePathType::kPress)
  {
    massage_motion::PressPathRequest parameters;
    parameters.stroke = 0.004;
    parameters.cycle_duration = 3.0;
    parameters.cycles = 1U;
    parameters.sample_period = 0.02;
    parameters.maximum_speed = 0.01;
    value.parameters = parameters;
  }
  else
  {
    massage_motion::KneadPathRequest parameters;
    parameters.initial_direction_x = 1.0;
    parameters.radius = 0.01;
    parameters.cycle_duration = 4.0;
    parameters.cycles = 1U;
    parameters.sample_period = 0.02;
    parameters.maximum_speed = 0.02;
    value.parameters = parameters;
  }
  return value;
}

massage_task::TechniqueTaskRequest task_with_two_segments()
{
  massage_task::TechniqueTaskRequest task;
  task.task_id = "orchestrator_test";
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kPlanOnly;
  task.segments = {
    segment("first", massage_motion::TechniquePathType::kPush),
    segment("second", massage_motion::TechniquePathType::kPress)};
  return task;
}

massage_task::TechniqueTaskRequest free_space_task()
{
  auto task = task_with_two_segments();
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  task.execute = true;
  return task;
}

class FakeDispatcher final : public massage_task::ITechniqueSegmentDispatcher
{
public:
  massage_task::PreparedTechniqueTask plan_remaining(
    const massage_task::TechniqueTaskRequest & task,
    std::size_t first_segment, std::size_t first_repetition,
    const std::function<bool()> &) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    plan_calls.push_back({task.revision, first_segment, first_repetition});
    events.push_back("plan");
    massage_task::PreparedTechniqueTask result;
    if (fail_preplanning)
    {
      result.message = "planning failed before execution";
      result.raw_result.error = massage_task::MassageTaskError::kPlanningFailed;
      result.raw_result.recovery_succeeded = true;
      return result;
    }
    result.accepted = true;
    result.revision = task.revision;
    for (std::size_t index = first_segment; index < task.segments.size(); ++index)
    {
      for (std::size_t repetition = index == first_segment ? first_repetition : 0U;
        repetition < task.segments[index].repetitions; ++repetition)
      {
        auto cache = std::make_shared<massage_task::TaskPlanCache>();
        cache->task_id = task.task_id;
        cache->revision = task.revision;
        cache->segment_id = task.segments[index].segment_id;
        cache->repetition_index = repetition;
        result.segments[{index, repetition}] = cache;
      }
    }
    return result;
  }

  massage_task::TechniqueSegmentDispatchResult execute(
    const massage_task::TechniqueTaskRequest & task,
    const massage_task::TechniqueSegment & segment,
    std::size_t, massage_task::TechniqueSegmentExecutionOptions options = {}) override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (options.cache) ++cache_received;
    if (throw_execute) throw std::runtime_error("执行替身异常");
    calls.push_back({task.revision, segment.segment_id});
    if (const auto * knead = std::get_if<massage_motion::KneadPathRequest>(
        &segment.parameters))
      dispatched_knead_cycles.push_back(knead->cycles);
    if (const auto * press = std::get_if<massage_motion::PressPathRequest>(&segment.parameters))
      dispatched_press_holds.push_back(press->hold_duration);
    events.push_back("execute");
    entered = true;
    condition.notify_all();
    if (block_first && !first_blocked)
    {
      first_blocked = true;
      condition.wait(lock, [&]() {return released || canceled;});
    }
    massage_task::TechniqueSegmentDispatchResult result;
    if (fail_once && !failed_once)
    {
      failed_once = true;
      needs_reset = true;
      result.message = "planning failed";
      result.raw_result.final_state = massage_task::MassageTaskState::kFault;
      result.raw_result.error = massage_task::MassageTaskError::kPlanningFailed;
      result.raw_result.recovery_attempted = true;
      result.raw_result.recovery_succeeded = true;
      result.raw_result.last_execution_result.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
      return result;
    }
    if (needs_reset)
    {
      result.message = "state machine is not idle";
      result.raw_result.error = massage_task::MassageTaskError::kBusy;
      return result;
    }
    result.accepted = !canceled;
    result.message = canceled ? "canceled" : "completed";
    result.raw_result.success = !canceled;
    result.raw_result.final_state = canceled ?
      massage_task::MassageTaskState::kCanceled :
      massage_task::MassageTaskState::kComplete;
    result.raw_result.error = canceled ?
      massage_task::MassageTaskError::kCanceled :
      massage_task::MassageTaskError::kNone;
    result.raw_result.recovery_attempted = canceled;
    result.raw_result.recovery_succeeded = true;
    result.raw_result.last_execution_result.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
    lock.unlock();
    if (options.on_cycle_completed && report_cycle) options.on_cycle_completed(1U);
    if (options.decide_return_to_standby && task.execution_mode ==
      massage_task::TechniqueTaskExecutionMode::kFreeSpace)
      returned_to_standby.push_back(options.decide_return_to_standby());
    if (invalidate_first_cache && options.cache && cache_received == 1)
      options.cache->invalidated.store(true);
    return result;
  }

  bool cancel() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++cancel_calls;
    canceled = true;
    condition.notify_all();
    return true;
  }

  bool reset_after_segment() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++reset_calls;
    if (!reset_succeeds) return false;
    needs_reset = false;
    released = false;
    entered = false;
    return true;
  }

  void wait_until_entered()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ASSERT_TRUE(condition.wait_for(
      lock, std::chrono::seconds(2), [&]() {return entered;}));
  }

  void release()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    released = true;
    condition.notify_all();
  }

  std::vector<bool> returned_to_standby;
  bool block_first{false};
  bool fail_once{false};
  bool reset_succeeds{true};
  bool invalidate_first_cache{false};
  bool fail_preplanning{false};
  bool report_cycle{false};
  bool throw_execute{false};
  bool throw_recovery{false};
  int recovery_calls{0};

  bool recovery_matches(const std::string &, std::uint64_t, const std::string &) const override
  {
    return true;
  }

  massage_task::MassageTaskResult recover_contact(
    const std::string &, std::uint64_t, const std::string &,
    const std::function<void(const massage_msgs::msg::PressContactState &)> & feedback) override
  {
    ++recovery_calls;
    if (throw_recovery) throw std::runtime_error("恢复替身异常");
    if (feedback) feedback(massage_msgs::msg::PressContactState());
    massage_task::MassageTaskResult result;
    result.success = true;
    result.recovery_succeeded = true;
    result.last_execution_result.evidence = {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed};
    return result;
  }

  struct Call
  {
    std::uint64_t revision;
    std::string segment_id;
  };
  std::vector<Call> calls;
  std::vector<std::size_t> dispatched_knead_cycles;
  std::vector<double> dispatched_press_holds;
  struct PlanCall
  {
    std::uint64_t revision;
    std::size_t segment_index;
    std::size_t repetition_index;
  };
  std::vector<PlanCall> plan_calls;
  std::vector<std::string> events;
  int cancel_calls{0};
  int reset_calls{0};
  int cache_received{0};

private:
  std::mutex mutex_;
  std::condition_variable condition;
  bool entered{false};
  bool released{false};
  bool canceled{false};
  bool first_blocked{false};
  bool failed_once{false};
  bool needs_reset{false};
};

}  // 匿名命名空间

TEST(TechniqueTaskOrchestratorTest, InitialCancelNeverDispatches)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(task_with_two_segments(), {},
    [&](const auto & result) {promise.set_value(result);}, true).accepted);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto result = future.get();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCanceled);
  EXPECT_TRUE(result.recovery_confirmed);
  EXPECT_FALSE(result.recovery_required);
  EXPECT_FALSE(result.stop_confirmed);
  orchestrator.wait();
  EXPECT_TRUE(dispatcher->calls.empty());
  EXPECT_TRUE(dispatcher->plan_calls.empty());
  EXPECT_EQ(dispatcher->reset_calls, 0);
}

TEST(TechniqueTaskOrchestratorTest, InitialRecoveryCancelNeverReleasesContact)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.recover_contact("blocked_task", 7U, "lease", {},
    [&](const auto & result) {promise.set_value(result);}, true));
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto result = future.get();
  orchestrator.wait();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCanceled);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_EQ(result.task_id, "blocked_task");
  EXPECT_EQ(result.task_revision, 7U);
  EXPECT_EQ(dispatcher->recovery_calls, 0);
}

TEST(TechniqueTaskOrchestratorTest, OldCycleFeedbackCannotRollBackAcceptedRevision)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  dispatcher->report_cycle = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = free_space_task();
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  std::vector<massage_task::TechniqueTaskFeedback> observations;
  ASSERT_TRUE(orchestrator.start(task,
    [&](const auto & value) {observations.push_back(value);},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  dispatcher->wait_until_entered();
  massage_task::TechniqueTaskUpdateRequest update;
  update.task_id = task.task_id;
  update.first_replaced_segment = 1U;
  update.replacement_segments = {segment("new_second", massage_motion::TechniquePathType::kPress)};
  std::string message;
  std::uint64_t applied = 0U;
  EXPECT_TRUE(orchestrator.update(update, &message, &applied)) << message;
  EXPECT_EQ(applied, 1U);
  const auto running = orchestrator.snapshot();
  EXPECT_TRUE(running.active);
  EXPECT_EQ(running.feedback.task_revision, 1U);
  dispatcher->release();
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto result = future.get();
  orchestrator.wait();
  bool saw_old_segment_cycle = false;
  for (const auto & value : observations)
  {
    if (value.current_segment_id == "first" && value.completed_cycles == 1U)
    {
      saw_old_segment_cycle = true;
      EXPECT_EQ(value.task_revision, 1U);
    }
  }
  EXPECT_TRUE(saw_old_segment_cycle);
  EXPECT_EQ(result.completed_cycles, 2U);
  EXPECT_EQ(result.planned_cycles, 0U);
  EXPECT_EQ(result.task_revision, 1U);
  const auto terminal = orchestrator.snapshot();
  EXPECT_FALSE(terminal.active);
  EXPECT_EQ(terminal.feedback.phase, result.final_phase);
  EXPECT_EQ(terminal.feedback.task_revision, 1U);
}

TEST(TechniqueTaskOrchestratorTest, RevisionOverflowDoesNotChangeActiveRequest)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  task.revision = std::numeric_limits<std::uint64_t>::max();
  ASSERT_TRUE(orchestrator.start(task).accepted);
  dispatcher->wait_until_entered();
  massage_task::TechniqueTaskUpdateRequest update;
  update.task_id = task.task_id;
  update.expected_revision = task.revision;
  update.first_replaced_segment = 1U;
  update.replacement_segments = {segment("new_second", massage_motion::TechniquePathType::kPress)};
  std::string message;
  EXPECT_FALSE(orchestrator.update(update, &message));
  EXPECT_EQ(orchestrator.feedback().task_revision, task.revision);
  dispatcher->release();
  orchestrator.wait();
}

TEST(TechniqueTaskOrchestratorTest, ExecuteExceptionRequestsStopAndBlocksNextTask)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->throw_execute = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  auto task = task_with_two_segments();
  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto result = future.get();
  orchestrator.wait();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kBlocked);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_FALSE(result.stop_confirmed);
  EXPECT_FALSE(result.recovery_confirmed);
  EXPECT_EQ(dispatcher->cancel_calls, 1);
  EXPECT_EQ(result.task_id, task.task_id);
  EXPECT_FALSE(orchestrator.start(task).accepted);
}

TEST(TechniqueTaskOrchestratorTest, FeedbackExceptionNeverEscapesWorker)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(task_with_two_segments(),
    [](const auto &) {throw std::runtime_error("反馈回调异常");},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(future.get().final_phase, massage_task::TechniqueTaskPhase::kBlocked);
  orchestrator.wait();
  EXPECT_TRUE(dispatcher->calls.empty());
  EXPECT_EQ(dispatcher->cancel_calls, 1);
}

TEST(TechniqueTaskOrchestratorTest, RecoveryExceptionUsesSameBlockedTerminal)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->throw_recovery = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.recover_contact("blocked_task", 9U, "lease", {},
    [&](const auto & result) {promise.set_value(result);}));
  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  const auto result = future.get();
  orchestrator.wait();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kBlocked);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_FALSE(result.stop_confirmed);
  EXPECT_EQ(result.task_id, "blocked_task");
  EXPECT_EQ(result.task_revision, 9U);
  EXPECT_EQ(dispatcher->cancel_calls, 1);
}

TEST(TechniqueTaskOrchestratorTest, TerminalCallbackExceptionIsNotRetried)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  unsigned int callback_calls = 0U;
  auto task = task_with_two_segments();
  ASSERT_TRUE(orchestrator.start(task, {}, [&](const auto &) {
    ++callback_calls;
    throw std::runtime_error("终态回调异常");
  }).accepted);
  orchestrator.wait();
  EXPECT_EQ(callback_calls, 1U);
  EXPECT_FALSE(orchestrator.snapshot().active);
  EXPECT_EQ(orchestrator.feedback().phase, massage_task::TechniqueTaskPhase::kBlocked);
  EXPECT_FALSE(orchestrator.start(task).accepted);
}

TEST(TechniqueTaskOrchestratorTest, RunsSegmentsThroughOneDispatcher)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();

  const auto accepted = orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      promise.set_value(result);
    });
  ASSERT_TRUE(accepted.accepted) << accepted.message;

  const auto result = future.get();
  orchestrator.wait();

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCompleted);
  EXPECT_EQ(result.completed_segments, 0U);
  EXPECT_EQ(result.completed_repetitions, 0U);
  EXPECT_EQ(dispatcher->calls.size(), 2U);
  EXPECT_EQ(dispatcher->reset_calls, 2);
}

TEST(TechniqueTaskOrchestratorTest, ResidentNodeCanStartNextTaskAfterCompletion)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  std::promise<massage_task::TechniqueTaskResult> first_promise;
  auto first_future = first_promise.get_future();

  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      first_promise.set_value(result);
    }).accepted);
  ASSERT_TRUE(first_future.get().success);

  std::promise<massage_task::TechniqueTaskResult> second_promise;
  auto second_future = second_promise.get_future();
  const auto second = orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      second_promise.set_value(result);
    });
  ASSERT_TRUE(second.accepted) << second.message;
  EXPECT_TRUE(second_future.get().success);
  orchestrator.wait();
}

TEST(TechniqueTaskOrchestratorTest, RecoveredFailureResetsBeforeNextTask)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->fail_once = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  task.segments.resize(1U);
  std::promise<massage_task::TechniqueTaskResult> first_promise;
  auto first_future = first_promise.get_future();

  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      first_promise.set_value(result);
    }).accepted);
  const auto first = first_future.get();
  EXPECT_FALSE(first.success);
  EXPECT_EQ(first.final_phase, massage_task::TechniqueTaskPhase::kFailed);
  EXPECT_TRUE(first.recovery_confirmed);
  EXPECT_FALSE(first.recovery_required);
  EXPECT_EQ(dispatcher->reset_calls, 1);

  std::promise<massage_task::TechniqueTaskResult> second_promise;
  auto second_future = second_promise.get_future();
  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      second_promise.set_value(result);
    }).accepted);
  EXPECT_TRUE(second_future.get().success);
  orchestrator.wait();
  EXPECT_EQ(dispatcher->calls.size(), 2U);
}

TEST(TechniqueTaskOrchestratorTest, FailedResetBlocksRecoveredFailure)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->fail_once = true;
  dispatcher->reset_succeeds = false;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  task.segments.resize(1U);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();

  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      promise.set_value(result);
    }).accepted);
  const auto result = future.get();
  orchestrator.wait();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kBlocked);
  EXPECT_FALSE(result.recovery_confirmed);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_EQ(dispatcher->reset_calls, 1);
}

TEST(TechniqueTaskOrchestratorTest, UpdatesOnlyFutureSegmentsAndBumpsRevision)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();

  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      promise.set_value(result);
    }).accepted);
  dispatcher->wait_until_entered();

  massage_task::TechniqueTaskUpdateRequest current_update;
  current_update.task_id = task.task_id;
  current_update.first_replaced_segment = 0U;
  current_update.replacement_segments = {
    segment("replacement", massage_motion::TechniquePathType::kKnead)};
  std::string message;
  EXPECT_FALSE(orchestrator.update(current_update, &message));

  massage_task::TechniqueTaskUpdateRequest future_update = current_update;
  future_update.first_replaced_segment = 1U;
  EXPECT_TRUE(orchestrator.update(future_update, &message)) << message;
  dispatcher->release();
  dispatcher->wait_until_entered();
  dispatcher->release();
  const auto result = future.get();
  orchestrator.wait();

  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.task_revision, 1U);
  ASSERT_EQ(dispatcher->calls.size(), 2U);
  EXPECT_EQ(dispatcher->calls[0].segment_id, "first");
  EXPECT_EQ(dispatcher->calls[1].segment_id, "replacement");
  EXPECT_EQ(dispatcher->calls[1].revision, 1U);
}

TEST(TechniqueTaskOrchestratorTest, CancelPropagatesWithoutRunningNextSegment)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = task_with_two_segments();
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();

  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const massage_task::TechniqueTaskResult & result) {
      promise.set_value(result);
    }).accepted);
  dispatcher->wait_until_entered();
  EXPECT_TRUE(orchestrator.cancel());
  const auto result = future.get();
  orchestrator.wait();

  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kCanceled);
  EXPECT_EQ(dispatcher->cancel_calls, 1);
  EXPECT_EQ(dispatcher->calls.size(), 1U);
}

TEST(TechniqueTaskOrchestratorTest, DisabledWholeTaskPlanningUsesNormalDispatch)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(free_space_task(), {}, [&](const auto & result) {
    promise.set_value(result);
  }).accepted);
  EXPECT_TRUE(future.get().success);
  orchestrator.wait();
  EXPECT_TRUE(dispatcher->plan_calls.empty());
  EXPECT_EQ(dispatcher->cache_received, 0);
  EXPECT_EQ(dispatcher->events, (std::vector<std::string>{"execute", "execute"}));
}

TEST(TechniqueTaskOrchestratorTest, WholeTaskPlanPrecedesEveryMovement)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(free_space_task(), {},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  EXPECT_TRUE(future.get().success);
  orchestrator.wait();
  ASSERT_EQ(dispatcher->plan_calls.size(), 1U);
  EXPECT_EQ(dispatcher->plan_calls.front().segment_index, 0U);
  EXPECT_EQ(dispatcher->cache_received, 2);
  ASSERT_EQ(dispatcher->events.size(), 3U);
  EXPECT_EQ(dispatcher->events[0], "plan");
  EXPECT_EQ(dispatcher->events[1], "execute");
  EXPECT_EQ(dispatcher->events[2], "execute");
}

TEST(TechniqueTaskOrchestratorTest, UpdatedSuffixIsReplannedAtBoundary)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true);
  auto task = free_space_task();
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  dispatcher->wait_until_entered();
  massage_task::TechniqueTaskUpdateRequest update;
  update.task_id = task.task_id;
  update.first_replaced_segment = 1U;
  update.replacement_segments = {
    segment("new_second", massage_motion::TechniquePathType::kKnead)};
  std::get<massage_motion::KneadPathRequest>(
    update.replacement_segments.front().parameters).cycles = 5U;
  std::string message;
  ASSERT_TRUE(orchestrator.update(update, &message)) << message;
  dispatcher->release();
  EXPECT_TRUE(future.get().success);
  orchestrator.wait();
  ASSERT_EQ(dispatcher->plan_calls.size(), 2U);
  EXPECT_EQ(dispatcher->plan_calls[0].revision, 0U);
  EXPECT_EQ(dispatcher->plan_calls[1].revision, 1U);
  EXPECT_EQ(dispatcher->plan_calls[1].segment_index, 1U);
  ASSERT_EQ(dispatcher->calls.size(), 2U);
  EXPECT_EQ(dispatcher->calls[1].segment_id, "new_second");
  EXPECT_EQ(dispatcher->dispatched_knead_cycles,
    (std::vector<std::size_t>{5U}));
}

TEST(TechniqueTaskOrchestratorTest, InvalidatedPlanReplansRemainingSuffix)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->invalidate_first_cache = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(free_space_task(), {},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  EXPECT_TRUE(future.get().success);
  orchestrator.wait();
  ASSERT_EQ(dispatcher->plan_calls.size(), 2U);
  EXPECT_EQ(dispatcher->plan_calls[1].segment_index, 1U);
  EXPECT_EQ(dispatcher->cache_received, 2);
}

TEST(TechniqueTaskOrchestratorTest, InvalidatedRepetitionReplansFromNextRepetition)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->invalidate_first_cache = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true);
  auto task = free_space_task();
  task.segments.front().repetitions = 2U;
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(task, {},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  EXPECT_TRUE(future.get().success);
  orchestrator.wait();
  ASSERT_EQ(dispatcher->plan_calls.size(), 2U);
  EXPECT_EQ(dispatcher->plan_calls[1].segment_index, 0U);
  EXPECT_EQ(dispatcher->plan_calls[1].repetition_index, 1U);
  EXPECT_EQ(dispatcher->cache_received, 3);
}

TEST(TechniqueTaskOrchestratorTest, WholeTaskPlanningFailureSendsNoMovement)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->fail_preplanning = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher, true);
  std::promise<massage_task::TechniqueTaskResult> promise;
  auto future = promise.get_future();
  ASSERT_TRUE(orchestrator.start(free_space_task(), {},
    [&](const auto & result) {promise.set_value(result);}).accepted);
  const auto result = future.get();
  orchestrator.wait();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kFailed);
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST(TechniqueTaskOrchestratorTest, HoldUpdateLocksCurrentAndRebuildsFutureSuffix)
{
  auto dispatcher=std::make_shared<FakeDispatcher>();dispatcher->block_first=true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher,true);
  auto task=free_space_task();task.segments[0]=segment("current",massage_motion::TechniquePathType::kPress);
  std::get<massage_motion::PressPathRequest>(task.segments[0].parameters).hold_duration=2;
  std::promise<massage_task::TechniqueTaskResult> promise;auto result=promise.get_future();
  ASSERT_TRUE(orchestrator.start(task,{},[&](const auto & r){promise.set_value(r);}).accepted);
  dispatcher->wait_until_entered();
  massage_task::TechniqueTaskUpdateRequest update;update.task_id=task.task_id;
  update.replacement_segments={segment("updated",massage_motion::TechniquePathType::kPress)};
  std::get<massage_motion::PressPathRequest>(update.replacement_segments[0].parameters).hold_duration=5;
  std::string message;update.first_replaced_segment=0;
  EXPECT_FALSE(orchestrator.update(update,&message));
  update.first_replaced_segment=1;ASSERT_TRUE(orchestrator.update(update,&message)) << message;
  dispatcher->release();EXPECT_TRUE(result.get().success);orchestrator.wait();
  ASSERT_EQ(dispatcher->plan_calls.size(),2U);EXPECT_EQ(dispatcher->plan_calls[1].revision,1U);
  EXPECT_EQ(dispatcher->dispatched_press_holds,(std::vector<double>{2,5}));
}

TEST(TechniqueTaskOrchestratorTest, DeletedFutureSuffixReturnsCurrentSegmentToStandby)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  const auto task = free_space_task();
  massage_task::TechniqueTaskResult result;
  ASSERT_TRUE(orchestrator.start(task, {}, [&](const auto & value) {result = value;}).accepted);
  dispatcher->wait_until_entered();
  massage_task::TechniqueTaskUpdateRequest update;
  update.task_id = task.task_id;
  update.first_replaced_segment = 1U;
  ASSERT_TRUE(orchestrator.update(update, nullptr));
  dispatcher->release();
  orchestrator.wait();
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.task_revision, 1U);
  EXPECT_EQ(result.completed_segments, 1U);
  EXPECT_EQ(dispatcher->returned_to_standby, (std::vector<bool>{true}));
}

TEST(TechniqueTaskOrchestratorTest, SuccessAndBoundaryCancelPreserveBackendConfirmations)
{
  for (const bool cancel_at_boundary : {false, true})
  {
    auto dispatcher = std::make_shared<FakeDispatcher>();
    massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
    massage_task::TechniqueTaskResult result;
    ASSERT_TRUE(orchestrator.start(free_space_task(), [&](const auto & feedback) {
      if (cancel_at_boundary && feedback.phase == massage_task::TechniqueTaskPhase::kTransition)
      {
        EXPECT_TRUE(orchestrator.cancel());
      }
    }, [&](const auto & value) {result = value;}).accepted);
    orchestrator.wait();
    EXPECT_EQ(result.success, !cancel_at_boundary);
    EXPECT_TRUE(result.stop_confirmed);
    EXPECT_TRUE(result.recovery_confirmed);
    EXPECT_FALSE(result.recovery_required);
    EXPECT_EQ(dispatcher->calls.size(), cancel_at_boundary ? 1U : 2U);
  }
}

TEST(TechniqueTaskOrchestratorTest, RecoveryRejectsUpdatesAndDoesNotReuseOldProgress)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  auto task = free_space_task();
  ASSERT_TRUE(orchestrator.start(task).accepted);
  orchestrator.wait();
  ASSERT_EQ(orchestrator.feedback().completed_segments, 2U);
  bool observed = false;
  ASSERT_TRUE(orchestrator.recover_contact(task.task_id, task.revision, "lease",
    [&](const auto & feedback) {
      observed = true;
      EXPECT_EQ(feedback.completed_segments, 0U);
      massage_task::TechniqueTaskUpdateRequest update;
      update.task_id = task.task_id;
      update.expected_revision = task.revision;
      update.first_replaced_segment = 1U;
      EXPECT_FALSE(orchestrator.update(update, nullptr));
    }, {}));
  orchestrator.wait();
  EXPECT_TRUE(observed);
}

TEST(TechniqueTaskOrchestratorTest, WorkPointExpiringBehindEarlierSegmentIsNeverDispatched)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->block_first = true;
  auto task = task_with_two_segments();
  rclcpp::Clock clock(RCL_SYSTEM_TIME);
  task.segments[1].work_point.stamp = clock.now();
  task.segments[1].work_point.validity_seconds = .1;
  massage_task::TechniqueTaskOrchestrator orchestrator(dispatcher);
  std::promise<massage_task::TechniqueTaskResult> promise;
  ASSERT_TRUE(orchestrator.start(task, {}, [&](const auto &value){promise.set_value(value);}).accepted);
  dispatcher->wait_until_entered();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  dispatcher->release();
  orchestrator.wait();
  const auto result = promise.get_future().get();
  EXPECT_EQ(result.final_phase, massage_task::TechniqueTaskPhase::kFailed);
  EXPECT_NE(result.message.find("过期"), std::string::npos);
  ASSERT_EQ(dispatcher->calls.size(), 1U);
}
