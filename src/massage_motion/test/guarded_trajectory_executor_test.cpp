#include <memory>
#include <thread>
#include <chrono>

#include "gtest/gtest.h"

#include "massage_motion/guarded_trajectory_executor.hpp"

namespace massage_motion
{

namespace
{

class FakeExecutor : public ITrajectoryExecutor
{
public:
  ExecutionResult execute(const ExecutionRequest &) override
  {
    ++execute_calls;
    return {true, ExecutionError::kNone, 0, "done", ExecutionStatus::kSucceeded, {MotionSubmission::Submitted, StopEvidence::Confirmed}};
  }

  massage_motion::CancelRequestResult request_cancel() override
  {
    ++cancel_calls;
    return {massage_motion::CancelPropagation::Requested, massage_motion::ExecutionError::kNone, 0, "fake cancel requested"};
  }

  ExecutionStatus status() const override
  {
    return ExecutionStatus::kIdle;
  }

  ExecutionResponsibility execution_responsibility() const override
  {return pending ? ExecutionResponsibility::Pending : ExecutionResponsibility::None;}
  bool pending{false};
  int execute_calls{0};
  int cancel_calls{0};
};

}  // namespace

TEST(GuardedTrajectoryExecutorTest, DelegatesWhenPreconditionPasses)
{
  auto backend = std::make_shared<FakeExecutor>();
  GuardedTrajectoryExecutor executor(
    backend,
    []() {return ExecutionValidationResult{true, ExecutionError::kNone, "ready"};});

  ExecutionRequest request;
  request.timeout = 1.0;
  const auto result = executor.execute(request);

  EXPECT_TRUE(result.success);
  EXPECT_EQ(backend->execute_calls, 1);
  EXPECT_TRUE(executor.cancel());
  EXPECT_EQ(backend->cancel_calls, 1);
}

TEST(GuardedTrajectoryExecutorTest, CancelDuringPreconditionNeverSubmits)
{
  auto backend = std::make_shared<FakeExecutor>();
  ExecutionRequest request;
  request.timeout = 1.0;
  request.cancellation = std::make_shared<ExecutionCancellation>();
  GuardedTrajectoryExecutor executor(backend, [&] {
    request.cancellation->cancel();
    return ExecutionValidationResult{true, ExecutionError::kNone, "ready"};
  });
  EXPECT_EQ(executor.execute(request).error, ExecutionError::kCanceled);
  EXPECT_EQ(backend->execute_calls, 0);
  bool submitted = false;
  EXPECT_FALSE(request.cancellation->submit([&] {submitted = true;}));
  EXPECT_FALSE(submitted);
}

TEST(GuardedTrajectoryExecutorTest, RejectsBeforeBackendExecution)
{
  auto backend = std::make_shared<FakeExecutor>();
  GuardedTrajectoryExecutor executor(
    backend,
    []()
    {
      return ExecutionValidationResult{
        false, ExecutionError::kRejected, "robot state changed"};
    });

  ExecutionRequest request;
  request.timeout = 1.0;
  const auto result = executor.execute(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, ExecutionError::kRejected);
  EXPECT_EQ(backend->execute_calls, 0);
}

TEST(GuardedTrajectoryExecutorTest, ExhaustedPreparationNeverCallsBackend)
{
  auto backend = std::make_shared<FakeExecutor>();
  GuardedTrajectoryExecutor executor(backend, [] {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    return ExecutionValidationResult{true, ExecutionError::kNone, "ready"};
  });
  ExecutionRequest request;
  request.timeout = 0.005;
  const auto result = executor.execute(request);
  EXPECT_EQ(result.error, ExecutionError::kTimeout);
  EXPECT_EQ(backend->execute_calls, 0);
}

TEST(GuardedTrajectoryExecutorTest, RequestPreconditionReceivesSessionCancellationAndBudget)
{
  auto backend = std::make_shared<FakeExecutor>();
  ExecutionRequest request;
  request.timeout = 1.0;
  request.cancellation = std::make_shared<ExecutionCancellation>();
  GuardedTrajectoryExecutor executor(backend, [&](const ExecutionRequest &incoming) {
    EXPECT_EQ(incoming.cancellation, request.cancellation);
    EXPECT_EQ(incoming.timeout, request.timeout);
    incoming.cancellation->cancel();
    return ExecutionValidationResult{true, ExecutionError::kNone, "ready"};
  });
  EXPECT_EQ(executor.execute(request).error, ExecutionError::kCanceled);
  EXPECT_EQ(backend->execute_calls, 0);
}

TEST(GuardedTrajectoryExecutorTest, EmptyLegacyPreconditionStillRejectsWithoutSubmitting)
{
  auto backend = std::make_shared<FakeExecutor>();
  GuardedTrajectoryExecutor executor(backend, ExecutionPrecondition{});
  ExecutionRequest request;
  request.timeout = 1.0;
  EXPECT_EQ(executor.execute(request).error, ExecutionError::kBackendUnavailable);
  EXPECT_EQ(backend->execute_calls, 0);
}

}  // namespace massage_motion

TEST(GuardedResponsibility, PrecheckRejectionProjectsLiveDelegateGateAfterReconciliation)
{
  using namespace massage_motion;
  auto backend = std::make_shared<FakeExecutor>();
  GuardedTrajectoryExecutor executor(backend, [] {
    return ExecutionValidationResult{false, ExecutionError::kRejected, "precheck blocked"};
  });
  ExecutionRequest request; request.timeout = 1.0;
  backend->pending = true;
  const auto busy = executor.execute(request);
  EXPECT_EQ(busy.evidence.submission, MotionSubmission::NotSubmitted);
  EXPECT_EQ(busy.evidence.stop, StopEvidence::Unobserved);
  EXPECT_EQ(busy.responsibility, ExecutionResponsibility::Pending);
  backend->pending = false; // Actual backend late completion / explicit recovery.
  const auto clean = executor.execute(request);
  EXPECT_EQ(clean.responsibility, ExecutionResponsibility::None);
  EXPECT_FALSE(clean.stop_confirmed());
  EXPECT_EQ(backend->execute_calls, 0);
}
