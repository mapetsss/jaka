#include <memory>
#include <atomic>
#include <future>
#include <functional>
#include <stdexcept>

#include "gtest/gtest.h"

#include "massage_motion/hybrid_trajectory_executor.hpp"

namespace
{

class FakeExecutor final : public massage_motion::ITrajectoryExecutor
{
public:
  massage_motion::ExecutionResult execute(
    const massage_motion::ExecutionRequest &) override
  {
    ++calls;
    if (on_execute) on_execute();
    if (throw_execute) throw std::runtime_error("uncertain backend exception");
    if (reject_before_send || pending_before_request) return {false,
      massage_motion::ExecutionError::kRejected, 0, "not submitted",
      massage_motion::ExecutionStatus::kFailed,
      {massage_motion::MotionSubmission::NotSubmitted, massage_motion::StopEvidence::Unobserved},
      execution_responsibility()};
    if (unknown_stop) return {false, massage_motion::ExecutionError::kTimeout, 0,
      "unknown stop", massage_motion::ExecutionStatus::kTimedOut,
      {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Unconfirmed}, massage_motion::ExecutionResponsibility::Pending};
    return {
      true, massage_motion::ExecutionError::kNone, 0, "ok",
      massage_motion::ExecutionStatus::kSucceeded,
      {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed}};
  }
  massage_motion::CancelRequestResult request_cancel() override
  {
    return {massage_motion::CancelPropagation::PropagationFailed, massage_motion::ExecutionError::kBackendUnavailable, 17,
      "backend cancellation channel unavailable"};
  }
  massage_motion::ExecutionStatus status() const override
  {
    return massage_motion::ExecutionStatus::kSucceeded;
  }
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {++gate_queries; return unknown_stop || pending_before_request ? massage_motion::ExecutionResponsibility::Pending :
    massage_motion::ExecutionResponsibility::None;}
  mutable std::atomic_uint gate_queries{0};
  std::function<void()> on_execute;
  bool throw_execute{false};
  bool reject_before_send{false}, pending_before_request{false};
  int calls{0};
  bool unknown_stop{false};
};

TEST(HybridTrajectoryExecutorTest, RoutesOnlySemanticPtpToNativeBackend)
{
  auto native = std::make_shared<FakeExecutor>();
  auto moveit = std::make_shared<FakeExecutor>();
  massage_motion::HybridTrajectoryExecutor hybrid(native, moveit);

  massage_motion::ExecutionRequest ptp;
  ptp.has_motion_semantics = true;
  ptp.motion_type = massage_motion::MotionType::kPtp;
  EXPECT_TRUE(hybrid.execute(ptp).success);

  massage_motion::ExecutionRequest lin;
  lin.has_motion_semantics = true;
  lin.motion_type = massage_motion::MotionType::kLin;
  EXPECT_TRUE(hybrid.execute(lin).success);

  massage_motion::ExecutionRequest unspecified;
  EXPECT_TRUE(hybrid.execute(unspecified).success);

  EXPECT_EQ(native->calls, 1);
  EXPECT_EQ(moveit->calls, 2);
}

TEST(HybridTrajectoryExecutorTest, UnconfirmedStopBlocksSwitchToAnotherBackend)
{
  auto native = std::make_shared<FakeExecutor>();
  auto moveit = std::make_shared<FakeExecutor>();
  native->unknown_stop = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, moveit);
  massage_motion::ExecutionRequest request;
  request.has_motion_semantics = true;
  request.motion_type = massage_motion::MotionType::kPtp;
  EXPECT_FALSE(hybrid.execute(request).stop_confirmed());
  request.motion_type = massage_motion::MotionType::kLin;
  EXPECT_FALSE(hybrid.execute(request).stop_confirmed());
  EXPECT_EQ(moveit->calls, 0);
}

}  // namespace

TEST(HybridCancellation, RetainedBackendPreservesFailureDetails)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  native->unknown_stop = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request;
  request.has_motion_semantics = true;
  ASSERT_FALSE(hybrid.execute(request).stop_confirmed());
  const auto canceled = hybrid.request_cancel();
  EXPECT_EQ(canceled.error, massage_motion::ExecutionError::kBackendUnavailable);
  EXPECT_EQ(canceled.backend_error_code, 17);
  EXPECT_EQ(canceled.message, "backend cancellation channel unavailable");
  EXPECT_EQ(canceled.propagation, massage_motion::CancelPropagation::PropagationFailed);
}

TEST(HybridResponsibility, CleanUnsentRejectionDoesNotInventStopOrRetainBackend)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  native->reject_before_send = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  const auto rejected = hybrid.execute(request);
  EXPECT_EQ(rejected.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
  EXPECT_EQ(rejected.evidence.stop, massage_motion::StopEvidence::Unobserved);
  EXPECT_EQ(rejected.responsibility, massage_motion::ExecutionResponsibility::None);
  EXPECT_FALSE(rejected.stop_confirmed());
  request.motion_type = massage_motion::MotionType::kLin;
  EXPECT_TRUE(hybrid.execute(request).success);
  EXPECT_EQ(fallback->calls, 1);
}

TEST(HybridResponsibility, BusyUnsentRequestRetainsOlderIdentityUntilActualGateClears)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  native->pending_before_request = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  const auto busy = hybrid.execute(request);
  EXPECT_EQ(busy.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
  EXPECT_EQ(busy.evidence.stop, massage_motion::StopEvidence::Unobserved);
  EXPECT_EQ(busy.responsibility, massage_motion::ExecutionResponsibility::Pending);
  request.motion_type = massage_motion::MotionType::kLin;
  EXPECT_EQ(hybrid.execute(request).responsibility, massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(fallback->calls, 0);
  // Models the real delegate gate closing after late completion / recovery.
  native->pending_before_request = false;
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::None);
  EXPECT_TRUE(hybrid.execute(request).success);
  EXPECT_EQ(fallback->calls, 1);
}

TEST(HybridResponsibility, LateReconciliationDoesNotLeavePermanentUnknownStopLatch)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  native->unknown_stop = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  EXPECT_EQ(hybrid.execute(request).responsibility, massage_motion::ExecutionResponsibility::Pending);
  native->unknown_stop = false;
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::None);
  request.motion_type = massage_motion::MotionType::kLin;
  EXPECT_TRUE(hybrid.execute(request).success);
  EXPECT_EQ(fallback->calls, 1);
}

TEST(HybridResponsibility, RunningOwnerCannotBeDroppedBeforeDelegateCreatesOperation)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  std::promise<void> entered, release;
  auto released = release.get_future().share();
  native->on_execute = [&] {entered.set_value(); released.wait();};
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  auto running = std::async(std::launch::async, [&] {return hybrid.execute(request);});
  EXPECT_EQ(entered.get_future().wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_EQ(native->execution_responsibility(), massage_motion::ExecutionResponsibility::None);
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::Pending);
  auto other = request; other.motion_type = massage_motion::MotionType::kLin;
  EXPECT_EQ(hybrid.execute(other).responsibility, massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(fallback->calls, 0);
  release.set_value();
  EXPECT_TRUE(running.get().success);
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::None);
}

TEST(HybridResponsibility, BackendExceptionReportsUnknownAndKeepsActualPendingOwner)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  native->throw_execute = true; native->pending_before_request = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  const auto result = hybrid.execute(request);
  EXPECT_EQ(result.evidence.submission, massage_motion::MotionSubmission::Unknown);
  EXPECT_EQ(result.evidence.stop, massage_motion::StopEvidence::Unconfirmed);
  EXPECT_EQ(result.responsibility, massage_motion::ExecutionResponsibility::Pending);
  request.motion_type = massage_motion::MotionType::kLin;
  EXPECT_FALSE(hybrid.execute(request).success);
  EXPECT_EQ(fallback->calls, 0);
}

// Mutation: a redundant post-execute virtual query adds lifecycle locks to
// every completed request even though its real result already owns the fact.
TEST(HybridResponsibility, CompletedReceiptRetiresWithoutAnotherDelegateGateRead)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  const auto completed = hybrid.execute(request);
  EXPECT_TRUE(completed.success);
  EXPECT_EQ(completed.responsibility, massage_motion::ExecutionResponsibility::None);
  EXPECT_EQ(native->gate_queries.load(), 0U);
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::None);
  EXPECT_EQ(native->gate_queries.load(), 0U);
  EXPECT_EQ(native->calls, 1); EXPECT_EQ(fallback->calls, 0);
}

// Mutation: eagerly querying/reclassifying a Pending snapshot wastes a read;
// deleting later reconciliation instead would leave a permanent route fence.
TEST(HybridResponsibility, PendingReceiptDefersGateReadUntilExplicitReconciliation)
{
  auto native = std::make_shared<FakeExecutor>();
  auto fallback = std::make_shared<FakeExecutor>();
  native->unknown_stop = true;
  massage_motion::HybridTrajectoryExecutor hybrid(native, fallback);
  massage_motion::ExecutionRequest request; request.has_motion_semantics = true;
  const auto pending = hybrid.execute(request);
  EXPECT_EQ(pending.responsibility, massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(native->gate_queries.load(), 0U);
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(native->gate_queries.load(), 1U);
  native->unknown_stop = false; // Same-identity actual late completion / recovery.
  EXPECT_EQ(hybrid.execution_responsibility(), massage_motion::ExecutionResponsibility::None);
  EXPECT_EQ(native->gate_queries.load(), 2U);
  EXPECT_EQ(pending.responsibility, massage_motion::ExecutionResponsibility::Pending);
  request.motion_type = massage_motion::MotionType::kLin;
  EXPECT_TRUE(hybrid.execute(request).success);
  EXPECT_EQ(native->gate_queries.load(), 3U); // Required existing entry reconciliation.
  EXPECT_EQ(fallback->gate_queries.load(), 0U);
  EXPECT_EQ(native->calls, 1); EXPECT_EQ(fallback->calls, 1);
}
