#include <limits>
#include <type_traits>
#include <utility>

#include "gtest/gtest.h"

#include "massage_motion/trajectory_execution_contract.hpp"
#include "massage_motion/action_execution_lifecycle.hpp"
#include "massage_motion/trajectory_executor.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"

namespace massage_motion
{
namespace
{

TEST(TrajectoryExecutionContractTest, AcceptsAlignedAndConservativeController)
{
  EXPECT_TRUE(validate_trajectory_execution_contract(
    0.002, 15.0, 0.002, 15.0).valid);
  EXPECT_TRUE(validate_trajectory_execution_contract(
    0.0008, 15.0, 0.002, 10.0).valid);
}

TEST(TrajectoryExecutionContractTest, RejectsPrematureControllerDeadline)
{
  const auto result = validate_trajectory_execution_contract(
    0.002, 2.0, 0.002, 15.0);

  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message.find("小于任务执行余量"), std::string::npos);
}

TEST(TrajectoryExecutionContractTest, RejectsControllerToleranceAboveTaskLimit)
{
  const auto result = validate_trajectory_execution_contract(
    0.003, 15.0, 0.002, 15.0);

  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message.find("大于任务终点容差"), std::string::npos);
}

TEST(TrajectoryExecutionContractTest, RejectsInvalidNumbers)
{
  EXPECT_FALSE(validate_trajectory_execution_contract(
    std::numeric_limits<double>::quiet_NaN(), 15.0, 0.002, 15.0).valid);
  EXPECT_FALSE(validate_trajectory_execution_contract(
    0.002, 0.0, 0.002, 15.0).valid);
  EXPECT_FALSE(validate_trajectory_execution_contract(
    0.002, 15.0, 0.0, 15.0).valid);
  EXPECT_FALSE(validate_trajectory_execution_contract(
    0.002, 15.0, 0.002, -1.0).valid);
}

// A1: request acknowledgement is a distinct contract, never an execution result.
static_assert(std::is_same_v<
  decltype(std::declval<ITrajectoryExecutor &>().request_cancel()), CancelRequestResult>);

TEST(TrajectoryExecutionContractTest, NoActiveOperationReturnsOnlyCancellationReceipt)
{
  ActionExecutionLifecycle<moveit_msgs::action::ExecuteTrajectory> lifecycle;
  const CancelRequestResult receipt = lifecycle.request_cancel();
  EXPECT_EQ(receipt.propagation, CancelPropagation::NoActiveOperation);
  EXPECT_FALSE(lifecycle.unresolved_operation());
}

TEST(TrajectoryExecutionContractTest, CanceledBeforeSubmissionHasNoObservedStop)
{
  using Lifecycle = ActionExecutionLifecycle<moveit_msgs::action::ExecuteTrajectory>;
  Lifecycle lifecycle;
  auto cancellation = std::make_shared<ExecutionCancellation>();
  const auto operation = lifecycle.begin(cancellation);
  ASSERT_TRUE(operation);
  EXPECT_EQ(lifecycle.execution_responsibility(), ExecutionResponsibility::Pending);
  ExecutionResult result;
  {
    Lifecycle::PreparationGuard preparation{operation};
    const CancelRequestResult receipt = lifecycle.request_cancel();
    EXPECT_EQ(receipt.propagation, CancelPropagation::Requested);
    EXPECT_TRUE(cancellation->canceled());
    result = Lifecycle::canceled_result();
  }
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, ExecutionError::kCanceled);
  EXPECT_EQ(result.evidence.submission, MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.evidence.stop, StopEvidence::Unobserved);
  EXPECT_FALSE(lifecycle.unresolved_operation());
  EXPECT_EQ(lifecycle.execution_responsibility(), ExecutionResponsibility::None);
  EXPECT_TRUE(lifecycle.begin(std::make_shared<ExecutionCancellation>()));
}

}  // namespace
}  // namespace massage_motion

TEST(ExecutionEvidenceContract, AggregateDefaultsAreOnlyCleanZeroDispatch)
{
  using namespace massage_motion;
  static_assert(std::is_aggregate_v<ExecutionResult>);
  const ExecutionResult empty;
  EXPECT_EQ(empty.evidence.submission, MotionSubmission::NotSubmitted);
  EXPECT_EQ(empty.evidence.stop, StopEvidence::Unobserved);
  EXPECT_EQ(empty.responsibility, ExecutionResponsibility::None);
  EXPECT_FALSE(empty.stop_confirmed());
  const ExecutionResult uncertain{false, ExecutionError::kExecutionFailed, 0,
    "dispatch may have happened", ExecutionStatus::kFailed,
    {MotionSubmission::Unknown, StopEvidence::Unconfirmed}, ExecutionResponsibility::Pending};
  EXPECT_FALSE(uncertain.stop_confirmed());
  EXPECT_EQ(uncertain.responsibility, ExecutionResponsibility::Pending);
  const auto retained = accumulate_execution_evidence(uncertain.evidence, empty.evidence);
  EXPECT_EQ(retained.submission, MotionSubmission::Unknown);
  EXPECT_EQ(retained.stop, StopEvidence::Unconfirmed);
}
