#include "massage_motion/guarded_trajectory_executor.hpp"

#include <utility>
#include <chrono>
#include <cmath>
#include "massage_motion/planning_timer.hpp"

namespace massage_motion
{

GuardedTrajectoryExecutor::GuardedTrajectoryExecutor(
  std::shared_ptr<ITrajectoryExecutor> executor,
  ExecutionPrecondition precondition)
: GuardedTrajectoryExecutor(std::move(executor), precondition ?
    RequestExecutionPrecondition([check = std::move(precondition)](const ExecutionRequest &) {
      return check();
    }) : RequestExecutionPrecondition{})
{
}

GuardedTrajectoryExecutor::GuardedTrajectoryExecutor(
  std::shared_ptr<ITrajectoryExecutor> executor,
  RequestExecutionPrecondition precondition)
: executor_(std::move(executor)), precondition_(std::move(precondition))
{
}

ExecutionResult GuardedTrajectoryExecutor::execute(
  const ExecutionRequest & request)
{
  const auto rejected = [this](ExecutionResult result) {
      result.responsibility = execution_responsibility();
      return result;
    };
  const auto started = std::chrono::steady_clock::now();
  PlanningTimer timing(rclcpp::get_logger("massage_execution_timing"), "execution_precondition");
  const auto canceled = [&]() {return request.cancellation && request.cancellation->canceled();};
  if (canceled()) return rejected({false, ExecutionError::kCanceled, 0,
    "执行前已取消", ExecutionStatus::kCanceled});
  if (!executor_ || !precondition_)
  {
    return rejected({
      false, ExecutionError::kBackendUnavailable, 0,
      "轨迹执行器或执行前置条件未配置", ExecutionStatus::kFailed});
  }

  if (!std::isfinite(request.timeout) || request.timeout <= 0.0)
    return rejected({false, ExecutionError::kInvalidRequest, 0, "execution timeout must be finite >0 s", ExecutionStatus::kFailed});
  const auto validation = precondition_(request);
  timing.mark("readiness_gate");
  if (canceled()) return rejected({false, ExecutionError::kCanceled, 0,
    "执行前置检查期间已取消", ExecutionStatus::kCanceled});
  if (!validation.valid)
  {
    return rejected({
      false, ExecutionError::kRejected, 0,
      "执行前置条件未通过: " + validation.message,
      ExecutionStatus::kFailed});
  }

  auto remaining = request;
  remaining.timeout -= std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  if (remaining.timeout <= 0.0) return rejected({false, ExecutionError::kTimeout, 0,
    "stage=precondition execution budget exhausted; backend not invoked", ExecutionStatus::kTimedOut});
  return executor_->execute(remaining);
}

bool GuardedTrajectoryExecutor::cancel()
{
  return request_cancel().propagation == CancelPropagation::Requested;
}

CancelRequestResult GuardedTrajectoryExecutor::request_cancel()
{
  if (!executor_) return {CancelPropagation::NoActiveOperation, ExecutionError::kBackendUnavailable, 0,
    "cancel rejected: executor not configured"};
  return executor_->request_cancel();
}

ExecutionResponsibility GuardedTrajectoryExecutor::execution_responsibility() const
{
  return executor_ ? executor_->execution_responsibility() : ExecutionResponsibility::None;
}

ExecutionStatus GuardedTrajectoryExecutor::status() const
{
  return executor_ ? executor_->status() : ExecutionStatus::kFailed;
}

}  // namespace massage_motion
