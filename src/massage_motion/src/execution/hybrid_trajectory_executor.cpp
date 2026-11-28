#include "massage_motion/hybrid_trajectory_executor.hpp"

#include <stdexcept>
#include <utility>

namespace massage_motion
{

HybridTrajectoryExecutor::HybridTrajectoryExecutor(
  std::shared_ptr<ITrajectoryExecutor> native_ptp,
  std::shared_ptr<ITrajectoryExecutor> moveit_fallback)
: native_ptp_(std::move(native_ptp)),
  moveit_fallback_(std::move(moveit_fallback))
{
  if (!native_ptp_ || !moveit_fallback_)
  {
    throw std::invalid_argument("混合轨迹执行器后端不能为空");
  }
}

HybridTrajectoryExecutor::HybridTrajectoryExecutor(
  std::shared_ptr<ITrajectoryExecutor> native_ptp,
  std::shared_ptr<ITrajectoryExecutor> native_cartesian,
  std::shared_ptr<ITrajectoryExecutor> moveit_fallback)
: native_ptp_(std::move(native_ptp)),
  native_cartesian_(std::move(native_cartesian)),
  moveit_fallback_(std::move(moveit_fallback))
{
  if (!native_ptp_ || !native_cartesian_ || !moveit_fallback_)
  {
    throw std::invalid_argument("混合轨迹执行器后端不能为空");
  }
}

ExecutionResult HybridTrajectoryExecutor::execute(
  const ExecutionRequest & request)
{
  auto selected = moveit_fallback_;
  if (request.has_motion_semantics && request.motion_type == MotionType::kPtp)
  {
    selected = native_ptp_;
  }
  else if (request.has_motion_semantics && native_cartesian_ &&
    (request.motion_type == MotionType::kLin ||
    request.motion_type == MotionType::kCirc))
  {
    selected = native_cartesian_;
  }
  {
    std::lock_guard<std::mutex> lock(active_mutex_);
    if (active_ && (active_->phase == ActivePhase::Running ||
      active_->backend->execution_responsibility() == ExecutionResponsibility::Pending))
    {
      return {
        false, ExecutionError::kRejected, 0,
        "混合轨迹执行器已有活动请求或停止尚未确认", status_.load(), {MotionSubmission::NotSubmitted, StopEvidence::Unobserved}, ExecutionResponsibility::Pending};
    }
    active_ = ActiveBackend{selected, ActivePhase::Running};
  }
  status_.store(ExecutionStatus::kExecuting);
  ExecutionResult result;
  try {
    result = selected->execute(request);
  } catch (const std::exception & error) {
    result = {false, ExecutionError::kExecutionFailed, 0,
      std::string("hybrid backend exception: ") + error.what(), ExecutionStatus::kFailed,
      {MotionSubmission::Unknown, StopEvidence::Unconfirmed}, ExecutionResponsibility::Pending};
  } catch (...) {
    result = {false, ExecutionError::kExecutionFailed, 0, "unknown hybrid backend exception",
      ExecutionStatus::kFailed, {MotionSubmission::Unknown, StopEvidence::Unconfirmed}, ExecutionResponsibility::Pending};
  }
  status_.store(result.status);
  {
    std::lock_guard<std::mutex> lock(active_mutex_);
    // The returned snapshot already projects this call's backend responsibility.
    // A retained Pending snapshot stays immutable; only a later entry/query
    // reconciles the live gate after late completion or explicit recovery.
    if (result.responsibility == ExecutionResponsibility::None) active_.reset();
    else active_->phase = ActivePhase::AwaitingReconciliation;
  }
  return result;
}

bool HybridTrajectoryExecutor::cancel()
{
  return request_cancel().propagation == CancelPropagation::Requested;
}

CancelRequestResult HybridTrajectoryExecutor::request_cancel()
{
  std::shared_ptr<ITrajectoryExecutor> active;
  {
    std::lock_guard<std::mutex> lock(active_mutex_);
    if (active_) active = active_->backend;
  }
  if (!active) return {CancelPropagation::NoActiveOperation, ExecutionError::kRejected, 0,
    "hybrid cancel rejected: no active backend"};
  return active->request_cancel();
}

ExecutionResponsibility HybridTrajectoryExecutor::execution_responsibility() const
{
  std::lock_guard<std::mutex> lock(active_mutex_);
  if (!active_) return ExecutionResponsibility::None;
  return active_->phase == ActivePhase::Running ? ExecutionResponsibility::Pending :
    active_->backend->execution_responsibility();
}

ExecutionStatus HybridTrajectoryExecutor::status() const
{
  return status_.load();
}

}  // namespace massage_motion
