#ifndef MASSAGE_MOTION__GUARDED_TRAJECTORY_EXECUTOR_HPP_
#define MASSAGE_MOTION__GUARDED_TRAJECTORY_EXECUTOR_HPP_

#include <functional>
#include <memory>

#include "massage_motion/execution_types.hpp"
#include "massage_motion/trajectory_executor.hpp"

namespace massage_motion
{

using ExecutionPrecondition = std::function<ExecutionValidationResult()>;
using RequestExecutionPrecondition =
  std::function<ExecutionValidationResult(const ExecutionRequest &)>;

// 前置条件必须自行有界；可读取请求的取消标志和时间预算。
// 保留无参数检查的适配入口，所有检查返回后仍复查取消，才允许委托后端。
class GuardedTrajectoryExecutor final : public ITrajectoryExecutor
{
public:
  GuardedTrajectoryExecutor(
    std::shared_ptr<ITrajectoryExecutor> executor,
    ExecutionPrecondition precondition);
  GuardedTrajectoryExecutor(
    std::shared_ptr<ITrajectoryExecutor> executor,
    RequestExecutionPrecondition precondition);

  ExecutionResult execute(const ExecutionRequest & request) override;
  bool cancel() override;
  CancelRequestResult request_cancel() override;
  ExecutionResponsibility execution_responsibility() const override;
  ExecutionStatus status() const override;

private:
  std::shared_ptr<ITrajectoryExecutor> executor_;
  RequestExecutionPrecondition precondition_;
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__GUARDED_TRAJECTORY_EXECUTOR_HPP_
