#ifndef MASSAGE_MOTION__HYBRID_TRAJECTORY_EXECUTOR_HPP_
#define MASSAGE_MOTION__HYBRID_TRAJECTORY_EXECUTOR_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>

#include "massage_motion/trajectory_executor.hpp"

namespace massage_motion
{

// 显式 PTP 路由到原生关节后端；装配原生笛卡尔后端时 LIN/CIRC 路由到该后端。
// 其他请求进入 MoveIt；active_mutex_ 保护活动后端，停止未确认时持续阻断切换。
// 仅实际后端 gate 的本地只读确认可清理保留身份；状态枚举或取消回复不是停止证据。
class HybridTrajectoryExecutor final : public ITrajectoryExecutor
{
public:
  HybridTrajectoryExecutor(
    std::shared_ptr<ITrajectoryExecutor> native_ptp,
    std::shared_ptr<ITrajectoryExecutor> moveit_fallback);
  HybridTrajectoryExecutor(
    std::shared_ptr<ITrajectoryExecutor> native_ptp,
    std::shared_ptr<ITrajectoryExecutor> native_cartesian,
    std::shared_ptr<ITrajectoryExecutor> moveit_fallback);

  ExecutionResult execute(const ExecutionRequest & request) override;
  bool cancel() override;
  CancelRequestResult request_cancel() override;
  ExecutionResponsibility execution_responsibility() const override;
  ExecutionStatus status() const override;

private:
  std::shared_ptr<ITrajectoryExecutor> native_ptp_;
  std::shared_ptr<ITrajectoryExecutor> native_cartesian_;
  std::shared_ptr<ITrajectoryExecutor> moveit_fallback_;
  mutable std::mutex active_mutex_;
  enum class ActivePhase {Running, AwaitingReconciliation};
  struct ActiveBackend
  {
    std::shared_ptr<ITrajectoryExecutor> backend;
    ActivePhase phase{ActivePhase::Running};
  };
  std::optional<ActiveBackend> active_;
  std::atomic<ExecutionStatus> status_{ExecutionStatus::kIdle};
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__HYBRID_TRAJECTORY_EXECUTOR_HPP_
