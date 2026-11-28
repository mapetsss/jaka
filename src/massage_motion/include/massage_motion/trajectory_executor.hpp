#ifndef TRAJECTORY_EXECUTOR_HPP_
#define TRAJECTORY_EXECUTOR_HPP_


#include "massage_motion/execution_types.hpp"

namespace massage_motion
{

class ITrajectoryExecutor
{
public:
    virtual ~ITrajectoryExecutor() = default;

    // 阻塞至本段终态；同一实例只能有一个执行会话。回调线程与等待线程
    // 必须能独立调度。request/cancellation 在执行期间由调用者保持有效。
    virtual ExecutionResult execute(
        const ExecutionRequest & request) = 0;

    // Only acknowledge request propagation. Physical stop comes from execution evidence.
    virtual CancelRequestResult request_cancel() = 0;
    virtual bool cancel()
    {
        return request_cancel().propagation == CancelPropagation::Requested;
    }

    // Pure local projection of the current owner/fence; no RPC or cancellation.
    virtual ExecutionResponsibility execution_responsibility() const = 0;
    virtual ExecutionStatus status() const = 0;
};

}


#endif // TRAJECTORY_EXECUTOR_HPP_
