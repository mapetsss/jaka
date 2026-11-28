/**
 * @file minimal_task_state_machine.hpp
 * @brief 提供一次运动请求的规划/执行状态机，供示例和基础运动工具使用。
 */

#ifndef MINIMAL_TASK_STATE_MACHINE_HPP_ 
#define MINIMAL_TASK_STATE_MACHINE_HPP_

#pragma once

#include <atomic>
#include <memory>
#include <mutex>

#include "massage_motion/motion_planner.hpp"
#include "massage_motion/trajectory_executor.hpp"
#include "massage_task/task_types.hpp"

namespace massage_task
{

// 单次基础运动状态机，不编排按摩手法或接触恢复。
class MinimalTaskStateMachine
{
public:
    MinimalTaskStateMachine(
        std::shared_ptr<massage_motion::IMotionPlanner> planner,
        std::shared_ptr<massage_motion::ITrajectoryExecutor> executor);

    // 同步执行；execute=false 时只规划。结束后显式 reset() 才能接收下一次请求。
    TaskResult run(const TaskRequest & request);

    bool cancel();
    // 执行停止未确认时拒绝复位；必须由上层独立确认并处理现场恢复。
    bool reset();

    TaskState state() const;

private:
    std::shared_ptr<massage_motion::IMotionPlanner> planner_;
    std::shared_ptr<massage_motion::ITrajectoryExecutor> executor_;

    std::mutex run_mutex_;
    std::mutex cancellation_mutex_;
    std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
    std::atomic<bool> stop_confirmed_{true};
    std::atomic<TaskState> state_{TaskState::kIdle};
};


}

#endif  // MINIMAL_TASK_STATE_MACHINE_HPP_
