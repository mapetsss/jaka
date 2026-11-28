/**
 * @file minimal_task_state_machine.cpp
 * @brief 提供一次运动请求的最小规划/执行示例状态机。
 */

#include "massage_task/minimal_task_state_machine.hpp"

#include <string>
#include <stdexcept>

namespace massage_task
{
using namespace massage_motion;

MinimalTaskStateMachine::MinimalTaskStateMachine(
        std::shared_ptr<massage_motion::IMotionPlanner> planner,
        std::shared_ptr<massage_motion::ITrajectoryExecutor> executor)
        : planner_(planner),
          executor_(executor)
{
    if (!planner_)
        throw std::invalid_argument("单次运动状态机缺少规划依赖");
}

TaskResult MinimalTaskStateMachine::run(const TaskRequest & request)
{
    const PlanResult empty_plan_result;
    const ExecutionResult empty_execution_result;
    const auto busy_execution_result = [this] {
        ExecutionResult result;  // This new request was not submitted.
        if (state_.load() == TaskState::kExecuting) {
            result.responsibility = ExecutionResponsibility::Pending;
            return result;
        }
        if (executor_) result.responsibility = executor_->execution_responsibility();
        // Cover Planning -> Executing while the cold delegate query was read,
        // including the interval before the delegate creates its Operation.
        if (state_.load() == TaskState::kExecuting)
            result.responsibility = ExecutionResponsibility::Pending;
        return result;
    };

    std::unique_lock<std::mutex> run_lock(
        run_mutex_,
        std::try_to_lock
    );

    if(!run_lock.owns_lock())
    {
        return {
            false,
            state_.load(),
            TaskError::kBusy,
            "当前状态机正在运行其他任务",
            empty_plan_result,
            busy_execution_result()
        };
    }

    if(state_.load() != TaskState::kIdle)
    {
        return {
            false,
            state_.load(),
            TaskError::kBusy,
            "当前状态机不处于空闲状态",
            empty_plan_result,
            busy_execution_result()
        };
    }

    state_.store(TaskState::kPlanning);

    PlanResult plan_result;
    try {plan_result = planner_->plan(request.motion_request);}
    catch (const std::exception & e) {plan_result.message = std::string("规划后端异常: ") + e.what();}
    catch (...) {plan_result.message = "规划后端发生未知异常";}

    // 规划失败时直接返回，不进入执行阶段。
    if(!plan_result.success)
    {
        state_.store(TaskState::kFault);

        return {
            false,
            TaskState::kFault,
            TaskError::kPlanningFailed,
            plan_result.message,
            plan_result,
            empty_execution_result
        };
    }

    if (!request.execute)
    {
        state_.store(TaskState::kCompleted);
        return {
            true,
            TaskState::kCompleted,
            TaskError::kNone,
            "只规划任务完成，未调用轨迹执行器",
            plan_result,
            empty_execution_result
        };
    }

    if (!executor_)
    {
        state_.store(TaskState::kFault);
        return {false, TaskState::kFault, TaskError::kExecutionFailed,
            "执行任务缺少轨迹执行器", plan_result, empty_execution_result};
    }

    const auto timing = calculate_execution_timing(
        plan_result.trajectory, request.execution_timing);
    if (!timing.valid)
    {
        state_.store(TaskState::kFault);
        return {
            false,
            TaskState::kFault,
            TaskError::kInvalidRequest,
            "无法确定轨迹执行超时: " + timing.message,
            plan_result,
            empty_execution_result
        };
    }

    ExecutionRequest execution_request;
    execution_request.request_id = request.task_id;
    execution_request.robot_trajectory = plan_result.trajectory;
    execution_request.timeout = timing.timeout;
    execution_request.has_motion_semantics = true;
    execution_request.motion_type = request.motion_request.motion_type;
    execution_request.velocity_scale = request.motion_request.velocity_scale;
    execution_request.acceleration_scale =
        request.motion_request.acceleration_scale;
    execution_request.planner_id = plan_result.planner_id;
    execution_request.motion_target = request.motion_request.target;

    bool previously_clear;
    {
        std::lock_guard<std::mutex> lock(cancellation_mutex_);
        previously_clear = stop_confirmed_.load();
        cancellation_ = std::make_shared<ExecutionCancellation>();
        execution_request.cancellation = cancellation_;
        stop_confirmed_.store(false);
        state_.store(TaskState::kExecuting);
    }
    ExecutionResult execution_result;
    try {execution_result = executor_->execute(execution_request);}
    catch (const std::exception & e) {
        execution_result.message = std::string("执行后端异常，停止未确认: ") + e.what();
        execution_result.evidence = {MotionSubmission::Unknown, StopEvidence::Unconfirmed};
        execution_result.responsibility = ExecutionResponsibility::Pending;
        execution_result.error = ExecutionError::kExecutionFailed;
        execution_result.status = ExecutionStatus::kFailed;
    }
    catch (...) {
        execution_result.message = "执行后端发生未知异常，停止未确认";
        execution_result.evidence = {MotionSubmission::Unknown, StopEvidence::Unconfirmed};
        execution_result.responsibility = ExecutionResponsibility::Pending;
        execution_result.error = ExecutionError::kExecutionFailed;
        execution_result.status = ExecutionStatus::kFailed;
    }
    // Our previously clear context can remain clear after an exact clean
    // no-submission result. Success/error still comes from that actual result.
    const bool clean_no_motion = previously_clear &&
        execution_result.responsibility == ExecutionResponsibility::None &&
        execution_result.evidence.submission == MotionSubmission::NotSubmitted &&
        execution_result.evidence.stop == StopEvidence::Unobserved;
    stop_confirmed_.store(execution_result.responsibility == ExecutionResponsibility::None &&
        (execution_result.stop_confirmed() || clean_no_motion));
    if (execution_result.responsibility == ExecutionResponsibility::Pending ||
        (!execution_result.stop_confirmed() && !clean_no_motion)) {
        execution_request.cancellation->cancel();
        try {
            const auto cancel_result = executor_->request_cancel();
            if (cancel_result.propagation != massage_motion::CancelPropagation::Requested) execution_result.message += "；停止请求失败: " + cancel_result.message;
        }
        catch (const std::exception & error) {
            execution_result.message += std::string("；停止请求异常: ") + error.what();
        }
        catch (...) {execution_result.message += "；停止请求发生未知异常";}
        state_.store(TaskState::kFault);
        return {false, TaskState::kFault, TaskError::kExecutionFailed,
            "执行停止未确认，禁止复位和新运动；" + execution_result.message,
            plan_result, execution_result};
    }
    if (execution_request.cancellation->canceled()) {
        execution_result.success = false;
        execution_result.status = ExecutionStatus::kCanceled;
    }
    const std::string task_message = execution_result.message + "; " + timing.message;

    if(execution_result.success)
    {
        state_.store(TaskState::kCompleted);

        return {
            true,
            TaskState::kCompleted,
            TaskError::kNone,
            task_message,
            plan_result,
            execution_result
        };
    }
    else if(execution_result.status == ExecutionStatus::kCanceled)
    {
        state_.store(TaskState::kCanceled);

        return {
            false,
            TaskState::kCanceled,
            TaskError::kCanceled,
            task_message,
            plan_result,
            execution_result
        };
    }
    else if (execution_result.status == ExecutionStatus::kTimedOut)
    {
        state_.store(TaskState::kFault);

        return {
            false,
            TaskState::kFault,
            TaskError::kTimeout,
            task_message,
            plan_result,
            execution_result
        };
    }

    state_.store(TaskState::kFault);
    return{
        false,
        TaskState::kFault,
        TaskError::kExecutionFailed,
        task_message,
        plan_result,
        execution_result
    };
}

bool MinimalTaskStateMachine::cancel()
{
    {
        std::lock_guard<std::mutex> lock(cancellation_mutex_);
        if (state_.load() != TaskState::kExecuting) return false;
        if (cancellation_) cancellation_->cancel();
    }
    try {return executor_->cancel();} catch (...) {return false;}
}

bool MinimalTaskStateMachine::reset()
{
    std::unique_lock<std::mutex> lock(run_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || !stop_confirmed_.load() ||
       state_.load() == TaskState::kPlanning || state_.load() == TaskState::kExecuting)
    {
        return false;
    }

    state_.store(TaskState::kIdle);
    return true;

}

TaskState MinimalTaskStateMachine::state() const
{
    return state_.load();
}

}
