#include <limits>
#include <stdexcept>
#include <future>
#include <chrono>
#include <functional>
#include <optional>

#include "gtest/gtest.h"

#include "massage_task/task_types.hpp"
#include "massage_task/minimal_task_state_machine.hpp"

class FakePlanner final : public massage_motion::IMotionPlanner
{
public:
    massage_motion::PlanResult next_result;
    int call_count{0};
    std::function<void()> on_plan;

    massage_motion::PlanResult plan(
        const massage_motion::MotionRequest &) override
    {
        ++call_count;
        if (on_plan) on_plan();
        auto result = next_result;
        if (result.success &&
            result.trajectory.joint_trajectory.points.empty() &&
            result.trajectory.multi_dof_joint_trajectory.points.empty())
        {
            trajectory_msgs::msg::JointTrajectoryPoint point;
            point.time_from_start.sec = 1;
            result.trajectory.joint_trajectory.points.push_back(point);
        }
        return result;
    }
};

class FakeExecutor final : public massage_motion::ITrajectoryExecutor
{
public:
    massage_motion::ExecutionResult next_result{false, massage_motion::ExecutionError::kNone, 0, "", massage_motion::ExecutionStatus::kIdle,
      {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed}};
    int execute_call_count{0};
    int cancel_call_count{0};
    bool throw_execute{false};
    std::function<void()> on_execute;
    std::optional<massage_motion::ExecutionResponsibility> live_responsibility;

    massage_motion::ExecutionResult execute(
        const massage_motion::ExecutionRequest & request) override
    {
        ++execute_call_count;
        if (on_execute) on_execute();
        if (throw_execute) throw std::runtime_error("执行替身异常");
        last_request = request;
        return next_result;
    }

    massage_motion::CancelRequestResult request_cancel() override
    {
        ++cancel_call_count;
        return {massage_motion::CancelPropagation::Requested, massage_motion::ExecutionError::kNone, 0, "fake cancel requested"};
    }
    massage_motion::ExecutionResponsibility execution_responsibility() const override
    {return live_responsibility.value_or(throw_execute ? massage_motion::ExecutionResponsibility::Pending : next_result.responsibility);}
    massage_motion::ExecutionRequest last_request;
    massage_motion::ExecutionStatus status() const override
    {
        return next_result.status;
    }
};

TEST(MinimalTaskStateMachineTest, PlanningAndExecutionSuccess)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();

    planner->next_result.success = true;

    executor->next_result.success = true;
    executor->next_result.status =
        massage_motion::ExecutionStatus::kSucceeded;

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "success_test";
    request.execution_timing.margin = 4.0;
    request.motion_request.motion_type = massage_motion::MotionType::kPtp;
    request.motion_request.velocity_scale = 0.2;
    request.motion_request.acceleration_scale = 0.3;
    planner->next_result.planner_id = "PTP";

    const auto result = machine.run(request);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kNone);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kCompleted);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kCompleted);

    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 1);
    EXPECT_EQ(executor->last_request.request_id, request.task_id);
    EXPECT_DOUBLE_EQ(executor->last_request.timeout, 5.0);
    EXPECT_TRUE(executor->last_request.has_motion_semantics);
    EXPECT_EQ(
        executor->last_request.motion_type, massage_motion::MotionType::kPtp);
    EXPECT_DOUBLE_EQ(executor->last_request.velocity_scale, 0.2);
    EXPECT_DOUBLE_EQ(executor->last_request.acceleration_scale, 0.3);
    EXPECT_EQ(executor->last_request.planner_id, "PTP");
}

TEST(MinimalTaskStateMachineTest, PlanningFailure)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();

    planner->next_result.success = false;
    planner->next_result.message = "Planning failed";

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "planning_failure_test";

    const auto result = machine.run(request);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kPlanningFailed);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kFault);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kFault);

    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 0);
}

TEST(MinimalTaskStateMachineTest, PlanOnlyDoesNotCallExecutor)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = true;

    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request;
    request.task_id = "plan_only_test";
    request.execute = false;

    const auto result = machine.run(request);

    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kCompleted);
    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 0);
}

TEST(MinimalTaskStateMachineTest, NullExecutorSupportsPlanOnlyButRejectsExecution)
{
    auto planner = std::make_shared<FakePlanner>();
    planner->next_result.success = true;
    massage_task::MinimalTaskStateMachine machine(planner, nullptr);
    massage_task::TaskRequest request;
    request.execute = false;
    EXPECT_TRUE(machine.run(request).success);
    ASSERT_TRUE(machine.reset());
    request.execute = true;
    const auto result = machine.run(request);
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kExecutionFailed);
}

TEST(MinimalTaskStateMachineTest, InvalidTimingDoesNotCallExecutor)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = true;

    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request;
    request.task_id = "invalid_timing_test";
    request.execution_timing.margin =
        std::numeric_limits<double>::quiet_NaN();

    const auto result = machine.run(request);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kInvalidRequest);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kFault);
    EXPECT_EQ(executor->execute_call_count, 0);
}

TEST(MinimalTaskStateMachineTest, ExecutionFailure)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();

    planner->next_result.success = true;

    executor->next_result.success = false;
    executor->next_result.status =
        massage_motion::ExecutionStatus::kFailed;
    executor->next_result.message = "Execution failed";

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "execution_failure_test";

    const auto result = machine.run(request);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kExecutionFailed);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kFault);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kFault);

    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 1);
}

TEST(MinimalTaskStateMachineTest, ExecutionCanceled)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();

    planner->next_result.success = true;

    executor->next_result.success = false;
    executor->next_result.status =
        massage_motion::ExecutionStatus::kCanceled;
    executor->next_result.message = "Execution canceled";

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "execution_canceled_test";

    const auto result = machine.run(request);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kCanceled);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kCanceled);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kCanceled);

    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 1);
}

TEST(MinimalTaskStateMachineTest, ExecutionTimedOut)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();

    planner->next_result.success = true;

    executor->next_result.success = false;
    executor->next_result.status =
        massage_motion::ExecutionStatus::kTimedOut;
    executor->next_result.message = "Execution timed out";

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "execution_timeout_test";

    const auto result = machine.run(request);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.error, massage_task::TaskError::kTimeout);
    EXPECT_EQ(result.final_state, massage_task::TaskState::kFault);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kFault);

    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 1);
}

// 非空闲状态下再次运行。
TEST(MinimalTaskStateMachineTest, RunWhileBusy)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();

    planner->next_result.success = true;

    executor->next_result.success = true;
    executor->next_result.status =
        massage_motion::ExecutionStatus::kSucceeded;

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "run_while_busy_test";

    // 第一次运行
    const auto result1 = machine.run(request);
    EXPECT_TRUE(result1.success);
    EXPECT_EQ(result1.final_state, massage_task::TaskState::kCompleted);

    // 第二次运行，应该返回忙碌错误
    const auto result2 = machine.run(request);
    EXPECT_FALSE(result2.success);
    EXPECT_EQ(result2.error, massage_task::TaskError::kBusy);
    EXPECT_EQ(executor->execute_call_count, 1); // 确保执行器只被调用了一次
    EXPECT_EQ(planner->call_count, 1);
    EXPECT_EQ(executor->execute_call_count, 1);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kCompleted);
    EXPECT_EQ(result2.final_state, massage_task::TaskState::kCompleted);
}

// reset() 复位测试。
TEST(MinimalTaskStateMachineTest, ResetAfterCompletion)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = true;
    executor->next_result.success = true;
    executor->next_result.status = massage_motion::ExecutionStatus::kSucceeded;

    massage_task::MinimalTaskStateMachine machine(planner, executor);

    massage_task::TaskRequest request;
    request.task_id = "reset_after_completion_test";

    const auto result1 = machine.run(request);
    EXPECT_TRUE(result1.success);
    EXPECT_EQ(machine.state(), massage_task::TaskState::kCompleted);
    EXPECT_TRUE(machine.reset());
    EXPECT_EQ(machine.state(), massage_task::TaskState::kIdle);

    const auto result2 = machine.run(request);
    EXPECT_TRUE(result2.success);
    EXPECT_EQ(planner->call_count, 2);
    EXPECT_EQ(executor->execute_call_count, 2);
}

TEST(MinimalTaskStateMachineTest, UnconfirmedStopCannotResetOrSubmitAnotherMotion)
{
    for (auto status : {massage_motion::ExecutionStatus::kCanceled,
            massage_motion::ExecutionStatus::kTimedOut,
            massage_motion::ExecutionStatus::kFailed,
            massage_motion::ExecutionStatus::kSucceeded}) {
        auto planner = std::make_shared<FakePlanner>();
        auto executor = std::make_shared<FakeExecutor>();
        planner->next_result.success = true;
        executor->next_result.status = status;
        executor->next_result.success = status == massage_motion::ExecutionStatus::kSucceeded;
        executor->next_result.evidence.stop = massage_motion::StopEvidence::Unconfirmed;
        executor->next_result.responsibility = massage_motion::ExecutionResponsibility::Pending;
        massage_task::MinimalTaskStateMachine machine(planner, executor);
        massage_task::TaskRequest request;
        const auto result = machine.run(request);
        EXPECT_FALSE(result.success);
        EXPECT_EQ(result.final_state, massage_task::TaskState::kFault);
        EXPECT_FALSE(machine.reset());
        const auto busy = machine.run(request);
        EXPECT_EQ(busy.error, massage_task::TaskError::kBusy);
        EXPECT_EQ(busy.execution_result.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
        EXPECT_EQ(busy.execution_result.evidence.stop, massage_motion::StopEvidence::Unobserved);
        EXPECT_EQ(busy.execution_result.responsibility, massage_motion::ExecutionResponsibility::Pending);
        EXPECT_EQ(executor->execute_call_count, 1);
        EXPECT_EQ(executor->cancel_call_count, 1);
    }
}

TEST(MinimalTaskStateMachineTest, ExecutionExceptionLatchesUnknownStop)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = true;
    executor->throw_execute = true;
    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request;
    const auto result = machine.run(request);
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.execution_result.stop_confirmed());
    EXPECT_FALSE(machine.reset());
    EXPECT_EQ(executor->cancel_call_count, 1);
}

namespace {
// Fixture-only bounded rendezvous. It releases a worker before future destruction
// on any ASSERT return; there is no production thread or scheduling change.
struct ReleasePromise {
    std::promise<void> & promise;
    bool released{false};
    void release() {if (!released) {promise.set_value(); released = true;}}
    ~ReleasePromise() {release();}
};
}

// Mutation: classifying every busy business state as Pending manufactures debt.
TEST(MinimalTaskStateMachineTest, CompletedButUnresetBusyHasNoBackendResponsibility)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = executor->next_result.success = true;
    executor->next_result.status = massage_motion::ExecutionStatus::kSucceeded;
    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request;
    ASSERT_TRUE(machine.run(request).success);
    const auto busy = machine.run(request);
    EXPECT_EQ(busy.error, massage_task::TaskError::kBusy);
    EXPECT_EQ(busy.execution_result.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
    EXPECT_EQ(busy.execution_result.evidence.stop, massage_motion::StopEvidence::Unobserved);
    EXPECT_EQ(busy.execution_result.responsibility, massage_motion::ExecutionResponsibility::None);
    EXPECT_EQ(executor->execute_call_count, 1); EXPECT_EQ(executor->cancel_call_count, 0);
}

// Mutation: projecting the historical reset latch as live Pending never clears
// exported backend debt after real same-identity late completion.
TEST(MinimalTaskStateMachineTest, LateClearChangesBusyResponsibilityWithoutResetOrRewritingHistory)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = true;
    executor->next_result = {false, massage_motion::ExecutionError::kTimeout, 0,
      "stop unknown", massage_motion::ExecutionStatus::kTimedOut,
      {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Unconfirmed},
      massage_motion::ExecutionResponsibility::Pending};
    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request;
    const auto original = machine.run(request);
    ASSERT_EQ(original.execution_result.responsibility, massage_motion::ExecutionResponsibility::Pending);
    executor->live_responsibility = massage_motion::ExecutionResponsibility::None;
    const auto busy = machine.run(request);
    EXPECT_EQ(busy.error, massage_task::TaskError::kBusy);
    EXPECT_EQ(busy.execution_result.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
    EXPECT_EQ(busy.execution_result.evidence.stop, massage_motion::StopEvidence::Unobserved);
    EXPECT_EQ(busy.execution_result.responsibility, massage_motion::ExecutionResponsibility::None);
    EXPECT_FALSE(machine.reset());
    EXPECT_EQ(original.execution_result.responsibility, massage_motion::ExecutionResponsibility::Pending);
    EXPECT_EQ(original.execution_result.evidence.stop, massage_motion::StopEvidence::Unconfirmed);
    EXPECT_EQ(executor->execute_call_count, 1); EXPECT_EQ(executor->cancel_call_count, 1);
}

// Mutation: consulting only the delegate misses the entered-call/before-Operation
// interval. The real MinimalTask state, not the fake, must supply that owner.
TEST(MinimalTaskStateMachineTest, ExecutingBusyRetainsOwnerBeforeDelegateCreatesOperation)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = executor->next_result.success = true;
    executor->next_result.status = massage_motion::ExecutionStatus::kSucceeded;
    executor->live_responsibility = massage_motion::ExecutionResponsibility::None;
    std::promise<void> entered, release;
    auto ready = entered.get_future(); auto released = release.get_future().share();
    executor->on_execute = [&] {
        entered.set_value();
        if (released.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
            throw std::runtime_error("fixture execution release deadline");
    };
    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request;
    auto running = std::async(std::launch::async, [&] {return machine.run(request);});
    ReleasePromise cleanup{release};
    ASSERT_EQ(ready.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    ASSERT_EQ(machine.state(), massage_task::TaskState::kExecuting);
    EXPECT_EQ(executor->execution_responsibility(), massage_motion::ExecutionResponsibility::None);
    const auto busy = machine.run(request);
    EXPECT_EQ(busy.error, massage_task::TaskError::kBusy);
    EXPECT_EQ(busy.execution_result.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
    EXPECT_EQ(busy.execution_result.evidence.stop, massage_motion::StopEvidence::Unobserved);
    EXPECT_EQ(busy.execution_result.responsibility, massage_motion::ExecutionResponsibility::Pending);
    EXPECT_EQ(executor->execute_call_count, 1); EXPECT_EQ(executor->cancel_call_count, 0);
    cleanup.release(); EXPECT_TRUE(running.get().success);
}

// Mutation: treating run_mutex contention alone as physical Pending would make
// a pure planning call acquire backend responsibility before any dispatch.
TEST(MinimalTaskStateMachineTest, PlanningBusyWithCleanDelegateDoesNotManufacturePending)
{
    auto planner = std::make_shared<FakePlanner>();
    auto executor = std::make_shared<FakeExecutor>();
    planner->next_result.success = true;
    std::promise<void> entered, release;
    auto ready = entered.get_future(); auto released = release.get_future().share();
    planner->on_plan = [&] {
        entered.set_value();
        if (released.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
            throw std::runtime_error("fixture planning release deadline");
    };
    massage_task::MinimalTaskStateMachine machine(planner, executor);
    massage_task::TaskRequest request; request.execute = false;
    auto running = std::async(std::launch::async, [&] {return machine.run(request);});
    ReleasePromise cleanup{release};
    ASSERT_EQ(ready.wait_for(std::chrono::seconds(2)), std::future_status::ready);
    ASSERT_EQ(machine.state(), massage_task::TaskState::kPlanning);
    const auto busy = machine.run(request);
    EXPECT_EQ(busy.error, massage_task::TaskError::kBusy);
    EXPECT_EQ(busy.execution_result.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
    EXPECT_EQ(busy.execution_result.evidence.stop, massage_motion::StopEvidence::Unobserved);
    EXPECT_EQ(busy.execution_result.responsibility, massage_motion::ExecutionResponsibility::None);
    cleanup.release(); EXPECT_TRUE(running.get().success);
    EXPECT_EQ(executor->execute_call_count, 0); EXPECT_EQ(executor->cancel_call_count, 0);
}
