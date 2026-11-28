/**
 * @file massage_task_state_machine.cpp
 * @brief 实现正式单段按摩流程，连接进场、姿态校验、手法执行、停止和返回。
 */

#include "massage_task/massage_task_state_machine.hpp"
#include "task_request_validation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "massage_task/technique_motion_limits.hpp"
#include "massage_motion/planning_timer.hpp"

namespace massage_task
{
MassageTaskStateMachine::MassageTaskStateMachine(
  std::shared_ptr<massage_motion::IMotionPlanner> motion_planner,
  std::shared_ptr<ITechniqueTrajectoryPlanner> technique_planner,
  std::shared_ptr<IToolAlignmentValidator> alignment_validator,
  std::shared_ptr<IReturnTrajectorySafetyValidator> return_safety_validator,
  std::shared_ptr<massage_motion::ITrajectoryExecutor> executor,
  std::shared_ptr<massage_motion::IComplianceController> compliance,
  std::shared_ptr<IForceTorqueManager> ft_manager,
  std::shared_ptr<IContactSceneManager> scene_manager,
  std::shared_ptr<IContactMotionExecutor> contact_executor,
  std::shared_ptr<massage_motion::IForceControlPreparation> force_preparation)
  : motion_planner_(std::move(motion_planner)),
  technique_planner_(std::move(technique_planner)),
  alignment_validator_(std::move(alignment_validator)),
  return_safety_validator_(std::move(return_safety_validator)),
  executor_(std::move(executor)),
  compliance_(std::move(compliance)),
  ft_manager_(std::move(ft_manager)),
  scene_manager_(std::move(scene_manager)),
  contact_executor_(std::move(contact_executor)),
  force_preparation_(std::move(force_preparation))
{
  if (!motion_planner_ || !technique_planner_ || !alignment_validator_ ||
    !return_safety_validator_)
  {
    throw std::invalid_argument("推拿状态机核心运动依赖不能为空");
  }
}

std::shared_ptr<MassageTaskStateMachine> MassageTaskStateMachine::planning_instance() const
{
  // 使用独立的 PlanOnly 状态，共享常驻规划器；仅在执行已确认到达边界时串行调用。
  // 不创建新的驱动、SDK 会话或 MoveGroup。
  return std::make_shared<MassageTaskStateMachine>(motion_planner_, technique_planner_,
           alignment_validator_, return_safety_validator_, executor_, compliance_, ft_manager_,
           scene_manager_, contact_executor_);
}

MassageTaskResult MassageTaskStateMachine::run(const MassageTaskRequest & request)
{
  massage_motion::PlanningTimingContext timing_context(
    massage_motion::PlanningTimingContext::current().empty() ?
    request.task_id : massage_motion::PlanningTimingContext::current());
  // run() 在整个流程中持有运行锁；取消通过独立锁和原子信号进入，不能并发运行新段。
  std::unique_lock<std::mutex> run_lock(run_mutex_, std::try_to_lock);
  if (!run_lock.owns_lock() || state_.load() != MassageTaskState::kIdle)
  {
    MassageTaskResult busy;
    busy.final_state = state_.load();
    busy.error = MassageTaskError::kBusy;
    busy.primary_error = busy.error;
    busy.last_execution_result.responsibility = massage_motion::ExecutionResponsibility::Pending;
    busy.message = "推拿状态机正在运行或尚未复位";
    busy.primary_message = busy.message;
    return busy;
  }

  {
    std::lock_guard<std::mutex> lock(cancel_mutex_);
    run_active_ = true;
    state_.store(MassageTaskState::kReady);
  }
  struct RunGuard
  {
    std::mutex & mutex;
    bool & active;
    ~RunGuard()
    {
      std::lock_guard<std::mutex> lock(mutex);
      active = false;
    }
  } run_guard{cancel_mutex_, run_active_};
  // 所有分支先经过相同的环境、授权和运动依赖门禁，避免专用按压绕过公共校验。
  const bool common_plan_only = request.execution_mode == MassageExecutionMode::kPlanOnly;
  MassageTaskError common_error = MassageTaskError::kNone;
  std::string common_message = detail::validate_common_request(request);
  if (!common_message.empty())
  {
    common_error = MassageTaskError::kInvalidRequest;
  }
  else if (!common_plan_only && request.execution_environment == "real" && !request.parameters_confirmed)
  {
    common_error = MassageTaskError::kAuthorizationRequired;
    common_message = "真机执行要求显式确认参数";
  }
  else if (!common_plan_only && !executor_)
  {
    common_error = MassageTaskError::kInvalidRequest;
    common_message = "执行模式缺少轨迹执行器";
  }
  if (common_error != MassageTaskError::kNone)
  {
    MassageTaskResult rejected;
    rejected.error = rejected.primary_error = common_error;
    rejected.message = rejected.primary_message = common_message;
    rejected.recovery_succeeded = true;
    rejected.final_state = MassageTaskState::kFault;
    state_ = rejected.final_state;
    return rejected;
  }
  // 显式恒力按压使用自己的搜索/保持/释放链及现场 profile，不沿用位置手法参数。
  try
  {
    if (request.press_force.enabled)
      return run_force_press(request);
    return run_position_task(request);
  } catch (...)
  {
    // 无法取得执行结果时不宣称停止或恢复；停止请求必须在 run_active_ 退出前传播。
    cancellation_->cancel();
    recovery_required_ = true;
    MassageTaskResult failed;
    failed.error = failed.primary_error = MassageTaskError::kRecoveryFailed;
    failed.last_execution_result = {false, massage_motion::ExecutionError::kExecutionFailed, 0,
      "task dispatch exception; completion unknown", massage_motion::ExecutionStatus::kFailed,
      {massage_motion::MotionSubmission::Unknown, massage_motion::StopEvidence::Unconfirmed},
      massage_motion::ExecutionResponsibility::Pending};
    try
    {
      throw;
    } catch (const std::exception & e)
    {
      failed.message = e.what();
    }
    catch (...)
    {
      failed.message = "单段执行发生未知异常";
    }
    failed.primary_message = failed.message;
    failed.final_state = MassageTaskState::kFault;
    // 主异常与停止请求异常分别保留；停止调用成功也不能代替物理停止确认。
    const auto request_stop = [&](const char * backend, const auto & executor) {
      if (!executor)
        return;
      try
      {
        executor->cancel();
      }
      catch (const std::exception & error)
      {
        failed.message += std::string("；") + backend + " 停止请求异常: " + error.what();
      }
      catch (...)
      {
        failed.message += std::string("；") + backend + " 停止请求发生未知异常";
      }
    };
    request_stop("接触执行器", contact_executor_);
    request_stop("轨迹执行器", executor_);
    failed.contact = contact_feedback();
    state_ = failed.final_state;
    return failed;
  }
}

bool MassageTaskStateMachine::cancel()
{
  std::lock_guard<std::mutex> lock(cancel_mutex_);
  const auto current = state_.load();
  if (!run_active_ || current == MassageTaskState::kIdle || current == MassageTaskState::kComplete ||
    current == MassageTaskState::kCanceled || current == MassageTaskState::kFault)
  {
    return false;
  }
  cancel_requested_.store(true);
  cancellation_->cancel();
  if (contact_executor_)
    contact_executor_->cancel();
  if (executor_)
  {
    executor_->cancel();
  }
  // run() 在接触执行器确认停止后关闭柔顺控制。
  // 若在此处关闭，就会与正在执行的原生运动或逐点参考运动产生竞态。
  return true;
}

bool MassageTaskStateMachine::reset()
{
  std::unique_lock<std::mutex> run_lock(run_mutex_, std::try_to_lock);
  if (!run_lock.owns_lock() || recovery_required_)
    return false;
  std::lock_guard<std::mutex> lock(cancel_mutex_);
  const auto current = state_.load();
  if (current != MassageTaskState::kIdle && current != MassageTaskState::kComplete &&
    current != MassageTaskState::kCanceled && current != MassageTaskState::kFault)
  {
    return false;
  }
  cancel_requested_.store(false);
  cancellation_ = std::make_shared<massage_motion::ExecutionCancellation>();
  state_.store(MassageTaskState::kIdle);
  return true;
}

MassageTaskState MassageTaskStateMachine::state() const
{
  return state_.load();
}

std::string to_string(MassageTaskState state)
{
  switch (state)
  {
    case MassageTaskState::kIdle: return "idle";
    case MassageTaskState::kPrepareForceControl: return "prepare_force_control";
    case MassageTaskState::kForceReady: return "force_ready";
    case MassageTaskState::kReady: return "ready";
    case MassageTaskState::kMoveStandby: return "move_standby";
    case MassageTaskState::kMoveWorkReady: return "move_work_ready";
    case MassageTaskState::kVerifyToolAlignment: return "verify_tool_alignment";
    case MassageTaskState::kMovePreContact: return "move_pre_contact";
    case MassageTaskState::kMoveTechniqueStart: return "move_technique_start";
    case MassageTaskState::kZeroAndValidateFt: return "zero_and_validate_ft";
    case MassageTaskState::kGuardedContactEntry: return "guarded_contact_entry";
    case MassageTaskState::kContactConfirmed: return "contact_confirmed";
    case MassageTaskState::kRampNormalForce: return "ramp_normal_force";
    case MassageTaskState::kExecuteTechnique: return "execute_technique";
    case MassageTaskState::kReleaseNormalForce: return "release_normal_force";
    case MassageTaskState::kInterCycleRetreat: return "inter_cycle_retreat";
    case MassageTaskState::kInterCycleReturn: return "inter_cycle_return";
    case MassageTaskState::kRetreat: return "retreat";
    case MassageTaskState::kReturnOverhead: return "return_overhead";
    case MassageTaskState::kMoveSafeReturnExit: return "move_safe_return_exit";
    case MassageTaskState::kComplete: return "complete";
    case MassageTaskState::kCanceled: return "canceled";
    case MassageTaskState::kFault: return "fault";
    default: return "unknown";
  }
}

std::string to_string(MassageExecutionMode mode)
{
  switch (mode)
  {
    case MassageExecutionMode::kPlanOnly: return "plan_only";
    case MassageExecutionMode::kFreeSpace: return "free_space";
    case MassageExecutionMode::kCompliantContact: return "compliant_contact";
    default: return "unknown";
  }
}

bool parse_execution_mode(
  const std::string & value, MassageExecutionMode * mode)
{
  if (!mode)
    return false;
  if (value == "plan_only")
  {
    *mode = MassageExecutionMode::kPlanOnly;
    return true;
  }
  if (value == "free_space")
  {
    *mode = MassageExecutionMode::kFreeSpace;
    return true;
  }
  if (value == "compliant_contact")
  {
    *mode = MassageExecutionMode::kCompliantContact;
    return true;
  }
  return false;
}

}  // 命名空间 massage_task
