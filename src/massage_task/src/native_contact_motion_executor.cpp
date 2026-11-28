/**
 * @file native_contact_motion_executor.cpp
 * @brief 通过注入的执行后端运行原生 LIN/CIRC，同时监测接触反馈并确认停止。
 */

#include "massage_task/native_contact_motion_executor.hpp"
#include <cmath>
#include <algorithm>
#include <future>
#include <stdexcept>

namespace massage_task
{
namespace
{
struct NativeContinuation : ContactMotionContinuation
{
  const NativeContactMotionExecutor * owner{nullptr};
  std::vector<massage_motion::PlannedMotionSegment> remaining;
  bool replan_first{false};
};
}
NativeContactMotionExecutor::NativeContactMotionExecutor(
  std::shared_ptr<massage_motion::ITrajectoryExecutor> executor,
  std::shared_ptr<massage_motion::IMotionPlanner> planner,
  std::shared_ptr<massage_motion::IComplianceController> compliance)
  : executor_(std::move(executor)), planner_(std::move(planner)), compliance_(std::move(compliance))
{
  if (!executor_ || !planner_)
    throw std::invalid_argument("native contact dependencies required");
}

ContactMotionResult NativeContactMotionExecutor::execute(
  const massage_motion::PlanResult & plan,
  const std::function<ContactMotionDecision()> & monitor,
  std::shared_ptr<ContactMotionContinuation> continuation)
{
  return execute_impl(plan, monitor, std::move(continuation), false);
}
ContactMotionResult NativeContactMotionExecutor::execute_release(
  const massage_motion::PlanResult & plan, const std::function<ContactMotionDecision()> & monitor)
{
  return execute_impl(plan, monitor, nullptr, true);
}
ContactMotionResult NativeContactMotionExecutor::execute_impl(
  const massage_motion::PlanResult & plan, const std::function<ContactMotionDecision()> & monitor,
  std::shared_ptr<ContactMotionContinuation> continuation, bool release)
{
  massage_motion::ExecutionEvidence accumulated;
  auto responsibility = massage_motion::ExecutionResponsibility::None;
  std::vector<std::string> limiting_reasons;
  const auto finish = [&](ContactMotionResult result) {
      result.execution_evidence = accumulated;
      result.execution_responsibility = responsibility;
      result.limiting_reasons=limiting_reasons;
      return result;
    };
  const auto retain = [&](massage_motion::ExecutionEvidence next) {
      accumulated = massage_motion::accumulate_execution_evidence(accumulated, next);
    };
  std::unique_lock<std::mutex> lock(execution_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    responsibility = massage_motion::ExecutionResponsibility::Pending;
    return finish({false, "contact executor already active", nullptr, false});
  }
  if (executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) {
    responsibility = massage_motion::ExecutionResponsibility::Pending;
    return finish({false, "previous delegated contact responsibility pending", nullptr, false});
  }
  {
    std::lock_guard<std::mutex> cancel_lock(cancellation_mutex_);
    canceled_.store(false);
    cancellation_ = std::make_shared<massage_motion::ExecutionCancellation>();
  }
  if (!plan.success || !monitor)
    return finish({false, "invalid native contact plan or monitor", nullptr});
  auto rest = std::make_shared<NativeContinuation>();
  if (continuation)
  {
    auto native = std::dynamic_pointer_cast<NativeContinuation>(continuation);
    if (!native || native->owner != this)
      return finish({false, "foreign native continuation", nullptr});
    *rest = *native;
  }
  else
  {
    rest->owner = this;
    rest->remaining = plan.execution_segments;
  }
  if (rest->remaining.empty())
    return finish({false, "native geometry is missing", nullptr});
  for (const auto & segment : rest->remaining)
    if (segment.motion_type != massage_motion::MotionType::kLin &&
      segment.motion_type != massage_motion::MotionType::kCirc)
      return finish({false, "only LIN/CIRC are allowed during native force", nullptr});

  while (!rest->remaining.empty()) {
    ContactMotionDecision gate;
    try
    {
      gate = canceled_.load()?ContactMotionDecision::kFault:monitor();
    }
    catch (const std::exception & e)
    {
      return finish({false, std::string("接触门禁异常: ") + e.what(), nullptr});
    }
    catch (...)
    {
      return finish({false, "接触门禁发生未知异常", nullptr});
    }
    if (gate == ContactMotionDecision::kFault)
      return finish({false, "contact feedback/cancel gate failed", nullptr});
    if (gate == ContactMotionDecision::kStop)
      return finish({true, "contact gate reached before next reference", rest});
    auto & segment = rest->remaining.front();
    if (rest->replan_first)
    {
      if (!compliance_)
        return finish({false, "contact continuation requires compliance feedback", nullptr});
      // 接触搜索继续朝原先受限的 LIN 终点运动，
      // 不重启未完成的圆弧，也不虚构新的关节轨迹起点。
      const auto * target = std::get_if<massage_motion::PoseTarget>(&segment.target);
      if (segment.motion_type != massage_motion::MotionType::kLin || !target || target->linear_cycle_count)
        return finish({false, "partial native geometry requires an explicit new plan", nullptr});
      const auto feedback = compliance_->feedback();
      if (feedback.stale || feedback.status != massage_motion::ComplianceStatus::kActive ||
        feedback.joint_names.empty() || feedback.joint_names.size() != feedback.joint_positions.size())
        return finish({false, "fresh joints required to replan contact continuation", nullptr});
      massage_motion::MotionRequest request;
      request.request_id = segment.request_id + "_resume";
      request.motion_type = segment.motion_type;
      request.target = segment.target;
      request.velocity_scale = segment.velocity_scale;
      request.acceleration_scale = segment.acceleration_scale;
      moveit_msgs::msg::RobotState start;
      start.joint_state.name = feedback.joint_names;
      start.joint_state.position = feedback.joint_positions;
      start.is_diff = true;
      request.start_state = start;
      const auto replanned = planner_->plan(request);
      if (!replanned.success || replanned.trajectory.joint_trajectory.points.empty())
        return finish({false, "contact continuation planning failed: " + replanned.message, nullptr});
      segment.trajectory = replanned.trajectory;
      rest->replan_first = false;
    }
    massage_motion::ExecutionRequest request;
    request.native_force_release = release;
    request.cancellation = cancellation_;
    request.request_id = segment.request_id;
    request.robot_trajectory = segment.trajectory;
    request.motion_type = segment.motion_type;
    request.motion_target = segment.target;
    request.has_motion_semantics = true;
    request.velocity_scale = segment.velocity_scale;
    request.acceleration_scale = segment.acceleration_scale;
    request.planner_id = segment.planner_id;
    request.desired_cartesian_speed_m_s = segment.desired_cartesian_speed_m_s;
    request.desired_cartesian_acceleration_m_s2 = segment.desired_cartesian_acceleration_m_s2;
    request.allow_motion_time_scaling = segment.allow_motion_time_scaling;
    request.cartesian_path_length_m = segment.cartesian_path_length_m;
    request.translation_tolerance_m = segment.translation_tolerance_m;
    if (release)
    {
      request.maximum_cartesian_speed_m_s = segment.desired_cartesian_speed_m_s;
      request.maximum_cartesian_acceleration_m_s2 = segment.desired_cartesian_acceleration_m_s2;
    }
    if (segment.trajectory.joint_trajectory.points.empty())
      return finish({false, "native contact segment lacks prechecked trajectory", nullptr});
    const auto & duration = segment.trajectory.joint_trajectory.points.back().time_from_start;
    request.timeout = duration.sec + duration.nanosec * 1e-9 + 5.0;
    if (segment.allow_motion_time_scaling && std::isfinite(segment.execution_timeout_s) &&
        segment.execution_timeout_s > 0)
      request.timeout = segment.execution_timeout_s;
    // 底层执行阻塞等待结果，当前线程继续轮询反馈门禁；触发停止后仍等待执行结果收口。
    // 5 ms 是本层监测轮询间隔，不代表控制柜内部伺服或力控周期。
    std::future<massage_motion::ExecutionResult> future;
    try {
      future = std::async(std::launch::async, [this, request]() {
          return executor_->execute(request);
        });
    } catch (const std::exception & error) {
      retain({massage_motion::MotionSubmission::Unknown, massage_motion::StopEvidence::Unconfirmed});
      responsibility = massage_motion::ExecutionResponsibility::Pending;
      return finish({false, std::string("contact asynchronous dispatch exception: ") + error.what(), nullptr, false});
    }
    catch (...) {
      retain({massage_motion::MotionSubmission::Unknown, massage_motion::StopEvidence::Unconfirmed});
      responsibility = massage_motion::ExecutionResponsibility::Pending;
      return finish({false, "unknown contact asynchronous dispatch exception", nullptr, false});
    }
    auto decision = ContactMotionDecision::kContinue;
    bool stop_requested = false;
    std::string monitor_error;
    while (future.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
      if (canceled_.load())
        decision = ContactMotionDecision::kFault;
      else if (decision == ContactMotionDecision::kContinue)
      {
        try
        {
          decision = monitor();
        }
        catch (const std::exception & e)
        {
          decision = ContactMotionDecision::kFault;
          monitor_error = e.what();
        }
        catch (...)
        {
          decision = ContactMotionDecision::kFault;
          monitor_error = "监测发生未知异常";
        }
      }
      if (decision != ContactMotionDecision::kContinue && !stop_requested)
      {
        stop_requested = true;
        cancellation_->cancel();
        try
        {
          const auto cancel_result = executor_->request_cancel();
          if (cancel_result.propagation != massage_motion::CancelPropagation::Requested)
            monitor_error += "；取消请求未接受: " + cancel_result.message;
        }
        catch (const std::exception & error)
        {
          monitor_error += std::string("；取消后端异常: ") + error.what();
          decision = ContactMotionDecision::kFault;
        }
        catch (...)
        {
          monitor_error += "；取消后端异常";
          decision = ContactMotionDecision::kFault;
        }
      }
    }
    massage_motion::ExecutionResult result;
    try
    {
      result = future.get();
    }
    catch (const std::exception & e)
    {
      retain({massage_motion::MotionSubmission::Unknown, massage_motion::StopEvidence::Unconfirmed});
      responsibility = massage_motion::ExecutionResponsibility::Pending;
      return finish({false, std::string("执行后端异常，停止未确认: ") + e.what(), nullptr, false});
    }
    catch (...)
    {
      retain({massage_motion::MotionSubmission::Unknown, massage_motion::StopEvidence::Unconfirmed});
      responsibility = massage_motion::ExecutionResponsibility::Pending;
      return finish({false, "执行后端发生未知异常，停止未确认", nullptr, false});
    }
    retain(result.evidence);
    for(const auto &limit:result.limiting_reasons)
      if(std::find(limiting_reasons.begin(),limiting_reasons.end(),limit)==limiting_reasons.end())limiting_reasons.push_back(limit);
    if (result.responsibility == massage_motion::ExecutionResponsibility::Pending)
      responsibility = massage_motion::ExecutionResponsibility::Pending;
    // A clean no-op has no this-segment motion; it cannot clear an earlier
    // Unknown/Unconfirmed segment or invent an observed physical stop.
    const bool clean_no_motion =
      responsibility == massage_motion::ExecutionResponsibility::None &&
      result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted &&
      result.evidence.stop == massage_motion::StopEvidence::Unobserved &&
      accumulated.submission != massage_motion::MotionSubmission::Unknown &&
      accumulated.stop != massage_motion::StopEvidence::Unconfirmed;
    if (responsibility == massage_motion::ExecutionResponsibility::Pending ||
      (!result.stop_confirmed() && !clean_no_motion))
      return finish({false, "native contact stop unconfirmed: " + result.message, nullptr, false});
    if (canceled_.load() || decision == ContactMotionDecision::kFault)
      return finish({false, "接触监测故障或取消: " + monitor_error + "; " + result.message, nullptr});
    if (decision == ContactMotionDecision::kStop)
    {
      if (!result.success && result.status != massage_motion::ExecutionStatus::kCanceled)
        return finish({false, "native stop was not acknowledged: " + result.message, nullptr});
      if (result.success)
        rest->remaining.erase(rest->remaining.begin());
      else
        rest->replan_first = true;
      return finish({true, "native reference stopped at contact gate", rest->remaining.empty() ? nullptr : rest});
    }
    if (!result.success)
      return finish({false, result.message, nullptr});
    rest->remaining.erase(rest->remaining.begin());
  }
  return finish({true, "native contact reference completed", nullptr});
}
void NativeContactMotionExecutor::cancel()
{
  std::lock_guard<std::mutex> lock(cancellation_mutex_);
  canceled_.store(true);
  if (cancellation_)
    cancellation_->cancel();
  executor_->request_cancel();
}
}
