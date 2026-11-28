/**
 * @file technique_task_orchestrator.cpp
 * @brief 管理组合任务工作线程、段顺序、版本更新、进度反馈和取消恢复。
 */

#include "massage_task/technique_task_orchestrator.hpp"

#include <limits>
#include <stdexcept>
#include <chrono>
#include "massage_motion/planning_timer.hpp"

namespace massage_task
{
namespace
{

constexpr std::size_t kNoSegment = std::numeric_limits<std::size_t>::max();

TechniqueTaskPhase phase_for_result(const MassageTaskResult & result)
{
  if (!result.recovery_succeeded && result.recovery_attempted)
  {
    return TechniqueTaskPhase::kBlocked;
  }
  if (result.error == MassageTaskError::kCanceled)
  {
    return TechniqueTaskPhase::kCanceled;
  }
  return TechniqueTaskPhase::kFailed;
}

}  // 匿名命名空间

TechniqueTaskOrchestrator::TechniqueTaskOrchestrator(
  std::shared_ptr<ITechniqueSegmentDispatcher> dispatcher,
  bool enable_whole_task_preplanning, rclcpp::Clock::SharedPtr clock,
  std::shared_ptr<MotionFlow> motion_flow)
: dispatcher_(std::move(dispatcher)), motion_flow_(std::move(motion_flow)),
  enable_whole_task_preplanning_(enable_whole_task_preplanning),
  clock_(clock ? std::move(clock) : std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME))
{
  if (!dispatcher_)
  {
    throw std::invalid_argument("任务编排器必须拥有三手法分派器");
  }
  feedback_.phase = TechniqueTaskPhase::kIdle;
  feedback_.current_segment_index = kNoSegment;
}

TechniqueTaskOrchestrator::~TechniqueTaskOrchestrator()
{
  (void)cancel();
  wait();
}

TechniqueTaskStartResult TechniqueTaskOrchestrator::start(
  const TechniqueTaskRequest & request,
  FeedbackCallback feedback_callback,
  ResultCallback result_callback,
  bool initially_canceled)
{
  std::lock_guard<std::mutex> start_lock(start_mutex_);
  TechniqueTaskStartResult result;
  if (dispatcher_->contact_blocked()) {result.message="接触恢复尚未确认，拒绝新任务";return result;}
  if (!motion_flow_ && request.execution_mode != TechniqueTaskExecutionMode::kPlanOnly &&
      (request.environment == TechniqueTaskEnvironment::kReal || request.segments.empty()))
  {
    result.message = "实机执行和空任务必须装配运动流程模块";
    return result;
  }
  result.validation = validate_technique_task(request, clock_.get());
  if (!result.validation.valid)
  {
    result.message = result.validation.message();
    return result;
  }

  std::thread completed_worker;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_ || worker_faulted_)
    {
      result.message = worker_faulted_ ? "工作线程异常后停止/恢复未确认，拒绝新任务" : "已有任务正在执行";
      return result;
    }
    // 工作线程在退出前调用结果回调；此处回收已完成的线程，
    // 使常驻节点能够接收下一个 Goal。
    if (worker_.joinable()) completed_worker = std::move(worker_);
  }
  if (completed_worker.joinable()) completed_worker.join();

  std::lock_guard<std::mutex> lock(mutex_);
  if (active_ || worker_.joinable() || worker_faulted_)
  {
    result.message = "已有任务正在执行或尚未回收工作线程";
    return result;
  }
  active_ = true;
  recovery_active_ = false;
  preflight_active_ = motion_flow_ && request.execution_mode != TechniqueTaskExecutionMode::kPlanOnly;
  cancel_requested_.store(initially_canceled);
  active_request_ = request;
  current_segment_index_ = kNoSegment;
  transition_locked_ = false;
  feedback_ = TechniqueTaskFeedback();
  feedback_.phase = TechniqueTaskPhase::kValidating;
  feedback_.task_id = request.task_id;
  feedback_.task_revision = request.revision;
  feedback_.current_segment_index = kNoSegment;
  result.accepted = true;
  result.message = "任务已接收";
  try
  {
    worker_ = std::thread([this, request, feedback_callback, result_callback] {
      run_worker([&] {return run_task(request, feedback_callback);}, result_callback);
    });
  }
  catch (const std::exception & error)
  {
    active_ = false;
    result.accepted = false;
    result.message = std::string("无法创建任务工作线程：") + error.what();
    feedback_.phase = TechniqueTaskPhase::kFailed;
    feedback_.message = result.message;
  }
  return result;
}

bool TechniqueTaskOrchestrator::recover_contact(const std::string & id,std::uint64_t revision,
  const std::string & session,FeedbackCallback f,ResultCallback done, bool initially_canceled)
{
  std::lock_guard<std::mutex> start(start_mutex_);
  std::thread previous;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_ || !dispatcher_->recovery_matches(id,revision,session)) return false;
    if (worker_.joinable()) previous=std::move(worker_);
  }
  if (previous.joinable()) previous.join();
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = true;
  recovery_active_ = true;
  transition_locked_ = false;
  preflight_active_ = false;
  cancel_requested_.store(initially_canceled);
  const auto previous_contact = feedback_.contact;
  feedback_ = TechniqueTaskFeedback();
  feedback_.contact = previous_contact;
  feedback_.current_segment_index = kNoSegment;
  feedback_.task_id = id;
  feedback_.task_revision = revision;
  feedback_.phase = TechniqueTaskPhase::kRecovering;
  try
  {
    worker_ = std::thread([this, id, revision, session, f, done] {
      run_worker([&] {
        TechniqueTaskResult result;
        result.task_id = id;
        result.task_revision = revision;
        if (cancel_requested_.load())
        {
          result.final_phase = TechniqueTaskPhase::kCanceled;
          result.recovery_required = true;
          result.contact = feedback().contact;
          result.message = "恢复启动前已取消，保留接触恢复阻断";
          return result;
        }
        auto motion_owner = motion_flow_ ? motion_flow_->acquire(true) : nullptr;
        if (motion_flow_ && !motion_owner)
        {
          result.final_phase = TechniqueTaskPhase::kBlocked;
          result.recovery_required = true;
          result.message = "运动通道正被占用，恢复尚未执行";
          return result;
        }
        const auto raw = dispatcher_->recover_contact(id, revision, session, [&](const auto & c) {
          if (cancel_requested_.load()) dispatcher_->cancel();
          auto value = feedback();
          value.contact = c;
          value.phase = TechniqueTaskPhase::kRecovering;
          publish_feedback(value, f);
        });
        result.contact = raw.contact;
        result.success = raw.success;
        if (result.success && !dispatcher_->reset_after_segment()) result.success = false;
        if (result.success && motion_flow_)
        {
          const auto confirmed = motion_flow_->confirm_recovery(*motion_owner, raw.contact);
          result.success = confirmed.success;
          if (!confirmed.success)
            result.message = confirmed.message;
        }
        result.stop_confirmed = raw.last_execution_result.stop_confirmed();
        result.recovery_confirmed = result.success;
        result.recovery_required = !result.success;
        result.final_phase = result.success ? TechniqueTaskPhase::kCompleted : TechniqueTaskPhase::kBlocked;
        if (result.message.empty()) result.message = raw.message;
        return result;
      }, done);
    });
  }
  catch (const std::exception & error)
  {
    active_ = false;
    recovery_active_ = false;
    feedback_.phase = TechniqueTaskPhase::kBlocked;
    feedback_.message = std::string("无法创建恢复工作线程：") + error.what();
    return false;
  }
  return true;
}

bool TechniqueTaskOrchestrator::cancel()
{
  std::shared_ptr<ITechniqueSegmentDispatcher> dispatcher;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_)
    {
      return false;
    }
    cancel_requested_.store(true);
    feedback_.phase = TechniqueTaskPhase::kStopping;
    feedback_.message = "已接收取消请求，等待停止和恢复确认";
    dispatcher = dispatcher_;
  }
  // 后端停止流程由状态机负责；当前段仍在规划时，此调用可以返回 false。
  // 工作线程仍会检查 cancel_requested_，并阻止后续段下发。
  if (motion_flow_) motion_flow_->cancel();
  (void)dispatcher->cancel();
  return true;
}

bool TechniqueTaskOrchestrator::update(
  const TechniqueTaskUpdateRequest & request, std::string * message,
  std::uint64_t * applied_revision)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_)
  {
    if (message) *message = "没有正在执行的任务";
    return false;
  }
  if (recovery_active_)
  {
    if (message) *message = "接触恢复期间不接受段更新";
    return false;
  }
  if (!active_request_.segments.empty() && active_request_.segments.front().press_force.enabled) {
    if (message) *message="接触按压不接受在线段更新";
    return false;
  }
  if (request.task_id != active_request_.task_id)
  {
    if (message) *message = "任务 ID 不匹配";
    return false;
  }
  if (request.expected_revision != active_request_.revision)
  {
    if (message) *message = "任务版本已过期";
    return false;
  }
  if (preflight_active_ || transition_locked_)
  {
    if (message) *message = "剩余段预规划或转场收尾已锁定，请在下一段边界重试更新";
    return false;
  }
  if (current_segment_index_ != kNoSegment &&
    request.first_replaced_segment <= current_segment_index_)
  {
    if (message) *message = "当前段或已锁定段不可更新";
    return false;
  }
  if (request.first_replaced_segment > active_request_.segments.size())
  {
    if (message) *message = "更新起始段超出任务范围";
    return false;
  }

  TechniqueTaskRequest candidate = active_request_;
  if (candidate.revision == std::numeric_limits<std::uint64_t>::max())
  {
    if (message) *message = "任务版本号已达上限";
    return false;
  }
  candidate.revision = active_request_.revision + 1U;
  candidate.segments.resize(request.first_replaced_segment);
  candidate.segments.insert(
    candidate.segments.end(), request.replacement_segments.begin(),
    request.replacement_segments.end());
  const auto validation = validate_technique_task(candidate, clock_.get(),
    current_segment_index_ == kNoSegment ? 0U : current_segment_index_ + 1U);
  if (!validation.valid)
  {
    if (message) *message = validation.message();
    return false;
  }
  active_request_ = std::move(candidate);
  feedback_.task_revision = active_request_.revision;
  if (applied_revision) *applied_revision = active_request_.revision;
  if (message) *message = "后续段更新已接受，将从下一段边界生效";
  return true;
}

TechniqueTaskSnapshot TechniqueTaskOrchestrator::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return {active_, feedback_};
}

TechniqueTaskFeedback TechniqueTaskOrchestrator::feedback() const
{
  return snapshot().feedback;
}

bool TechniqueTaskOrchestrator::active() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_;
}

void TechniqueTaskOrchestrator::wait()
{
  std::thread worker;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (worker_.joinable()) worker = std::move(worker_);
  }
  if (worker.joinable()) worker.join();
}

void TechniqueTaskOrchestrator::publish_feedback(
  TechniqueTaskFeedback value, const FeedbackCallback & callback)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // 当前段可能仍使用旧请求副本；对外版本始终取已接受的活动请求版本。
    value.task_revision = feedback_.task_revision;
    if (cancel_requested_.load())
    {
      value.phase = TechniqueTaskPhase::kStopping;
      value.message = feedback_.message;
    }
    feedback_ = value;
  }
  // 先保存快照再释放锁，允许用户回调查询反馈而不递归占用 mutex_。
  if (callback) callback(value);
}

TechniqueTaskResult TechniqueTaskOrchestrator::run_task(
  TechniqueTaskRequest request,
  FeedbackCallback feedback_callback)
{
  if (motion_flow_ && request.execution_mode != TechniqueTaskExecutionMode::kPlanOnly)
    return run_flow_task(request, feedback_callback);
  TechniqueTaskResult result;
  result.task_id = request.task_id;
  result.task_revision = request.revision;
  result.final_phase = TechniqueTaskPhase::kValidating;
  std::uint64_t preflight_revision = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t planned_revision = std::numeric_limits<std::uint64_t>::max();
  PreparedTechniqueTask prepared_task;
  const bool plan_only = request.execution_mode == TechniqueTaskExecutionMode::kPlanOnly;
  const bool whole_task = enable_whole_task_preplanning_ &&
    request.execution_mode == TechniqueTaskExecutionMode::kFreeSpace;

  if (cancel_requested_.load())
  {
    // 工作线程尚未进入规划/执行，无本任务控制副作用可恢复，也没有新的停稳证据。
    result.final_phase = TechniqueTaskPhase::kCanceled;
    result.recovery_confirmed = true;
    result.message = "任务启动前已取消，未进行规划或下发运动";
    return result;
  }

  for (std::size_t index = 0U;; ++index)
  {
    TechniqueTaskRequest task_snapshot;
    TechniqueSegment segment;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (cancel_requested_.load()) break;
      if (index >= active_request_.segments.size())
      {
        result.success = true;
        result.final_phase = TechniqueTaskPhase::kCompleted;
        result.message = plan_only ? "组合任务仅规划完成，未下发运动" : "组合任务执行完成";
        break;
      }
      // 在段边界锁定当前段并复制请求；在线更新只能影响后续段。
      transition_locked_ = false;
      current_segment_index_ = index;
      task_snapshot = active_request_;
      task_snapshot.skip_initial_standby = active_request_.skip_initial_standby || index > 0U;
      segment = task_snapshot.segments[index];
      result.task_revision = task_snapshot.revision;
      if (!whole_task && task_snapshot.environment == TechniqueTaskEnvironment::kReal &&
        task_snapshot.execution_mode != TechniqueTaskExecutionMode::kPlanOnly &&
        preflight_revision != task_snapshot.revision)
        preflight_active_ = true;
    }

    TechniqueTaskFeedback feedback;
    feedback.phase = TechniqueTaskPhase::kPlanning;
    feedback.task_id = task_snapshot.task_id;
    feedback.task_revision = task_snapshot.revision;
    feedback.current_segment_index = index;
    feedback.current_segment_id = segment.segment_id;
    feedback.completed_segments = result.completed_segments;
    publish_feedback(feedback, feedback_callback);

    if (!whole_task && task_snapshot.environment == TechniqueTaskEnvironment::kReal &&
      task_snapshot.execution_mode != TechniqueTaskExecutionMode::kPlanOnly &&
      preflight_revision != task_snapshot.revision)
    {
      const auto checked = dispatcher_->preflight(task_snapshot, index,
        [this]() {return cancel_requested_.load();});
      {
        std::lock_guard<std::mutex> lock(mutex_);
        preflight_active_ = false;
      }
      if (!checked.accepted)
      {
        result.final_phase = phase_for_result(checked.raw_result);
        result.stop_confirmed = checked.raw_result.last_execution_result.stop_confirmed();
        result.recovery_confirmed = checked.raw_result.recovery_succeeded;
        result.recovery_required = !checked.raw_result.recovery_succeeded;
        result.message = checked.message;
        goto finished;
      }
      preflight_revision = task_snapshot.revision;
      if (cancel_requested_.load()) break;
    }

    for (std::size_t repetition = 0U;
      repetition < segment.repetitions; ++repetition)
    {
      if (cancel_requested_.load()) break;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        transition_locked_ = false;
      }
      if (whole_task)
      {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (active_request_.revision != task_snapshot.revision)
          {
            task_snapshot = active_request_;
            segment = task_snapshot.segments[index];
            result.task_revision = task_snapshot.revision;
          }
          if (planned_revision != task_snapshot.revision)
            preflight_active_ = true;
        }
        // 更新版本后旧预规划结果失效，从当前段/重复边界重新连接完整剩余路径。
        if (planned_revision != task_snapshot.revision)
        {
          prepared_task = dispatcher_->plan_remaining(
            task_snapshot, index, repetition,
            [this]() {return cancel_requested_.load();});
          {
            std::lock_guard<std::mutex> lock(mutex_);
            preflight_active_ = false;
          }
          if (!prepared_task.accepted)
          {
            result.final_phase = phase_for_result(prepared_task.raw_result);
            result.stop_confirmed = prepared_task.raw_result.last_execution_result.stop_confirmed();
            result.recovery_confirmed = prepared_task.raw_result.recovery_succeeded;
            result.recovery_required = prepared_task.raw_result.recovery_attempted &&
              !prepared_task.raw_result.recovery_succeeded;
            result.message = prepared_task.message;
            goto finished;
          }
          planned_revision = task_snapshot.revision;
          if (cancel_requested_.load()) break;
        }
      }
      feedback.phase = plan_only ? TechniqueTaskPhase::kPlanning : TechniqueTaskPhase::kRunning;
      feedback.task_revision = task_snapshot.revision;
      feedback.current_segment_id = segment.segment_id;
      feedback.current_repetition = repetition;
      feedback.completed_cycles = 0U;
      feedback.total_cycles = segment.technique == massage_motion::TechniquePathType::kPush ?
        segment.push_cycles : segment.technique == massage_motion::TechniquePathType::kPress ?
        std::get<massage_motion::PressPathRequest>(segment.parameters).cycles :
        std::get<massage_motion::KneadPathRequest>(segment.parameters).cycles;
      feedback.cycle_progress_known =
        segment.technique == massage_motion::TechniquePathType::kPush &&
        task_snapshot.execution_mode != TechniqueTaskExecutionMode::kPlanOnly;
      publish_feedback(feedback, feedback_callback);

      auto dispatch_segment = segment;
      const bool has_following_segment =
        repetition + 1U < segment.repetitions ||
        index + 1U < task_snapshot.segments.size();
      if (has_following_segment &&
        dispatch_segment.transition_policy == TechniqueTransitionPolicy::kReturnToStandby)
      {
        dispatch_segment.transition_policy = TechniqueTransitionPolicy::kDirectFreeSpace;
      }
      task_snapshot.skip_initial_standby = task_snapshot.skip_initial_standby || index > 0U || repetition > 0U;
      std::shared_ptr<TaskPlanCache> prepared_cache;
      if (whole_task)
      {
        const auto found = prepared_task.segments.find({index, repetition});
        if (found == prepared_task.segments.end())
        {
          result.final_phase = TechniqueTaskPhase::kBlocked;
          result.recovery_required = true;
          result.message = "整任务规划缺少当前段缓存，拒绝执行";
          goto finished;
        }
        prepared_cache = found->second;
      }
      if (whole_task)
      {
        prepared_cache->rebuild_suffix = [&](std::size_t completed) -> PlanReuseCheck {
          massage_motion::PlanningTimer timing(rclcpp::get_logger("massage_task_timing"),
            "whole_suffix_replan");
          TechniqueTaskRequest latest_task;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            if (cancel_requested_.load())
              return {ReuseDecision::kReject, "完整后缀重规划前已取消"};
            latest_task = active_request_;
            preflight_active_ = true;
          }
          auto planning_feedback = feedback;
          planning_feedback.phase = TechniqueTaskPhase::kPlanning;
          planning_feedback.task_revision = latest_task.revision;
          planning_feedback.message = "从确认运动边界串行重建完整剩余路径";
          publish_feedback(planning_feedback, feedback_callback);
          PreparedTechniqueTask rebuilt;
          PlanReuseCheck checked{ReuseDecision::kReject, "完整后缀未完成场景复核"};
          try
          {
            rebuilt = dispatcher_->replan_remaining(latest_task, index, repetition,
              completed, prepared_cache, [this]() {return cancel_requested_.load();});
            checked = rebuilt.check_suffix(index, repetition, completed, prepared_cache);
          }
          catch (const std::exception & error)
          {
            checked.message = std::string("完整后缀重规划异常: ") + error.what();
          }
          std::lock_guard<std::mutex> lock(mutex_);
          preflight_active_ = false;
          if (cancel_requested_.load())
            return {ReuseDecision::kReject, "完整后缀重规划期间已取消，未继续运动"};
          if (active_request_.revision != latest_task.revision)
            return {ReuseDecision::kReject, "完整后缀重规划期间任务版本变化"};
          if (!rebuilt.accepted)
            return {ReuseDecision::kReject, rebuilt.message};
          if (checked.decision != ReuseDecision::kReuse) return checked;
          if (!prepared_task.adopt_suffix(std::move(rebuilt), index, repetition, prepared_cache))
            return {ReuseDecision::kReject, "完整后缀缺少当前段缓存"};
          planned_revision = latest_task.revision;
          task_snapshot = latest_task;
          result.task_revision = latest_task.revision;
          feedback.task_revision = latest_task.revision;
          feedback_.phase = TechniqueTaskPhase::kRunning;
          if (prepared_cache->log)
            prepared_cache->log("WHOLE TASK SUFFIX READY: segment=" + segment.segment_id +
              " completed_operations=" + std::to_string(completed) +
              " revision=" + std::to_string(latest_task.revision));
          return {ReuseDecision::kReuse, "完整剩余路径已串行重建并通过当前场景复核"};
        };
      }
      std::size_t reported_cycles = 0U;
      const auto on_cycle_completed = [&](std::size_t completed) {
          if (plan_only) return;
          if (completed <= reported_cycles) return;
          result.completed_cycles += completed - reported_cycles;
          reported_cycles = completed;
          feedback.completed_cycles = completed;
          feedback.cycle_progress_known = true;
          if (!cancel_requested_.load())
            publish_feedback(feedback, feedback_callback);
        };
      TechniqueSegmentExecutionOptions options;
      options.cache = prepared_cache;
      options.on_cycle_completed = on_cycle_completed;
      options.canceled = [this]() {return cancel_requested_.load();};
      options.on_contact_feedback = [&](const auto & contact) {
        if (cancel_requested_.load()) dispatcher_->cancel();
        feedback.contact = contact;
        publish_feedback(feedback, feedback_callback);
      };
      options.decide_return_to_standby = [&, index, repetition]() {
        std::lock_guard<std::mutex> lock(mutex_);
        // 此后拒绝更新，避免决定不返回后又删除后续段而丢失收尾。
        transition_locked_ = true;
        const auto & latest = active_request_.segments.at(index);
        const bool following = repetition + 1U < latest.repetitions ||
          index + 1U < active_request_.segments.size();
        return latest.transition_policy == TechniqueTransitionPolicy::kRequireRelease ||
          (!following && latest.transition_policy == TechniqueTransitionPolicy::kReturnToStandby);
      };
      const auto time_error = work_point_time_error(dispatch_segment.work_point, *clock_);
      if (!time_error.empty()) {
        result.final_phase = TechniqueTaskPhase::kFailed;
        result.recovery_confirmed = true; // This segment was never dispatched.
        result.recovery_required = false;
        result.message = dispatch_segment.segment_id + ": " + time_error;
        goto finished;
      }
      const auto dispatch = dispatcher_->execute(
        task_snapshot, dispatch_segment, repetition, std::move(options));
      if (plan_only)
      {
        // 旧只规划路线使用 completed_technique_cycles 保存规划周期；
        // 仅在正式 PlanOnly 结果边界归类，不从请求圈数推断规划是否成功。
        result.planned_cycles += dispatch.raw_result.planned_technique_cycles +
          dispatch.raw_result.completed_technique_cycles;
      }
      result.contact = dispatch.raw_result.contact;
      result.stop_confirmed = dispatch.raw_result.last_execution_result.stop_confirmed();
      result.recovery_confirmed = dispatch.raw_result.recovery_succeeded;
      result.recovery_required = !result.recovery_confirmed;
      if (prepared_cache) prepared_cache->rebuild_suffix = {};
      if (!dispatch.accepted)
      {
        result.final_phase = phase_for_result(dispatch.raw_result);
        result.recovery_confirmed = dispatch.raw_result.recovery_succeeded;
        result.recovery_required = !dispatch.raw_result.recovery_succeeded;
        result.message = dispatch.message;
        if (result.recovery_confirmed && !dispatcher_->reset_after_segment())
        {
          result.final_phase = TechniqueTaskPhase::kBlocked;
          result.recovery_confirmed = false;
          result.recovery_required = true;
          result.message += "；执行失败后状态机无法安全复位";
        }
        goto finished;
      }
      if (!plan_only) ++result.completed_repetitions;
      if (whole_task && prepared_cache->log)
      {
        prepared_cache->log(
          "WHOLE TASK EXECUTION: segment=" + segment.segment_id +
          " repetition=" + std::to_string(repetition + 1U) +
          " runtime_motion_plans=" + std::to_string(
          prepared_cache->motion_plan_calls - prepared_cache->preplanned_motion_calls) +
          " runtime_technique_plans=" + std::to_string(
          prepared_cache->technique_plan_calls - prepared_cache->preplanned_technique_calls) +
          " invalidated=" + (prepared_cache->invalidated.load() ? "true" : "false"));
      }
      if (whole_task && prepared_cache->invalidated.load())
        planned_revision = std::numeric_limits<std::uint64_t>::max();
      if (!dispatcher_->reset_after_segment())
      {
        result.final_phase = TechniqueTaskPhase::kBlocked;
        result.recovery_required = true;
        result.recovery_confirmed = false;
        result.message = "当前段完成后状态机无法安全复位";
        goto finished;
      }
    }
    if (cancel_requested_.load()) break;
    if (!plan_only) ++result.completed_segments;
    feedback.phase = TechniqueTaskPhase::kTransition;
    feedback.completed_segments = result.completed_segments;
    publish_feedback(feedback, feedback_callback);
  }

  if (!result.success)
  {
    result.final_phase = TechniqueTaskPhase::kCanceled;
    // 段间取消沿用刚完成段的恢复证据；从未下发过段则无恢复副作用。
    if (result.completed_repetitions == 0U) result.recovery_confirmed = true;
    result.recovery_required = !result.recovery_confirmed;
    result.message = "任务取消请求已传播，未继续下发后续段";
  }

finished:
  return result;
}

void TechniqueTaskOrchestrator::run_worker(
  const std::function<TechniqueTaskResult()> & operation,
  const ResultCallback & callback)
{
  TechniqueTaskResult result;
  bool faulted = false;
  try
  {
    result = operation();
  }
  catch (...)
  {
    faulted = true;
    cancel_requested_.store(true);
    result.final_phase = TechniqueTaskPhase::kBlocked;
    result.recovery_required = true;
    result.contact = feedback().contact;
    try {throw;}
    catch (const std::exception & error) {result.message = std::string("任务工作线程异常：") + error.what();}
    catch (...) {result.message = "任务工作线程发生未知异常";}
    // cancel() 返回仅代表停止请求传播；异常后没有足够证据确认物理停止或恢复。
    try {(void)dispatcher_->cancel();}
    catch (...) {result.message += "；停止请求也发生异常";}
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    result.task_id = feedback_.task_id;
    result.task_revision = feedback_.task_revision;
    if (motion_flow_ && result.success && cancel_requested_.load())
    {
      result.success = false;
      result.final_phase = TechniqueTaskPhase::kCanceled;
      result.message = "完成发布前已接受取消";
    }
    worker_faulted_ = faulted || (worker_faulted_ && !result.recovery_confirmed);
    active_ = false;
    recovery_active_ = false;
    preflight_active_ = false;
    feedback_.phase = result.final_phase;
    feedback_.task_id = result.task_id;
    feedback_.task_revision = result.task_revision;
    feedback_.completed_segments = result.completed_segments;
    feedback_.stop_confirmed = result.stop_confirmed;
    feedback_.recovery_confirmed = result.recovery_confirmed;
    feedback_.contact=result.contact;
    feedback_.message = result.message;
  }
  try
  {
    if (callback) callback(result);
  }
  catch (...)
  {
    // 终态回调失败时不重发结果，也不允许新任务掩盖尚未交付的终态。
    std::lock_guard<std::mutex> lock(mutex_);
    worker_faulted_ = true;
    feedback_.phase = TechniqueTaskPhase::kBlocked;
    feedback_.message = "终态回调异常，结果交付未确认";
  }
}

}  // 命名空间 massage_task
