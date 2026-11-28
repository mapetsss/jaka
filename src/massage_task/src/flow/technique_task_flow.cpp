#include "massage_task/technique_task_orchestrator.hpp"


namespace massage_task
{
TechniqueTaskResult TechniqueTaskOrchestrator::run_flow_task(
    const TechniqueTaskRequest &request, const FeedbackCallback &callback)
{
  TechniqueTaskResult result;
  result.task_id = request.task_id;
  result.task_revision = request.revision;
  std::string performance_summary;
  const auto fail = [&](const FlowResult &motion) {
    result.success = false;
    result.final_phase = motion.error == FlowError::kCanceled ? TechniqueTaskPhase::kCanceled :
        motion_flow_->blocked() ? TechniqueTaskPhase::kBlocked : TechniqueTaskPhase::kFailed;
    result.recovery_required = motion_flow_->blocked();
    result.recovery_confirmed = false;
    result.stop_confirmed = motion.execution.stop_confirmed();
    result.message = motion.message + performance_summary;
    return result;
  };
  auto session = motion_flow_->acquire();
  if (!session)
    return fail({false, FlowError::kBusy, "运动通道忙或停止/恢复尚未确认", {}, {}});
  try
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      preflight_active_ = true;
    }
    std::vector<TechniqueFlowContract> contracts;
    // 在任何进场前拒绝缺少交接能力的手法；真实手法不能用替身证据补齐。
    for (std::size_t index = 0U; index < request.segments.size(); ++index)
    {
      for (std::size_t repetition = 0U; repetition < request.segments[index].repetitions; ++repetition)
      {
        contracts.push_back(dispatcher_->flow_contract(request, index, repetition));
        const auto checked = motion_flow_->validate_contract(contracts.back());
        if (!checked.success)
          return fail(checked);
      }
    }
    const auto configured = motion_flow_->validate_sequence(contracts);
    if (!configured.success)
      return fail(configured);
    PreparedTechniqueTask prepared;
    if (enable_whole_task_preplanning_ && !request.segments.empty())
    {
      prepared = dispatcher_->plan_flow_remaining(request, 0U, 0U,
          [this, token = session->cancellation] {
            return cancel_requested_.load() || token->canceled();
          });
      if (!prepared.accepted || prepared.revision != request.revision)
        return fail({false, session->cancellation->canceled() || cancel_requested_.load() ?
            FlowError::kCanceled : FlowError::kPlanningFailed,
            "完整流程预规划拒绝: " + prepared.message, {}, {}});
      const auto routes = motion_flow_->preflight_routes(*session, contracts);
      if (!routes.success)
        return fail(routes);
    }
    if (cancel_requested_.load() || session->cancellation->canceled())
      return fail({false, FlowError::kCanceled, "任务启动前取消，未发送运动", {}, {}});
    auto motion = motion_flow_->current_to_initial(*session);
    if (!motion.success)
      return fail(motion);
    if (request.segments.empty())
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // 空任务此刻锁定收尾；后续新增动作必须作为新任务提交。
      transition_locked_ = true;
      preflight_active_ = false;
    }
    else
    {
      motion = motion_flow_->initial_to_ready(*session);
      if (!motion.success)
        return fail(motion);
    }
    if (request.segments.empty())
    {
      const bool return_stop_confirmed = motion.execution.stop_confirmed();
      motion = motion_flow_->confirm_initial(*session);
      if (!motion.success)
        return fail(motion);
      result.success = true;
      result.final_phase = TechniqueTaskPhase::kCompleted;
      result.recovery_confirmed = true;
      result.stop_confirmed = return_stop_confirmed;
      result.message = "空任务初始位已确认，未进入预备位";
      return result;
    }

    auto task = request;
    std::size_t index = 0U;
    std::size_t repetition = 0U;
    auto contract = dispatcher_->flow_contract(task, index, repetition);
    motion = motion_flow_->first_entry(*session, contract);
    if (!motion.success)
      return fail(motion);
    while (true)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        current_segment_index_ = index;
        transition_locked_ = false;
        preflight_active_ = false;
      }
      if (cancel_requested_.load() || session->cancellation->canceled())
        return fail({false, FlowError::kCanceled, "任务已取消，未进入普通回位", {}, {}});
      const auto &segment = task.segments.at(index);
      TechniqueTaskFeedback value;
      value.phase = TechniqueTaskPhase::kRunning;
      value.task_id = task.task_id;
      value.task_revision = task.revision;
      value.current_segment_index = index;
      value.current_segment_id = segment.segment_id;
      value.current_repetition = repetition;
      value.completed_segments = result.completed_segments;
      publish_feedback(value, callback);
      if (cancel_requested_.load() || session->cancellation->canceled())
        return fail({false, FlowError::kCanceled, "入口确认后取消，未启动手法", {}, {}});
      const auto time_error = work_point_time_error(segment.work_point, *clock_);
      if (!time_error.empty())
        return fail({false, FlowError::kPrecondition, time_error, {}, {}});
      TechniqueSegmentExecutionOptions options;
      options.flow_managed = true;
      options.motion_owner = session.get();
      const auto cached = prepared.segments.find({index, repetition});
      const auto executing_cache = cached != prepared.segments.end() ? cached->second : nullptr;
      if (enable_whole_task_preplanning_ && cached != prepared.segments.end())
      {
        options.cache = cached->second;
        const auto current_cache = options.cache;
        current_cache->rebuild_suffix = [&, weak_cache = std::weak_ptr<TaskPlanCache>(current_cache)](
            std::size_t completed) {
          const auto current_cache = weak_cache.lock();
          if (!current_cache)
            return PlanReuseCheck{ReuseDecision::kReject, "局部执行缓存已失效"};
          {
            std::lock_guard<std::mutex> lock(mutex_);
            preflight_active_ = true;
          }
          PreparedTechniqueTask rebuilt;
          PlanReuseCheck checked{ReuseDecision::kReject, "局部执行完整后缀尚未复核"};
          try
          {
            // 使用本段锁定版本；运行中提交的新后缀在本段交接后另行准备。
            rebuilt = dispatcher_->replan_remaining(task, index, repetition, completed,
                current_cache, [this, token = session->cancellation] {
                  return cancel_requested_.load() || token->canceled();
                });
            checked = rebuilt.check_suffix(index, repetition, completed, current_cache);
          }
          catch (const std::exception &error)
          {
            checked.message = std::string("局部执行后缀重规划异常: ") + error.what();
          }
          {
            std::lock_guard<std::mutex> lock(mutex_);
            preflight_active_ = false;
          }
          if (cancel_requested_.load() || session->cancellation->canceled())
            return PlanReuseCheck{ReuseDecision::kReject, "后缀重规划期间取消，未继续运动"};
          if (!rebuilt.accepted)
            return PlanReuseCheck{ReuseDecision::kReject, rebuilt.message};
          if (checked.decision != ReuseDecision::kReuse)
            return checked;
          if (!prepared.adopt_suffix(std::move(rebuilt), index, repetition, current_cache))
            return PlanReuseCheck{ReuseDecision::kReject, "局部完整后缀缺少当前段边界"};
          return checked;
        };
      }
      options.canceled = [this, token = session->cancellation]() {
        return cancel_requested_.load() || token->canceled();
      };
      // 只运行持有同一Session的局部手法，整体回位由流程统一负责。
      options.decide_return_to_standby = [] { return false; };
      options.on_contact_feedback = [&](const auto &contact) {
        value.contact = contact;
        if (cancel_requested_.load())
          dispatcher_->cancel();
        publish_feedback(value, callback);
      };
      options.on_cycle_completed = [&](std::size_t cycles) {
        if (cycles <= value.completed_cycles)
          return;
        result.completed_cycles += cycles - value.completed_cycles;
        value.completed_cycles = cycles;
        value.cycle_progress_known = true;
        publish_feedback(value, callback);
      };
      options.on_performance_feedback = [&](const std::string &message) {
        value.message = message;
        publish_feedback(value, callback);
      };
      const auto dispatch = dispatcher_->execute(task, segment, repetition, std::move(options));
      if (dispatch.current_result)
        performance_summary += "; segment=" + segment.segment_id + " revision=" +
            std::to_string(task.revision) + " {" + dispatch.message + "}";
      if (executing_cache)
        executing_cache->rebuild_suffix = {};
      result.contact = dispatch.raw_result.contact;
      if (!dispatch.accepted || !dispatch.raw_result.success)
      {
        // 新入口在提交前拒绝时没有新增恢复义务；旧接口未提供该项证据。
        if (!dispatch.current_result || dispatch.current_result->motion_submitted)
          motion_flow_->block();
        return fail({false, cancel_requested_.load() ? FlowError::kCanceled :
            FlowError::kExecutionFailed, dispatch.message, {}, dispatch.raw_result.last_execution_result});
      }
      if (!dispatch.handoff || dispatch.handoff->task_id != task.task_id ||
          dispatch.handoff->revision != task.revision || dispatch.handoff->segment_id != segment.segment_id ||
          dispatch.handoff->repetition != repetition)
      {
        motion_flow_->block();
        return fail({false, FlowError::kPrecondition, "手法缺少匹配执行版本及段身份的交接证据", {}, {}});
      }
      const auto &handoff = *dispatch.handoff;
      if (!handoff.success || !handoff.motion_ended || !handoff.stop_confirmed ||
          !handoff.control_released ||
          handoff.recovery_required || !handoff.configuration_restored ||
          (handoff.release_required && (!handoff.unloaded || !handoff.separated)))
      {
        motion_flow_->block();
        return fail({false, FlowError::kPrecondition, "必要释放、配置恢复或控制权交接尚未确认", {}, {}});
      }
      if (!dispatcher_->reset_after_segment())
      {
        motion_flow_->block();
        return fail({false, FlowError::kPrecondition, "手法交出控制权后仍无法安全复位", {}, {}});
      }
      ++result.completed_repetitions;
      if (repetition + 1U == segment.repetitions)
        ++result.completed_segments;
      TechniqueTaskRequest destination;
      std::size_t next_index = index;
      std::size_t next_repetition = repetition + 1U;
      bool following = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        // 选择下一动作和锁定版本必须在同一锁内，锁定一直持续至下一入口确认。
        transition_locked_ = true;
        destination = active_request_;
        result.task_revision = destination.revision;
        if (next_repetition >= destination.segments.at(index).repetitions)
        {
          ++next_index;
          next_repetition = 0U;
        }
        following = next_index < destination.segments.size();
      }
      if (cancel_requested_.load() || session->cancellation->canceled())
        return fail({false, FlowError::kCanceled, "手法结束后取消，禁止普通衔接和回位", {}, {}});
      if (following && destination.revision != task.revision)
      {
        // 更新只影响已完成边界之后的后缀；原动作与完成计数不会重放。
        contracts.clear();
        for (std::size_t suffix = next_index; suffix < destination.segments.size(); ++suffix)
        {
          const auto first_repeat = suffix == next_index ? next_repetition : 0U;
          for (std::size_t repeat = first_repeat;
               repeat < destination.segments[suffix].repetitions; ++repeat)
          {
            contracts.push_back(dispatcher_->flow_contract(destination, suffix, repeat));
            const auto checked = motion_flow_->validate_contract(contracts.back());
            if (!checked.success)
              return fail(checked);
          }
        }
        const auto sequence = motion_flow_->validate_sequence(contracts);
        if (!sequence.success)
          return fail(sequence);
        if (enable_whole_task_preplanning_)
        {
          prepared = dispatcher_->plan_flow_remaining(destination, next_index, next_repetition,
              [this, token = session->cancellation] {
                return cancel_requested_.load() || token->canceled();
              });
          if (!prepared.accepted || prepared.revision != destination.revision)
            return fail({false, FlowError::kPlanningFailed,
                "未执行后缀预规划拒绝: " + prepared.message, {}, {}});
          const auto routes = motion_flow_->preflight_routes(*session, contracts, false);
          if (!routes.success)
            return fail(routes);
        }
      }
      // 更新后重新取得当前出口路径，其去向与锁定的下一动作/最终初始位一致。
      contract = dispatcher_->flow_contract(destination, index, repetition);
      const auto checked = motion_flow_->validate_contract(contract);
      if (!checked.success)
        return fail(checked);
      value.phase = TechniqueTaskPhase::kTransition;
      value.completed_segments = result.completed_segments;
      publish_feedback(value, callback);
      if (following)
      {
        const auto next = dispatcher_->flow_contract(destination, next_index, next_repetition);
        motion = motion_flow_->transition(*session, *dispatch.handoff, contract.exit_route, next);
      }
      else
        motion = motion_flow_->finish_return(*session, *dispatch.handoff, contract.exit_route);
      if (!motion.success)
      {
        // 交接条件缺失也属于未完成的恢复义务，不能作为下一任务的无接触证据。
        motion_flow_->block();
        return fail(motion);
      }
      if (!following)
      {
        if (cancel_requested_.load() || session->cancellation->canceled())
          return fail({false, FlowError::kCanceled, "回位确认期间取消", {}, {}});
        result.success = true;
        result.final_phase = TechniqueTaskPhase::kCompleted;
        result.recovery_confirmed = true;
        // A verification-only return submits no new command. Preserve the
        // completed technique's explicit stop evidence in that case only.
        result.stop_confirmed = motion.execution.evidence.submission ==
            massage_motion::MotionSubmission::NotSubmitted ? handoff.stop_confirmed :
            motion.execution.stop_confirmed();
        result.message = "整体结束，初始位独立确认成功；保持登录、上电和使能" + performance_summary;
        return result;
      }
      task = std::move(destination);
      index = next_index;
      repetition = next_repetition;
    }
  }
  catch (...)
  {
    motion_flow_->block();
    throw;
  }
}
}  // namespace massage_task
