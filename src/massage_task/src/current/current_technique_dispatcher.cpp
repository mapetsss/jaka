#include "massage_task/current_technique_dispatcher.hpp"

#include <algorithm>
#include <stdexcept>
#include "adaptive_motion.hpp"

namespace massage_task
{
CurrentTechniqueDispatcher::CurrentTechniqueDispatcher(
    std::shared_ptr<ITechniqueSegmentDispatcher> legacy,
    std::shared_ptr<CurrentTechniqueRunner> runner, std::shared_ptr<MotionFlow> flow,
    Contracts contracts)
: legacy_(std::move(legacy)), runner_(std::move(runner)), flow_(std::move(flow)),
  contracts_(std::move(contracts))
{
  if (!legacy_ || !runner_ || !flow_)
    throw std::invalid_argument("当前位置分派器依赖缺失");
}

TechniqueFlowContract CurrentTechniqueDispatcher::flow_contract(const TechniqueTaskRequest &task,
    std::size_t index, std::size_t repetition) const
{
  const auto &segment = task.segments.at(index);
  if (!segment.current.enabled)
    return legacy_->flow_contract(task, index, repetition);
  TechniqueFlowContract result;
  if (!runner_->direction_matches(segment.direction.surface_normal,
                                  segment.direction.tangent_direction))
  {
    result.message = "组合段方向与当前位置模块已确认几何不一致";
    return result;
  }
  const auto error = runner_->preflight(current_request(task.task_id, task.revision,
      segment.technique, segment.current));
  if (!error.empty())
  {
    result.message = error;
    return result;
  }
  if (!contracts_)
  {
    result.message = "当前位置手法缺少已确认的组合入口姿态、入口路径及去向相关出口路径";
    return result;
  }
  result = contracts_(task, index, repetition);
  if (!result.supported || !result.entry_target)
    return result;
  const auto *entry = std::get_if<massage_motion::PoseTarget>(&*result.entry_target);
  if (!entry)
  {
    result.supported = false;
    result.message = "当前位置手法名义几何预检需要显式TCP入口姿态";
    return result;
  }
  FlowObservation nominal;
  nominal.tcp = entry->pose;
  // 此处只生成名义参考，不为valid/powered/关节状态制造实测证据。
  const auto geometry_error = runner_->preflight_at(current_request(task.task_id, task.revision,
      segment.technique, segment.current), nominal);
  if (!geometry_error.empty())
  {
    result.supported = false;
    result.message = geometry_error;
  }
  return result;
}

TechniqueSegmentDispatchResult CurrentTechniqueDispatcher::execute(
    const TechniqueTaskRequest &task, const TechniqueSegment &segment, std::size_t repetition,
    TechniqueSegmentExecutionOptions options)
{
  current_segment_ = segment.current.enabled;
  if (!current_segment_)
    return legacy_->execute(task, segment, repetition, std::move(options));
  TechniqueSegmentDispatchResult dispatch;
  if (!options.flow_managed || !options.motion_owner || segment.repetitions != 1U ||
      repetition != 0U)
  {
    dispatch.message = "新手法组合调用须持有 MotionFlow Session，且 repetitions=1";
    return dispatch;
  }
  if (options.canceled && options.canceled())
    options.motion_owner->cancellation->cancel();
  const auto request = runner_->resolve_request(current_request(task.task_id, task.revision,
      segment.technique, segment.current));
  const auto performance = adaptive_motion::report(request);
  auto result = runner_->run_owned(request, *options.motion_owner, segment.segment_id, repetition,
      [&](std::size_t cycles, CurrentTechniqueStage) {
        if (options.canceled && options.canceled())
          options.motion_owner->cancellation->cancel();
        if (options.on_cycle_completed)
          options.on_cycle_completed(cycles);
        if (options.on_performance_feedback && !performance.empty())
          options.on_performance_feedback(performance);
      });
  if (options.on_cycle_completed)
    options.on_cycle_completed(result.completed_cycles);
  if (options.on_performance_feedback && request.adaptive_motion)
    options.on_performance_feedback(result.message);
  dispatch.accepted = true;
  dispatch.message = result.message;
  dispatch.raw_result.success = result.success;
  dispatch.raw_result.message = result.message;
  dispatch.raw_result.completed_technique_cycles = result.completed_cycles;
  dispatch.raw_result.trial_started = result.motion_submitted;
  auto &execution = dispatch.raw_result.last_execution_result;
  execution.evidence.submission = result.motion_submitted ?
      massage_motion::MotionSubmission::Submitted : massage_motion::MotionSubmission::NotSubmitted;
  execution.evidence.stop = result.evidence.stop_confirmed ?
      massage_motion::StopEvidence::Confirmed : result.motion_submitted ?
      massage_motion::StopEvidence::Unconfirmed : massage_motion::StopEvidence::Unobserved;
  execution.responsibility = result.motion_submitted && !result.evidence.stop_confirmed ?
      massage_motion::ExecutionResponsibility::Pending :
      massage_motion::ExecutionResponsibility::None;
  auto &contact = dispatch.raw_result.contact;
  if (result.evidence.force_feedback)
    contact.session_id = result.evidence.force_feedback->session_id;
  contact.stop_confirmed = result.evidence.stop_confirmed;
  contact.force_disabled = result.evidence.mode_exited;
  contact.configuration_restored = result.evidence.configuration_restored;
  contact.unloaded = result.evidence.unloaded;
  contact.separated = result.evidence.separated;
  contact.stage = result.handoff ? massage_msgs::msg::PressContactState::SEPARATED :
      result.motion_submitted ? massage_msgs::msg::PressContactState::BLOCKED :
      massage_msgs::msg::PressContactState::NONE;
  contact.current_cycle = static_cast<uint32_t>(result.completed_cycles);
  contact.target_normal_force = request.force_n;
  dispatch.handoff = result.handoff;
  dispatch.current_result = std::move(result);
  return dispatch;
}

PreparedTechniqueTask CurrentTechniqueDispatcher::plan_remaining(const TechniqueTaskRequest &task,
    std::size_t index, std::size_t repetition, const std::function<bool()> &canceled)
{
  if (std::any_of(task.segments.begin(), task.segments.end(),
                  [](const auto &segment) { return segment.current.enabled; }))
  {
    PreparedTechniqueTask result;
    result.message = "当前位置手法须取得运动所有权后实测准备，不使用旧圆周/工作点预规划缓存";
    return result;
  }
  return legacy_->plan_remaining(task, index, repetition, canceled);
}

TechniqueSegmentDispatchResult CurrentTechniqueDispatcher::preflight(
    const TechniqueTaskRequest &task, std::size_t first, const std::function<bool()> &canceled)
{
  TechniqueSegmentDispatchResult result;
  result.accepted = true;
  for (std::size_t index = first; index < task.segments.size(); ++index)
  {
    if (canceled && canceled())
    {
      result.accepted = false;
      result.message = "完整流程预检期间取消";
      return result;
    }
    if (task.segments[index].current.enabled)
    {
      const auto contract = flow_contract(task, index, 0U);
      if (!contract.supported)
      {
        result.accepted = false;
        result.message = contract.message;
        return result;
      }
    }
    else
    {
      auto one = task;
      one.segments = {task.segments[index]};
      result = legacy_->preflight(one, 0U, canceled);
      if (!result.accepted)
        return result;
    }
  }
  return result;
}

PreparedTechniqueTask CurrentTechniqueDispatcher::plan_flow_remaining(
    const TechniqueTaskRequest &task, std::size_t first, std::size_t repetition,
    const std::function<bool()> &canceled)
{
  PreparedTechniqueTask result;
  result.revision = task.revision;
  for (std::size_t index = first; index < task.segments.size(); ++index)
  {
    if (canceled && canceled())
    {
      result.message = "完整流程预规划期间取消";
      return result;
    }
    const auto first_repeat = index == first ? repetition : 0U;
    if (task.segments[index].current.enabled)
    {
      const auto contract = flow_contract(task, index, first_repeat);
      if (!contract.supported)
      {
        result.message = contract.message;
        return result;
      }
      // 当前力控几何由preflight_at生成；实际建力、出口和局部释放只使用运行时反馈。
      continue;
    }
    auto one = task;
    one.segments = {task.segments[index]};
    auto part = legacy_->plan_flow_remaining(one, 0U, first_repeat, canceled);
    if (!part.accepted)
    {
      result.message = part.message;
      result.raw_result = std::move(part.raw_result);
      return result;
    }
    for (auto &entry : part.segments)
      result.segments[{index, entry.first.second}] = std::move(entry.second);
  }
  result.accepted = true;
  result.message = "全部自由空间手法与名义接触几何预规划通过；接触出口待实测";
  return result;
}

bool CurrentTechniqueDispatcher::cancel()
{
  flow_->cancel();
  return legacy_->cancel();
}

bool CurrentTechniqueDispatcher::reset_after_segment()
{
  return current_segment_ ? !flow_->blocked() : legacy_->reset_after_segment();
}

bool CurrentTechniqueDispatcher::contact_blocked() const
{
  return flow_->blocked() || legacy_->contact_blocked();
}

bool CurrentTechniqueDispatcher::recovery_matches(const std::string &id, std::uint64_t revision,
                                                 const std::string &session) const
{
  return legacy_->recovery_matches(id, revision, session);
}

MassageTaskResult CurrentTechniqueDispatcher::recover_contact(const std::string &id,
    std::uint64_t revision, const std::string &session,
    const std::function<void(const massage_msgs::msg::PressContactState &)> &feedback)
{
  return legacy_->recover_contact(id, revision, session, feedback);
}
}  // namespace massage_task
