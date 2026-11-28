/**
 * @file technique_task_dispatcher.cpp
 * @brief 将组合任务的业务段转换为单段请求，串行预规划并分派给状态机。
 */

#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_task/technique_task_validator.hpp"

#include <stdexcept>
#include <algorithm>
#include <chrono>
#include <cmath>
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/planning_reuse_scope.hpp"

namespace massage_task
{
namespace
{

MassageExecutionMode execution_mode(TechniqueTaskExecutionMode mode)
{
  switch (mode)
  {
    case TechniqueTaskExecutionMode::kPlanOnly:
      return MassageExecutionMode::kPlanOnly;
    case TechniqueTaskExecutionMode::kFreeSpace:
      return MassageExecutionMode::kFreeSpace;
    case TechniqueTaskExecutionMode::kCompliantContact:
      return MassageExecutionMode::kCompliantContact;
  }
  return MassageExecutionMode::kPlanOnly;
}

std::string environment(TechniqueTaskEnvironment value)
{
  return value == TechniqueTaskEnvironment::kReal ? "real" : "simulation";
}

std::string segment_task_id(
  const TechniqueTaskRequest & task, const TechniqueSegment & segment,
  std::size_t repetition_index)
{
  return task.task_id + "/segment/" + segment.segment_id + "/repeat/" +
         std::to_string(repetition_index + 1U);
}

}  // 匿名命名空间

TechniqueTaskDispatcher::TechniqueTaskDispatcher(
  std::shared_ptr<MassageTaskStateMachine> state_machine,
  TechniqueTaskDispatcherConfig config)
: state_machine_(std::move(state_machine)), config_(std::move(config))
{
  if (!config_.clock) config_.clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  if (!state_machine_)
  {
    throw std::invalid_argument("三手法分派器必须拥有任务状态机");
  }
}

void TechniqueTaskDispatcher::set_flow_adapter(std::shared_ptr<MotionFlow> flow,
    massage_motion::MotionTarget initial_target, Contracts current_contracts)
{
  motion_flow_ = std::move(flow);
  flow_initial_target_ = std::move(initial_target);
  current_contracts_ = std::move(current_contracts);
}

TechniqueFlowContract TechniqueTaskDispatcher::flow_contract(const TechniqueTaskRequest &task,
    std::size_t index, std::size_t repetition) const
{
  TechniqueFlowContract result;
  const auto &segment = task.segments.at(index);
  if (!motion_flow_ || !flow_initial_target_ || segment.current.enabled ||
      segment.press_force.enabled || task.execution_mode != TechniqueTaskExecutionMode::kFreeSpace)
  {
    result.message = "旧段局部合同仅支持已配置MotionFlow的无接触位置手法";
    return result;
  }
  const auto entry = [&](std::size_t at, std::size_t repeat)
      -> std::optional<massage_motion::MotionTarget> {
    const auto &next = task.segments.at(at);
    if (next.current.enabled)
    {
      if (!current_contracts_)
        return {};
      const auto contract = current_contracts_(task, at, repeat);
      return contract.supported ? contract.entry_target : std::nullopt;
    }
    if (next.press_force.enabled)
      return {};
    auto request = make_request(task, next, config_, repeat);
    massage_motion::ToolOrientationRequest orientation;
    orientation.surface_normal_world = {request.surface_normal.x, request.surface_normal.y,
                                        request.surface_normal.z};
    orientation.tangent_direction_world = {request.surface_tangent.x, request.surface_tangent.y,
                                           request.surface_tangent.z};
    const auto aligned = massage_motion::make_surface_aligned_tool_orientation(orientation);
    if (!aligned.valid)
      return {};
    request.contact_pose.pose.orientation = aligned.orientation;
    massage_motion::TechniquePathResult path;
    if (request.technique == massage_motion::TechniquePathType::kPush)
    {
      request.push.start_pose = request.contact_pose;
      path = massage_motion::TechniquePathGenerator::generate_push(request.push);
    }
    else if (request.technique == massage_motion::TechniquePathType::kPress)
    {
      request.press.contact_pose = request.contact_pose;
      path = massage_motion::TechniquePathGenerator::generate_press(request.press);
    }
    else
    {
      request.knead.center_pose = request.contact_pose;
      path = massage_motion::TechniquePathGenerator::generate_knead(request.knead);
    }
    if (!path.success || path.path.points.empty())
      return {};
    auto pose = request.contact_pose;
    pose.pose = path.path.points.front().pose;
    return massage_motion::PoseTarget{pose};
  };
  result.entry_target = entry(index, repetition);
  const bool repeated = repetition + 1U < segment.repetitions;
  const bool following = index + 1U < task.segments.size();
  const auto destination = repeated ? result.entry_target : following ? entry(index + 1U, 0U) :
      flow_initial_target_;
  if (!result.entry_target || !destination)
  {
    result.message = "旧位置手法或下一动作缺少可验证入口几何";
    return result;
  }
  const auto leg = [&](const auto &target, const std::string &id) {
    massage_motion::MotionRequest request;
    request.request_id = task.task_id + "/" + segment.segment_id + id;
    request.target = target;
    request.velocity_scale = config_.base_request.free_space_velocity_scale;
    request.acceleration_scale = config_.base_request.free_space_acceleration_scale;
    request.planning_timeout = config_.base_request.planning_timeout;
    return request;
  };
  result.supported = true;
  result.message = "无接触位置手法局部执行；实际出口由停止/恢复/新鲜反馈共同确认";
  result.entry_path = std::vector<massage_motion::MotionRequest>{leg(*result.entry_target, "/entry")};
  result.exit_route.local_exit_required = false;
  result.exit_route.path = std::vector<massage_motion::MotionRequest>{leg(*destination, "/exit")};
  return result;
}

PreparedTechniqueTask TechniqueTaskDispatcher::plan_flow_remaining(const TechniqueTaskRequest &task,
    std::size_t index, std::size_t repetition, const std::function<bool()> &canceled)
{
  return plan_remaining_impl(task, index, repetition, canceled, state_machine_, nullptr, 0U, true);
}

MassageTaskRequest TechniqueTaskDispatcher::make_request(
  const TechniqueTaskRequest & task,
  const TechniqueSegment & segment,
  const TechniqueTaskDispatcherConfig & config,
  std::size_t repetition_index)
{
  auto request = config.base_request;
  request.task_id = segment_task_id(task, segment, repetition_index);
  request.root_task_id=task.task_id;
  request.task_revision=task.revision;
  request.press_force=segment.press_force;
  request.execution_mode = execution_mode(task.execution_mode);
  request.execution_environment = environment(task.environment);
  request.execute = task.execute;
  request.parameters_confirmed = task.parameters_confirmed;
  request.skip_initial_standby = task.skip_initial_standby;
  // 组合策略优先于 base_request 的同名字段：执行模式决定进场，
  // segment.transition_policy 决定返回；力控段再由 profile 决定返回。
  // 组合任务的自由空间接口使用 jointmove 完成进场及返回转场。
  // 接触模式保留受保护的 LIN 进近和完整力控生命周期。
  request.direct_joint_transfer =
    task.execution_mode == TechniqueTaskExecutionMode::kPlanOnly ||
    task.execution_mode == TechniqueTaskExecutionMode::kFreeSpace;
  request.technique = segment.technique;
  request.contact_pose.header.frame_id = segment.work_point.frame_id;
  request.contact_pose.header.stamp = segment.work_point.stamp;
  request.contact_pose.pose.position.x = segment.work_point.position.x;
  request.contact_pose.pose.position.y = segment.work_point.position.y;
  request.contact_pose.pose.position.z = segment.work_point.position.z;
  request.contact_pose.pose.orientation.x = 0.0;
  request.contact_pose.pose.orientation.y = 0.0;
  request.contact_pose.pose.orientation.z = 0.0;
  request.contact_pose.pose.orientation.w = 1.0;
  request.surface_normal = segment.direction.surface_normal;
  request.surface_tangent = segment.direction.tangent_direction;
  request.return_to_standby =
    segment.transition_policy != TechniqueTransitionPolicy::kDirectFreeSpace;
  if (segment.press_force.enabled) {
    request.direct_joint_transfer=false;
    request.return_to_standby=request.press_force_profile.return_to_standby;
  }

  // 每个段使用独立缓存；编排器在将已规划转场交给本请求前，
  // 会核对任务版本和段身份。
  request.plan_cache.reset();

  switch (segment.technique)
  {
    case massage_motion::TechniquePathType::kPush:
      request.push = std::get<massage_motion::PushPathRequest>(segment.parameters);
      request.push.start_pose = request.contact_pose;
      request.push_repetitions = segment.push_cycles;
      break;
    case massage_motion::TechniquePathType::kPress:
      request.press = std::get<massage_motion::PressPathRequest>(segment.parameters);
      request.press.contact_pose = request.contact_pose;
      request.press.surface_normal_x = request.surface_normal.x;
      request.press.surface_normal_y = request.surface_normal.y;
      request.press.surface_normal_z = request.surface_normal.z;
      break;
    case massage_motion::TechniquePathType::kKnead:
      request.knead = std::get<massage_motion::KneadPathRequest>(segment.parameters);
      request.knead.center_pose = request.contact_pose;
      break;
  }
  return request;
}

TechniqueSegmentDispatchResult TechniqueTaskDispatcher::execute(
  const TechniqueTaskRequest & task,
  const TechniqueSegment & segment,
  std::size_t repetition_index, TechniqueSegmentExecutionOptions options)
{
  if (options.flow_managed && (!motion_flow_ || !options.motion_owner ||
      segment.press_force.enabled || task.execution_mode != TechniqueTaskExecutionMode::kFreeSpace))
  {
    TechniqueSegmentDispatchResult unsupported;
    unsupported.message = "局部位置执行缺少运动所有权，或该段并非无接触位置手法";
    unsupported.raw_result.error = MassageTaskError::kInvalidRequest;
    return unsupported;
  }
  auto cache = options.cache;
  TechniqueSegmentDispatchResult result;
  massage_motion::PlanningTimingContext timing_context(
    segment_task_id(task, segment, repetition_index) + "/revision/" +
    std::to_string(task.revision) + "/dispatch");
  massage_motion::PlanningTimer timing(rclcpp::get_logger("massage_task_timing"), "segment_dispatch");
  const auto time_error = work_point_time_error(segment.work_point, *config_.clock);
  if (!time_error.empty()) {
    result.message = time_error;
    result.raw_result.error = MassageTaskError::kInvalidRequest;
    result.raw_result.message = time_error;
    return result;
  }
  result.request = make_request(task, segment, config_, repetition_index);
  if (options.flow_managed)
  {
    const auto found_segment = std::find_if(task.segments.begin(), task.segments.end(),
        [&](const auto &candidate) { return candidate.segment_id == segment.segment_id; });
    const auto segment_index = static_cast<std::size_t>(found_segment - task.segments.begin());
    if (found_segment == task.segments.end())
    {
      result.message = "局部执行段不属于当前任务快照";
      return result;
    }
    const auto contract = flow_contract(task, segment_index, repetition_index);
    if (!contract.supported || !contract.entry_target)
    {
      result.message = contract.message;
      return result;
    }
    const auto checked = motion_flow_->confirm_target(*options.motion_owner, *contract.entry_target);
    const auto entry = checked.actual.value_or(FlowObservation{});
    if (!checked.success)
    {
      result.message = checked.message;
      return result;
    }
    result.request.flow_managed = true;
    result.request.direct_joint_transfer = true;
    result.request.skip_initial_standby = true;
    result.request.return_to_standby = false;
    result.request.initial_planning_start = entry.state;
  }
  if (cache && !cache->task_id.empty() &&
    (cache->task_id != task.task_id || cache->revision != task.revision ||
    cache->segment_id != segment.segment_id ||
    cache->repetition_index != repetition_index))
  {
    result.message = "整任务规划缓存身份不匹配，拒绝执行";
    result.raw_result.error = MassageTaskError::kInvalidRequest;
    result.raw_result.message = result.message;
    return result;
  }
  result.request.on_contact_feedback = std::move(options.on_contact_feedback);
  result.request.planning_canceled = [cancel = std::move(options.canceled),
      point = segment.work_point, clock = config_.clock] {
    return (cancel && cancel()) || !work_point_time_error(point, *clock).empty();
  };
  result.request.decide_return_to_standby = std::move(options.decide_return_to_standby);
  result.request.plan_cache = std::move(cache);
  result.request.on_cycle_completed = std::move(options.on_cycle_completed);
  const bool recording=result.request.press_force.enabled && result.request.execute &&
    result.request.execution_mode!=MassageExecutionMode::kPlanOnly && config_.recording.required;
  if(recording) {
    if(recording_failed_) {
      result.message="记录器故障已锁存，禁止新试次；原身份物理恢复仍可请求";
      result.raw_result.error=MassageTaskError::kInvalidRequest;
      result.raw_result.message=result.message;return result;
    }
    result.request.press_recorder=std::make_shared<PressTrialRecorder>(config_.recording);
    if(!result.request.press_recorder->begin(result.request)) {
      recording_failed_=true;result.message="记录初始化失败，未启动执行: "+result.request.press_recorder->error();
      result.raw_result.error=MassageTaskError::kInvalidRequest;result.raw_result.message=result.message;return result;
    }
    {std::lock_guard<std::mutex> lock(recording_mutex_);active_recorder_=result.request.press_recorder;}
  }
  result.raw_result = state_machine_->run(result.request);
  if(recording) {
    {std::lock_guard<std::mutex> lock(recording_mutex_);active_recorder_.reset();}
    // run() has released its execution lock. Durability is independent of
    // physical recovery, and the orchestrator remains active until this ends.
    const auto record=result.request.press_recorder->finalize(result.raw_result);
    result.raw_result.recording_complete=record.complete;
    result.raw_result.recording_directory=record.directory;
    result.raw_result.recording_error=record.error;
    previous_trial_directory_=record.directory;
    if(!record.complete)recording_failed_=true;
  }
  if (options.flow_managed && result.raw_result.success)
  {
    auto endpoint = result.request.contact_pose;
    if (!result.raw_result.path_result.path.points.empty())
      endpoint.pose = result.raw_result.path_result.path.points.back().pose;
    const auto checked = motion_flow_->confirm_target(*options.motion_owner,
        massage_motion::PoseTarget{endpoint});
    const auto actual = checked.actual.value_or(FlowObservation{});
    const auto &execution = result.raw_result.last_execution_result;
    if (checked.success)
    {
      TechniqueHandoff handoff;
      handoff.task_id = task.task_id;
      handoff.revision = task.revision;
      handoff.segment_id = segment.segment_id;
      handoff.repetition = repetition_index;
      handoff.success = result.raw_result.success;
      handoff.motion_ended = execution.success && execution.stop_confirmed();
      handoff.stop_confirmed = execution.stop_confirmed();
      handoff.control_released = execution.responsibility ==
          massage_motion::ExecutionResponsibility::None && result.raw_result.recovery_succeeded;
      handoff.release_required = false;
      handoff.configuration_restored = actual.mode_valid && actual.force_disabled &&
          !actual.recovery_required && result.raw_result.recovery_succeeded;
      handoff.recovery_required = actual.recovery_required || !handoff.control_released ||
          !handoff.stop_confirmed;
      handoff.actual_exit = actual;
      result.handoff = std::move(handoff);
    }
    else
    {
      result.raw_result.success = false;
      result.raw_result.error = MassageTaskError::kRecoveryFailed;
      result.raw_result.primary_error = MassageTaskError::kExecutionFailed;
      result.raw_result.recovery_succeeded = false;
      result.raw_result.message = "局部手法结束后实测出口未确认: " + checked.message;
      result.raw_result.primary_message = result.raw_result.message;
      motion_flow_->block();
    }
  }
  result.accepted = result.raw_result.success;
  if(recording && !result.raw_result.recording_complete)result.accepted=false;
  result.message = result.raw_result.message;
  if(recording && !result.raw_result.recording_complete)result.message+="; 记录不完整: "+result.raw_result.recording_error;
  return result;
}

MassageTaskResult TechniqueTaskDispatcher::recover_contact(const std::string &id,std::uint64_t revision,
  const std::string &session,const std::function<void(const massage_msgs::msg::PressContactState &)> &feedback)
{
  std::shared_ptr<PressTrialRecorder> recorder;
  if(config_.recording.required && state_machine_->press_recovery_matches(id,revision,session)) {
    recorder=std::make_shared<PressTrialRecorder>(config_.recording);
    const auto request=state_machine_->press_recovery_recording_request(id,revision,session);
    // Recording failure cannot deny an already owned physical recovery.
    if(!request || !recorder->begin(*request,previous_trial_directory_))recording_failed_=true;
    if(recorder->healthy()){std::lock_guard<std::mutex> lock(recording_mutex_);active_recorder_=recorder;}
  }
  auto result=state_machine_->recover_press_contact(id,revision,session,feedback,recorder);
  if(recorder) {
    {std::lock_guard<std::mutex> lock(recording_mutex_);active_recorder_.reset();}
    const auto record=recorder->finalize(result);result.recording_complete=record.complete;
    result.recording_directory=record.directory;result.recording_error=record.error;
    previous_trial_directory_=record.directory;if(!record.complete)recording_failed_=true;
  }
  return result;
}

void TechniqueTaskDispatcher::observe_wrench(const std::string &source,const std::string &processing,
  const std::string &parent,const geometry_msgs::msg::WrenchStamped &message,int64_t mono,int64_t unix_time)
{
  // Keep the handoff atomic with the finalization boundary. No disk I/O here.
  std::lock_guard<std::mutex> lock(recording_mutex_);
  if(active_recorder_)active_recorder_->observe_wrench(source,processing,parent,message,mono,unix_time);
}

PreparedTechniqueTask TechniqueTaskDispatcher::plan_remaining(
  const TechniqueTaskRequest & task, std::size_t first_segment_index,
  std::size_t first_repetition_index,
  const std::function<bool()> & canceled)
{
  return plan_remaining_impl(task, first_segment_index, first_repetition_index,
    canceled, state_machine_, nullptr, 0U);
}

PreparedTechniqueTask TechniqueTaskDispatcher::replan_remaining(
  const TechniqueTaskRequest & task, std::size_t first_segment_index,
  std::size_t first_repetition_index, std::size_t completed_operations,
  const std::shared_ptr<TaskPlanCache> & current_cache,
  const std::function<bool()> & canceled)
{
  return plan_remaining_impl(task, first_segment_index, first_repetition_index,
    canceled, state_machine_->planning_instance(), current_cache, completed_operations,
    static_cast<bool>(motion_flow_));
}

PreparedTechniqueTask TechniqueTaskDispatcher::plan_remaining_impl(
  const TechniqueTaskRequest & task, std::size_t first_segment_index,
  std::size_t first_repetition_index, const std::function<bool()> & canceled,
  std::shared_ptr<MassageTaskStateMachine> planning_machine,
  const std::shared_ptr<TaskPlanCache> & resume_cache, std::size_t completed_operations,
  bool flow_managed)
{
  PreparedTechniqueTask prepared;
  massage_motion::PlanningTimingContext timing_context(
    task.task_id + "/revision/" + std::to_string(task.revision) + "/whole_plan");
  massage_motion::PlanningTimer timing(rclcpp::get_logger("massage_task_timing"), "whole_plan");
  const auto started = std::chrono::steady_clock::now();
  if (!std::isfinite(config_.whole_task_planning_timeout) ||
    config_.whole_task_planning_timeout <= 0.0 ||
    config_.whole_task_planning_timeout > 86400.0)
  {
    prepared.message = "整任务规划期限无效";
    prepared.raw_result.error = MassageTaskError::kInvalidRequest;
    return prepared;
  }
  const auto deadline = started + std::chrono::duration_cast<
    std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(config_.whole_task_planning_timeout));
  massage_motion::PlanningReuseScope reuse_scope(canceled, deadline);
  prepared.revision = task.revision;
  if (task.execution_mode == TechniqueTaskExecutionMode::kPlanOnly ||
    first_segment_index >= task.segments.size() ||
    first_repetition_index >= task.segments[first_segment_index].repetitions)
  {
    prepared.message = "整任务预规划仅支持尚未完成的自由空间组合";
    prepared.raw_result.error = MassageTaskError::kInvalidRequest;
    return prepared;
  }
  std::optional<moveit_msgs::msg::RobotState> predicted_start;
  for (std::size_t index = first_segment_index; index < task.segments.size(); ++index)
  {
    for (std::size_t repetition = index == first_segment_index ?
      first_repetition_index : 0U;
      repetition < task.segments[index].repetitions; ++repetition)
    {
      if (canceled && canceled())
      {
        prepared.message = "整任务预规划期间任务被取消";
        prepared.raw_result.error = MassageTaskError::kCanceled;
        return prepared;
      }
      if (std::chrono::steady_clock::now() >= deadline)
      {
        prepared.message = "整任务预规划超过总期限，未发送运动 Goal";
        prepared.raw_result.error = MassageTaskError::kPlanningFailed;
        return prepared;
      }
      auto segment_task = task;
      segment_task.skip_initial_standby = task.skip_initial_standby || index > 0U || repetition > 0U;
      auto segment = task.segments[index];
      const bool has_following = repetition + 1U < segment.repetitions ||
        index + 1U < task.segments.size();
      if (has_following &&
        segment.transition_policy == TechniqueTransitionPolicy::kReturnToStandby)
        segment.transition_policy = TechniqueTransitionPolicy::kDirectFreeSpace;

      auto request = make_request(segment_task, segment, config_, repetition);
      request.flow_managed = flow_managed;
      if (flow_managed)
      {
        request.direct_joint_transfer = true;
        request.skip_initial_standby = true;
        request.return_to_standby = false;
      }
      request.execution_mode = MassageExecutionMode::kPlanOnly;
      request.execute = false;
      request.parameters_confirmed = false;
      request.initial_planning_start = predicted_start;
      request.planning_deadline = deadline;
      request.planning_canceled = canceled;
      auto cache = std::make_shared<TaskPlanCache>();
      cache->task_id = task.task_id;
      cache->revision = task.revision;
      cache->segment_id = segment.segment_id;
      cache->repetition_index = repetition;
      if (config_.base_request.plan_cache)
      {
        cache->check = config_.base_request.plan_cache->check;
        cache->log = config_.base_request.plan_cache->log;
        cache->check_suffix = config_.base_request.plan_cache->check_suffix;
      }
      if (resume_cache && index == first_segment_index && repetition == first_repetition_index)
      {
        if (completed_operations > resume_cache->operation_order.size())
        {
          prepared.message = "重规划缺少未执行的确认边界";
          prepared.raw_result.error = MassageTaskError::kInvalidRequest;
          return prepared;
        }
        cache->motions = resume_cache->motions;
        cache->techniques = resume_cache->techniques;
        request.resume_after_operations = completed_operations;
      }
      request.plan_cache = cache;
      massage_motion::PlanningTimingContext segment_context(
        request.task_id + "/revision/" + std::to_string(task.revision) + "/plan");
      prepared.raw_result = planning_machine->run(request);
      const bool valid_terminal = prepared.raw_result.planned_terminal_state &&
        !prepared.raw_result.planned_terminal_state->joint_state.name.empty() &&
        prepared.raw_result.planned_terminal_state->joint_state.name.size() ==
        prepared.raw_result.planned_terminal_state->joint_state.position.size() &&
        std::all_of(
        prepared.raw_result.planned_terminal_state->joint_state.position.begin(),
        prepared.raw_result.planned_terminal_state->joint_state.position.end(),
        [](double position) {return std::isfinite(position);});
      const bool expired = std::chrono::steady_clock::now() >= deadline;
      const bool reset = planning_machine->reset();
      if (!prepared.raw_result.success || (!segment.press_force.enabled && !valid_terminal) || !reset ||
        expired)
      {
        std::string reason;
        if (!prepared.raw_result.success) reason = prepared.raw_result.message;
        else if (!segment.press_force.enabled && !valid_terminal) reason = "预测终点的关节名称/位置无效";
        if (expired) reason += (reason.empty() ? "" : "; ") + std::string("整任务预规划超过总期限");
        if (!reset) reason += (reason.empty() ? "" : "; ") + std::string("规划状态机无法复位");
        prepared.message = "整任务第 " + std::to_string(index + 1U) +
          " 段第 " + std::to_string(repetition + 1U) + " 次预规划失败: " +
          reason;
        if (!reset) prepared.raw_result.recovery_succeeded = false;
        if (prepared.raw_result.success)
        {
          prepared.raw_result.success = false;
          prepared.raw_result.error = reset ? MassageTaskError::kPlanningFailed :
            MassageTaskError::kRecoveryFailed;
          prepared.raw_result.message = prepared.message;
        }
        return prepared;
      }
      // 仅接受成功且终点有效的规划，并把预测终点传给下一段，避免每段从实际起点重算。
      // 执行前仍须以新鲜反馈检查实际起点，预测终点本身不构成到位证据。
      predicted_start = prepared.raw_result.planned_terminal_state;
      cache->preplanned_motion_calls = cache->motion_plan_calls;
      cache->preplanned_technique_calls = cache->technique_plan_calls;
      prepared.segments[{index, repetition}] = std::move(cache);
    }
  }
  prepared.accepted = true;
  prepared.message = "整任务正常路径串行规划通过";
  if (config_.base_request.plan_cache && config_.base_request.plan_cache->log)
  {
    std::size_t motion_calls = 0U;
    std::size_t technique_calls = 0U;
    for (const auto & entry : prepared.segments)
    {
      motion_calls += entry.second->motion_plan_calls;
      technique_calls += entry.second->technique_plan_calls;
    }
    const auto elapsed = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    config_.base_request.plan_cache->log(
      "WHOLE TASK PLAN READY: task=" + task.task_id +
      " revision=" + std::to_string(task.revision) +
      " segments=" + std::to_string(prepared.segments.size()) +
      " motion_calls=" + std::to_string(motion_calls) +
      " technique_calls=" + std::to_string(technique_calls) +
      " wall_ms=" + std::to_string(elapsed));
  }
  return prepared;
}

TechniqueSegmentDispatchResult TechniqueTaskDispatcher::preflight(
  const TechniqueTaskRequest & task, std::size_t first_segment_index,
  const std::function<bool()> & canceled)
{
  TechniqueSegmentDispatchResult result;
  result.accepted = true;
  if (task.environment != TechniqueTaskEnvironment::kReal ||
    task.execution_mode == TechniqueTaskExecutionMode::kPlanOnly)
    return result;

  // 与整任务缓存规划使用同一个串行流程；接触预检由专用状态机分支完成，
  // 不要求其提供自由空间预测终点，也不把预检缓存用于实际接触。
  auto prepared = plan_remaining_impl(task, first_segment_index, 0U,
    canceled, state_machine_, nullptr, 0U);
  result.accepted = prepared.accepted;
  result.message = prepared.message;
  result.raw_result = std::move(prepared.raw_result);
  return result;
}

PlanReuseCheck PreparedTechniqueTask::check_suffix(
  std::size_t index, std::size_t repetition, std::size_t completed,
  const std::shared_ptr<TaskPlanCache> & current) const
{
  if (!accepted) return {ReuseDecision::kReject, message};
  if (!current || !current->check_suffix)
    return {ReuseDecision::kReject, "完整后缀缺少场景复核器"};
  if (!segments.count({index, repetition}))
    return {ReuseDecision::kReject, "完整后缀缺少当前段缓存"};
  std::vector<moveit_msgs::msg::RobotTrajectory> remaining;
  for (const auto & entry : segments)
  {
    const auto & part = *entry.second;
    const auto first = entry.first == std::make_pair(index, repetition) ? completed : 0U;
    if (first > part.operation_order.size())
      return {ReuseDecision::kReject, "完整后缀确认边界超出范围"};
    for (std::size_t op = first; op < part.operation_order.size(); ++op)
    {
      const auto & operation = part.operation_order[op];
      remaining.push_back(operation.technique ?
        part.techniques.at(operation.technique_index).plan.trajectory :
        part.motions.at(operation.motion_key).plan.trajectory);
    }
  }
  return current->check_suffix(remaining);
}

bool PreparedTechniqueTask::adopt_suffix(
  PreparedTechniqueTask rebuilt, std::size_t index, std::size_t repetition,
  const std::shared_ptr<TaskPlanCache> & current)
{
  const auto found = rebuilt.segments.find({index, repetition});
  if (!rebuilt.accepted || !current || found == rebuilt.segments.end()) return false;
  current->motions = std::move(found->second->motions);
  current->techniques = std::move(found->second->techniques);
  current->operation_order = std::move(found->second->operation_order);
  current->motion_plan_calls += found->second->motion_plan_calls;
  current->technique_plan_calls += found->second->technique_plan_calls;
  current->revision = rebuilt.revision;
  current->invalidated.store(false);
  found->second = current;
  *this = std::move(rebuilt);
  return true;
}

bool TechniqueTaskDispatcher::cancel()
{
  return state_machine_->cancel();
}

bool TechniqueTaskDispatcher::reset_after_segment()
{
  return state_machine_->reset();
}

}  // 命名空间 massage_task
