/**
 * @file technique_task_ros_interface.cpp
 * @brief 提供组合任务及接触恢复 Action，以及后续段更新和状态查询服务。
 */

#include "massage_task/technique_task_ros_interface.hpp"
#include "massage_motion/planning_timer.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace massage_task
{

TechniqueTaskRosInterface::TechniqueTaskRosInterface(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<TechniqueTaskOrchestrator> orchestrator,
  TechniqueTaskRosInterfaceNames names)
: node_(std::move(node)), orchestrator_(std::move(orchestrator)),
  expected_environment_(names.expected_environment)
{
  if (!node_)
  {
    throw std::invalid_argument("ROS 任务接口必须拥有节点");
  }
  if (!orchestrator_)
  {
    throw std::invalid_argument("ROS 任务接口必须拥有任务编排器");
  }

  // 接口回调允许并发进入，活动 Goal/预留状态仍由 goal_mutex_ 串行保护。
  // 长时间执行在编排器工作线程中运行，接口回调负责接收和传播协议请求。
  callback_group_ = node_->create_callback_group(
    rclcpp::CallbackGroupType::Reentrant);
  action_server_ = rclcpp_action::create_server<Action>(
    node_, names.action_name,
    std::bind(
      &TechniqueTaskRosInterface::handle_goal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(
      &TechniqueTaskRosInterface::handle_cancel, this,
      std::placeholders::_1),
    std::bind(
      &TechniqueTaskRosInterface::handle_accepted, this,
      std::placeholders::_1),
    rcl_action_server_get_default_options(), callback_group_);

  recovery_server_ = rclcpp_action::create_server<Recovery>(
    node_, "/massage_task/recover_press_contact",
    std::bind(&TechniqueTaskRosInterface::handle_recovery_goal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(&TechniqueTaskRosInterface::handle_recovery_cancel, this, std::placeholders::_1),
    std::bind(&TechniqueTaskRosInterface::handle_recovery_accepted, this, std::placeholders::_1),
    rcl_action_server_get_default_options(), callback_group_);

  update_service_ = node_->create_service<UpdateService>(
    names.update_service_name,
    std::bind(
      &TechniqueTaskRosInterface::handle_update, this,
      std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default, callback_group_);
  state_service_ = node_->create_service<StateService>(
    names.state_service_name,
    std::bind(
      &TechniqueTaskRosInterface::handle_state, this,
      std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default, callback_group_);
}

TechniqueTaskRosInterface::~TechniqueTaskRosInterface()
{
  (void)orchestrator_->cancel();
  orchestrator_->wait();
  recovery_server_.reset();
  action_server_.reset();
  update_service_.reset();
  state_service_.reset();
}

rclcpp_action::GoalResponse TechniqueTaskRosInterface::handle_recovery_goal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Recovery::Goal> g)
{
  if (g->communication_probe) return rclcpp_action::GoalResponse::REJECT;
  std::lock_guard<std::mutex> lock(goal_mutex_);
  recovery_pending_.expire(std::chrono::steady_clock::now());
  if (active_goal_ || pending_goal_.reserved() || recovery_goal_ || recovery_pending_.reserved() ||
    orchestrator_->active() || !g->execute || !g->parameters_confirmed || g->recovery_id.empty() ||
    !orchestrator_->recovery_matches(g->task_id,g->expected_revision,g->force_session_id))
    return rclcpp_action::GoalResponse::REJECT;
  const auto identity = std::make_tuple(g->task_id, g->expected_revision, g->force_session_id);
  if (identity != recovery_identity_) {
    recovery_identity_ = identity;
    recovery_ids_.clear();
  }
  if (recovery_ids_.count(g->recovery_id) || recovery_ids_.size() >= 128U)
    return rclcpp_action::GoalResponse::REJECT;
  // recovery_id 在接收时登记，防止同一恢复请求因客户端重试而重复执行。
  recovery_pending_.reserve(uuid,std::chrono::steady_clock::now());
  recovery_cancel_pending_ = false;
  recovery_ids_.insert(g->recovery_id);
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TechniqueTaskRosInterface::handle_recovery_cancel(
  std::shared_ptr<RecoveryHandle> h)
{
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (recovery_pending_.matches(h->get_goal_id()) ||
    (h == recovery_goal_ && !orchestrator_->active()))
  {
    recovery_cancel_pending_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  return h == recovery_goal_ && orchestrator_->cancel() ?
    rclcpp_action::CancelResponse::ACCEPT : rclcpp_action::CancelResponse::REJECT;
}

void TechniqueTaskRosInterface::handle_recovery_accepted(std::shared_ptr<RecoveryHandle> handle)
{
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    recovery_pending_.expire(std::chrono::steady_clock::now());
    if (!recovery_pending_.matches(handle->get_goal_id()))
    {
      auto result = std::make_shared<Recovery::Result>();
      result->recovery_required = true;
      result->message = "恢复保留身份已失效";
      handle->abort(result);
      return;
    }
    recovery_pending_.release();
    recovery_goal_ = handle;
  }
  const auto goal = handle->get_goal();
  const auto complete = [this, handle](const TechniqueTaskResult & value) {
    complete_recovery(handle, value);
  };
  bool started = false;
  {
    // 取消锁存与工作线程初始化共用接收锁，避免先启动再补发取消的窗口。
    std::lock_guard<std::mutex> lock(goal_mutex_);
    started = orchestrator_->recover_contact(
      goal->task_id, goal->expected_revision, goal->force_session_id,
      [handle](const TechniqueTaskFeedback & value) {
        auto feedback = std::make_shared<Recovery::Feedback>();
        feedback->contact = value.contact;
        feedback->message = value.message;
        handle->publish_feedback(feedback);
      }, complete, recovery_cancel_pending_);
  }
  if (!started)
  {
    TechniqueTaskResult result;
    result.recovery_required = true;
    result.message = "原接触执行链拒绝恢复";
    complete(result);
  }
}

void TechniqueTaskRosInterface::complete_recovery(
  const std::shared_ptr<RecoveryHandle> & handle, const TechniqueTaskResult & value)
{
  auto result = std::make_shared<Recovery::Result>();
  result->success = value.success;
  result->contact = value.contact;
  result->stop_confirmed = value.stop_confirmed;
  result->recovery_confirmed = value.recovery_confirmed;
  result->recovery_required = value.recovery_required;
  result->message = value.message;
  if (result->success) handle->succeed(result);
  else if (handle->is_canceling()) handle->canceled(result);
  else handle->abort(result);
  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (recovery_goal_ == handle) recovery_goal_.reset();
}

rclcpp_action::GoalResponse TechniqueTaskRosInterface::handle_goal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Action::Goal> goal)
{
  if (goal->communication_probe)
  {
    RCLCPP_INFO(node_->get_logger(), "组合任务通信探测：无副作用拒绝 uuid=%s",
      rclcpp_action::to_string(uuid).c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  RCLCPP_INFO(node_->get_logger(), "组合任务请求：task=%s revision=%llu uuid=%s",
    goal->task_id.c_str(), static_cast<unsigned long long>(goal->revision),
    rclcpp_action::to_string(uuid).c_str());
  massage_motion::PlanningTimingContext timing_context(
    goal->task_id + "/revision/" + std::to_string(goal->revision));
  massage_motion::PlanningTimer timing(node_->get_logger(), "goal_validation");
  massage_motion::PlanningTimer::event(node_->get_logger(), "task_goal", "received");
  TechniqueTaskRequest converted;
  std::string error;
  if (!from_ros(*goal, &converted, &error))
  {
    RCLCPP_WARN(node_->get_logger(), "拒绝组合任务 Goal: %s", error.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (expected_environment_ && converted.environment != *expected_environment_)
  {
    RCLCPP_WARN(node_->get_logger(), "拒绝组合任务 Goal: 执行环境与节点后端不匹配");
    return rclcpp_action::GoalResponse::REJECT;
  }
  const auto validation = validate_technique_task(converted, node_->get_clock().get());
  if (!validation.valid)
  {
    RCLCPP_WARN(
      node_->get_logger(), "拒绝组合任务 Goal: %s",
      validation.message().c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::lock_guard<std::mutex> lock(goal_mutex_);
  const auto now = std::chrono::steady_clock::now();
  if (!active_goal_ && !orchestrator_->active() && pending_goal_.expire(now))
  {
    RCLCPP_WARN(node_->get_logger(), "清理未收到接收确认的超时 Goal 保留");
  }
  if (pending_goal_.reserved() || active_goal_ || recovery_goal_ || recovery_pending_.reserved() || orchestrator_->contact_blocked())
  {
    RCLCPP_WARN(node_->get_logger(), "拒绝组合任务 Goal: 已有任务占用执行权");
    return rclcpp_action::GoalResponse::REJECT;
  }
  // 预留只绑定本次 UUID，实际启动留给 accepted 回调；迟到或失配的确认不能执行。
  pending_goal_.reserve(uuid, now);
  cancel_pending_ = false;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TechniqueTaskRosInterface::handle_cancel(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  massage_motion::PlanningTimingContext timing_context(goal_handle->get_goal()->task_id);
  massage_motion::PlanningTimer::event(node_->get_logger(), "task_goal", "cancel_received");
  bool start_pending = false;
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (pending_goal_.matches(goal_handle->get_goal_id()))
    {
      cancel_pending_ = true;
      return rclcpp_action::CancelResponse::ACCEPT;
    }
    if (active_goal_ != goal_handle)
    {
      return rclcpp_action::CancelResponse::REJECT;
    }
    start_pending = !orchestrator_->active();
    // Goal 已登记但工作线程尚未启动时，先保存取消意图，启动后立即传播。
    if (start_pending)
    {
      cancel_pending_ = true;
    }
  }
  if (start_pending)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  return orchestrator_->cancel() ?
    rclcpp_action::CancelResponse::ACCEPT :
    rclcpp_action::CancelResponse::REJECT;
}

void TechniqueTaskRosInterface::handle_accepted(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  bool stale = false;
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    pending_goal_.expire(std::chrono::steady_clock::now());
    stale = !pending_goal_.matches(goal_handle->get_goal_id());
    if (!stale)
    {
      pending_goal_.release();
      active_goal_ = goal_handle;
    }
  }
  if (stale)
  {
    TechniqueTaskResult result;
    result.task_id = goal_handle->get_goal()->task_id;
    result.final_phase = TechniqueTaskPhase::kFailed;
    result.message = "Goal 接收确认已失效，未启动任务";
    complete_goal(goal_handle, result);
    return;
  }

  TechniqueTaskRequest request;
  std::string error;
  if (!from_ros(*goal_handle->get_goal(), &request, &error))
  {
    TechniqueTaskResult result;
    result.task_id = goal_handle->get_goal()->task_id;
    result.final_phase = TechniqueTaskPhase::kFailed;
    result.message = error;
    complete_goal(goal_handle, result);
    return;
  }

  TechniqueTaskStartResult started;
  {
    // 已接收的取消在创建线程时即生效；后续取消回调须等启动登记完成后进入。
    std::lock_guard<std::mutex> lock(goal_mutex_);
    started = orchestrator_->start(
      request,
      [this, goal_handle](const TechniqueTaskFeedback & feedback)
      {
        if (!goal_handle->is_canceling())
        {
          goal_handle->publish_feedback(
            std::make_shared<Action::Feedback>(to_ros(feedback)));
        }
      },
      [this, goal_handle](const TechniqueTaskResult & result)
      {
        complete_goal(goal_handle, result);
      }, cancel_pending_);
  }
  if (!started.accepted)
  {
    TechniqueTaskResult result;
    result.task_id = request.task_id;
    result.task_revision = request.revision;
    result.final_phase = TechniqueTaskPhase::kFailed;
    result.message = started.message;
    complete_goal(goal_handle, result);
    return;
  }
}

void TechniqueTaskRosInterface::handle_update(
  const UpdateService::Request::SharedPtr request,
  UpdateService::Response::SharedPtr response)
{
  TechniqueTaskUpdateRequest converted;
  converted.task_id = request->task_id;
  converted.expected_revision = request->expected_revision;
  converted.first_replaced_segment = request->first_replaced_segment;
  converted.replacement_segments.reserve(request->replacement_segments.size());
  for (const auto & message : request->replacement_segments)
  {
    TechniqueSegment segment;
    std::string error;
    if (!from_ros(message, &segment, &error))
    {
      response->message = error;
      return;
    }
    converted.replacement_segments.push_back(std::move(segment));
  }

  response->accepted = orchestrator_->update(
    converted, &response->message, &response->applied_revision);
}

void TechniqueTaskRosInterface::handle_state(
  const StateService::Request::SharedPtr request,
  StateService::Response::SharedPtr response)
{
  const auto snapshot = orchestrator_->snapshot();
  const auto & feedback = snapshot.feedback;
  fill_state(feedback, snapshot.active, response.get());
  if (!request->task_id.empty() && request->task_id != feedback.task_id)
  {
    response->active = false;
    response->message = "任务 ID 不匹配；返回的是当前任务状态";
  }
}

void TechniqueTaskRosInterface::complete_goal(
  const std::shared_ptr<GoalHandle> & goal_handle,
  const TechniqueTaskResult & result)
{
  massage_motion::PlanningTimingContext timing_context(
    result.task_id + "/revision/" + std::to_string(result.task_revision));
  massage_motion::PlanningTimer::event(node_->get_logger(), "task_goal", "terminal",
    "success=" + std::to_string(result.success) +
    " phase=" + std::to_string(static_cast<unsigned>(result.final_phase)) +
    " stop_confirmed=" + std::to_string(result.stop_confirmed) +
    " recovery_confirmed=" + std::to_string(result.recovery_confirmed));
  if (result.success)
  {
    goal_handle->succeed(std::make_shared<Action::Result>(to_ros(result)));
  }
  else if (result.final_phase == TechniqueTaskPhase::kCanceled &&
    goal_handle->is_canceling())
  {
    goal_handle->canceled(std::make_shared<Action::Result>(to_ros(result)));
  }
  else
  {
    goal_handle->abort(std::make_shared<Action::Result>(to_ros(result)));
  }

  std::lock_guard<std::mutex> lock(goal_mutex_);
  if (active_goal_ == goal_handle)
  {
    active_goal_.reset();
    cancel_pending_ = false;
  }
}

std::uint32_t TechniqueTaskRosInterface::wire_index(std::size_t value)
{
  constexpr auto maximum = std::numeric_limits<std::uint32_t>::max();
  return value > maximum ? maximum : static_cast<std::uint32_t>(value);
}

void TechniqueTaskRosInterface::fill_state(
  const TechniqueTaskFeedback & feedback,
  bool active,
  StateService::Response * response)
{
  response->contact=feedback.contact;
  response->active = active;
  response->phase = static_cast<std::uint8_t>(feedback.phase);
  response->task_id = feedback.task_id;
  response->task_revision = feedback.task_revision;
  response->current_segment_index = wire_index(feedback.current_segment_index);
  response->current_segment_id = feedback.current_segment_id;
  response->current_repetition = wire_index(feedback.current_repetition);
  response->completed_cycles = wire_index(feedback.completed_cycles);
  response->total_cycles = wire_index(feedback.total_cycles);
  response->cycle_progress_known = feedback.cycle_progress_known;
  response->completed_segments = wire_index(feedback.completed_segments);
  response->stop_confirmed = feedback.stop_confirmed;
  response->recovery_confirmed = feedback.recovery_confirmed;
  response->message = feedback.message;
}

}  // 命名空间 massage_task
