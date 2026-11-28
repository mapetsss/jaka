#include "../force/topic_feedback_freshness.hpp"
#include "massage_jaka/jaka_native_joint_executor.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

#include <cmath>
#include <future>
#include <stdexcept>
#include <utility>

namespace massage_jaka
{
namespace
{

massage_motion::ExecutionResult failure(
  massage_motion::ExecutionError error,
  const std::string & message,
  std::int32_t backend_code = 0,
  massage_motion::ExecutionStatus status =
  massage_motion::ExecutionStatus::kFailed)
{
  return {false, error, backend_code, message, status};
}

}  // namespace

JakaNativeJointExecutor::JakaNativeJointExecutor(
  rclcpp::Node::SharedPtr node,
  JakaNativeJointExecutorConfig config)
: node_(std::move(node)),
  logger_(node_ ? node_->get_logger() : rclcpp::get_logger("jaka_native_ptp")),
  config_(std::move(config)), execution_callbacks_(node_)
{
  if (!node_ || config_.action_name.empty() ||
    config_.joint_state_topic.empty() || config_.rapid_rate_service.empty() ||
    !std::isfinite(config_.joint_state_timeout) ||
    config_.joint_state_timeout <= 0.0 ||
    !std::isfinite(config_.action_server_timeout) ||
    config_.action_server_timeout <= 0.0 ||
    !std::isfinite(config_.result_grace_period) ||
    config_.result_grace_period <= 0.0)
  {
    throw std::invalid_argument("JAKA 原生 PTP 执行器配置无效");
  }
  client_ = rclcpp_action::create_client<Action>(
    node_, config_.action_name, execution_callbacks_.group());
  recovery_client_ = node_->create_client<massage_msgs::srv::RecoverJointMove>(
    config_.action_name + "/recover_stop", rmw_qos_profile_services_default,
    execution_callbacks_.group());
  rapid_rate_client_ =
    node_->create_client<massage_msgs::srv::GetRapidRate>(
    config_.rapid_rate_service, rmw_qos_profile_services_default,
    execution_callbacks_.group());
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = execution_callbacks_.group();
  subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    config_.joint_state_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr message)
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_state_ = *message;
      state_received_at_ = std::chrono::steady_clock::now();
      state_ready_.notify_all();
    }, subscription_options);
}

bool JakaNativeJointExecutor::wait_for_joint_state(double timeout_seconds)
{
  if (!std::isfinite(timeout_seconds) || timeout_seconds <= 0.0) return false;
  std::unique_lock<std::mutex> lock(state_mutex_);
  return state_ready_.wait_for(lock, std::chrono::duration<double>(timeout_seconds), [this]() {
    return joint_feedback_fresh(latest_state_,state_received_at_,node_->now().nanoseconds(),config_.joint_state_timeout);
  });
}

massage_motion::ExecutionResult JakaNativeJointExecutor::execute(
  const massage_motion::ExecutionRequest & request)
{
  std::unique_lock<std::mutex> execution_lock(execution_mutex_, std::try_to_lock);
  if (!execution_lock.owns_lock())
  {
    return {false, massage_motion::ExecutionError::kRejected, 0,
      "JAKA 原生 PTP 执行器已有活动请求", status_.load(), {massage_motion::MotionSubmission::NotSubmitted, massage_motion::StopEvidence::Unobserved},
      massage_motion::ExecutionResponsibility::Pending};
  }
  auto operation = lifecycle_.begin(request.cancellation);
  if (!operation) return {false, massage_motion::ExecutionError::kRejected, 0,
    "previous native motion stop unconfirmed", massage_motion::ExecutionStatus::kFailed, {massage_motion::MotionSubmission::NotSubmitted, massage_motion::StopEvidence::Unobserved},
    massage_motion::ExecutionResponsibility::Pending};
  NativeActionLifecycle<Action>::PreparationGuard preparation{operation};
  if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
  if (!request.has_motion_semantics ||
    request.motion_type != massage_motion::MotionType::kPtp)
  {
    return failure(
      massage_motion::ExecutionError::kInvalidRequest,
      "JAKA 原生关节执行器只接受显式 PTP 请求");
  }

  sensor_msgs::msg::JointState current;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!joint_feedback_fresh(latest_state_,state_received_at_,node_->now().nanoseconds(),config_.joint_state_timeout))
    {
      return failure(
        massage_motion::ExecutionError::kRejected,
        "原生 PTP 执行前没有新鲜的 /joint_states");
    }
    current = latest_state_;
  }
  if (!NativeActionLifecycle<Action>::wait_ready(operation, config_.action_server_timeout,
      [this] {return rapid_rate_client_->service_is_ready();}))
  {
    if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
    return failure(
      massage_motion::ExecutionError::kBackendUnavailable,
      "等待 /jaka_driver/get_rapid_rate 服务超时");
  }
  auto rapid_request =
    std::make_shared<massage_msgs::srv::GetRapidRate::Request>();
  auto rapid_future = rapid_rate_client_->async_send_request(rapid_request);
  if (!NativeActionLifecycle<Action>::wait_ready(operation, config_.action_server_timeout,
      [&] {return rapid_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;}))
  {
    rapid_rate_client_->remove_pending_request(rapid_future);
    if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
    return failure(
      massage_motion::ExecutionError::kTimeout,
      "读取 JAKA 全局速度倍率超时", 0,
      massage_motion::ExecutionStatus::kTimedOut);
  }
  const auto rapid_response = rapid_future.get();
  if (!rapid_response || !rapid_response->success ||
    !std::isfinite(rapid_response->rapid_rate) ||
    rapid_response->rapid_rate <= 0.0 || rapid_response->rapid_rate > 1.0)
  {
    return failure(
      massage_motion::ExecutionError::kRejected,
      rapid_response ? rapid_response->message :
      "JAKA 全局速度倍率响应无效",
      rapid_response ? rapid_response->error_code : 0);
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if(!joint_feedback_fresh(latest_state_,state_received_at_,node_->now().nanoseconds(),config_.joint_state_timeout))
      return failure(massage_motion::ExecutionError::kRejected,"joint evidence stale after rapid-rate reply");
    current=latest_state_;
  }
  const auto command = massage_motion::make_native_ptp_command(
    request.robot_trajectory, current, request.timeout, config_.ptp,
    rapid_response->rapid_rate);
  if (!command.valid)
  {
    return failure(
      massage_motion::ExecutionError::kRejected,
      "NATIVE PTP EQUIVALENCE GATE: REJECTED: " + command.message,
      command.start_state_mismatch ? moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE : 0);
  }
  if (command.already_at_target)
  {
    RCLCPP_INFO(
      logger_,
      "NATIVE PTP ALREADY AT TARGET: PASS: request=%s, start_error=%.9f rad; 未发送 joint_move Goal",
      request.request_id.c_str(), command.maximum_start_error);
    status_.store(massage_motion::ExecutionStatus::kSucceeded);
    return {
      true, massage_motion::ExecutionError::kNone, 0,
      command.message, massage_motion::ExecutionStatus::kSucceeded};
  }
  RCLCPP_INFO(
    logger_,
    "NATIVE PTP EQUIVALENCE GATE: PASS: request=%s, planner=%s, start_error=%.9f rad, path_deviation=%.9f rad, programmed_speed=%.6f rad/s, rapid_rate=%.3f, nominal_effective_speed=%.6f rad/s, acceleration=%.6f rad/s^2, estimated_duration=%.3f s, effective_timeout=%.3f s",
    request.request_id.c_str(), request.planner_id.c_str(),
    command.maximum_start_error, command.maximum_path_deviation,
    command.speed, command.rapid_rate, command.effective_speed,
    command.acceleration, command.estimated_duration,
    command.effective_timeout);

  if (!NativeActionLifecycle<Action>::wait_ready(operation, config_.action_server_timeout,
      [this] {return client_->action_server_is_ready();}))
  {
    if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
    return failure(massage_motion::ExecutionError::kBackendUnavailable,
      "native motion Action server unavailable");
  }
  Action::Goal goal;
  goal.request_id = request.request_id;
  goal.target_positions = command.target_positions;
  goal.speed = command.speed;
  goal.acceleration = command.acceleration;
  goal.endpoint_tolerance = config_.ptp.endpoint_tolerance;
  goal.timeout = command.effective_timeout;
  // Re-read the current snapshot after discovery/rapid-rate waits. A new reply
  // cannot extend the source lifetime of the joint evidence used to dispatch.
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if(!joint_feedback_fresh(latest_state_,state_received_at_,node_->now().nanoseconds(),config_.joint_state_timeout))
      return failure(massage_motion::ExecutionError::kRejected,"joint evidence stale at motion dispatch");
    const auto live=massage_motion::make_native_ptp_command(request.robot_trajectory,latest_state_,request.timeout,config_.ptp,rapid_response->rapid_rate);
    if(!live.valid)return failure(massage_motion::ExecutionError::kRejected,"motion dispatch start state changed: "+live.message);
  }
  status_.store(massage_motion::ExecutionStatus::kExecuting);
  auto result = NativeActionLifecycle<Action>::run(
    operation, client_, goal, config_.action_server_timeout, config_.result_grace_period);
  status_.store(result.status);
  return result;
}

massage_motion::CancelRequestResult JakaNativeJointExecutor::request_cancel()
{
  return lifecycle_.request_cancel();
}

massage_motion::ExecutionResult JakaNativeJointExecutor::recover_stop()
{
  using Result = massage_motion::ExecutionResult;
  using Error = massage_motion::ExecutionError;
  using Status = massage_motion::ExecutionStatus;
  const auto rejected = [](const std::string & reason,
    massage_motion::ExecutionResponsibility responsibility = massage_motion::ExecutionResponsibility::Pending) -> Result {
    return {false, Error::kRejected, 0, reason, Status::kFailed,
      {massage_motion::MotionSubmission::NotSubmitted, massage_motion::StopEvidence::Unobserved}, responsibility};
  };
  // Serialize with execute and another recovery, but never wait for a blocked
  // execution just to discover that it still owns the operation.
  std::unique_lock<std::mutex> execution_lock(execution_mutex_, std::try_to_lock);
  if (!execution_lock.owns_lock()) return rejected("Execution/recovery still running");
  const auto operation = lifecycle_.unresolved_operation();
  if (!operation) return rejected("No unresolved PTP operation", massage_motion::ExecutionResponsibility::None);
  std::string uuid;
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    if (!operation->handle || !operation->backend_completion)
      return rejected("PTP has no terminal result; active worker must finish first");
    uuid = rclcpp_action::to_string(operation->handle->get_goal_id());
  }
  using Service = massage_msgs::srv::RecoverJointMove;
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(config_.action_server_timeout);
  const auto call = [&](bool query, const std::string & epoch) -> Service::Response::SharedPtr {
    if (!recovery_client_->service_is_ready()) return {};
    auto request = std::make_shared<Service::Request>();
    request->query_only = query; request->goal_uuid = uuid; request->server_epoch = epoch;
    auto future = recovery_client_->async_send_request(request);
    if (future.wait_until(deadline) != std::future_status::ready) {
      recovery_client_->remove_pending_request(future); return {};
    }
    return future.get();
  };
  try {
    const auto query = call(true, "");
    if (!query || !query->success || query->goal_uuid != uuid || query->server_epoch.empty())
      return rejected("Original Goal/driver epoch not found; responsibility retained");
    const auto recovered = call(false, query->server_epoch);
    if (!recovered || !recovered->success || !recovered->stop_confirmed ||
      !recovered->owner_released || recovered->worker_active || recovered->goal_uuid != uuid ||
      recovered->server_epoch != query->server_epoch)
      return rejected(recovered ? recovered->message : "Recovery response unknown; responsibility retained");
    std::lock_guard<std::mutex> lock(operation->mutex);
    if (!operation->handle || rclcpp_action::to_string(operation->handle->get_goal_id()) != uuid)
      return rejected("Operation identity changed; local responsibility retained");
    // Recovery proves cleanup, never success of the original motion.
    Result result{true, Error::kNone, 0, "Original PTP stop recovered; original motion outcome unchanged",
      Status::kCanceled, {massage_motion::MotionSubmission::Submitted, massage_motion::StopEvidence::Confirmed}};
    operation->completion_gate = massage_motion::CompletionGate::Closed;
    if (operation->backend_completion) {
      operation->backend_completion->evidence.stop = massage_motion::StopEvidence::Confirmed;
      operation->backend_completion->responsibility = massage_motion::ExecutionResponsibility::None;
    }
    status_.store(Status::kCanceled);
    return result;
  } catch (const std::exception & e) {
    return rejected(std::string("Recovery exception; responsibility retained: ") + e.what());
  }
}

bool JakaNativeJointExecutor::cancel()
{
  return lifecycle_.cancel();
}

massage_motion::ExecutionStatus JakaNativeJointExecutor::status() const
{
  return status_.load();
}

}  // namespace massage_jaka
