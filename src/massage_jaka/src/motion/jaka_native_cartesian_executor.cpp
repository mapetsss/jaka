#include "../force/topic_feedback_freshness.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "massage_msgs/knead_profile.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <future>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

namespace massage_jaka
{
namespace
{

massage_motion::ExecutionResult failure(
  massage_motion::ExecutionError error, const std::string & message,
  std::int32_t backend_code = 0,
  massage_motion::ExecutionStatus status =
  massage_motion::ExecutionStatus::kFailed)
{
  return {false, error, backend_code, message, status};
}

bool finite_positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

std::array<double, 6> sdk_pose(
  const geometry_msgs::msg::PoseStamped & value,
  const std::string & expected_frame)
{
  if (value.header.frame_id != expected_frame)
  {
    throw std::invalid_argument(
            "原生笛卡尔目标必须位于 " + expected_frame + " 坐标系");
  }
  const auto & q = value.pose.orientation;
  tf2::Quaternion quaternion(q.x, q.y, q.z, q.w);
  if (!std::isfinite(quaternion.length2()) || quaternion.length2() < 1.0e-12)
  {
    throw std::invalid_argument("原生笛卡尔目标四元数无效");
  }
  quaternion.normalize();
  double roll;
  double pitch;
  double yaw;
  tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
  std::array<double, 6> result{{
      value.pose.position.x * 1000.0,
      value.pose.position.y * 1000.0,
      value.pose.position.z * 1000.0,
      roll, pitch, yaw}};
  if (!std::all_of(
      result.begin(), result.end(),
      [](double item) {return std::isfinite(item);}))
  {
    throw std::invalid_argument("原生笛卡尔目标包含非有限值");
  }
  return result;
}

double start_error(
  const moveit_msgs::msg::RobotTrajectory & trajectory,
  const sensor_msgs::msg::JointState & current)
{
  if (trajectory.joint_trajectory.points.empty()) return INFINITY;
  const auto & names = trajectory.joint_trajectory.joint_names;
  const auto & planned = trajectory.joint_trajectory.points.front().positions;
  if (names.size() != planned.size()) return INFINITY;
  std::unordered_map<std::string, double> actual;
  for (std::size_t index = 0; index < current.name.size() &&
    index < current.position.size(); ++index)
  {
    actual[current.name[index]] = current.position[index];
  }
  double result = 0.0;
  for (std::size_t index = 0; index < names.size(); ++index)
  {
    const auto found = actual.find(names[index]);
    if (found == actual.end() || !std::isfinite(found->second) ||
      !std::isfinite(planned[index])) return INFINITY;
    result = std::max(result, std::abs(found->second - planned[index]));
  }
  return result;
}

}  // namespace

JakaNativeCartesianExecutor::JakaNativeCartesianExecutor(
  rclcpp::Node::SharedPtr node, JakaNativeCartesianExecutorConfig config)
: node_(std::move(node)),
  logger_(node_ ? node_->get_logger() : rclcpp::get_logger("jaka_native_cartesian")),
  config_(std::move(config)), execution_callbacks_(node_)
{
  if (!node_ || config_.action_name.empty() ||
    config_.rapid_rate_service.empty() || config_.joint_state_topic.empty() ||
    config_.controller_frame.empty() ||
    !finite_positive(config_.joint_state_timeout) ||
    !finite_positive(config_.action_server_timeout) ||
    !finite_positive(config_.result_grace_period) ||
    !finite_positive(config_.maximum_start_error) ||
    !finite_positive(config_.maximum_linear_speed_mm_s) ||
    !finite_positive(config_.maximum_linear_acceleration_mm_s2) ||
    !finite_positive(config_.programmed_linear_speed_limit_mm_s) ||
    !finite_positive(config_.programmed_linear_acceleration_limit_mm_s2) ||
    !finite_positive(config_.orientation_speed_rad_s) ||
    !finite_positive(config_.orientation_acceleration_rad_s2) ||
    !finite_positive(config_.translation_tolerance_mm) ||
    !finite_positive(config_.rotation_tolerance_rad))
  {
    throw std::invalid_argument("JAKA 原生笛卡尔执行器配置无效");
  }
  client_ = rclcpp_action::create_client<Action>(
    node_, config_.action_name, execution_callbacks_.group());
  rapid_rate_client_ = node_->create_client<massage_msgs::srv::GetRapidRate>(
    config_.rapid_rate_service, rmw_qos_profile_services_default,
    execution_callbacks_.group());
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = execution_callbacks_.group();
  subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    config_.joint_state_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr message) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_state_ = *message;
      state_received_at_ = std::chrono::steady_clock::now();
    }, subscription_options);
}

void JakaNativeCartesianExecutor::set_guarded_identity_provider(std::function<std::pair<std::string, std::uint8_t>()> provider)
{std::lock_guard<std::mutex> lock(execution_mutex_);config_.guarded_position_identity=std::move(provider);}

massage_motion::ExecutionResult JakaNativeCartesianExecutor::execute(
  const massage_motion::ExecutionRequest & request)
{
  std::unique_lock<std::mutex> execution_lock(execution_mutex_, std::try_to_lock);
  if (!execution_lock.owns_lock())
  {
    return {false, massage_motion::ExecutionError::kRejected, 0,
      "JAKA 原生笛卡尔执行器已有活动请求", status_.load(), {massage_motion::MotionSubmission::NotSubmitted, massage_motion::StopEvidence::Unobserved},
      massage_motion::ExecutionResponsibility::Pending};
  }
  auto operation = lifecycle_.begin(request.cancellation);
  if (!operation) return {false, massage_motion::ExecutionError::kRejected, 0,
    "previous native motion stop unconfirmed", massage_motion::ExecutionStatus::kFailed, {massage_motion::MotionSubmission::NotSubmitted, massage_motion::StopEvidence::Unobserved},
    massage_motion::ExecutionResponsibility::Pending};
  NativeActionLifecycle<Action>::PreparationGuard preparation{operation};
  if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
  const bool profile_requested = request.knead_profile_version != massage_msgs::knead::kUniform ||
    (request.motion_type == massage_motion::MotionType::kCirc &&
     request.desired_cartesian_acceleration_m_s2 != 0.0 && !request.allow_motion_time_scaling);
  if (profile_requested &&
    (request.knead_profile_version != massage_msgs::knead::kWholeAction ||
    request.motion_type != massage_motion::MotionType::kCirc ||
    !finite_positive(request.desired_cartesian_speed_m_s) ||
    !finite_positive(request.desired_cartesian_acceleration_m_s2)))
  {
    return failure(massage_motion::ExecutionError::kInvalidRequest,
      "揉法 profile 必须显式使用整动作版本2及完整峰速/加速度；旧逐圈请求须迁移");
  }
  if (!request.has_motion_semantics ||
    (request.motion_type != massage_motion::MotionType::kLin &&
    request.motion_type != massage_motion::MotionType::kCirc) ||
    !finite_positive(request.velocity_scale) || request.velocity_scale > 1.0 ||
    !finite_positive(request.acceleration_scale) ||
    request.acceleration_scale > 1.0 || !finite_positive(request.timeout) ||
    (request.desired_cartesian_acceleration_m_s2 != 0.0 &&
    !finite_positive(request.desired_cartesian_acceleration_m_s2)) ||
    (request.maximum_cartesian_speed_m_s != 0.0 &&
    !finite_positive(request.maximum_cartesian_speed_m_s)) ||
    (request.maximum_cartesian_acceleration_m_s2 != 0.0 &&
    !finite_positive(request.maximum_cartesian_acceleration_m_s2)))
  {
    return failure(
      massage_motion::ExecutionError::kInvalidRequest,
      "原生笛卡尔执行请求缺少 LIN/CIRC 语义或速度参数无效");
  }
  sensor_msgs::msg::JointState current;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!joint_feedback_fresh(latest_state_,state_received_at_,node_->now().nanoseconds(),config_.joint_state_timeout))
    {
      return failure(
        massage_motion::ExecutionError::kRejected,
        "原生笛卡尔执行前没有新鲜的 /joint_states");
    }
    current = latest_state_;
  }
  const double maximum_start_error = start_error(
    request.robot_trajectory, current);
  if (!std::isfinite(maximum_start_error) ||
    maximum_start_error > config_.maximum_start_error)
  {
    std::ostringstream message;
    message << std::fixed << std::setprecision(9)
            << "NATIVE CARTESIAN START GATE: REJECTED: "
            << "规划起点与当前关节状态不一致: start_error="
            << maximum_start_error << " rad, limit="
            << config_.maximum_start_error << " rad";
    return failure(
      massage_motion::ExecutionError::kRejected,
      message.str(), moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE);
  }

  Action::Goal goal;
  goal.request_id = request.request_id;
  if (config_.force_session_id) {
    goal.force_session_id = config_.force_session_id();
    if (goal.force_session_id.empty()) return failure(
      massage_motion::ExecutionError::kRejected, "native contact requires an active force session");
  }
  if (config_.guarded_position_identity) {
    const auto identity=config_.guarded_position_identity();
    goal.guarded_position_id=identity.first;goal.guarded_position_purpose=identity.second;
    if(goal.guarded_position_id.empty()||!goal.force_session_id.empty())return failure(
      massage_motion::ExecutionError::kRejected,"guarded position requires one independent active identity");
  }
  goal.motion_type = request.motion_type == massage_motion::MotionType::kLin ?
    goal.LINEAR : goal.CIRCULAR;
  goal.reference_purpose = request.native_force_release ? goal.REFERENCE_RELEASE : goal.REFERENCE_NORMAL;
  try
  {
    if (request.motion_type == massage_motion::MotionType::kLin)
    {
      const auto * target = std::get_if<massage_motion::PoseTarget>(
        &request.motion_target);
      if (!target) throw std::invalid_argument("LIN 缺少 PoseTarget");
      goal.target_pose = sdk_pose(target->pose, config_.controller_frame);
      goal.has_midpoint = false;
      if (target->linear_cycle_count > 20U)
        throw std::invalid_argument("原生LIN往返最多20次");
      goal.linear_cycle_count = target->linear_cycle_count;
      if (!std::isfinite(target->linear_hold_duration) || target->linear_hold_duration < 0.0 ||
        target->linear_hold_duration > 5.0 ||
        (target->linear_hold_duration > 0.0 && target->linear_cycle_count == 0U))
        throw std::invalid_argument("原生LIN保持参数无效");
      goal.linear_hold_duration = target->linear_hold_duration;
    }
    else
    {
      const auto * target = std::get_if<massage_motion::CircularTarget>(
        &request.motion_target);
      if (!target) throw std::invalid_argument("CIRC 缺少 CircularTarget");
      goal.target_pose = sdk_pose(target->goal_pose, config_.controller_frame);
      goal.midpoint_pose = sdk_pose(
        target->interim_pose, config_.controller_frame);
      goal.has_midpoint = true;
      if (target->circle_count > 20U)
        throw std::invalid_argument("原生圆弧最多20圈");
      if (profile_requested && target->circle_count == 0U)
        throw std::invalid_argument("整动作揉法必须为1至20个完整圆");
      goal.circle_count = target->circle_count;
      goal.circle_mode = 0;
    }
  }
  catch (const std::exception & exception)
  {
    return failure(
      massage_motion::ExecutionError::kInvalidRequest, exception.what());
  }

  if (!NativeActionLifecycle<Action>::wait_ready(operation, config_.action_server_timeout,
      [this] {return rapid_rate_client_->service_is_ready();}))
  {
    if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
    return failure(
      massage_motion::ExecutionError::kBackendUnavailable,
      "等待 /jaka_driver/get_rapid_rate 服务超时");
  }
  auto rapid_future = rapid_rate_client_->async_send_request(
    std::make_shared<massage_msgs::srv::GetRapidRate::Request>());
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
  const auto rapid = rapid_future.get();
  if (!rapid || !rapid->success || !finite_positive(rapid->rapid_rate) ||
    rapid->rapid_rate > 1.0)
  {
    return failure(
      massage_motion::ExecutionError::kRejected,
      rapid ? rapid->message : "JAKA 全局速度倍率响应无效",
      rapid ? rapid->error_code : 0);
  }

  const double requested_effective_speed =
    finite_positive(request.desired_cartesian_speed_m_s) ?
    request.desired_cartesian_speed_m_s * 1000.0 :
    config_.maximum_linear_speed_mm_s * request.velocity_scale;
  const double speed_limit = request.maximum_cartesian_speed_m_s > 0.0 ?
    std::min(config_.maximum_linear_speed_mm_s,
    request.maximum_cartesian_speed_m_s * 1000.0) :
    config_.maximum_linear_speed_mm_s;
  const double acceleration_limit =
    request.maximum_cartesian_acceleration_m_s2 > 0.0 ?
    std::min(config_.maximum_linear_acceleration_mm_s2,
    request.maximum_cartesian_acceleration_m_s2 * 1000.0) :
    config_.maximum_linear_acceleration_mm_s2;
  double desired_effective_speed = std::min(
    requested_effective_speed, speed_limit);
  double desired_effective_acceleration =
    request.desired_cartesian_acceleration_m_s2 > 0.0 ?
    request.desired_cartesian_acceleration_m_s2 * 1000.0 :
    config_.maximum_linear_acceleration_mm_s2 * request.acceleration_scale;
  const bool adaptive_line = request.allow_motion_time_scaling &&
    (request.motion_type == massage_motion::MotionType::kLin ||
     request.motion_type == massage_motion::MotionType::kCirc) && !profile_requested &&
    goal.linear_cycle_count == 0U;
  if(config_.require_actual_approach_limit && (!rapid->approach_limit_valid ||
    !finite_positive(rapid->approach_linear_speed_limit_mm_s)))
    return failure(massage_motion::ExecutionError::kRejected,
      "CONTROLLER_CAPABILITY_UNCONFIRMED: actual approach speed limit is unavailable");
  const double requested_acceleration = desired_effective_acceleration;
  if (adaptive_line) {
    desired_effective_speed = std::min(desired_effective_speed,
      config_.programmed_linear_speed_limit_mm_s * rapid->rapid_rate);
    desired_effective_acceleration = std::min({desired_effective_acceleration,
      acceleration_limit, config_.programmed_linear_acceleration_limit_mm_s2 * rapid->rapid_rate});
    if(config_.require_actual_approach_limit)
      desired_effective_speed=std::min(desired_effective_speed,rapid->approach_linear_speed_limit_mm_s);
  }
  const bool performance_limited = adaptive_line &&
    (desired_effective_speed < requested_effective_speed ||
     desired_effective_acceleration < requested_acceleration);
  if (!adaptive_line && (goal.circle_count > 0.0 || goal.linear_cycle_count > 0U ||
    finite_positive(request.desired_cartesian_speed_m_s)) &&
    (requested_effective_speed > speed_limit ||
    desired_effective_acceleration > acceleration_limit ||
    requested_effective_speed / rapid->rapid_rate > config_.programmed_linear_speed_limit_mm_s ||
    desired_effective_acceleration / rapid->rapid_rate > config_.programmed_linear_acceleration_limit_mm_s2 ||
    (config_.require_actual_approach_limit && requested_effective_speed>rapid->approach_linear_speed_limit_mm_s)))
  {
    return failure(massage_motion::ExecutionError::kRejected,
      "原生笛卡尔运动请求超出速度/加速度范围，未截断请求；请检查全局倍率及笛卡尔速度上限");
  }
  goal.speed = std::min(desired_effective_speed / rapid->rapid_rate, config_.programmed_linear_speed_limit_mm_s);
  goal.acceleration = std::min(
    desired_effective_acceleration / rapid->rapid_rate, config_.programmed_linear_acceleration_limit_mm_s2);
  if (profile_requested) {
    goal.profile_version = massage_msgs::knead::kWholeAction;
    goal.expected_rapid_rate = rapid->rapid_rate;
    goal.profile_ramp_duration_s = requested_effective_speed / desired_effective_acceleration;
  }
  goal.orientation_speed = config_.orientation_speed_rad_s;
  goal.orientation_acceleration = config_.orientation_acceleration_rad_s2;
  if (!std::isfinite(request.translation_tolerance_m) || request.translation_tolerance_m < 0.)
    return failure(massage_motion::ExecutionError::kInvalidRequest, "invalid derived endpoint tolerance");
  goal.translation_tolerance = request.translation_tolerance_m > 0. ?
    std::min(config_.translation_tolerance_mm, request.translation_tolerance_m * 1000.) :
    config_.translation_tolerance_mm;
  goal.rotation_tolerance = config_.rotation_tolerance_rad;
  // The SDK speed and acceleration above are already compensated for the
  // controller-wide rapid rate, so the planned execution window remains in
  // wall-clock seconds. Dividing it by rapid_rate again would make failures
  // take up to 5x longer to surface at the commonly used 20% override.
  goal.timeout = request.timeout;
  if(adaptive_line && request.cartesian_path_length_m!=0.)
  {
    if(!finite_positive(request.cartesian_path_length_m))
      return failure(massage_motion::ExecutionError::kInvalidRequest,"derived Cartesian path length invalid");
    const double length=request.cartesian_path_length_m*1000.;
    const double speed=goal.speed*rapid->rapid_rate,acceleration=goal.acceleration*rapid->rapid_rate;
    const double physical_time=length<=speed*speed/acceleration ?
      2*std::sqrt(length/acceleration):length/speed+speed/acceleration;
    if(!std::isfinite(physical_time+config_.result_grace_period))
      return failure(massage_motion::ExecutionError::kInvalidRequest,"derived native execution window overflows");
    goal.timeout=std::max(goal.timeout,physical_time+config_.result_grace_period);
  }
  if(goal.timeout>std::chrono::duration<double>(std::chrono::steady_clock::time_point::max()-std::chrono::steady_clock::now()).count())
    return failure(massage_motion::ExecutionError::kInvalidRequest,"native execution window exceeds monotonic-clock representation");
  RCLCPP_INFO(
    logger_,
    "NATIVE CARTESIAN GATE: PASS: request=%s, type=%s, start_error=%.9f rad, programmed_speed=%.3f mm/s, rapid_rate=%.3f, nominal_effective_speed=%.3f mm/s, timeout=%.3f s",
    request.request_id.c_str(),
    request.motion_type == massage_motion::MotionType::kLin ? "LIN" : "CIRC",
    maximum_start_error, goal.speed, rapid->rapid_rate,
    goal.speed * rapid->rapid_rate, goal.timeout);

  if (!NativeActionLifecycle<Action>::wait_ready(operation, config_.action_server_timeout,
      [this] {return client_->action_server_is_ready();}))
  {
    if (operation->cancellation->canceled()) return NativeActionLifecycle<Action>::canceled_result();
    return failure(massage_motion::ExecutionError::kBackendUnavailable,
      "native motion Action server unavailable");
  }
  // Re-read the current snapshot after discovery/rapid-rate waits. A new reply
  // cannot extend the source lifetime of the joint evidence used to dispatch.
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if(!joint_feedback_fresh(latest_state_,state_received_at_,node_->now().nanoseconds(),config_.joint_state_timeout))
      return failure(massage_motion::ExecutionError::kRejected,"joint evidence stale at motion dispatch");
    const double live_error=start_error(request.robot_trajectory,latest_state_);
    if(!std::isfinite(live_error) || live_error>config_.maximum_start_error)
      return failure(massage_motion::ExecutionError::kRejected,"motion dispatch start state changed");
  }
  status_.store(massage_motion::ExecutionStatus::kExecuting);
  auto result = NativeActionLifecycle<Action>::run(
    operation, client_, goal, config_.action_server_timeout, config_.result_grace_period);
  if (performance_limited) {
    result.limiting_reasons.push_back("CONTROLLER_EFFECTIVE_LIMIT: rapid="+std::to_string(rapid->rapid_rate)+
      ", requested_speed_mm_s="+std::to_string(requested_effective_speed)+
      ", effective_speed_mm_s="+std::to_string(goal.speed*rapid->rapid_rate)+
      ", effective_acceleration_mm_s2="+std::to_string(goal.acceleration*rapid->rapid_rate)+
      (config_.require_actual_approach_limit ? ", actual_approach_limit_mm_s="+std::to_string(rapid->approach_linear_speed_limit_mm_s):""));
    result.message += "; performance_limited=true requested_speed_mm_s=" +
      std::to_string(requested_effective_speed) + " commanded_effective_speed_mm_s=" +
      std::to_string(goal.speed * rapid->rapid_rate) + " commanded_effective_acceleration_mm_s2=" +
      std::to_string(goal.acceleration * rapid->rapid_rate) + "; longer_time_required";
    RCLCPP_WARN(node_->get_logger(), "%s", result.message.c_str());
  }
  status_.store(result.status);
  return result;
}

massage_motion::CancelRequestResult JakaNativeCartesianExecutor::request_cancel()
{
  return lifecycle_.request_cancel();
}

bool JakaNativeCartesianExecutor::cancel()
{
  return lifecycle_.cancel();
}

massage_motion::ExecutionStatus JakaNativeCartesianExecutor::status() const
{
  return status_.load();
}

}  // namespace massage_jaka
