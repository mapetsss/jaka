#ifndef MASSAGE_TASK__REAL_FLOW_FEEDBACK_HPP_
#define MASSAGE_TASK__REAL_FLOW_FEEDBACK_HPP_
#include <future>
#include <sstream>
#include <thread>
#include "massage_motion/execution_callback_executor.hpp"
#include "massage_msgs/robot_state_evidence.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_task/motion_flow.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
namespace massage_task::real
{
// 只读现有驱动的 STATE 和安全反馈；不建立 SDK 会话，不发送力控命令。
class RealFlowFeedback
{
public:
  RealFlowFeedback(rclcpp::Node::SharedPtr node, double maximum_age_s, bool free_space_confirmed, bool cabinet_proxy = false)
  : node_(std::move(node)), maximum_age_s_(maximum_age_s),
    free_space_confirmed_(free_space_confirmed), cabinet_proxy_(cabinet_proxy)
  {
    callbacks_ = std::make_unique<massage_motion::ExecutionCallbackExecutor>(node_);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callbacks_->group();
    subscription_ = node_->create_subscription<massage_msgs::msg::RobotMsg>(
        "/jaka_driver/robot_states", rclcpp::QoS(10),
        [this](const massage_msgs::msg::RobotMsg::SharedPtr value) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (observing_)
          {
            identity_faulted_ |= massage_msgs::robot_identity(*value) != safety_identity_ ||
                                 value->feedback_sequence < safety_sequence_;
            faulted_ |= identity_faulted_ || massage_msgs::robot_safety_fault(*value) ||
                        value->power_state != 1 || value->servo_state != 1;
          }
          latest_ = *value;
          safety_sequence_ = value->feedback_sequence;
        }, options);
    client_ = node_->create_client<massage_msgs::srv::NativeForceControl>(
        "/jaka_driver/native_force_control", rmw_qos_profile_services_default, callbacks_->group());
  }

  ~RealFlowFeedback()
  {
    callbacks_.reset();
  }

  FlowObservation observe()
  {
    return read(false, 0);
  }

  // Shutdown-only read. The execution fault latch is neither consulted nor cleared.
  FlowResult confirm_stop(int64_t requested_after_ns)
  {
    return confirm_idle(requested_after_ns, true);
  }

  FlowResult confirm_completion(int64_t completed_after_ns)
  {
    return confirm_idle(completed_after_ns, false);
  }

private:
  FlowResult confirm_idle(int64_t after_ns, bool require_stop_receipt)
  {
    FlowResult result;
    const auto actual = read(true, after_ns, require_stop_receipt);
    result.success = actual.valid && actual.idle && actual.mode_valid && actual.force_disabled &&
                     !actual.recovery_required && actual.powered && actual.enabled &&
                     actual.motion_allowed;
    result.error = result.success ? FlowError::kNone : FlowError::kPrecondition;
    result.message = result.success ? "fresh stop, mode exit and driver ownership release confirmed" :
        (require_stop_receipt ? "waiting for post-cancel stop_move receipt and fresh " :
                                "waiting for post-result fresh ") +
        std::string("same-source idle/mode evidence and release of all driver recovery responsibility");
    result.actual = actual;
    if (!result.success && !actual.diagnostic.empty())
      result.message += "; " + actual.diagnostic;
    return result;
  }

  FlowObservation read(bool stopping, int64_t requested_after_ns, bool require_stop_receipt = false)
  {
    std::lock_guard<std::mutex> read_lock(read_mutex_);
    FlowObservation result;
    if (!free_space_confirmed_)
    {
      result.diagnostic = "OBSERVATION_DISABLED";
      return result;
    }
    const auto started = std::chrono::steady_clock::now();
    const auto read_after_ns = massage_msgs::host_clock::monotonic_ns();
    const auto deadline = started + std::chrono::duration<double>(maximum_age_s_);
    using Service = massage_msgs::srv::NativeForceControl;
    std::shared_ptr<Service::Response> response;
    while (std::chrono::steady_clock::now() < deadline)
    {
      if (!client_->service_is_ready())
      {
        result.diagnostic = "STATE_SERVICE_UNAVAILABLE: discovery is not feedback readiness";
        return result;
      }
      auto request = std::make_shared<Service::Request>();
      request->command = Service::Request::STATE;
      auto pending = client_->async_send_request(request);
      if (pending.wait_until(deadline) != std::future_status::ready)
      {
        client_->remove_pending_request(pending);
        result.diagnostic = "STATE_RESPONSE_TIMEOUT: no response within maximum_feedback_age_s=" +
                            std::to_string(maximum_age_s_);
        return result;
      }
      response = pending.get();
      if (response->read_batch.batch_id > last_batch_ &&
          response->read_batch.start_monotonic_ns > read_after_ns)
        break;
      // 驱动允许复用 <=50ms 的同一批STATE；即使本reader未见过，
      // 也可能是backend刚用的阶段样本，不能作为调用后的独立确认。
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (!response)
    {
      result.diagnostic = "STATE_RESPONSE_MISSING";
      return result;
    }
    const auto &batch = response->read_batch;
    const auto now_ns = massage_msgs::host_clock::monotonic_ns();
    const auto limit_ns = massage_msgs::FeedbackTimingPolicy::nanoseconds(maximum_age_s_);
    massage_msgs::msg::RobotMsg safety;
    massage_msgs::RobotSourceCheck safety_check;
    std::string safety_identity;
    bool faulted = false;
    bool identity_faulted = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      safety = latest_;
      safety_check = massage_msgs::check_robot_source(safety, now_ns, limit_ns);
      safety_identity = massage_msgs::robot_identity(safety);
      if (!observing_ && safety_check)
      {
        safety_identity_ = safety_identity;
        observing_ = true;
      }
      faulted = faulted_;
      identity_faulted = identity_faulted_;
    }
    const std::string batch_source = batch.host_id + "/" + batch.boot_id + "/" +
                                     batch.reader_instance_id;
    const bool source_changed = !batch_source_.empty() && batch_source_ != batch_source;
    // Preserve the rejection evidence before advancing local batch watermarks.
    // These describe observed software/SDK fields, not a physical root cause.
    std::ostringstream detail;
    detail << "STATE success=" << response->success << " error_code=" << response->error_code
           << " message=" << response->message << "; batch=" << batch.batch_id
           << " valid=" << batch.valid << " joints_valid=" << batch.joints_valid;
    if (batch.batch_id <= last_batch_ || batch.start_monotonic_ns <= read_after_ns ||
        batch.start_monotonic_ns <= last_read_ns_)
      detail << "; STATE_BATCH_NOT_ADVANCED last_batch=" << last_batch_
             << " read_after_ns=" << read_after_ns << " last_read_ns=" << last_read_ns_;
    if (batch.start_monotonic_ns <= 0 || batch.end_monotonic_ns < batch.start_monotonic_ns ||
        batch.end_monotonic_ns > now_ns ||
        !massage_msgs::FeedbackTimingPolicy::accepts(now_ns - batch.start_monotonic_ns, limit_ns))
      detail << "; STATE_BATCH_TIME_INVALID_OR_STALE start_ns=" << batch.start_monotonic_ns
             << " end_ns=" << batch.end_monotonic_ns << " now_ns=" << now_ns
             << " maximum_age_ns=" << limit_ns;
    if (source_changed || identity_faulted ||
        batch.host_id != massage_msgs::host_clock::host_id() ||
        batch.boot_id != massage_msgs::host_clock::boot_id() ||
        batch.reader_instance_id.empty() || batch.feedback_source != (cabinet_proxy_ ? "cabinet_sdk_proxy" : "state_sdk"))
      detail << "; FEEDBACK_IDENTITY_INVALID_OR_CHANGED batch_source=" << batch_source
             << " expected_batch_source=" << batch_source_
             << " feedback_source=" << batch.feedback_source
             << " identity_faulted=" << identity_faulted;
    if (!safety_check)
      detail << "; ROBOT_FEEDBACK_"
             << (safety.feedback_sequence == 0 ? "MISSING" : safety_check.reason);
    detail << "; safety_source=" << safety_identity
           << " expected_safety_source=" << safety_identity_
           << " safety_sequence=" << safety.feedback_sequence
           << " execution_fault_latched=" << faulted
           << "; tool_valid=" << batch.tool_valid << " tool_id=" << batch.tool_id
           << " user_frame_id=" << batch.user_frame_id
           << " force_frame=" << batch.force_frame << " torque_reference=" << batch.torque_reference
           << "; batch_mode_valid=" << batch.mode_valid
           << " response_mode_valid=" << response->mode_valid
           << " batch_force_enabled=" << batch.force_enabled
           << " response_force_enabled=" << response->force_control_enabled
           << "; recovery_required=" << response->recovery_required
           << " faulted=" << response->faulted
           << " release_active=" << response->release_active
           << " session_id=" << response->session_id << " batch_session_id=" << batch.session_id
           << " control_released=" << response->control_released;
    for (std::size_t i = 0U; i < batch.signal_error_codes.size(); ++i)
      if (batch.signal_error_codes[i] != 0)
        detail << "; SDK_READ_ERROR signal="
               << (i < batch.signal_names.size() ? batch.signal_names[i] : "unknown")
               << " code=" << batch.signal_error_codes[i];
    result.diagnostic = detail.str();
    result.valid = response->success && batch.valid && batch.joints_valid && !identity_faulted &&
        (stopping || !faulted) &&
        !source_changed && batch.feedback_source == (cabinet_proxy_ ? "cabinet_sdk_proxy" : "state_sdk") &&
        batch.host_id == massage_msgs::host_clock::host_id() &&
        batch.boot_id == massage_msgs::host_clock::boot_id() && !batch.reader_instance_id.empty() &&
        batch.batch_id > last_batch_ && batch.start_monotonic_ns > last_read_ns_ &&
        batch.start_monotonic_ns > read_after_ns &&
        batch.end_monotonic_ns >= batch.start_monotonic_ns && batch.end_monotonic_ns <= now_ns &&
        massage_msgs::FeedbackTimingPolicy::accepts(now_ns - batch.start_monotonic_ns, limit_ns) &&
        safety_check && safety_identity == safety_identity_;
    if (stopping)
    {
      const auto boundary_ns = require_stop_receipt ? response->stop_move_response_monotonic_ns :
                                                    requested_after_ns;
      result.valid = result.valid && requested_after_ns > 0 &&
                     (!require_stop_receipt || boundary_ns > requested_after_ns) &&
                     batch.start_monotonic_ns > boundary_ns &&
                     safety.read_start_monotonic_ns > boundary_ns && batch.robot_state_valid &&
                     batch.robot_idle && response->control_released;
    }
    if (batch_source_.empty() && result.valid)
      batch_source_ = batch_source;
    if (batch.batch_id > last_batch_)
      last_batch_ = batch.batch_id;
    if (batch.start_monotonic_ns > last_read_ns_)
      last_read_ns_ = batch.start_monotonic_ns;
    result.powered = safety.power_state == 1;
    result.enabled = safety.servo_state == 1;
    result.motion_allowed = !massage_msgs::robot_safety_fault(safety) &&
        (!cabinet_proxy_ || (batch.robot_state_valid && batch.robot_motion_allowed));
    result.idle = safety.motion_state == 0 && !response->motion_active && !response->stopping;
    result.mode_valid = batch.mode_valid && response->mode_valid;
    result.force_disabled = !batch.force_enabled && !response->force_control_enabled;
    result.recovery_required = response->recovery_required || response->faulted ||
                               response->release_active || !response->session_id.empty() ||
                               !batch.session_id.empty();
    result.source = batch_source + "/" + safety_identity;
    result.sequence = batch.batch_id;
    result.sampled_at = std::chrono::steady_clock::time_point(
        std::chrono::nanoseconds(batch.start_monotonic_ns));
    result.state.is_diff = false;
    for (std::size_t joint = 0U; joint < 6U; ++joint)
    {
      result.state.joint_state.name.push_back("joint_" + std::to_string(joint + 1U));
      result.state.joint_state.position.push_back(batch.joint_position_rad[joint]);
    }
    geometry_msgs::msg::PoseStamped tcp;
    tcp.header.frame_id = "world";
    tcp.pose.position.x = batch.tcp_raw_mm_rad[0] * 0.001;
    tcp.pose.position.y = batch.tcp_raw_mm_rad[1] * 0.001;
    tcp.pose.position.z = batch.tcp_raw_mm_rad[2] * 0.001;
    tf2::Quaternion orientation;
    orientation.setRPY(batch.tcp_raw_mm_rad[3], batch.tcp_raw_mm_rad[4], batch.tcp_raw_mm_rad[5]);
    tcp.pose.orientation.x = orientation.x();
    tcp.pose.orientation.y = orientation.y();
    tcp.pose.orientation.z = orientation.z();
    tcp.pose.orientation.w = orientation.w();
    result.tcp = tcp;
    result.tool_valid = batch.tool_valid;
    result.tool_id = batch.tool_id;
    result.user_frame_id = batch.user_frame_id;
    result.force_frame=batch.force_frame;result.torque_reference=batch.torque_reference;
    result.tool_tcp_mm_rad = batch.tool_tcp_mm_rad;
    return result;
  }

private:
  rclcpp::Node::SharedPtr node_;
  double maximum_age_s_;
  bool free_space_confirmed_;
  bool cabinet_proxy_{false};
  std::mutex mutex_;
  std::mutex read_mutex_;
  massage_msgs::msg::RobotMsg latest_;
  bool observing_{false};
  bool faulted_{false};
  bool identity_faulted_{false};
  std::string safety_identity_;
  std::uint64_t safety_sequence_{0U};
  std::string batch_source_;
  std::uint64_t last_batch_{0U};
  int64_t last_read_ns_{0};
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> callbacks_;
  rclcpp::Subscription<massage_msgs::msg::RobotMsg>::SharedPtr subscription_;
  rclcpp::Client<massage_msgs::srv::NativeForceControl>::SharedPtr client_;
};

}
#endif
