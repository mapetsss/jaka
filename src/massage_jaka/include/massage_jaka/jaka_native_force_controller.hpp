#ifndef MASSAGE_JAKA__JAKA_NATIVE_FORCE_CONTROLLER_HPP_
#define MASSAGE_JAKA__JAKA_NATIVE_FORCE_CONTROLLER_HPP_
#include <mutex>
#include "massage_msgs/feedback_timing_policy.hpp"
#include <condition_variable>
#include "massage_jaka/feedback_source_registry.hpp"
#include <optional>
#include <thread>
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_motion/compliance_controller.hpp"
#include "massage_motion/compliance_operation_evidence.hpp"
#include "massage_motion/wrench_subscriber.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace massage_jaka
{
struct JakaNativeForceConfig
{
  std::string service{"/jaka_driver/native_force_control"};
  std::string wrench_topic{"/massage/ft_sensor/wrench_world"};
  std::string wrench_frame{"massage_tool_tip_world_aligned"};
  std::string joint_topic{"/joint_states"};
  // The task entry uses world-aligned feedback and one world translation axis.
  std::array<double, 6> damping{};
  std::array<double, 6> rebound{};
  double compliance_speed_mm_s{0};
  double approach_speed_mm_s{0};
  double angular_speed_rad_s{0};
  double service_timeout{3};
  double feedback_timeout{massage_msgs::FeedbackTimingPolicy::control_seconds};
  double state_response_timeout{massage_msgs::FeedbackTimingPolicy::state_response_wait_seconds};  // Pending response only; never refreshes a read batch.
  std::shared_ptr<FeedbackSourceRegistry> sources;
};

class JakaNativeForceController final : public massage_motion::IComplianceController
{
public:
  using Service = massage_msgs::srv::NativeForceControl;
  JakaNativeForceController(rclcpp::Node::SharedPtr node, JakaNativeForceConfig config);
  ~JakaNativeForceController() override;
  massage_motion::ComplianceCapabilities capabilities() const override {return {false, true};}
  massage_motion::ComplianceOperationResult configure(
    const massage_motion::ComplianceRequest & request);
  massage_motion::ComplianceOperationResult start(const massage_motion::ComplianceRequest & request) override;
  // Explicit bounded commissioning; ordinary start/configure retain their evidence gate.
  massage_motion::ComplianceOperationResult commission(const massage_motion::ComplianceRequest & request);
  massage_motion::ComplianceOperationResult stop() override;
  massage_motion::ComplianceOperationResult begin_release() override;
  massage_motion::ComplianceOperationResult complete_release() override;
  std::string force_session_id() const override {return session_id();}
  bool update_reference(const massage_motion::ComplianceReference &) override {return false;}
  massage_motion::ComplianceOperationResult update_reference_with_result(
    const massage_motion::ComplianceReference &) override;
  massage_motion::ComplianceFeedback feedback() const override;
  void wait_for_feedback(int64_t after_read_ns,double maximum_wait_s) const override;
  bool reset() override;
  massage_motion::ComplianceOperationResult reset_with_result() override;
  massage_motion::ComplianceStatus status() const override;
  std::string session_id() const;
private:
  massage_motion::ComplianceOperationResult start_operation(
    const massage_motion::ComplianceRequest & request, uint8_t command);
  void refresh_mode();
  massage_motion::ComplianceOperationResult release_command(uint8_t command);
  // Caller holds mutex_: acceptance and generation checks form one operation.
  void adopt_mode_locked(const Service::Response::SharedPtr & response);
  // Only an independent STATE callback may reconcile a submitted UNKNOWN COMPLETE.
  bool reconcile_completion_locked(const Service::Response::SharedPtr & response,
    std::uint64_t read_generation, const std::string & requested_session);
  struct ServiceCallResult
  {
    Service::Response::SharedPtr response;
    massage_motion::CommandDelivery delivery{massage_motion::CommandDelivery::kUnknown};
    std::string reason;
    int64_t submitted_monotonic_ns{0};
    explicit operator bool() const { return bool(response); }
    Service::Response *operator->() const { return response.get(); }
    massage_motion::ComplianceOperationEvidence evidence(const char *operation, bool success,
                                                         bool recovery_required) const;
  };
  ServiceCallResult call_mode(const Service::Request & request,const std::shared_ptr<massage_motion::ExecutionCancellation> &cancellation = {});
  ServiceCallResult call(const Service::Request & request,const std::shared_ptr<massage_motion::ExecutionCancellation> &cancellation = {}) const;
  // Caller holds mutex_: one value freezes local state, evidence and feedback together.
  massage_motion::ComplianceOperationResult freeze_operation_locked(
    massage_motion::ComplianceResult result,
    massage_motion::ComplianceOperationEvidence evidence,
    const massage_motion::CommandIdentity & identity);
  // Raw cached reply only: no external query/lock/clock; freshness stays unavailable.
  massage_motion::ComplianceFeedback snapshot_from_cached_mode_locked() const;
  JakaNativeForceConfig config_;
  rclcpp::Clock::SharedPtr ros_clock_;
  int64_t mode_receive_monotonic_ns_{0};
  rclcpp::Client<Service>::SharedPtr client_;
  rclcpp::Client<Service>::SharedPtr state_client_;
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> service_callbacks_,feedback_callbacks_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  bool source_fault_{false};
  rclcpp::TimerBase::SharedPtr mode_timer_;
  struct PendingModeRead
  {
    rclcpp::Client<Service>::SharedFutureAndRequestId future;
    std::chrono::steady_clock::time_point sent_at;
    std::string session_id;
    std::uint64_t generation;
  };
  std::optional<PendingModeRead> pending_state_;
  std::uint64_t generation_{0};
  struct PendingCompletion
  {
    massage_motion::CommandIdentity original_command;
    std::uint64_t generation{0};
    int64_t submitted_monotonic_ns{0};
    massage_msgs::msg::FeedbackReadBatch before;
  };
  std::optional<PendingCompletion> pending_completion_;
  bool mode_command_pending_{false};
  std::mutex mode_command_mutex_;
  Service::Response::SharedPtr mode_response_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr tcp_;
  std::array<double,3> tcp_position_{{NAN,NAN,NAN}};
  std::chrono::steady_clock::time_point tcp_time_{};
  std::shared_ptr<massage_motion::WrenchSubscriber> wrench_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  mutable std::mutex mutex_;
  mutable std::condition_variable feedback_changed_;
  sensor_msgs::msg::JointState latest_joints_;
  sensor_msgs::msg::JointState initial_joints_;
  massage_motion::ComplianceRequest request_;
  std::chrono::steady_clock::time_point joints_time_{};
  std::string session_id_;
  massage_motion::ComplianceStatus status_{massage_motion::ComplianceStatus::kIdle};
};
}
#endif
