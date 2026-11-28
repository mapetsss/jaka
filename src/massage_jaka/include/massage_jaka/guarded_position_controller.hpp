#ifndef MASSAGE_JAKA__GUARDED_POSITION_CONTROLLER_HPP_
#define MASSAGE_JAKA__GUARDED_POSITION_CONTROLLER_HPP_
#include "massage_motion/execution_callback_executor.hpp"
#include "massage_motion/guarded_position_controller.hpp"
#include "massage_msgs/srv/guarded_position_control.hpp"
#include <chrono>
#include <mutex>
namespace massage_jaka
{
class JakaGuardedPositionController final : public massage_motion::IGuardedPositionController
{
public:
  using Service = massage_msgs::srv::GuardedPositionControl;
  explicit JakaGuardedPositionController(
      rclcpp::Node::SharedPtr node,
      std::string service_name = "/jaka_driver/guarded_position_control",
      std::chrono::milliseconds service_timeout = std::chrono::milliseconds(2000));
  massage_motion::GuardedPositionOperation
  start(const massage_motion::GuardedPositionRequest &) override;
  massage_motion::GuardedPositionState state() const override;
  massage_motion::GuardedPositionOperation stop() override;
  massage_motion::GuardedPositionOperation complete() override;
  massage_motion::GuardedPositionOperation
  register_upper(const massage_motion::ComplianceFeedback &) override;
  massage_motion::GuardedPositionOperation
  register_lower(const massage_motion::ComplianceFeedback &) override;
  std::string guard_id() const override;
  void set_motion_purpose(massage_motion::GuardedPositionPurpose) override;
  std::pair<std::string, uint8_t> motion_identity() const override;

private:
  struct Reply
  {
    Service::Response::SharedPtr value;
    massage_motion::CommandDelivery delivery;
    std::string reason;
  };
  Reply call(Service::Request &) const;
  massage_motion::GuardedPositionState decode(const Reply &) const;
  massage_motion::GuardedPositionOperation
  command(uint8_t, const massage_motion::ComplianceFeedback *witness = nullptr);
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> callbacks_;
  rclcpp::Client<Service>::SharedPtr client_;
  std::chrono::milliseconds timeout_;
  mutable std::mutex mutex_;
  mutable std::string id_, reader_, host_, boot_;
  mutable int64_t pending_complete_ns_{0};
  mutable double feedback_timeout_s_{2.0};
  uint8_t purpose_{0};
};
} // namespace massage_jaka
#endif
