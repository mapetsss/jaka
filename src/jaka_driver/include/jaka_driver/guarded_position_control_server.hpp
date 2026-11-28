#ifndef JAKA_DRIVER__GUARDED_POSITION_CONTROL_SERVER_HPP_
#define JAKA_DRIVER__GUARDED_POSITION_CONTROL_SERVER_HPP_
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/driver_read_identity.hpp"
#include "jaka_driver/guarded_position_session.hpp"
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <mutex>
#include <unordered_map>
namespace jaka_driver
{
class GuardedPositionControlServer
{
public:
  using Service = massage_msgs::srv::GuardedPositionControl;
  GuardedPositionControlServer(const rclcpp::Node::SharedPtr &, JAKAZuRobot &, std::atomic<bool> &,
                               std::atomic<ControlOwner> &, std::mutex &,
                               std::shared_ptr<DriverReadIdentity> read_identity = nullptr);
  ~GuardedPositionControlServer();
  // These methods require the driver's session mutex, exactly like NativeForceSession.
  GuardedPositionSession::Result begin_motion_locked(const std::string &, uint8_t,
                                                     const std::string &,
                                                     const std::array<double, 6> &, double, double,
                                                     double, double, double);
  GuardedPositionSession::Result check_motion_locked(const std::string &, uint8_t);
  GuardedPositionSession::Result end_motion_locked(const std::string &);
  void invalidate_locked(const std::string &m)
  {
    session_.invalidate(m);
  }
  bool intentional_stop_locked() const
  {
    return session_.intentional_stop();
  }
  int request_stop();

private:
  void read_observation_locked(int64_t);
  void callback(std::shared_ptr<Service::Request>, std::shared_ptr<Service::Response>);
  void monitor();
  JAKAZuRobot &robot_;
  std::atomic<bool> &logged_;
  std::mutex &mutex_;
  GuardedPositionSession session_;
  rclcpp::Node::SharedPtr node_;
  bool enabled_{false};
  rclcpp::CallbackGroup::SharedPtr command_group_, monitor_group_;
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<int64_t> healthy_status_codes_;
  std::shared_ptr<DriverReadIdentity> read_identity_;
  massage_msgs::msg::FeedbackReadBatch read_batch_;
  std::array<double, 6> last_world_wrench_{};
  std::array<double, 3> last_tcp_mm_{};
  int64_t last_sample_ns_{0};
  std::unordered_map<std::string, Service::Response> receipts_;
};
} // namespace jaka_driver
#endif
