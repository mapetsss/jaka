#ifndef JAKA_DRIVER__NATIVE_FORCE_CONTROL_SERVER_HPP_
#define JAKA_DRIVER__NATIVE_FORCE_CONTROL_SERVER_HPP_
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <cstdint>
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/native_force_session.hpp"
#include "jaka_driver/driver_read_identity.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_msgs/srv/native_force_damping.hpp"
#include "massage_msgs/srv/native_force_damping_update.hpp"
#include "rclcpp/rclcpp.hpp"

namespace jaka_driver
{
class NativeForceControlServer
{
public:
  using Service = massage_msgs::srv::NativeForceControl;
  NativeForceControlServer(const rclcpp::Node::SharedPtr & node,
    JAKAZuRobot & robot, std::atomic<bool> & logged,
    std::atomic<ControlOwner> & owner, std::mutex & mutex,
    std::shared_ptr<DriverReadIdentity> read_identity = nullptr);
  ~NativeForceControlServer();
  std::shared_ptr<NativeForceSession> session() const {return session_;}
  int request_stop();
  // Called around the public stop service; never establishes physical stopping.
  void record_stop_move_response(bool success);
  // Caller holds the one SDK session mutex. Fresh canonical read, no mode write.
  Service::Response position_observation_locked();
private:
  void callback(const std::shared_ptr<Service::Request> request,
    std::shared_ptr<Service::Response> response);
  void monitor();
  void read_observation_locked(int64_t lock_wait_ns);
  bool check_force_guard_locked(double maximum_sample_s,
    std::chrono::steady_clock::time_point entered);
  void damping_callback(
    const std::shared_ptr<massage_msgs::srv::NativeForceDampingUpdate::Request> request,
    std::shared_ptr<massage_msgs::srv::NativeForceDampingUpdate::Response> response);
  int configure(const NativeForceConfig & config);
  int read_config(NativeForceConfig & config);
  int read_stopped(bool & stopped);
  int save_configuration();
  int restore_configuration();
  JAKAZuRobot & robot_;
  std::atomic<bool> & logged_;
  std::atomic<ControlOwner> & owner_;
  std::mutex & mutex_;
  int64_t stop_move_response_ns_{0};  // Protected by mutex_.
  std::shared_ptr<NativeForceSession> session_;
  rclcpp::CallbackGroup::SharedPtr command_group_,monitor_group_;
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<massage_msgs::srv::NativeForceDamping>::SharedPtr damping_service_;
  std::vector<int64_t> healthy_status_codes_;
  bool damping_probe_enabled_{false};
  bool online_damping_enabled_{false};
  double damping_request_max_age_s_{0.2}, damping_operation_timeout_s_{0.2};
  rclcpp::CallbackGroup::SharedPtr damping_group_;
  rclcpp::Service<massage_msgs::srv::NativeForceDampingUpdate>::SharedPtr online_damping_service_;
  Service::Request settings_;
  Service::Request saved_settings_;
  NativeForceConfig saved_config_;
  bool restore_needed_{false};
  CartesianPose origin_{};
  bool commissioning_{false};
  std::array<double,6> commissioning_initial_joints_{};
  std::chrono::steady_clock::time_point started_{};
  std::string monitor_fault_;
  CartesianPose strict_tool_{};
  std::array<double, 3> last_tcp_mm_{};
  std::array<double, 6> last_world_wrench_{};
  int64_t last_sample_ns_{0};
  massage_msgs::msg::FeedbackReadBatch read_batch_;
  std::shared_ptr<DriverReadIdentity> read_identity_;
  bool idle_state_cached_{false};
  int strict_torque_reference_{-1};
};
}
#endif
