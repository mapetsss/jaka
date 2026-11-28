#ifndef JAKA_DRIVER__DRIVER_CONTEXT_HPP_
#define JAKA_DRIVER__DRIVER_CONTEXT_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/control_ownership.hpp"
#include "jaka_driver/driver_read_identity.hpp"
#include "jaka_driver/feedback_dispatcher.hpp"
#include "massage_msgs/srv/move.hpp"
#include "massage_msgs/srv/servo_move_enable.hpp"
#include "massage_msgs/srv/servo_move.hpp"
#include "massage_msgs/srv/set_user_frame.hpp"
#include "massage_msgs/srv/set_tcp_frame.hpp"
#include "massage_msgs/srv/set_payload.hpp"
#include "massage_msgs/srv/set_tool_id.hpp"
#include "massage_msgs/srv/set_collision.hpp"
#include "massage_msgs/srv/set_io.hpp"
#include "massage_msgs/srv/get_io.hpp"
#include "massage_msgs/srv/get_fk.hpp"
#include "massage_msgs/srv/get_ik.hpp"
#include "massage_msgs/srv/get_rapid_rate.hpp"
#include "massage_msgs/srv/set_rapid_rate.hpp"
#include "massage_msgs/srv/set_approach_speed_limit.hpp"
#include "massage_msgs/srv/set_admittance_config.hpp"
#include "massage_msgs/srv/get_admittance_state.hpp"
#include "massage_msgs/srv/set_force_control_frame.hpp"
#include "massage_msgs/srv/set_torque_sensor_soft_limit.hpp"
#include "massage_msgs/srv/set_tool_drive_config.hpp"
#include "massage_msgs/srv/set_tool_drive_frame.hpp"
#include "massage_msgs/srv/set_tool_drive_tuning.hpp"
#include "massage_msgs/srv/get_tool_drive_state.hpp"

namespace jaka_driver
{
class LifecyclePreparationServer;
class FollowJointTrajectoryServer;
class NativeJointMoveServer;
class NativeCartesianMoveServer;
class ForceDescentServer;
class NativeForceControlServer;
class GuardedPositionControlServer;
class JakaComplianceDevice;
class ComplianceOperations;
class ComplianceServer;

// One startup assembly owns the existing SDK/session and every callback user.
// Server-specific state machines remain in their original server/session types.
class DriverContext final
{
public:
  explicit DriverContext(std::string configured_robot_ip);
  ~DriverContext();
  DriverContext(const DriverContext &) = delete;
  DriverContext & operator=(const DriverContext &) = delete;
  DriverContext(DriverContext &&) = delete;
  DriverContext & operator=(DriverContext &&) = delete;

  // Dependency roots precede users, and therefore outlive them on destruction.
  rclcpp::Node::SharedPtr node;
  JAKAZuRobot robot;
  std::string robot_ip;
  std::atomic<bool> sdk_logged_in{false};
  std::atomic<ControlOwner> control_owner{ControlOwner::kIdle};
  std::mutex session_mutex;
  std::shared_ptr<DriverReadIdentity> canonical_read_identity{std::make_shared<DriverReadIdentity>()};
  std::atomic<bool> manual_admittance_commanded{false};
  bool legacy_stop_required{false};  // Protected by session_mutex.
  bool tool_stop_required{false};    // Protected by session_mutex.
  std::atomic<int> jog_index_last{-1};
  std::atomic<int> jog_count{0};
  std::atomic<int> jog_count_temp{0};
  std::string ft_frame_id{"Link_06"};
  int ft_data_type{3};
  std::vector<int64_t> ft_healthy_status_codes;
  bool native_world_wrench_confirmed{false};

  rclcpp::CallbackGroup::SharedPtr sdk_callback_group;
  rclcpp::CallbackGroup::SharedPtr interrupt_callback_group;
  rclcpp::CallbackGroup::SharedPtr force_sensor_callback_group;
  std::vector<rclcpp::ServiceBase::SharedPtr> service_handles;
  rclcpp::TimerBase::SharedPtr stop_jog_timer;
  std::unique_ptr<JakaComplianceDevice> compliance_device;
  std::unique_ptr<ComplianceOperations> compliance_operations;
  std::shared_ptr<ComplianceServer> compliance_server;
  std::shared_ptr<LifecyclePreparationServer> lifecycle_server;
  std::weak_ptr<LifecyclePreparationServer> lifecycle_preparation;
  std::shared_ptr<FollowJointTrajectoryServer> trajectory_action_server;
  std::weak_ptr<FollowJointTrajectoryServer> trajectory_server;
  std::shared_ptr<NativeJointMoveServer> native_joint_action_server;
  std::weak_ptr<NativeJointMoveServer> native_joint_move_server;
  std::shared_ptr<NativeForceControlServer> native_force_server;
  std::weak_ptr<NativeForceControlServer> native_force_control_server;
  std::shared_ptr<GuardedPositionControlServer> guarded_position_server;
  std::shared_ptr<ForceDescentServer> force_descent_server;
  std::shared_ptr<NativeCartesianMoveServer> native_cartesian_action_server;
  std::weak_ptr<NativeCartesianMoveServer> native_cartesian_move_server;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr tool_position_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_position_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub;
  rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr robot_state_pub;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr world_wrench_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controller_diagnostic_pub;

  std::atomic<bool> feedback_stopping{false};
  std::unique_ptr<FeedbackDispatcher> feedback_dispatcher;
  FeedbackDispatcher * feedback_dispatcher_view{nullptr};  // Same owned instance.
  std::thread feedback_thread;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  bool executor_node_added{false};

  // Remove owned executor node first; join sampler and three dispatcher lanes
  // before releasing servers/services. Never hold session_mutex while joining,
  // retry SDK operations, log out, or manufacture Idle/stopped evidence.
  void shutdown();
  void sample_feedback(FeedbackDispatcher & dispatcher);
  std::string sdk_error_text(int code) const;

private:
  class ScopedLegacyControl;
  bool claim_legacy_control();
  friend void register_lifecycle_services(rclcpp::Node &, DriverContext &);
  friend void register_configuration_services(rclcpp::Node &, DriverContext &);
  void set_torque_sensor_soft_limit_callback(
      const std::shared_ptr<massage_msgs::srv::SetTorqueSensorSoftLimit::Request> request,
      std::shared_ptr<massage_msgs::srv::SetTorqueSensorSoftLimit::Response> response);
  void set_admittance_config_callback(
      const std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Request> request,
      std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Response> response);
  void set_force_control_frame_callback(
      const std::shared_ptr<massage_msgs::srv::SetForceControlFrame::Request> request,
      std::shared_ptr<massage_msgs::srv::SetForceControlFrame::Response> response);
  void get_admittance_state_callback(
      const std::shared_ptr<massage_msgs::srv::GetAdmittanceState::Request>,
      std::shared_ptr<massage_msgs::srv::GetAdmittanceState::Response> response);
  void enable_admittance_callback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void set_tool_drive_config_callback(
      const std::shared_ptr<massage_msgs::srv::SetToolDriveConfig::Request> request,
      std::shared_ptr<massage_msgs::srv::SetToolDriveConfig::Response> response);
  void set_tool_drive_frame_callback(
      const std::shared_ptr<massage_msgs::srv::SetToolDriveFrame::Request> request,
      std::shared_ptr<massage_msgs::srv::SetToolDriveFrame::Response> response);
  void set_tool_drive_tuning_callback(
      const std::shared_ptr<massage_msgs::srv::SetToolDriveTuning::Request> request,
      std::shared_ptr<massage_msgs::srv::SetToolDriveTuning::Response> response);
  void get_tool_drive_state_callback(
      const std::shared_ptr<massage_msgs::srv::GetToolDriveState::Request>,
      std::shared_ptr<massage_msgs::srv::GetToolDriveState::Response> response);
  void enable_tool_drive_callback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void set_tool_id_callback(
      const std::shared_ptr<massage_msgs::srv::SetToolId::Request> request,
      std::shared_ptr<massage_msgs::srv::SetToolId::Response> response);
  void get_tool_configuration_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void zero_ft_sensor_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void get_ft_sensor_status_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  bool linear_move_callback(const std::shared_ptr<massage_msgs::srv::Move::Request> request,
      std::shared_ptr<massage_msgs::srv::Move::Response> response);
  bool joint_move_callback(const std::shared_ptr<massage_msgs::srv::Move::Request> request,
      std::shared_ptr<massage_msgs::srv::Move::Response> response);
  bool jog_callback(const std::shared_ptr<massage_msgs::srv::Move::Request> request,
      std::shared_ptr<massage_msgs::srv::Move::Response> response);
  bool servo_move_enable_callback(const std::shared_ptr<massage_msgs::srv::ServoMoveEnable::Request> request,
      std::shared_ptr<massage_msgs::srv::ServoMoveEnable::Response> response);
  bool servo_p_callback(const std::shared_ptr<massage_msgs::srv::ServoMove::Request> request,
      std::shared_ptr<massage_msgs::srv::ServoMove::Response> response);
  bool servo_j_callback(const std::shared_ptr<massage_msgs::srv::ServoMove::Request> request,
      std::shared_ptr<massage_msgs::srv::ServoMove::Response> response);
  void stop_move_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  bool set_toolFrame_callback(const std::shared_ptr<massage_msgs::srv::SetTcpFrame::Request> request,
      std::shared_ptr<massage_msgs::srv::SetTcpFrame::Response> response);
  bool set_userFrame_callback(const std::shared_ptr<massage_msgs::srv::SetUserFrame::Request> request,
      std::shared_ptr<massage_msgs::srv::SetUserFrame::Response> response);
  bool set_payload_callback(const std::shared_ptr<massage_msgs::srv::SetPayload::Request> request,
      std::shared_ptr<massage_msgs::srv::SetPayload::Response> response);
  bool drag_mode_callback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  bool set_collisionLevel_callback(const std::shared_ptr<massage_msgs::srv::SetCollision::Request> request,
      std::shared_ptr<massage_msgs::srv::SetCollision::Response> response);
  bool set_io_callback(const std::shared_ptr<massage_msgs::srv::SetIO::Request> request,
      std::shared_ptr<massage_msgs::srv::SetIO::Response> response);
  bool get_io_callback(const std::shared_ptr<massage_msgs::srv::GetIO::Request> request,
      std::shared_ptr<massage_msgs::srv::GetIO::Response> response);
  bool get_fk_callback(const std::shared_ptr<massage_msgs::srv::GetFK::Request> request,
      std::shared_ptr<massage_msgs::srv::GetFK::Response> response);
  bool get_ik_callback(const std::shared_ptr<massage_msgs::srv::GetIK::Request> request,
      std::shared_ptr<massage_msgs::srv::GetIK::Response> response);
  void stop_jog_callback();
  void login_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void get_rapid_rate_callback(
      const std::shared_ptr<massage_msgs::srv::GetRapidRate::Request>,
      std::shared_ptr<massage_msgs::srv::GetRapidRate::Response> response);
  void set_rapid_rate_callback(
      const std::shared_ptr<massage_msgs::srv::SetRapidRate::Request> request,
      std::shared_ptr<massage_msgs::srv::SetRapidRate::Response> response);
  void set_approach_speed_limit_callback(
      const std::shared_ptr<massage_msgs::srv::SetApproachSpeedLimit::Request> request,
      std::shared_ptr<massage_msgs::srv::SetApproachSpeedLimit::Response> response);
  void disable_robot_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void power_off_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void logout_callback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
};

void register_lifecycle_services(rclcpp::Node & node, DriverContext & context);
void register_configuration_services(rclcpp::Node & node, DriverContext & context);
}  // namespace jaka_driver
#endif  // JAKA_DRIVER__DRIVER_CONTEXT_HPP_
