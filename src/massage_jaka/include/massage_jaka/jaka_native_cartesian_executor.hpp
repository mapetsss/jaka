#ifndef MASSAGE_JAKA__JAKA_NATIVE_CARTESIAN_EXECUTOR_HPP_
#define MASSAGE_JAKA__JAKA_NATIVE_CARTESIAN_EXECUTOR_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <functional>

#include "massage_msgs/action/execute_cartesian_move.hpp"
#include "massage_msgs/srv/get_rapid_rate.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "massage_motion/trajectory_executor.hpp"
#include "massage_jaka/native_action_lifecycle.hpp"
#include "massage_motion/execution_callback_executor.hpp"

namespace massage_jaka
{

struct JakaNativeCartesianExecutorConfig
{
  std::string action_name{"/jaka_driver/execute_cartesian_move"};
  std::string rapid_rate_service{"/jaka_driver/get_rapid_rate"};
  std::string joint_state_topic{"/joint_states"};
  std::string controller_frame{"world"};
  double joint_state_timeout{1.0};
  double action_server_timeout{5.0};
  double result_grace_period{2.0};
  double maximum_start_error{0.002};
  double maximum_linear_speed_mm_s{100.0};
  double maximum_linear_acceleration_mm_s2{500.0};
  // Existing programmed bounds retained for legacy assemblies. The new real
  // modules use catalogue speed and retain the existing acceleration bound;
  // requested task dynamics are derived separately from path and duration.
  double programmed_linear_speed_limit_mm_s{500.0};
  double programmed_linear_acceleration_limit_mm_s2{2000.0};
  bool require_actual_approach_limit{false}; // enabled by new real module assembly
  double orientation_speed_rad_s{0.50};
  double orientation_acceleration_rad_s2{1.0};
  double translation_tolerance_mm{1.0};
  double rotation_tolerance_rad{0.01};
  // Set only on the independent contact executor instance; free-space calls
  // never inherit a force lease implicitly.
  std::function<std::string()> force_session_id;
  std::function<std::pair<std::string, std::uint8_t>()> guarded_position_identity;
};

class JakaNativeCartesianExecutor final :
  public massage_motion::ITrajectoryExecutor
{
public:
  using Action = massage_msgs::action::ExecuteCartesianMove;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;

  JakaNativeCartesianExecutor(
    rclcpp::Node::SharedPtr node,
    JakaNativeCartesianExecutorConfig config = {});

  massage_motion::ExecutionResult execute(
    const massage_motion::ExecutionRequest & request) override;
  void set_guarded_identity_provider(std::function<std::pair<std::string, std::uint8_t>()> provider);
  bool cancel() override;
  massage_motion::CancelRequestResult request_cancel() override;
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return lifecycle_.execution_responsibility();}
  massage_motion::ExecutionStatus status() const override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  JakaNativeCartesianExecutorConfig config_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp::Client<massage_msgs::srv::GetRapidRate>::SharedPtr rapid_rate_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  mutable std::mutex state_mutex_;
  sensor_msgs::msg::JointState latest_state_;
  std::chrono::steady_clock::time_point state_received_at_;
  NativeActionLifecycle<Action> lifecycle_;
  std::mutex execution_mutex_;
  std::atomic<massage_motion::ExecutionStatus> status_{
    massage_motion::ExecutionStatus::kIdle};
  massage_motion::ExecutionCallbackExecutor execution_callbacks_;
};

}  // namespace massage_jaka

#endif  // MASSAGE_JAKA__JAKA_NATIVE_CARTESIAN_EXECUTOR_HPP_
