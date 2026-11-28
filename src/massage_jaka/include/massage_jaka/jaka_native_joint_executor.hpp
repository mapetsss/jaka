#ifndef MASSAGE_JAKA__JAKA_NATIVE_JOINT_EXECUTOR_HPP_
#define MASSAGE_JAKA__JAKA_NATIVE_JOINT_EXECUTOR_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include "massage_msgs/action/execute_joint_move.hpp"
#include "massage_msgs/srv/get_rapid_rate.hpp"
#include "massage_msgs/srv/recover_joint_move.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "massage_motion/native_ptp_contract.hpp"
#include "massage_motion/trajectory_executor.hpp"
#include "massage_jaka/native_action_lifecycle.hpp"
#include "massage_motion/execution_callback_executor.hpp"

namespace massage_jaka
{

struct JakaNativeJointExecutorConfig
{
  std::string action_name{"/jaka_driver/execute_joint_move"};
  std::string joint_state_topic{"/joint_states"};
  std::string rapid_rate_service{"/jaka_driver/get_rapid_rate"};
  double joint_state_timeout{1.0};
  double action_server_timeout{5.0};
  double result_grace_period{2.0};
  massage_motion::NativePtpConfig ptp;
};

class JakaNativeJointExecutor final :
  public massage_motion::ITrajectoryExecutor
{
public:
  using Action = massage_msgs::action::ExecuteJointMove;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;

  JakaNativeJointExecutor(
    rclcpp::Node::SharedPtr node,
    JakaNativeJointExecutorConfig config = {});

  massage_motion::ExecutionResult execute(
    const massage_motion::ExecutionRequest & request) override;
  // Wait for this executor subscription, not another node's feedback cache.
  bool wait_for_joint_state(double timeout_seconds);
  bool cancel() override;
  massage_motion::CancelRequestResult request_cancel() override;
  // Explicit, never automatic. Does not replay a Goal or repeat terminal cancel.
  massage_motion::ExecutionResult recover_stop();
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return lifecycle_.execution_responsibility();}
  massage_motion::ExecutionStatus status() const override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  JakaNativeJointExecutorConfig config_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp::Client<massage_msgs::srv::GetRapidRate>::SharedPtr rapid_rate_client_;
  rclcpp::Client<massage_msgs::srv::RecoverJointMove>::SharedPtr recovery_client_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  mutable std::mutex state_mutex_;
  std::condition_variable state_ready_;
  sensor_msgs::msg::JointState latest_state_;
  std::chrono::steady_clock::time_point state_received_at_;
  NativeActionLifecycle<Action> lifecycle_;
  std::mutex execution_mutex_;
  std::atomic<massage_motion::ExecutionStatus> status_{
    massage_motion::ExecutionStatus::kIdle};
  massage_motion::ExecutionCallbackExecutor execution_callbacks_;
};

}  // namespace massage_jaka

#endif  // MASSAGE_JAKA__JAKA_NATIVE_JOINT_EXECUTOR_HPP_
