#ifndef MASSAGE_TASK__FORCE_APPROACH_ROS_HPP_
#define MASSAGE_TASK__FORCE_APPROACH_ROS_HPP_

#include <map>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "massage_msgs/action/approach_until_force.hpp"
#include "massage_msgs/action/recover_force_approach.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_task/force_approach.hpp"
#include "massage_task/press_force_profile.hpp"

namespace massage_task
{
ForceApproachConfig load_force_approach_config(
  const rclcpp::Node::SharedPtr &, const PressForceProfile &);

// Pure STATE reads on an independently spinning callback group.
class ForceApproachStateReader
{
public:
  ForceApproachStateReader(rclcpp::Node::SharedPtr, std::string service_name, double timeout_s);
  ~ForceApproachStateReader();
  massage_motion::ComplianceFeedback feedback();

private:
  rclcpp::Node::SharedPtr node_;
  double timeout_s_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Client<massage_msgs::srv::NativeForceControl>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor callbacks_;
  std::thread worker_;
  std::mutex mutex_;
};

class ForceApproachActionServer
{
public:
  using Action = massage_msgs::action::ApproachUntilForce;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using Recovery = massage_msgs::action::RecoverForceApproach;
  using RecoveryGoalHandle = rclcpp_action::ServerGoalHandle<Recovery>;

  ForceApproachActionServer(rclcpp::Node::SharedPtr, std::shared_ptr<ForceApproachRunner>,
    std::string action_name = "/massage_task/approach_until_force",
    std::string recovery_name = "/massage_task/recover_force_approach");
  ~ForceApproachActionServer();

private:
  void execute(const std::shared_ptr<GoalHandle> &,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &);
  void execute_recovery(const std::shared_ptr<RecoveryGoalHandle> &,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ForceApproachRunner> runner_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp_action::Server<Recovery>::SharedPtr recovery_server_;
  std::mutex mutex_;
  bool active_{false};
  rclcpp_action::GoalUUID goal_id_{};
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
  std::map<std::string, uint64_t> revisions_;
  std::thread worker_;
};
} // namespace massage_task
#endif
