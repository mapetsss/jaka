#ifndef MASSAGE_TASK__DESCENT_TO_FORCE_ROS_HPP_
#define MASSAGE_TASK__DESCENT_TO_FORCE_ROS_HPP_
#include "massage_task/descent_driver_client.hpp"
#include "massage_task/motion_flow.hpp"
#include "massage_msgs/action/descend_to_force.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <mutex>
#include <thread>
namespace massage_task
{
// One public force input; forwards through the unique driver and shared MotionFlow.
class DescentToForceRos
{
public:
  using Action=massage_msgs::action::DescendToForce;
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  using AdmitGoal = std::function<bool(const std::string &, const rclcpp_action::GoalUUID &)>;
  DescentToForceRos(rclcpp::Node::SharedPtr,std::shared_ptr<MotionFlow>,
    std::function<void()> preflight={},std::shared_ptr<DescentDriverClient> driver={},
    std::function<void(double,const Action::Result&)> completed={},AdmitGoal admit={});
  ~DescentToForceRos();
  // Main-thread shutdown only; never join from an Action/driver callback.
  bool finish();
private:
  void execute(std::shared_ptr<Handle>,std::shared_ptr<massage_motion::ExecutionCancellation>);
  rclcpp::Node::SharedPtr node_;std::shared_ptr<MotionFlow> flow_;std::function<void()> preflight_;
  std::shared_ptr<DescentDriverClient> driver_;
  std::function<void(double,const Action::Result&)> completed_;
  AdmitGoal admit_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::mutex mutex_;bool active_{false};rclcpp_action::GoalUUID id_{};
  bool terminal_published_{true};
  bool recovery_required_{false};
  // Independent shutdown review must still confirm the current physical state.
  bool task_stop_ready_{true};
  std::shared_ptr<massage_motion::ExecutionCancellation> token_;std::thread worker_;
};
}
#endif
