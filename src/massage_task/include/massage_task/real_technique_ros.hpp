#ifndef MASSAGE_TASK__REAL_TECHNIQUE_ROS_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_ROS_HPP_
#include <mutex>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "massage_msgs/action/run_press.hpp"
#include "massage_msgs/action/run_push.hpp"
#include "massage_msgs/action/run_knead.hpp"
#include "massage_task/motion_flow.hpp"
#include "massage_task/real_technique_preparation.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_task::realtech
{
Input real_request(const massage_msgs::action::RunPress::Goal &);
Input real_request(const massage_msgs::action::RunPush::Goal &);
Input real_request(const massage_msgs::action::RunKnead::Goal &);
class RealTechniqueRos
{
public:
  using AdmitGoal = std::function<bool(const std::string &, const rclcpp_action::GoalUUID &)>;
  RealTechniqueRos(rclcpp::Node::SharedPtr,std::shared_ptr<MotionFlow>,
    std::shared_ptr<IModuleBackend>,std::function<FlowObservation()> actual_exit,Prepare prepare={},
    AdmitGoal admit={});
  ~RealTechniqueRos();
  // Main-thread shutdown only: join after terminal publication, with ROS still running.
  bool finish();
private:
  template<class Action>typename rclcpp_action::Server<Action>::SharedPtr create(const std::string &);
  template<class Action>void execute(std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>>,
    std::shared_ptr<massage_motion::ExecutionCancellation>);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<MotionFlow> flow_;
  std::shared_ptr<IModuleBackend> backend_;
  std::function<FlowObservation()> actual_exit_;
  Prepare prepare_;
  AdmitGoal admit_;
  rclcpp_action::Server<massage_msgs::action::RunPress>::SharedPtr press_;
  rclcpp_action::Server<massage_msgs::action::RunPush>::SharedPtr push_;
  rclcpp_action::Server<massage_msgs::action::RunKnead>::SharedPtr knead_;
  std::mutex mutex_;
  bool active_{false};
  bool terminal_published_{true};
  bool recovery_required_{false};
  // No task command dispatched, or its stopped receipt was explicitly confirmed.
  bool task_stop_ready_{true};
  rclcpp_action::GoalUUID active_id_{};
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
  std::thread worker_;
};
}
#endif
