#ifndef MASSAGE_TASK__CURRENT_TECHNIQUE_ROS_HPP_
#define MASSAGE_TASK__CURRENT_TECHNIQUE_ROS_HPP_

#include <thread>
#include <map>
#include "massage_msgs/action/run_current_technique.hpp"
#include "massage_task/current_technique.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_task
{
CurrentTechniqueConfig load_current_technique_config(const rclcpp::Node::SharedPtr &,
                                                    const PressForceProfile &);

// Action 的取消令牌属于本 Goal；不能取消碰巧持有通道的另一个任务。
class CurrentTechniqueRosInterface
{
public:
  using Action = massage_msgs::action::RunCurrentTechnique;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  CurrentTechniqueRosInterface(rclcpp::Node::SharedPtr,
      std::shared_ptr<CurrentTechniqueRunner>, std::function<bool()> task_busy);
  ~CurrentTechniqueRosInterface();
private:
  void execute(const std::shared_ptr<GoalHandle> &,
               const std::shared_ptr<massage_motion::ExecutionCancellation> &);
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<CurrentTechniqueRunner> runner_;
  std::function<bool()> task_busy_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::mutex mutex_;
  bool active_{false};
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
  rclcpp_action::GoalUUID goal_id_{};
  std::map<std::string, std::uint64_t> revisions_;
  std::thread worker_;
};
}  // namespace massage_task
#endif  // MASSAGE_TASK__CURRENT_TECHNIQUE_ROS_HPP_
