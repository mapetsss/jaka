#ifndef MASSAGE_TASK__DESCENT_DRIVER_CLIENT_HPP_
#define MASSAGE_TASK__DESCENT_DRIVER_CLIENT_HPP_

#include <functional>
#include <memory>

#include "massage_motion/execution_callback_executor.hpp"
#include "massage_motion/execution_cancellation.hpp"
#include "massage_msgs/action/descend_to_force.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_task
{
// Internal driver transport. The caller retains its existing MotionFlow session.
// It creates no SDK session and never reacquires motion ownership or resends a goal.
class DescentDriverClient
{
public:
  using Action = massage_msgs::action::DescendToForce;
  using Feedback = std::function<void(const Action::Feedback &)>;
  struct Outcome
  {
    Action::Result result;
    bool driver_accepted{false};
    bool command_outcome_unknown{false};
  };

  explicit DescentDriverClient(rclcpp::Node::SharedPtr node);
  Outcome run(double target_force_n,
    std::shared_ptr<massage_motion::ExecutionCancellation> cancellation,
    Feedback feedback = {});

private:
  using GoalService = Action::Impl::SendGoalService;
  using ResultService = Action::Impl::GetResultService;
  using CancelService = Action::Impl::CancelGoalService;
  bool driver_ready() const;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> callbacks_;
  rclcpp::Client<GoalService>::SharedPtr goal_client_;
  rclcpp::Client<ResultService>::SharedPtr result_client_;
  rclcpp::Client<CancelService>::SharedPtr cancel_client_;
};
}  // namespace massage_task

#endif  // MASSAGE_TASK__DESCENT_DRIVER_CLIENT_HPP_
