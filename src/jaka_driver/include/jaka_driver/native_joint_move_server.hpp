#ifndef JAKA_DRIVER__NATIVE_JOINT_MOVE_SERVER_HPP_
#define JAKA_DRIVER__NATIVE_JOINT_MOVE_SERVER_HPP_

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "massage_msgs/action/execute_joint_move.hpp"
#include "massage_msgs/srv/recover_joint_move.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/control_ownership.hpp"

namespace jaka_driver
{

class NativeJointMoveServer
{
public:
    using Action = massage_msgs::action::ExecuteJointMove;
    using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

    NativeJointMoveServer(
        const rclcpp::Node::SharedPtr & node,
        JAKAZuRobot & robot,
        std::atomic<bool> & sdk_logged_in,
        std::atomic<ControlOwner> & control_owner,
        std::mutex & session_mutex,
        std::string action_name,
        std::function<uint64_t()> session_epoch = [] {return uint64_t{0};});
    ~NativeJointMoveServer();

    int request_stop();

private:
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const Action::Goal> goal);
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandle> goal_handle);
    void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
    void execute(const std::shared_ptr<GoalHandle> goal_handle);
    void execute_impl(const std::shared_ptr<GoalHandle> goal_handle);
    bool robot_ready(std::string & error);
    int abort_motion();
    void recover(
        const std::shared_ptr<massage_msgs::srv::RecoverJointMove::Request> request,
        std::shared_ptr<massage_msgs::srv::RecoverJointMove::Response> response);

    rclcpp::Node::SharedPtr node_;
    JAKAZuRobot & robot_;
    std::atomic<bool> & sdk_logged_in_;
    std::atomic<ControlOwner> & control_owner_;
    std::mutex & session_mutex_;
    rclcpp_action::Server<Action>::SharedPtr server_;
    rclcpp::Service<massage_msgs::srv::RecoverJointMove>::SharedPtr recovery_service_;
    // Protected by session_mutex_; the epoch is immutable for this SDK lifetime.
    std::string server_epoch_;
    std::function<uint64_t()> session_epoch_;
    uint64_t goal_session_epoch_{0};
    std::string goal_uuid_;
    bool worker_running_{false};
    bool owner_released_{false};
    int abort_code_{0};
    // Bounded receipts let a lost recovery response be reconciled after a new
    // Goal starts, without touching the new Goal's SDK/owner state.
    std::deque<std::pair<std::string, uint64_t>> recovered_goals_;
    std::atomic<uint64_t> generation_{0};
    double feedback_period_{0.05};
    double timeout_margin_{15.0};
    double progress_timeout_{10.0};
    double progress_epsilon_{1.0e-5};
    double endpoint_settle_timeout_{2.0};
    double status_log_period_{1.0};

    mutable std::mutex worker_mutex_;
    std::thread worker_;
    std::atomic<bool> goal_active_{false};
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> shutting_down_{false};
};

}  // namespace jaka_driver

#endif  // JAKA_DRIVER__NATIVE_JOINT_MOVE_SERVER_HPP_
