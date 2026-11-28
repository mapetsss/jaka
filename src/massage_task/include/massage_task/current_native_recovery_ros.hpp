#ifndef MASSAGE_TASK__CURRENT_NATIVE_RECOVERY_ROS_HPP_
#define MASSAGE_TASK__CURRENT_NATIVE_RECOVERY_ROS_HPP_
#include "massage_msgs/action/recover_press_contact.hpp"
#include "massage_task/current_native_backend.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <mutex>
#include <set>
#include <thread>
namespace massage_task
{
// Local validation only. Communication probes never reserve an owner or call a backend.
std::string validate_current_recovery_goal(const massage_msgs::action::RecoverPressContact::Goal &,
                                           const NativeCurrentTechniqueBackend::PendingIdentity &);
std::string current_recovery_identity_json(const NativeCurrentTechniqueBackend::PendingIdentity &);
class CurrentNativeRecoveryRos final
{
public:
  using Action = massage_msgs::action::RecoverPressContact;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  CurrentNativeRecoveryRos(const rclcpp::Node::SharedPtr &,
                           std::shared_ptr<NativeCurrentTechniqueBackend>,
                           std::shared_ptr<MotionFlow>, double timeout);
  ~CurrentNativeRecoveryRos();
  CurrentNativeRecoveryRos(const CurrentNativeRecoveryRos &) = delete;
  CurrentNativeRecoveryRos &operator=(const CurrentNativeRecoveryRos &) = delete;

private:
  rclcpp_action::GoalResponse goal(const rclcpp_action::GoalUUID &,
                                   std::shared_ptr<const Action::Goal>);
  rclcpp_action::CancelResponse cancel(std::shared_ptr<Handle>);
  void accepted(std::shared_ptr<Handle>);
  void run(std::shared_ptr<Handle>);
  std::shared_ptr<NativeCurrentTechniqueBackend> backend_;
  std::shared_ptr<MotionFlow> flow_;
  double timeout_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr query_;
  std::mutex mutex_;
  bool reserved_{false}, shutting_down_{false};
  rclcpp_action::GoalUUID reserved_id_{};
  std::shared_ptr<Handle> active_;
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
  // IDs are burned on acceptance, including canceled/failed/finished recoveries.
  std::set<std::string> recovery_ids_;
  std::thread worker_;
};
} // namespace massage_task
#endif
