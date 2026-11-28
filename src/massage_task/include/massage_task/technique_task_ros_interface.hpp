/**
 * @file technique_task_ros_interface.hpp
 * @brief 提供组合任务及接触恢复 Action，以及后续段更新和状态查询服务。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TASK_ROS_INTERFACE_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_ROS_INTERFACE_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <set>
#include <tuple>
#include "massage_msgs/action/recover_press_contact.hpp"

#include "massage_task/technique_task_orchestrator.hpp"
#include "massage_task/technique_task_ros_conversions.hpp"
#include "massage_msgs/action/execute_technique_task.hpp"
#include "massage_msgs/srv/get_technique_task_state.hpp"
#include "massage_msgs/srv/update_technique_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_task
{

struct TechniqueTaskRosInterfaceNames
{
  std::string action_name{"/massage_task/execute_technique_task"};
  std::string update_service_name{"/massage_task/update_technique_task"};
  std::string state_service_name{"/massage_task/get_technique_task_state"};
  std::optional<TechniqueTaskEnvironment> expected_environment;
};

// Goal 校验与 accepted 回调之间的 UUID 预留，防止并发请求占用同一执行入口。
// 超时后迟到的 accepted 回调不能启动任务；线程互斥由外层 goal_mutex_ 提供。
class TechniqueGoalReservation
{
public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto kTimeout = std::chrono::seconds(30);

  void reserve(const rclcpp_action::GoalUUID & id, Clock::time_point now)
  {
    id_ = id;
    reserved_at_ = now;
    reserved_ = true;
  }

  bool expire(Clock::time_point now)
  {
    if (!reserved_ || now - reserved_at_ < kTimeout) return false;
    reserved_ = false;
    return true;
  }

  bool matches(const rclcpp_action::GoalUUID & id) const
  {
    return reserved_ && id == id_;
  }

  bool reserved() const {return reserved_;}
  void release() {reserved_ = false;}

private:
  rclcpp_action::GoalUUID id_{};
  Clock::time_point reserved_at_{};
  bool reserved_{false};
};

// 此处的 ROS 2 接口只负责任务协议；规划与执行仍由
// TechniqueTaskOrchestrator 及注入的分派器负责。
class TechniqueTaskRosInterface final
{
public:
  using Recovery = massage_msgs::action::RecoverPressContact;
  using RecoveryHandle = rclcpp_action::ServerGoalHandle<Recovery>;
  using Action = massage_msgs::action::ExecuteTechniqueTask;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using UpdateService = massage_msgs::srv::UpdateTechniqueTask;
  using StateService = massage_msgs::srv::GetTechniqueTaskState;

  TechniqueTaskRosInterface(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<TechniqueTaskOrchestrator> orchestrator,
    TechniqueTaskRosInterfaceNames names = {});
  ~TechniqueTaskRosInterface();

  TechniqueTaskRosInterface(const TechniqueTaskRosInterface &) = delete;
  TechniqueTaskRosInterface & operator=(const TechniqueTaskRosInterface &) = delete;

private:
  friend struct TechniqueTaskRosInterfaceTestAccess;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const Action::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
  rclcpp_action::GoalResponse handle_recovery_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Recovery::Goal>);
  rclcpp_action::CancelResponse handle_recovery_cancel(std::shared_ptr<RecoveryHandle>);
  void handle_recovery_accepted(std::shared_ptr<RecoveryHandle>);
  void complete_recovery(const std::shared_ptr<RecoveryHandle> &, const TechniqueTaskResult &);
  void handle_update(
    const UpdateService::Request::SharedPtr request,
    UpdateService::Response::SharedPtr response);
  void handle_state(
    const StateService::Request::SharedPtr request,
    StateService::Response::SharedPtr response);

  void complete_goal(
    const std::shared_ptr<GoalHandle> & goal_handle,
    const TechniqueTaskResult & result);
  static std::uint32_t wire_index(std::size_t value);
  static void fill_state(
    const TechniqueTaskFeedback & feedback,
    bool active,
    StateService::Response * response);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<TechniqueTaskOrchestrator> orchestrator_;
  std::optional<TechniqueTaskEnvironment> expected_environment_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp_action::Server<Action>::SharedPtr action_server_;
  rclcpp_action::Server<Recovery>::SharedPtr recovery_server_;
  std::shared_ptr<RecoveryHandle> recovery_goal_;
  TechniqueGoalReservation recovery_pending_;
  bool recovery_cancel_pending_{false};
  // 去重仅绑定原 task/revision/session；新接触会话不继承旧恢复请求配额。
  std::tuple<std::string, std::uint64_t, std::string> recovery_identity_;
  std::set<std::string> recovery_ids_;
  rclcpp::Service<UpdateService>::SharedPtr update_service_;
  rclcpp::Service<StateService>::SharedPtr state_service_;

  mutable std::mutex goal_mutex_;
  // ROS 回调可并发进入；预留、活动 Goal 和接收前取消标记由同一锁保护。
  std::shared_ptr<GoalHandle> active_goal_;
  TechniqueGoalReservation pending_goal_;
  bool cancel_pending_{false};
};

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_ROS_INTERFACE_HPP_
