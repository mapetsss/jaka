#ifndef MASSAGE_TASK_CLIENT__TASK_REQUEST_CLIENT_HPP_
#define MASSAGE_TASK_CLIENT__TASK_REQUEST_CLIENT_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "massage_msgs/action/execute_technique_task.hpp"
#include "massage_msgs/action/recover_press_contact.hpp"
#include "massage_msgs/srv/get_technique_task_state.hpp"
#include "massage_msgs/srv/update_technique_task.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_task_client
{

class TaskRequestClient final
{
public:
  using Recovery = massage_msgs::action::RecoverPressContact;
  using RecoveryHandle = rclcpp_action::ClientGoalHandle<Recovery>;
  using RecoveryFuture = std::shared_future<RecoveryHandle::SharedPtr>;
  using Action = massage_msgs::action::ExecuteTechniqueTask;
  using Segment = massage_msgs::msg::TechniqueSegment;
  using UpdateService = massage_msgs::srv::UpdateTechniqueTask;
  using StateService = massage_msgs::srv::GetTechniqueTaskState;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  using FeedbackCallback =
    std::function<void (const std::shared_ptr<const Action::Feedback> &)>;
  using GoalFuture = std::shared_future<GoalHandle::SharedPtr>;
  using ResultFuture = std::shared_future<typename GoalHandle::WrappedResult>;
  using CancelFuture = std::shared_future<
    typename rclcpp_action::Client<Action>::CancelResponse::SharedPtr>;
  using UpdateFuture = typename rclcpp::Client<UpdateService>::SharedFuture;
  using StateFuture = typename rclcpp::Client<StateService>::SharedFuture;

  struct Config
  {
    std::string action_name{"/massage_task/execute_technique_task"};
    std::string update_service_name{"/massage_task/update_technique_task"};
    std::string state_service_name{"/massage_task/get_technique_task_state"};
    std::string recovery_action_name{"/massage_task/recover_press_contact"};
    std::optional<std::uint8_t> expected_environment;
    std::chrono::milliseconds discovery_timeout{std::chrono::seconds(10)};
    // Humble 在回复到达前保留 send_goal 回调；限制未回复探测数量，
    // 不替换客户端，也不干扰已接受的业务 Goal。
    std::size_t maximum_unanswered_probes{32U};
  };

  struct GoalChannelDiagnostics
  {
    std::size_t unanswered_probes{0U};
    std::uint64_t probes_started{0U};
    std::uint64_t probe_replies{0U};
    std::uint64_t probe_limit_rejections{0U};
  };

  struct ValidationResult
  {
    bool valid{false};
    std::vector<std::string> issues;

    std::string message() const;
  };

  explicit TaskRequestClient(rclcpp::Node::SharedPtr node);
  TaskRequestClient(rclcpp::Node::SharedPtr node, Config config);

  TaskRequestClient(const TaskRequestClient &) = delete;
  TaskRequestClient & operator=(const TaskRequestClient &) = delete;

  // 不访问 ROS 端点；提供 clock 时额外检查工作点时效，缺省只校验格式。
  // repetitions=1；旧手法每段1..20周期，current每段1..256次，总量不超过256。
  // offline_draft只用于本地草稿校验，不修改授权字段；发送接口始终使用严格默认值。
  static ValidationResult validate_goal(
    const Action::Goal & goal, rclcpp::Clock * clock = nullptr, bool offline_draft = false);
  static ValidationResult validate_update(
    const UpdateService::Request & request, rclcpp::Clock * clock = nullptr);

  static ValidationResult validate_recovery(const Recovery::Goal & goal);

  bool wait_for_recovery_server() const;
  RecoveryFuture async_probe_recovery_channel();
  void invalidate_recovery_channel();
  GoalChannelDiagnostics recovery_channel_diagnostics() const;
  RecoveryFuture async_recover_contact(const Recovery::Goal & goal,
    std::function<void(const Recovery::Feedback &)> feedback = {});
  std::shared_future<RecoveryHandle::WrappedResult> async_recovery_result(const RecoveryHandle::SharedPtr & goal_handle) const;
  bool wait_for_servers() const;
  bool wait_for_servers(std::chrono::milliseconds timeout) const;

  // 所有异步接口均由调用方驱动 executor 并管理等待期限。
  // 探测应收到空 handle（拒绝）；只有无副作用探测可在有限期限内重试。
  // 探测超时必须使对应通道失效，避免迟到回复重新授权；业务请求禁止自动重发。
  GoalFuture async_probe_goal_channel(std::uint8_t environment);
  void invalidate_goal_channel();
  GoalChannelDiagnostics goal_channel_diagnostics() const;

  GoalFuture async_send_goal(
    const Action::Goal & goal, FeedbackCallback feedback = {});
  ResultFuture async_get_result(const GoalHandle::SharedPtr & goal_handle) const;
  CancelFuture async_cancel_recovery(const RecoveryHandle::SharedPtr & goal_handle) const;
  CancelFuture async_cancel_goal(const GoalHandle::SharedPtr & goal_handle) const;
  UpdateFuture async_update(
    const std::shared_ptr<UpdateService::Request> & request,
    std::int64_t * request_id = nullptr) const;
  StateFuture async_get_state(
    const std::shared_ptr<StateService::Request> & request,
    std::int64_t * request_id = nullptr) const;

  // 服务请求超时后移除本地 pending request；这不撤销服务端操作，也不解除 UNKNOWN。
  bool discard_update_request(std::int64_t request_id) const;
  bool discard_state_request(std::int64_t request_id) const;

  const Config & config() const
  {
    return config_;
  }

private:
  struct ChannelPreparation
  {
    std::mutex mutex;
    std::uint64_t generation{0U};
    std::optional<std::uint8_t> environment;
    GoalChannelDiagnostics diagnostics;
  };
  template<typename ActionType>
  std::shared_future<typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr>
  probe_channel(const std::shared_ptr<rclcpp_action::Client<ActionType> > & client,
    const std::shared_ptr<ChannelPreparation> & preparation, std::uint8_t environment);
  static void invalidate_channel(const std::shared_ptr<ChannelPreparation> & preparation);
  static GoalChannelDiagnostics channel_diagnostics(
    const std::shared_ptr<ChannelPreparation> & preparation);

  std::shared_ptr<ChannelPreparation> preparation_{std::make_shared<ChannelPreparation>()};
  rclcpp::Node::SharedPtr node_;
  Config config_;
  rclcpp_action::Client<Action>::SharedPtr action_client_;
  rclcpp_action::Client<Recovery>::SharedPtr recovery_client_;
  std::shared_ptr<ChannelPreparation> recovery_preparation_{std::make_shared<ChannelPreparation>()};
  rclcpp::Client<UpdateService>::SharedPtr update_client_;
  rclcpp::Client<StateService>::SharedPtr state_client_;
};

}  // namespace massage_task_client

#endif  // MASSAGE_TASK_CLIENT__TASK_REQUEST_CLIENT_HPP_
