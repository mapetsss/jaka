#ifndef MASSAGE_TASK_CLIENT__MANUAL_SESSION_STATE_HPP_
#define MASSAGE_TASK_CLIENT__MANUAL_SESSION_STATE_HPP_

#include <stdexcept>
#include <string>
#include <utility>
#include "massage_task_client/task_request_client.hpp"

namespace massage_task_client
{
namespace manual
{

// 会话状态只依据本次等待到的业务终态改变；查询和迟到回复不能解除 UNKNOWN。
class SessionState
{
public:
  enum class Status {
    kReady, kUnknown, kContactRecoveryRequired
  };
  struct ContactIdentity
  {
    std::string task_id;
    std::uint64_t revision{0};
    std::string session_id;
  };

  bool unknown() const
  {
    return status_ == Status::kUnknown;
  }
  bool recovery_required() const
  {
    return status_ == Status::kContactRecoveryRequired;
  }
  void mark_unknown()
  {
    communication_unknown_ = true;
    status_ = Status::kUnknown;
  }
  void begin_task_wait()
  {
    require_new_task();
    status_ = Status::kUnknown; // pending, not a communication-timeout settlement
  }
  void begin_recovery_wait() {status_ = Status::kUnknown;}
  void observe_goal_rejected()
  {
    if (!communication_unknown_) status_ = Status::kReady;
  }
  void restore_after_rejected_recovery(const SessionState & previous)
  {
    status_ = previous.status_;
    contact_ = previous.contact_;
    communication_unknown_ = previous.communication_unknown_;
  }

  void require_new_task() const
  {
    if (unknown())
      throw std::runtime_error("previous task state is uncertain (UNKNOWN); only --query-state is allowed; never resend automatically");
    if (recovery_required())
      throw std::runtime_error("contact recovery required; only query or explicit recovery of the original task/revision/session is allowed");
  }

  void require_recovery(const TaskRequestClient::Recovery::Goal & goal) const
  {
    if (unknown())
      throw std::runtime_error("previous outcome UNKNOWN; only query-state allowed");
    if (recovery_required() && (goal.task_id != contact_.task_id ||
      goal.expected_revision != contact_.revision || goal.force_session_id != contact_.session_id))
      throw std::runtime_error("recovery identity mismatch: expected task=" + contact_.task_id +
              " revision=" + std::to_string(contact_.revision) + " session=" + contact_.session_id);
  }

  void observe_task_result(const TaskRequestClient::GoalHandle::WrappedResult & wrapped)
  {
    if (communication_unknown_) return;
    const auto & result = wrapped.result;
    if (!result || !terminal(wrapped.code))
    {
      mark_unknown();
      return;
    }
    if (result->recovery_required)
    {
      retain_contact({result->task_id, result->task_revision, result->contact.session_id});
      return;
    }
    const bool succeeded = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && result->success;
    const bool recovered = wrapped.code != rclcpp_action::ResultCode::SUCCEEDED &&
      !result->success && result->recovery_confirmed;
    status_ = succeeded || recovered ? Status::kReady : Status::kUnknown;
  }

  void observe_recovery_result(const TaskRequestClient::RecoveryHandle::WrappedResult & wrapped,
    const TaskRequestClient::Recovery::Goal & goal)
  {
    if (communication_unknown_) return;
    const auto & result = wrapped.result;
    if (!result || !terminal(wrapped.code))
    {
      mark_unknown();
      return;
    }
    const auto & contact = result->contact;
    const bool complete = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
      result->success && result->recovery_confirmed && !result->recovery_required &&
      contact.session_id == goal.force_session_id && contact.separated && contact.unloaded &&
      contact.force_disabled && contact.configuration_restored;
    if (complete)
    {
      status_ = Status::kReady;
      return;
    }
    if (!result->success && result->recovery_required)
    {
      retain_contact({goal.task_id, goal.expected_revision, goal.force_session_id});
      return;
    }
    mark_unknown();
  }

private:
  static bool terminal(rclcpp_action::ResultCode code)
  {
    return code == rclcpp_action::ResultCode::SUCCEEDED ||
           code == rclcpp_action::ResultCode::ABORTED || code == rclcpp_action::ResultCode::CANCELED;
  }
  void retain_contact(ContactIdentity identity)
  {
    contact_ = std::move(identity);
    status_ = contact_.task_id.empty() || contact_.revision == 0 || contact_.session_id.empty() ?
      Status::kUnknown : Status::kContactRecoveryRequired;
  }
  bool communication_unknown_{false};
  Status status_{Status::kReady};
  ContactIdentity contact_;
};

}  // 人工请求入口
}  // namespace massage_task_client
#endif  // MASSAGE_TASK_CLIENT__MANUAL_SESSION_STATE_HPP_
