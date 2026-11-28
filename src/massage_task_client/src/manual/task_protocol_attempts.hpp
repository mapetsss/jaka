#ifndef MASSAGE_TASK_CLIENT__TASK_PROTOCOL_ATTEMPTS_HPP_
#define MASSAGE_TASK_CLIENT__TASK_PROTOCOL_ATTEMPTS_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include "massage_task_client/task_request_client.hpp"

namespace massage_task_client::manual
{
using ProtocolClock = std::chrono::steady_clock;
enum class AttemptPhase {NotStarted, Waiting, Completed, TimedOut};

// Only this update owner mutates its original future, middleware id and deadline.
class UpdateAttempt
{
public:
  using Response = TaskRequestClient::UpdateService::Response::SharedPtr;
  AttemptPhase phase() const {return phase_;}
  ProtocolClock::time_point deadline() const {return deadline_;}
  std::int64_t request_id() const {return request_id_.value();}
  bool has_request_id() const {return request_id_.has_value();}
  bool pending() const {return future_.has_value();}
  bool waiting() const {return phase_ == AttemptPhase::Waiting;}
  bool ready() const
  {return future_ && future_->valid() && future_->wait_for(std::chrono::seconds(0)) == std::future_status::ready;}
  bool accepted() const {return accepted_;}
  void start(TaskRequestClient::UpdateFuture future, std::int64_t request_id,
    ProtocolClock::time_point deadline)
  {
    prepare_send(deadline);
    bind_future(std::move(future), request_id);
  }
  void prepare_send(ProtocolClock::time_point deadline)
  {
    if (phase_ != AttemptPhase::NotStarted) throw std::logic_error("update attempt cannot be resent");
    deadline_ = deadline; phase_ = AttemptPhase::Waiting;
  }
  void bind_future(TaskRequestClient::UpdateFuture future, std::int64_t request_id)
  {
    if (!waiting() || future_) throw std::logic_error("original update future cannot be replaced");
    future_ = std::move(future); request_id_ = request_id;
  }
  Response consume()
  {
    if (!ready()) throw std::logic_error("update reply is not ready");
    auto response = future_->get();
    if (!response) throw std::runtime_error("task update response is empty; outcome UNKNOWN");
    accepted_ = response->accepted;
    future_.reset(); phase_ = AttemptPhase::Completed;
    return response;
  }
  bool expire(ProtocolClock::time_point now)
  {
    if (!waiting() || now < deadline_) return false;
    phase_ = AttemptPhase::TimedOut;
    return true;
  }
  void discard_future()
  {
    future_.reset(); // local removal is not remote settlement; retain id/phase.
  }
private:
  std::optional<TaskRequestClient::UpdateFuture> future_;
  std::optional<std::int64_t> request_id_;
  ProtocolClock::time_point deadline_{};
  AttemptPhase phase_{AttemptPhase::NotStarted};
  bool accepted_{false};
};

class CancelAttempt
{
public:
  using Response = rclcpp_action::Client<TaskRequestClient::Action>::CancelResponse::SharedPtr;
  AttemptPhase phase() const {return phase_;}
  ProtocolClock::time_point deadline() const {return deadline_;}
  // TaskRequestClient exposes no cancel middleware sequence. This is the real
  // goal UUID in the outgoing cancel, not an invented middleware request id.
  const rclcpp_action::GoalUUID & request_id() const {return target_.value();}
  bool pending() const {return future_.has_value();}
  bool waiting() const {return phase_ == AttemptPhase::Waiting;}
  bool ready() const
  {return future_ && future_->valid() && future_->wait_for(std::chrono::seconds(0)) == std::future_status::ready;}
  bool rejected() const {return phase_ == AttemptPhase::Completed && !accepted_;}
  bool matched_goal() const {return matched_goal_;}
  bool accepted() const {return accepted_;}
  void schedule(ProtocolClock::time_point trigger)
  {
    if (phase_ != AttemptPhase::NotStarted) throw std::logic_error("cancel already started");
    trigger_ = trigger;
  }
  bool due(ProtocolClock::time_point now) const {return trigger_ && now >= *trigger_;}
  void start(TaskRequestClient::CancelFuture future, rclcpp_action::GoalUUID target,
    ProtocolClock::time_point deadline)
  {
    prepare_send(target, deadline);
    bind_future(std::move(future));
  }
  void prepare_send(rclcpp_action::GoalUUID target, ProtocolClock::time_point deadline)
  {
    if (phase_ != AttemptPhase::NotStarted) throw std::logic_error("cancel attempt cannot be resent");
    target_ = target; deadline_ = deadline; phase_ = AttemptPhase::Waiting;
  }
  void bind_future(TaskRequestClient::CancelFuture future)
  {
    if (!waiting() || future_) throw std::logic_error("original cancel future cannot be replaced");
    future_ = std::move(future);
  }
  Response consume()
  {
    if (!ready()) throw std::logic_error("cancel reply is not ready");
    auto response = future_->get();
    if (!response) throw std::runtime_error("cancel response is empty; outcome UNKNOWN");
    matched_goal_ = false;
    for (const auto & entry : response->goals_canceling) {
      if (entry.goal_id.uuid == target_.value()) {matched_goal_ = true; break;}
    }
    accepted_ = response->return_code == response->ERROR_NONE && matched_goal_;
    future_.reset();
    // A late reply is diagnostic only; preserve the timeout phase/latch.
    if (phase_ != AttemptPhase::TimedOut) phase_ = AttemptPhase::Completed;
    return response;
  }
  bool expire(ProtocolClock::time_point now)
  {
    if (!waiting() || now < deadline_) return false;
    phase_ = AttemptPhase::TimedOut;
    return true; // original future remains owned for late diagnostics.
  }
private:
  std::optional<TaskRequestClient::CancelFuture> future_;
  std::optional<rclcpp_action::GoalUUID> target_;
  ProtocolClock::time_point deadline_{};
  std::optional<ProtocolClock::time_point> trigger_;
  AttemptPhase phase_{AttemptPhase::NotStarted};
  bool accepted_{false};
  bool matched_goal_{false};
};

struct GoalIdentity
{
  std::string task_id;
  std::uint64_t revision;
};

// One context is the only handle/acceptance/result owner in a Runtime. Attempts
// freeze only their own actually sent association. Query never replaces it.
class GoalContext
{
public:
  GoalContext(std::string task_id, std::uint64_t revision)
  : identity_{std::move(task_id), revision} {}
  const GoalIdentity & identity() const {return identity_;}
  const TaskRequestClient::GoalHandle::SharedPtr & handle() const {return handle_;}
  bool acceptance_pending() const {return acceptance_.has_value();}
  const TaskRequestClient::GoalFuture & acceptance_future() const {return acceptance_.value();}
  ProtocolClock::time_point acceptance_deadline() const {return acceptance_deadline_;}
  void begin_acceptance(TaskRequestClient::GoalFuture future, ProtocolClock::time_point deadline)
  {
    if (acceptance_phase_ != AttemptPhase::NotStarted || handle_)
      throw std::logic_error("goal context already owns a request");
    acceptance_ = std::move(future); acceptance_deadline_ = deadline;
    acceptance_phase_ = AttemptPhase::Waiting;
  }
  void adopt_accepted(TaskRequestClient::GoalHandle::SharedPtr handle)
  {
    if (handle_) throw std::logic_error("goal handle already bound");
    handle_ = std::move(handle);
  }
  void consume_acceptance()
  {
    auto handle = acceptance_.value().get();
    acceptance_.reset(); adopt_accepted(std::move(handle));
    acceptance_phase_ = AttemptPhase::Completed;
  }
  void attach_result(TaskRequestClient::ResultFuture future)
  {
    if (result_phase_ != AttemptPhase::NotStarted)
      throw std::logic_error("original result future cannot be replaced");
    result_ = std::move(future); result_phase_ = AttemptPhase::Waiting;
  }
  bool result_pending() const {return result_.has_value();}
  bool result_ready() const
  {return result_ && result_->valid() && result_->wait_for(std::chrono::seconds(0)) == std::future_status::ready;}
  void set_result_deadline(ProtocolClock::time_point deadline)
  {
    if (result_deadline_) throw std::logic_error("original result deadline cannot be replaced");
    result_deadline_ = deadline;
  }
  bool result_expired(ProtocolClock::time_point now) const {return result_deadline_ && now >= *result_deadline_;}
  TaskRequestClient::GoalHandle::WrappedResult consume_result()
  {
    auto wrapped = result_.value().get(); result_.reset();
    result_phase_ = AttemptPhase::Completed; return wrapped;
  }
  void retain_late_diagnostics() {late_diagnostics_ = true;}
  bool late_pending() const
  {return late_diagnostics_ && (acceptance_pending() || result_pending() || cancel.pending());}
  void mark_communication_anomaly() {communication_anomaly_ = true;}
  bool communication_anomaly() const
  {return communication_anomaly_ || update.phase() == AttemptPhase::TimedOut || cancel.phase() == AttemptPhase::TimedOut;}
  UpdateAttempt update;
  CancelAttempt cancel;
private:
  const GoalIdentity identity_;
  TaskRequestClient::GoalHandle::SharedPtr handle_;
  std::optional<TaskRequestClient::GoalFuture> acceptance_;
  ProtocolClock::time_point acceptance_deadline_{};
  AttemptPhase acceptance_phase_{AttemptPhase::NotStarted};
  std::optional<TaskRequestClient::ResultFuture> result_;
  std::optional<ProtocolClock::time_point> result_deadline_;
  AttemptPhase result_phase_{AttemptPhase::NotStarted};
  bool late_diagnostics_{false};
  bool communication_anomaly_{false};
};
}  // namespace massage_task_client::manual
#endif
