#ifndef MASSAGE_MOTION__ACTION_EXECUTION_LIFECYCLE_HPP_
#define MASSAGE_MOTION__ACTION_EXECUTION_LIFECYCLE_HPP_

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "massage_motion/execution_types.hpp"
#include "massage_motion/steady_deadline.hpp"
#include "massage_motion/planning_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_motion
{
enum class SubmissionPhase {Preparing, Sent, Accepted, Rejected};
enum class CompletionGate {Open, Closed};
enum class LocalWaitOutcome {Waiting, Returned, TimedOut};
struct StopChannelAttempt
{
  bool sent{false};
  unsigned attempts{0};
  std::string error;
  std::chrono::steady_clock::time_point retry_at{};
};

// One Goal identity survives local return. Operation fields use its existing
// mutex; the outer mutex protects only the current shared Operation pointer.
template<typename Action>
class ActionExecutionLifecycle
{
public:
  using Client = rclcpp_action::Client<Action>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  using Clock = std::chrono::steady_clock;
  using Result = massage_motion::ExecutionResult;
  using Error = massage_motion::ExecutionError;
  using Status = massage_motion::ExecutionStatus;
  struct Operation
  {
    std::mutex mutex;
    std::shared_ptr<massage_motion::ExecutionCancellation> cancellation;
    std::weak_ptr<Client> client;
    typename Handle::SharedPtr handle;
    SubmissionPhase submission_phase{SubmissionPhase::Preparing};
    CompletionGate completion_gate{CompletionGate::Open};
    LocalWaitOutcome local_wait_outcome{LocalWaitOutcome::Waiting};
    MotionSubmission motion_submission{MotionSubmission::NotSubmitted};
    std::function<void()> interrupt;
    std::optional<Result> backend_completion;
    std::string timing_context;
    StopChannelAttempt stop_interrupt;
    StopChannelAttempt targeted_cancel;
  };
  using OperationPtr = std::shared_ptr<Operation>;

  struct PreparationGuard
  {
    OperationPtr operation;
    ~PreparationGuard()
    {
      if (!operation) return;
      std::lock_guard<std::mutex> lock(operation->mutex);
      if (operation->submission_phase == SubmissionPhase::Preparing) {
        operation->submission_phase = SubmissionPhase::Rejected;
        operation->completion_gate = CompletionGate::Closed;
        if (operation->local_wait_outcome == LocalWaitOutcome::Waiting)
          operation->local_wait_outcome = LocalWaitOutcome::Returned;
      }
    }
  };

  OperationPtr begin(std::shared_ptr<massage_motion::ExecutionCancellation> cancellation)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (operation_) {
      std::lock_guard<std::mutex> state_lock(operation_->mutex);
      if (operation_->completion_gate != CompletionGate::Closed) return nullptr;
    }
    operation_ = std::make_shared<Operation>();
    operation_->cancellation = cancellation ? std::move(cancellation) :
      std::make_shared<massage_motion::ExecutionCancellation>();
    return operation_;
  }

  ExecutionResponsibility execution_responsibility() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!operation_) return ExecutionResponsibility::None;
    std::lock_guard<std::mutex> state_lock(operation_->mutex);
    return operation_->completion_gate == CompletionGate::Closed ?
      ExecutionResponsibility::None : ExecutionResponsibility::Pending;
  }

  bool cancel() {return request_cancel().propagation == CancelPropagation::Requested;}

  OperationPtr unresolved_operation()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!operation_) return {};
    std::lock_guard<std::mutex> state_lock(operation_->mutex);
    return operation_->completion_gate == CompletionGate::Closed ? OperationPtr{} : operation_;
  }

  CancelRequestResult request_cancel()
  {
    OperationPtr operation;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      operation = operation_;
    }
    if (!operation) return {CancelPropagation::NoActiveOperation, Error::kRejected, 0,
      "cancel rejected: no active execution"};
    {
      std::lock_guard<std::mutex> lock(operation->mutex);
      if (operation->completion_gate == CompletionGate::Closed)
        return {CancelPropagation::NoActiveOperation, Error::kRejected, 0,
          "cancel rejected: execution responsibility already closed"};
    }
    operation->cancellation->cancel();
    try {
      request_stop(operation);
    } catch (const std::exception & error) {
      return {CancelPropagation::PropagationFailed, Error::kExecutionFailed, 0,
        std::string("cancel propagation exception: ") + error.what()};
    }
    // Independent interrupt errors remain in their own channel and execution
    // diagnostics; they cannot overwrite the targeted cancellation receipt.
    std::lock_guard<std::mutex> lock(operation->mutex);
    if (!operation->targeted_cancel.error.empty())
      return {CancelPropagation::PropagationFailed, Error::kExecutionFailed, 0,
        "targeted cancel propagation failed: " + operation->targeted_cancel.error};
    return {CancelPropagation::Requested, Error::kNone, 0,
      "cancel requested; backend completion and physical stop remain separate"};
  }

  template<typename Ready>
  static bool wait_ready(const OperationPtr & operation, double timeout, Ready ready)
  {
    const auto deadline = detail::steady_deadline(timeout);
    while (rclcpp::ok() && !operation->cancellation->canceled()) {
      if (Clock::now() >= deadline) break;
      if (ready()) return !operation->cancellation->canceled() && Clock::now() < deadline;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  static Result canceled_result()
  {
    return {false, Error::kCanceled, 0, "motion canceled before submission", Status::kCanceled,
      {MotionSubmission::NotSubmitted, StopEvidence::Unobserved}};
  }

  template<typename Decode>
  static Result run(
    const OperationPtr & operation, const std::shared_ptr<Client> & client,
    const typename Action::Goal & goal, double response_timeout, double grace,
    double execution_timeout, Decode decode, std::function<void()> interrupt = {})
  {
    {
      std::lock_guard<std::mutex> lock(operation->mutex);
      operation->interrupt = std::move(interrupt);
      operation->timing_context = PlanningTimingContext::current();
    }
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [operation](typename Handle::SharedPtr handle) {
        PlanningTimingContext context(operation->timing_context);
        PlanningTimer::event(rclcpp::get_logger("massage_execution_timing"),
          "trajectory_action", "goal_response",
          handle ? "uuid=" + rclcpp_action::to_string(handle->get_goal_id()) : "rejected=true");
        {
          std::lock_guard<std::mutex> lock(operation->mutex);
          operation->handle = handle;
          operation->submission_phase = handle ? SubmissionPhase::Accepted : SubmissionPhase::Rejected;
          operation->motion_submission = handle ? MotionSubmission::Submitted : MotionSubmission::NotSubmitted;
          if (!handle) {
            operation->completion_gate = CompletionGate::Closed;
            operation->backend_completion = Result{false, Error::kRejected, 0,
              "motion Goal rejected", Status::kFailed,
              {MotionSubmission::NotSubmitted, StopEvidence::Unobserved}};
          }
        }
        request_stop(operation);
      };
    const std::weak_ptr<Operation> weak_operation = operation;
    options.result_callback = [weak_operation, decode](const typename Handle::WrappedResult & wrapped) {
        const auto operation = weak_operation.lock();
        if (!operation) return;
        PlanningTimingContext context(operation->timing_context);
        const auto identity = "uuid=" + rclcpp_action::to_string(wrapped.goal_id);
        PlanningTimer::event(rclcpp::get_logger("massage_execution_timing"),
          "trajectory_action", "result_callback", identity);
        Result result = decode(wrapped);
        {
          std::lock_guard<std::mutex> lock(operation->mutex);
          // A delayed Action cannot roll back explicit same-identity recovery.
          if (operation->completion_gate == CompletionGate::Closed) return;
          if (operation->handle && wrapped.goal_id != operation->handle->get_goal_id()) return;
          operation->motion_submission = MotionSubmission::Submitted;
          result.evidence.submission = MotionSubmission::Submitted;
          if (result.stop_confirmed()) operation->completion_gate = CompletionGate::Closed;
          result.responsibility = operation->completion_gate == CompletionGate::Closed ?
            ExecutionResponsibility::None : ExecutionResponsibility::Pending;
          operation->backend_completion = result;
        }
        PlanningTimer::event(rclcpp::get_logger("massage_execution_timing"),
          "trajectory_action", "result_confirmed",
          identity + " stop_confirmed=" + std::to_string(result.stop_confirmed()));
      };

    const auto sent_at = Clock::now();
    try {
      const bool submitted = operation->cancellation->submit([&] {
          {
            std::lock_guard<std::mutex> lock(operation->mutex);
            operation->client = client;
            operation->submission_phase = SubmissionPhase::Sent;
            operation->motion_submission = MotionSubmission::Submitted;
          }
          PlanningTimer::event(rclcpp::get_logger("massage_execution_timing"),
            "trajectory_action", "submit");
          client->async_send_goal(goal, options);
        });
      if (!submitted) {
        {
          std::lock_guard<std::mutex> lock(operation->mutex);
          operation->submission_phase = SubmissionPhase::Rejected;
          operation->completion_gate = CompletionGate::Closed;
        }
        return local_return(operation, canceled_result());
      }
    } catch (const std::exception & error) {
      {
        std::lock_guard<std::mutex> lock(operation->mutex);
        if (operation->submission_phase == SubmissionPhase::Sent)
          operation->motion_submission = MotionSubmission::Unknown;
      }
      operation->cancellation->cancel();
      request_stop(operation);
      return local_return(operation, append_stop_diagnostics(operation,
        {false, Error::kExecutionFailed, 0,
        std::string("motion submission outcome unknown: ") + error.what(), Status::kFailed,
        submission_evidence(operation), ExecutionResponsibility::Pending}));
    }

    const auto response_deadline = detail::steady_deadline(response_timeout, sent_at);
    const auto result_deadline = detail::steady_deadline(execution_timeout, sent_at);
    std::optional<Clock::time_point> stopping_at;
    for (;;) {
      const auto now = Clock::now();
      std::optional<Result> result;
      bool responded, timed_out;
      {
        std::lock_guard<std::mutex> lock(operation->mutex);
        result = operation->backend_completion;
        responded = operation->submission_phase == SubmissionPhase::Accepted ||
          operation->submission_phase == SubmissionPhase::Rejected;
        timed_out = operation->local_wait_outcome == LocalWaitOutcome::TimedOut;
      }
      if (result) {
        if (timed_out) {
          result->success = false;
          result->error = Error::kTimeout;
          result->status = Status::kTimedOut;
          result->message = "motion deadline exceeded; " + result->message;
        }
        return local_return(operation, append_stop_diagnostics(operation, *result));
      }
      if (!stopping_at && !operation->cancellation->canceled() &&
        ((!responded && now >= response_deadline) || now >= result_deadline)) {
        {
          std::lock_guard<std::mutex> lock(operation->mutex);
          operation->local_wait_outcome = LocalWaitOutcome::TimedOut;
        }
        timed_out = true;
        operation->cancellation->cancel();
      }
      if (!rclcpp::ok()) operation->cancellation->cancel();
      if (operation->cancellation->canceled()) {
        if (!stopping_at) stopping_at = now;
        request_stop(operation);
        if (!rclcpp::ok() || now - *stopping_at >= std::chrono::duration<double>(grace)) {
          return local_return(operation, append_stop_diagnostics(operation,
            {false, timed_out ? Error::kTimeout : Error::kCanceled, 0,
            "motion stop unconfirmed; further execution blocked",
            timed_out ? Status::kTimedOut : Status::kCanceled, submission_evidence(operation), ExecutionResponsibility::Pending}));
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

private:
  static ExecutionEvidence submission_evidence(const OperationPtr & operation)
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    return {operation->motion_submission, operation->motion_submission == MotionSubmission::NotSubmitted ?
      StopEvidence::Unobserved : StopEvidence::Unconfirmed};
  }
  static Result local_return(const OperationPtr & operation, Result result)
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    if (operation->local_wait_outcome == LocalWaitOutcome::Waiting)
      operation->local_wait_outcome = LocalWaitOutcome::Returned;
    return result;
  }
  static std::string stop_diagnostics(const OperationPtr & operation)
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    std::string message;
    if (!operation->stop_interrupt.error.empty()) message += "stop_interrupt: " + operation->stop_interrupt.error;
    if (!operation->targeted_cancel.error.empty()) {
      if (!message.empty()) message += "; ";
      message += "targeted_cancel: " + operation->targeted_cancel.error;
    }
    return message;
  }
  static Result append_stop_diagnostics(const OperationPtr & operation, Result result)
  {
    const auto detail = stop_diagnostics(operation);
    if (!detail.empty()) result.message += "; stop_diagnostics={" + detail + "}";
    return result;
  }
  static void record_stop_failure(const OperationPtr & operation, bool interrupt,
    const std::string & reason, bool retryable)
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    auto & channel = interrupt ? operation->stop_interrupt : operation->targeted_cancel;
    if (channel.error.empty()) {
      channel.error = reason;
      RCLCPP_ERROR(rclcpp::get_logger("massage_execution_stop"), "uuid=%s channel=%s %s",
        operation->handle ? rclcpp_action::to_string(operation->handle->get_goal_id()).c_str() : "unknown",
        interrupt ? "stop_interrupt" : "targeted_cancel", reason.c_str());
    }
    if (retryable) {
      channel.sent = false;
      channel.retry_at = Clock::now() + std::chrono::milliseconds(50);
    }
  }
  static void request_stop(const OperationPtr & operation)
  {
    std::shared_ptr<Client> client;
    typename Handle::SharedPtr handle;
    std::function<void()> interrupt;
    bool send_cancel = false;
    bool send_interrupt = false;
    {
      std::lock_guard<std::mutex> lock(operation->mutex);
      if (!operation->cancellation->canceled() || operation->completion_gate == CompletionGate::Closed ||
        operation->backend_completion || !operation->handle) return;
      client = operation->client.lock();
      if (!client) return;
      handle = operation->handle;
      const auto now = Clock::now();
      if (!operation->stop_interrupt.sent && operation->interrupt &&
        operation->stop_interrupt.attempts < 3U && now >= operation->stop_interrupt.retry_at) {
        ++operation->stop_interrupt.attempts;
        operation->stop_interrupt.sent = true;
        interrupt = operation->interrupt;
        send_interrupt = true;
      }
      if (!operation->targeted_cancel.sent && operation->targeted_cancel.attempts < 3U &&
        now >= operation->targeted_cancel.retry_at) {
        ++operation->targeted_cancel.attempts;
        operation->targeted_cancel.sent = true;
        send_cancel = true;
      }
    }
    if (send_interrupt) {
      try {
        PlanningTimingContext context(operation->timing_context);
        PlanningTimer::event(rclcpp::get_logger("massage_execution_timing"),
          "trajectory_action", "stop_interrupt", "uuid=" + rclcpp_action::to_string(handle->get_goal_id()));
        interrupt();
      } catch (const std::exception & error) {
        record_stop_failure(operation, true, error.what(), true);
      } catch (...) {
        record_stop_failure(operation, true, "unknown stop interrupt exception", true);
      }
    }
    if (send_cancel) {
      try {
        PlanningTimingContext context(operation->timing_context);
        PlanningTimer::event(rclcpp::get_logger("massage_execution_timing"),
          "trajectory_action", "cancel_submit", "uuid=" + rclcpp_action::to_string(handle->get_goal_id()));
        client->async_cancel_goal(handle, [operation, goal_id = handle->get_goal_id()](auto response) {
          try {
            if (!response || response->return_code != 0) {
              record_stop_failure(operation, false, response ?
                "cancel response return_code=" + std::to_string(response->return_code) :
                "null cancel response", false);
            } else if (std::none_of(response->goals_canceling.begin(), response->goals_canceling.end(),
                [&goal_id](const auto & info) {return info.goal_id.uuid == goal_id;})) {
              record_stop_failure(operation, false,
                "cancel response does not include requested Goal uuid=" + rclcpp_action::to_string(goal_id), false);
            }
          } catch (const std::exception & error) {
            record_stop_failure(operation, false, error.what(), false);
          } catch (...) {
            record_stop_failure(operation, false, "unknown cancel response exception", false);
          }
        });
      } catch (const std::exception & error) {
        record_stop_failure(operation, false, error.what(), true);
      } catch (...) {
        record_stop_failure(operation, false, "unknown cancel submission exception", true);
      }
    }
  }
  mutable std::mutex mutex_;
  OperationPtr operation_;
};
}  // namespace massage_motion
#endif
