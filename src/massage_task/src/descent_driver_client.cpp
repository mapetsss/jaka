#include "massage_task/descent_driver_client.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <mutex>
#include <optional>
#include <random>
#include <thread>

using namespace std::chrono_literals;

namespace massage_task
{
namespace
{
using Action = DescentDriverClient::Action;
using GoalService = Action::Impl::SendGoalService;
using ResultService = Action::Impl::GetResultService;
using CancelService = Action::Impl::CancelGoalService;
using GoalClient = rclcpp::Client<GoalService>;
using ResultClient = rclcpp::Client<ResultService>;
using CancelClient = rclcpp::Client<CancelService>;
using Clock = std::chrono::steady_clock;

struct Callbacks
{
  std::mutex mutex;
  DescentDriverClient::Feedback feedback;
  bool accepted{false};
  bool abandoned{false};
};

struct Cleanup
{
  std::function<void()> close;
  ~Cleanup() {try {close();} catch (...) {}}
};

rclcpp_action::GoalUUID new_uuid()
{
  std::random_device random;
  rclcpp_action::GoalUUID id;
  for (auto & value : id) value = static_cast<std::uint8_t>(random());
  id[6] = static_cast<std::uint8_t>((id[6] & 0x0fU) | 0x40U);
  id[8] = static_cast<std::uint8_t>((id[8] & 0x3fU) | 0x80U);
  return id;
}

std::shared_ptr<CancelService::Request> cancel_request(const rclcpp_action::GoalUUID & id)
{
  if (std::all_of(id.begin(), id.end(), [](auto value) {return value == 0;}))
    throw std::invalid_argument("force descent must never cancel an unspecified UUID");
  auto request = std::make_shared<CancelService::Request>();
  request->goal_info.goal_id.uuid = id;
  // A nonzero UUID with a zero stamp selects exactly this goal. A nonzero
  // stamp could additionally cancel unrelated older goals under Action rules.
  return request;
}

void cancel_owned(const CancelClient::SharedPtr & client, const rclcpp_action::GoalUUID & id)
{
  try {
    auto request = client->async_send_request(cancel_request(id));
    // The command is dispatched; this best-effort path needs no acknowledgement.
    client->remove_pending_request(request.request_id);
  } catch (...) {}
}
}  // namespace

DescentDriverClient::DescentDriverClient(rclcpp::Node::SharedPtr node)
: node_(std::move(node)),
  callbacks_(std::make_unique<massage_motion::ExecutionCallbackExecutor>(node_)),
  goal_client_(node_->create_client<GoalService>(
      "/jaka_driver/descend_to_force/_action/send_goal", rmw_qos_profile_services_default,
      callbacks_->group())),
  result_client_(node_->create_client<ResultService>(
      "/jaka_driver/descend_to_force/_action/get_result", rmw_qos_profile_services_default,
      callbacks_->group())),
  cancel_client_(node_->create_client<CancelService>(
      "/jaka_driver/descend_to_force/_action/cancel_goal", rmw_qos_profile_services_default,
      callbacks_->group()))
{}

bool DescentDriverClient::driver_ready() const
{
  return goal_client_->service_is_ready() && result_client_->service_is_ready() &&
    cancel_client_->service_is_ready();
}

DescentDriverClient::Outcome DescentDriverClient::run(double target_force_n,
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation, Feedback feedback)
{
  Outcome outcome;
  auto callbacks = std::make_shared<Callbacks>();
  callbacks->feedback = std::move(feedback);
  if (!cancellation) cancellation = std::make_shared<massage_motion::ExecutionCancellation>();
  const auto context = node_->get_node_base_interface()->get_context();
  bool dispatched = false;
  rclcpp_action::GoalUUID id{};
  std::optional<GoalClient::SharedFutureAndRequestId> accepted;
  std::optional<ResultClient::FutureAndRequestId> finished;
  std::optional<CancelClient::FutureAndRequestId> cancel;
  rclcpp::Subscription<Action::Impl::FeedbackMessage>::SharedPtr feedback_subscription;
  rclcpp::Subscription<Action::Impl::GoalStatusMessage>::SharedPtr status_subscription;
  Cleanup cleanup{[&] {
      bool abandoned;
      {
        // Also wait for a currently running user feedback callback before return.
        std::lock_guard<std::mutex> lock(callbacks->mutex);
        callbacks->feedback = {};
        abandoned = callbacks->abandoned;
      }
      // Keep an unknown admission callback alive: a late accepted reply must
      // still trigger cancellation of this UUID, even after the local return.
      if (accepted && !abandoned) goal_client_->remove_pending_request(accepted->request_id);
      if (finished) result_client_->remove_pending_request(finished->request_id);
      if (cancel) cancel_client_->remove_pending_request(cancel->request_id);
    }};
  const auto unknown = [&](const std::string & message) {
      outcome.command_outcome_unknown = true;
      // An untrusted payload is not stopped/pose evidence, including any future
      // result metadata. Start from the generated message's safe defaults.
      outcome.result = Action::Result();
      outcome.result.success = false;
      outcome.result.recovery_required = true;
      outcome.result.error_code = "DRIVER_OUTCOME_UNKNOWN";
      outcome.result.message = message;
      {
        std::lock_guard<std::mutex> lock(callbacks->mutex);
        callbacks->abandoned = true;
        outcome.driver_accepted = outcome.driver_accepted || callbacks->accepted;
      }
      cancel_owned(cancel_client_, id);
    };

  try {
    if (!std::isfinite(target_force_n) || target_force_n <= 0.0 || target_force_n >= 13.0) {
      outcome.result.error_code = "INVALID_TARGET_FORCE";
      outcome.result.message = "target force must be finite and in (0, 13) N";
      return outcome;
    }
    const auto discovery_deadline = Clock::now() + 5s;
    while (true) {
      if (cancellation->canceled()) {
        outcome.result.error_code = "CANCELED";
        outcome.result.message = "canceled before driver dispatch";
        return outcome;
      }
      if (!rclcpp::ok(context)) {
        outcome.result.error_code = "CONTEXT_SHUTDOWN";
        outcome.result.message = "ROS context closed before driver dispatch";
        return outcome;
      }
      if (driver_ready()) break;
      if (Clock::now() >= discovery_deadline) {
        outcome.result.error_code = "DRIVER_UNAVAILABLE";
        outcome.result.message = "driver descend_to_force action unavailable";
        return outcome;
      }
      std::this_thread::sleep_for(20ms);
    }

    // Owning the UUID before dispatch makes cancellation independent of a
    // delayed/lost SendGoal response. No second goal or SDK connection is made.
    id = new_uuid();
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = callbacks_->group();
    feedback_subscription = node_->create_subscription<Action::Impl::FeedbackMessage>(
      "/jaka_driver/descend_to_force/_action/feedback", 10,
      [callbacks, id, logger = node_->get_logger()](
        const Action::Impl::FeedbackMessage::ConstSharedPtr value) {
        if (value->goal_id.uuid != id) return;
        std::lock_guard<std::mutex> lock(callbacks->mutex);
        callbacks->accepted = true;
        if (!callbacks->feedback) return;
        try {callbacks->feedback(value->feedback);}
        catch (const std::exception & error) {
          RCLCPP_ERROR(logger, "force descent feedback callback failed: %s", error.what());
        } catch (...) {
          RCLCPP_ERROR(logger, "force descent feedback callback failed");
        }
      }, subscription_options);
    status_subscription = node_->create_subscription<Action::Impl::GoalStatusMessage>(
      "/jaka_driver/descend_to_force/_action/status", rclcpp::QoS(1).transient_local(),
      [callbacks, id](const Action::Impl::GoalStatusMessage::ConstSharedPtr value) {
        for (const auto & status : value->status_list) {
          if (status.goal_info.goal_id.uuid != id ||
            status.status == action_msgs::msg::GoalStatus::STATUS_UNKNOWN) continue;
          std::lock_guard<std::mutex> lock(callbacks->mutex);
          callbacks->accepted = true;
        }
      }, subscription_options);
    auto request = std::make_shared<GoalService::Request>();
    request->goal_id.uuid = id;
    request->goal.target_force_n = target_force_n;
    const std::weak_ptr<CancelClient> weak_cancel = cancel_client_;
    const auto sent_at = Clock::now();
    if (!cancellation->submit([&] {
          dispatched = true;
          accepted.emplace(goal_client_->async_send_request(request,
            [callbacks, id, weak_cancel](GoalClient::SharedFuture response) {
              const auto value = response.get();
              if (!value) return;
              bool abandoned;
              {
                std::lock_guard<std::mutex> lock(callbacks->mutex);
                callbacks->accepted = callbacks->accepted || value->accepted;
                abandoned = callbacks->abandoned;
              }
              if (abandoned && value->accepted) {
                if (const auto client = weak_cancel.lock()) cancel_owned(client, id);
              }
            }));
        })) {
      outcome.result.error_code = "CANCELED";
      outcome.result.message = "canceled before driver dispatch";
      return outcome;
    }

    bool admission_processed = false;
    bool cancel_acknowledged = false;
    std::optional<Clock::time_point> canceled_at;
    auto cancel_sent_at = Clock::time_point{};
    auto retry_cancel_at = Clock::time_point{};
    for (;;) {
      const auto now = Clock::now();
      if (!admission_processed && accepted->wait_for(0ms) == std::future_status::ready) {
        admission_processed = true;
        const auto response = accepted->get();
        if (!response) {unknown("driver returned no admission receipt"); return outcome;}
        if (!response->accepted) {
          {
            // Read all same-UUID evidence at this decision, rather than using
            // the previous loop's projection of concurrent feedback/status.
            std::lock_guard<std::mutex> lock(callbacks->mutex);
            outcome.driver_accepted = outcome.driver_accepted || callbacks->accepted;
          }
          if (outcome.driver_accepted) {
            unknown("driver rejected a UUID it had already acknowledged");
          } else {
            outcome.result.error_code = "DRIVER_REJECTED";
            outcome.result.message = "driver rejected request; check control ownership and force admission";
          }
          return outcome;
        }
        outcome.driver_accepted = true;
      }
      {
        std::lock_guard<std::mutex> lock(callbacks->mutex);
        outcome.driver_accepted = outcome.driver_accepted || callbacks->accepted;
      }
      if (finished && finished->wait_for(0ms) == std::future_status::ready) {
        const auto response = finished->get();
        if (!response) {unknown("driver returned no terminal receipt"); return outcome;}
        outcome.result = response->result;
        const auto status = response->status;
        if (status != action_msgs::msg::GoalStatus::STATUS_SUCCEEDED &&
          status != action_msgs::msg::GoalStatus::STATUS_CANCELED &&
          status != action_msgs::msg::GoalStatus::STATUS_ABORTED)
        {
          unknown("driver has no terminal result for the dispatched UUID; execution outcome is unknown");
          return outcome;
        }
        outcome.driver_accepted = true;
        if (status != action_msgs::msg::GoalStatus::STATUS_SUCCEEDED) outcome.result.success = false;
        if (outcome.result.success && (outcome.result.recovery_required || !outcome.result.stop_confirmed ||
          !outcome.result.actual_pose_valid || !outcome.result.target_reached))
        {
          outcome.result.success = false;
          outcome.result.error_code = "DRIVER_RECEIPT_INVALID";
          outcome.result.message = outcome.result.recovery_required ?
            "driver success retains recovery responsibility" :
            "success lacks stopped measured target pose";
          outcome.result.recovery_required = true;
        }
        return outcome;
      }
      if (!rclcpp::ok(context)) {
        unknown("ROS context closed after driver dispatch; execution outcome is unknown");
        return outcome;
      }
      if (!driver_ready()) {
        unknown("driver disappeared before its terminal receipt; execution outcome is unknown");
        return outcome;
      }
      const bool canceled = cancellation->canceled();
      if (canceled) {
        if (!canceled_at) canceled_at = now;
        // This bounds only stop-receipt communication after explicit cancel;
        // it is never an execution deadline and cannot establish that motion stopped.
        if (now - *canceled_at >= 5s) {
          unknown("cancellation has no terminal stop receipt; execution outcome is unknown");
          return outcome;
        }
        if (cancel && cancel->wait_for(0ms) == std::future_status::ready) {
          const auto response = cancel->get();
          cancel_acknowledged = response && response->return_code == CancelService::Response::ERROR_NONE &&
            std::any_of(response->goals_canceling.begin(), response->goals_canceling.end(),
              [&id](const auto & goal) {return goal.goal_id.uuid == id;});
          if (cancel_acknowledged) outcome.driver_accepted = true;
          cancel.reset();
          retry_cancel_at = now + 100ms;
        }
        if (cancel && now - cancel_sent_at >= 100ms) {
          cancel_client_->remove_pending_request(cancel->request_id);
          cancel.reset();
          retry_cancel_at = now;
        }
        if (!cancel_acknowledged && !cancel && now >= retry_cancel_at) {
          cancel.emplace(cancel_client_->async_send_request(cancel_request(id)));
          cancel_sent_at = now;
        }
      }
      // A known UUID permits GetResult even when the admission response is lost.
      // After admission silence, this is a read, never a resend or motion deadline.
      if (!finished && (outcome.driver_accepted || canceled || now - sent_at >= 5s)) {
        auto result_request = std::make_shared<ResultService::Request>();
        result_request->goal_id.uuid = id;
        finished.emplace(result_client_->async_send_request(result_request));
      }
      if (finished) finished->wait_for(20ms); else accepted->wait_for(20ms);
    }
  } catch (const std::exception & error) {
    if (dispatched) unknown(error.what());
    else {
      outcome.result.success = false;
      outcome.result.error_code = "DESCENT_CLIENT_EXCEPTION";
      outcome.result.message = error.what();
    }
  } catch (...) {
    if (dispatched) unknown("non-standard exception during driver transaction");
    else {
      outcome.result.success = false;
      outcome.result.error_code = "DESCENT_CLIENT_EXCEPTION";
      outcome.result.message = "non-standard exception before driver dispatch";
    }
  }
  return outcome;
}
}  // namespace massage_task
