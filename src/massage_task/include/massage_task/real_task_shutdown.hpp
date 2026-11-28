#ifndef MASSAGE_TASK__REAL_TASK_SHUTDOWN_HPP_
#define MASSAGE_TASK__REAL_TASK_SHUTDOWN_HPP_

#include <iomanip>
#include <sstream>

#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/motion_flow.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace massage_task::real
{
// The main thread polls with the executor and Action servers alive. Callbacks only
// close admission/acknowledge delivery; they never stop hardware or join workers.
class RealTaskShutdown
{
public:
  using ConfirmStop = std::function<FlowResult(int64_t)>;
  RealTaskShutdown(rclcpp::Node::SharedPtr node, std::shared_ptr<MotionFlow> flow,
                   std::function<bool()> finish, ConfirmStop confirm_stop,
                   std::string session_id = {}, std::string endpoint = {},
                   ConfirmStop confirm_completion = {}, std::function<FlowResult()> check_ready = {})
  : flow_(std::move(flow)), finish_(std::move(finish)), confirm_stop_(std::move(confirm_stop)),
    confirm_completion_(std::move(confirm_completion)), session_id_(std::move(session_id)),
    endpoint_(std::move(endpoint)), check_ready_(std::move(check_ready))
  {
    if (!session_id_.empty())
    {
      if (session_id_.size() != 32 || session_id_.find_first_not_of("0123456789abcdef") !=
          std::string::npos || (endpoint_ != "/massage_task/press" &&
          endpoint_ != "/massage_task/push" && endpoint_ != "/massage_task/knead" &&
          endpoint_ != "/massage_task/descend_to_force"))
        throw std::invalid_argument("managed task requires a Goal UUID and one module endpoint");
      const auto prefix = "/massage_task/session_" + session_id_;
      ready_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      ready_ = node->create_service<std_srvs::srv::Trigger>(prefix + "/ready",
          [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                 const std::shared_ptr<std_srvs::srv::Trigger::Response> response)
          {
            response->success = false;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              const auto refusal = readiness_refusal();
              if (!refusal.empty())
              {
                response->message = session_id_ + "; " + refusal;
                return;
              }
            }
            FlowResult result;
            try
            {
              if (check_ready_)
                result = check_ready_();
              else
                result.message = "feedback readiness check unavailable";
            }
            catch (const std::exception &e)
            {
              result.message = e.what();
            }
            catch (...)
            {
              result.message = "feedback readiness check failed: unknown exception";
            }
            // Never wait for STATE with the shutdown mutex held. Recheck cancellation
            // and admission after the read; no successful readiness is cached here.
            std::lock_guard<std::mutex> lock(mutex_);
            const auto refusal = readiness_refusal();
            if (!refusal.empty())
            {
              response->message = session_id_ + "; " + refusal;
              return;
            }
            response->success = result.success;
            response->message = result.success ? session_id_ : session_id_ + "; " + result.message;
          }, rmw_qos_profile_services_default, ready_group_);
      received_ = node->create_service<std_srvs::srv::Trigger>(prefix + "/result_received",
          [this](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service,
                 const std::shared_ptr<rmw_request_id_t> header,
                 const std::shared_ptr<std_srvs::srv::Trigger::Request>)
          {
            std::lock_guard<std::mutex> lock(mutex_);
            std_srvs::srv::Trigger::Response response;
            response.success = state_ != State::kExiting;
            response.message = session_id_;
            service->send_response(*header, response);
            if (!response.success)
              return;
            result_received_ = true;
            if (state_ == State::kRunning)
            {
              flow_->close();
              requested_after_ns_ = massage_msgs::host_clock::monotonic_ns();
              state_ = State::kCompleted;
            }
          });
    }
    service_ = node->create_service<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow",
        [this](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service,
               const std::shared_ptr<rmw_request_id_t> header,
               const std::shared_ptr<std_srvs::srv::Trigger::Request>)
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto requested_at = massage_msgs::host_clock::monotonic_ns();
          std_srvs::srv::Trigger::Response response;
          response.success = state_ != State::kExiting;
          response.message = response.success ?
              "cancel processed; new tasks disabled; awaiting stop_move, confirmed stop and "
              "action cleanup before task-node exit" : "task-node exit already confirmed";
          if (response.success)
            flow_->close();
          service->send_response(*header, response);
          if (response.success && state_ != State::kCanceling)
          {
            // Cancellation overrides normal completion. Repeats keep its first boundary.
            requested_after_ns_ = requested_at;
            state_ = State::kCanceling;
          }
        });
  }

  bool admit(const std::string &endpoint, const rclcpp_action::GoalUUID &id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != State::kRunning || flow_->closing())
      return false;
    if (session_id_.empty())
      return true;
    std::ostringstream identity;
    for (const auto byte : id)
      identity << std::hex << std::setfill('0') << std::setw(2) << unsigned(byte);
    if (goal_claimed_ || endpoint != endpoint_ || identity.str() != session_id_)
      return false;
    goal_claimed_ = true;
    return true;
  }

  FlowResult poll()
  {
    State state;
    int64_t requested_after;
    bool delivered;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state = state_;
      requested_after = requested_after_ns_;
      delivered = session_id_.empty() || !goal_claimed_ || result_received_;
    }
    if (state == State::kExiting)
    {
      FlowResult result;
      result.success = true;
      result.message = "task-node exit already confirmed";
      return result;
    }
    if (state == State::kRunning)
      return FlowResult{};
    bool finished = false;
    // Continue independent review even when cleanup/recovery/delivery prevents exit.
    FlowResult result;
    try
    {
      finished = finish_();
      result = state == State::kCanceling ? confirm_stop_(requested_after) :
          (confirm_completion_ ? confirm_completion_(requested_after) : FlowResult{});
    }
    catch (const std::exception &e)
    {
      result.error = FlowError::kPrecondition;
      result.message = std::string("task shutdown review failed; node retained: ") + e.what();
      return result;
    }
    catch (...)
    {
      result.error = FlowError::kPrecondition;
      result.message = "task shutdown review failed; node retained: unknown exception";
      return result;
    }
    if (!finished || !delivered)
    {
      result.success = false;
      result.error = FlowError::kPrecondition;
      result.message += "; waiting for client result receipt, Action terminal publication, "
                        "worker cleanup, confirmed task stop and unresolved recovery responsibility";
    }
    if (result.success)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // A cancellation received during the read requires its own later stop receipt.
      if (state_ != state || requested_after_ns_ != requested_after)
      {
        result.success = false;
        result.error = FlowError::kPrecondition;
        result.message = "shutdown request changed during review; awaiting current stop evidence";
      }
      else
        state_ = State::kExiting;
    }
    return result;
  }

private:
  // Requires mutex_. This only checks software admission, never feedback.
  std::string readiness_refusal() const
  {
    if (state_ != State::kRunning || flow_->closing())
      return "TASK_ADMISSION_CLOSED";
    if (goal_claimed_)
      return "TASK_GOAL_ALREADY_CLAIMED";
    if (flow_->blocked())
      return "MOTION_FLOW_BLOCKED: unresolved recovery responsibility";
    return {};
  }

  enum class State
  {
    kRunning,
    kCompleted,
    kCanceling,
    kExiting
  };
  std::shared_ptr<MotionFlow> flow_;
  std::function<bool()> finish_;
  ConfirmStop confirm_stop_;
  ConfirmStop confirm_completion_;
  std::string session_id_;
  std::string endpoint_;
  std::function<FlowResult()> check_ready_;
  std::mutex mutex_;
  State state_{State::kRunning};
  int64_t requested_after_ns_{0};
  bool goal_claimed_{false};
  bool result_received_{false};
  rclcpp::CallbackGroup::SharedPtr ready_group_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_, ready_, received_;
};
}  // namespace massage_task::real
#endif  // MASSAGE_TASK__REAL_TASK_SHUTDOWN_HPP_
