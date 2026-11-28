#ifndef MASSAGE_JAKA__CABINET_TABLE_CLIENT_HPP_
#define MASSAGE_JAKA__CABINET_TABLE_CLIENT_HPP_
#include "massage_msgs/action/execute_point_table.hpp"
#include "massage_msgs/srv/get_rapid_rate.hpp"
#include "massage_motion/execution_callback_executor.hpp"
#include "massage_motion/execution_cancellation.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <mutex>
#include <cmath>

namespace massage_jaka
{
class CabinetTableClient
{
public:
  using Action = massage_msgs::action::ExecutePointTable;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  explicit CabinetTableClient(rclcpp::Node::SharedPtr node)
    : callbacks_(node), client_(rclcpp_action::create_client<Action>(
          node, "/jaka_driver/execute_point_table", callbacks_.group()))
  {
    limits_ = node->create_client<massage_msgs::srv::GetRapidRate>(
        "/jaka_driver/get_rapid_rate", rmw_qos_profile_services_default, callbacks_.group());
  }
  double linear_limit_mm_s()
  {
    if (!limits_->wait_for_service(std::chrono::seconds(3)))
      throw std::runtime_error("cabinet approach limit service unavailable");
    auto pending = limits_->async_send_request(std::make_shared<massage_msgs::srv::GetRapidRate::Request>());
    if (pending.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
    {
      limits_->remove_pending_request(pending);
      throw std::runtime_error("cabinet approach limit read timed out");
    }
    const auto response = pending.get();
    if (!response->success || !response->approach_limit_valid ||
        !std::isfinite(response->rapid_rate) || response->rapid_rate <= 0 || response->rapid_rate > 1 ||
        !std::isfinite(response->approach_linear_speed_limit_mm_s) || response->approach_linear_speed_limit_mm_s <= 0)
      throw std::runtime_error("cabinet approach limit/rapid rate invalid");
    return response->approach_linear_speed_limit_mm_s * response->rapid_rate;
  }
  Action::Result run(const Action::Goal &goal, std::function<bool()> canceled,
                    std::function<void(const Action::Feedback &)> progress)
  {
    Action::Result failure;
    failure.error_code = "CABINET_TRANSPORT_UNKNOWN";
    failure.recovery_required = true;
    const auto not_submitted = [&]() {
      failure.error_code = "CANCELED_BEFORE_SUBMISSION";
      failure.recovery_required = false;
      failure.message = "canceled before sending the complete-table Goal";
      return failure;
    };
    if (canceled()) return not_submitted();
    if (!client_->wait_for_action_server(std::chrono::seconds(3)))
    {
      failure.error_code = "CABINET_SERVER_UNAVAILABLE";
      failure.recovery_required = false;
      return failure;
    }
    struct Admission
    {
      std::mutex mutex;
      bool abandoned{false};
      Handle::SharedPtr handle;
      std::function<void(const Action::Feedback &)> progress;
    };
    auto admission = std::make_shared<Admission>();
    admission->progress = std::move(progress);
    struct ClearFeedback
    {
      std::shared_ptr<Admission> state;
      ~ClearFeedback() { std::lock_guard<std::mutex> lock(state->mutex); state->progress = {}; }
    } clear{admission};
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    const std::weak_ptr<rclcpp_action::Client<Action>> client = client_;
    options.goal_response_callback = [admission, client](Handle::SharedPtr handle) {
      std::lock_guard<std::mutex> lock(admission->mutex);
      admission->handle = handle;
      if (admission->abandoned && handle)
        if (const auto current = client.lock()) current->async_cancel_goal(handle);
    };
    options.feedback_callback = [admission](Handle::SharedPtr, const std::shared_ptr<const Action::Feedback> feedback) {
      std::lock_guard<std::mutex> lock(admission->mutex);
      if (admission->progress) admission->progress(*feedback);
    };
    if (canceled()) return not_submitted();
    auto sent = client_->async_send_goal(goal, options);
    if (sent.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
    {
      std::lock_guard<std::mutex> lock(admission->mutex);
      admission->abandoned = true;
      if (admission->handle)
        client_->async_cancel_goal(admission->handle);
      failure.message = "admission unknown; a late acceptance is canceled and never resubmitted";
      return failure;
    }
    const auto handle = sent.get();
    if (!handle)
    {
      failure.error_code = "CABINET_GOAL_REJECTED";
      failure.recovery_required = false;
      return failure;
    }
    auto finished = client_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration<double>(goal.points.size() * .008 + 15.0);
    bool cancel_sent = false;
    while (finished.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready)
    {
      if (canceled() && !cancel_sent)
      {
        client_->async_cancel_goal(handle);
        cancel_sent = true;
      }
      if (std::chrono::steady_clock::now() >= deadline)
      {
        if (!cancel_sent) client_->async_cancel_goal(handle);
        failure.message = "cabinet result timeout; physical outcome remains unknown";
        return failure;
      }
    }
    const auto result = finished.get();
    if (!result.result)
      return failure;
    auto value = *result.result;
    value.success = value.success && result.code == rclcpp_action::ResultCode::SUCCEEDED;
    return value;
  }
private:
  rclcpp::Client<massage_msgs::srv::GetRapidRate>::SharedPtr limits_;
  massage_motion::ExecutionCallbackExecutor callbacks_;
  rclcpp_action::Client<Action>::SharedPtr client_;
};
}  // namespace massage_jaka
#endif
