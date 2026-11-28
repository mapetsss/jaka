#pragma once
// RPC surface only. No lifecycle state, cancellation policy or decoder lives here.
// The actual rclcpp_action namespace and dynamic-library symbols stay untouched.
#include "hooks.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include <functional>
#include <memory>
#include <stdexcept>

namespace a1_test_rpc {
template<class Action> class Handle {
public:
  using SharedPtr = std::shared_ptr<Handle>;
  struct WrappedResult {
    rclcpp_action::GoalUUID goal_id{};
    rclcpp_action::ResultCode code{rclcpp_action::ResultCode::UNKNOWN};
    std::shared_ptr<typename Action::Result> result;
  };
  explicit Handle(rclcpp_action::GoalUUID uuid) : uuid_(uuid) {}
  const rclcpp_action::GoalUUID & get_goal_id() const {return uuid_;}
private:
  rclcpp_action::GoalUUID uuid_;
};

template<class Action> class Client {
public:
  using GoalHandle = Handle<Action>;
  using CancelResponse = action_msgs::srv::CancelGoal::Response;
  using CancelCallback = typename rclcpp_action::Client<Action>::CancelCallback;
  struct SendGoalOptions {
    std::function<void(typename GoalHandle::SharedPtr)> goal_response_callback;
    std::function<void(const typename GoalHandle::WrappedResult &)> result_callback;
  };
  explicit Client(const rclcpp_action::GoalUUID & uuid)
  : handle(std::make_shared<GoalHandle>(uuid)), result(std::make_shared<typename Action::Result>()),
    cancel_response(std::make_shared<CancelResponse>())
  {
    action_msgs::msg::GoalInfo info;
    info.goal_id.uuid = uuid;
    cancel_response->goals_canceling.push_back(info);
  }
  void async_send_goal(const typename Action::Goal &, const SendGoalOptions & options)
  {
    a1_bench::check_thread();
    // Never invoke callbacks under ExecutionCancellation::submit's mutex.
    state_bench::Pause fixture;
    options_ = options;
    ++sends;
    a1_bench::record("send_goal", handle->get_goal_id());
    if (throw_after_send) throw std::runtime_error("a1 injected ambiguous send outcome");
  }
  void async_cancel_goal(typename GoalHandle::SharedPtr target, CancelCallback callback = nullptr)
  {
    a1_bench::check_thread();
    state_bench::Pause fixture;
    if (!target || target->get_goal_id() != handle->get_goal_id())
      throw std::runtime_error("a1 double received a foreign cancel identity");
    ++cancel_attempts;
    last_cancel = state_bench::Clock::now();
    a1_bench::record("cancel_goal", target->get_goal_id());
    if (cancel_attempts <= cancel_throws)
      throw std::runtime_error("a1 injected targeted cancel send failure");
    cancel_callback_ = std::move(callback);
    cancel_pending = true;
  }
  void deliver_acceptance()
  {
    a1_bench::check_thread();
    if (!options_.goal_response_callback || accepted)
      throw std::runtime_error("a1 acceptance delivery missing callback or duplicated");
    {
      state_bench::Pause fixture;
      accepted = true;
      a1_bench::record("goal_response", handle->get_goal_id());
    }
    options_.goal_response_callback(handle); // Pause ended: actual production lambda.
  }
  void deliver_cancel_receipt()
  {
    a1_bench::check_thread();
    if (!cancel_pending || !cancel_callback_)
      throw std::runtime_error("a1 cancel receipt has no pending RPC");
    {
      state_bench::Pause fixture;
      cancel_pending = false;
      a1_bench::record("cancel_response", handle->get_goal_id(), cancel_response->return_code);
    }
    cancel_callback_(cancel_response); // Actual original cancel-response lambda.
  }
  void deliver_result(rclcpp_action::ResultCode code)
  {
    a1_bench::check_thread();
    if (!options_.result_callback || !accepted || result_delivered)
      throw std::runtime_error("a1 result delivery has invalid transport ordering");
    typename GoalHandle::WrappedResult wrapped;
    {
      state_bench::Pause fixture;
      wrapped.goal_id = handle->get_goal_id(); wrapped.code = code; wrapped.result = result;
      result_delivered = true;
      a1_bench::record("backend_result", wrapped.goal_id, static_cast<int>(code));
    }
    options_.result_callback(wrapped); // Decoder is NativeActionLifecycle production code.
  }

  typename GoalHandle::SharedPtr handle;
  std::shared_ptr<typename Action::Result> result;
  std::shared_ptr<CancelResponse> cancel_response;
  unsigned sends{}, cancel_attempts{}, cancel_throws{};
  state_bench::Clock::time_point last_cancel{};
  bool throw_after_send{}, accepted{}, result_delivered{}, cancel_pending{};
private:
  SendGoalOptions options_;
  CancelCallback cancel_callback_;
};
}  // namespace a1_test_rpc
