#ifndef MASSAGE_TASK_DEMO_REAL_READINESS_GATE_HPP_
#define MASSAGE_TASK_DEMO_REAL_READINESS_GATE_HPP_

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "massage_msgs/robot_state_evidence.hpp"
#include "massage_motion/execution_types.hpp"

class RealReadinessGateState
{
public:
  struct CheckResult
  {
    massage_motion::ExecutionValidationResult validation;
    double waited_seconds{0.0};
    std::string snapshot;
  };

  RealReadinessGateState(double timeout, double maximum_feedback_age)
  : timeout_(timeout), maximum_feedback_age_(maximum_feedback_age) {}

  void update(const massage_msgs::msg::RobotMsg & message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto id=massage_msgs::robot_identity(message);
    identity_fault_ |= (!identity_.empty() && identity_!=id) || message.feedback_sequence<batch_;
    if(identity_.empty())identity_=id;
    batch_=message.feedback_sequence;
    safety_fault_ |= massage_msgs::robot_safety_fault(message) ||
      (checking_ && (message.power_state!=1 || message.servo_state!=1));
    latest_ = message;
    received_at_ = std::chrono::steady_clock::now();
    ++sequence_;
    condition_.notify_all();
  }

  CheckResult check(
    const std::shared_ptr<massage_motion::ExecutionCancellation> & cancellation = nullptr)
  {
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started + std::chrono::duration<double>(timeout_);
    std::unique_lock<std::mutex> lock(mutex_);
    checking_=true;
    struct CheckScope {bool &active;~CheckScope(){active=false;}} scope{checking_};
    const auto initial_sequence = sequence_;
    while (true)
    {
      const auto now = std::chrono::steady_clock::now();
      const double age = sequence_ == 0U ? std::numeric_limits<double>::infinity() :
        std::chrono::duration<double>(now - received_at_).count();
      const double waited = std::chrono::duration<double>(now - started).count();
      const auto snapshot = describe(age);

      if (cancellation && cancellation->canceled())
      {
        return {{false, massage_motion::ExecutionError::kCanceled,
          "canceled while waiting for fresh idle robot state: " + snapshot}, waited, snapshot};
      }

      const bool source_fresh=massage_msgs::robot_source_fresh(latest_,massage_msgs::host_clock::monotonic_ns(),
        massage_msgs::FeedbackTimingPolicy::nanoseconds(maximum_feedback_age_));
      if(identity_fault_ || safety_fault_)return {{false,massage_motion::ExecutionError::kRejected,
        "robot safety/identity fault latched: "+snapshot},waited,snapshot};
      // 电源、伺服、碰撞及明确故障状态异常时必须拒绝，不得等待其自行消失后继续。
      if (sequence_ > 0U && age <= maximum_feedback_age_ && source_fresh &&
        (latest_.power_state != 1 || latest_.servo_state != 1 ||
        latest_.collision_state != 0 ||
        (latest_.motion_state != 0 && latest_.motion_state != 3)))
      {
        return {{false, massage_motion::ExecutionError::kRejected,
          "robot safety state abnormal: " + snapshot}, waited, snapshot};
      }
      if (sequence_ > initial_sequence && age <= maximum_feedback_age_ && source_fresh &&
        latest_.motion_state == 0)
      {
        return {{true, massage_motion::ExecutionError::kNone, "real robot ready"},
          waited, snapshot};
      }
      if (now >= deadline)
      {
        return {{false, massage_motion::ExecutionError::kRejected,
          "timed out waiting for fresh idle robot state: " + snapshot},
          waited, snapshot};
      }
      const auto observed_sequence = sequence_;
      // The shared cancellation token has no notification callback. Sleep on the
      // feedback condition with a bounded cancellation poll; never hold its mutex
      // while waiting, and never require fresh feedback to observe cancellation.
      const auto wake = cancellation ?
        std::min(deadline, now + std::chrono::duration<double>(0.02)) : deadline;
      condition_.wait_until(lock, wake, [&]() {
        return sequence_ > observed_sequence || (cancellation && cancellation->canceled());
      });
    }
  }

private:
  std::string describe(double age) const
  {
    if (sequence_ == 0U) return "no /jaka_driver/robot_states feedback";
    return "power=" + std::to_string(latest_.power_state) +
      ", servo=" + std::to_string(latest_.servo_state) +
      ", motion=" + std::to_string(latest_.motion_state) +
      ", collision=" + std::to_string(latest_.collision_state) +
      ", age=" + std::to_string(age) + " s, sequence=" +
      std::to_string(sequence_);
  }

  const double timeout_;
  const double maximum_feedback_age_;
  std::mutex mutex_;
  std::condition_variable condition_;
  massage_msgs::msg::RobotMsg latest_;
  std::chrono::steady_clock::time_point received_at_{};
  std::size_t sequence_{0U};
  std::string identity_;
  uint64_t batch_{0};
  bool identity_fault_{false},safety_fault_{false},checking_{false};
};

#endif  // MASSAGE_TASK_DEMO_REAL_READINESS_GATE_HPP_
