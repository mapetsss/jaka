#pragma once

#include <chrono>
#include <atomic>
#include <cstdint>
#include <string>
#include <utility>
#include "rclcpp/rclcpp.hpp"

namespace massage_motion
{
// 任务身份沿当前线程的同步调用传播，作用域退出后恢复上层身份。
class PlanningTimingContext
{
public:
  explicit PlanningTimingContext(std::string identity)
  : previous_(std::move(identity_)) {identity_ = std::move(identity);}
  ~PlanningTimingContext() {identity_ = std::move(previous_);}
  PlanningTimingContext(const PlanningTimingContext &) = delete;
  PlanningTimingContext & operator=(const PlanningTimingContext &) = delete;
  static const std::string & current() {return identity_;}
private:
  std::string previous_;
  inline static thread_local std::string identity_;
};

// 使用单调墙钟计时，与 ROS/仿真时间无关；嵌套阶段耗时不能相加当总耗时。
class PlanningTimer
{
public:
  PlanningTimer(rclcpp::Logger logger, std::string scope)
  : logger_(logger), scope_(std::move(scope)), context_(PlanningTimingContext::current()),
    start_(Clock::now()), last_(start_), id_(++next_id_), parent_(current_id_)
  {
    current_id_ = id_;
    log("begin", start_, 0.0);
  }
  void mark(const char * phase)
  {
    const auto now = Clock::now();
    log(phase, now, milliseconds(now - last_));
    last_ = now;
  }
  ~PlanningTimer()
  {
    const auto now = Clock::now();
    log("total", now, milliseconds(now - start_));
    current_id_ = parent_;
  }
  PlanningTimer(const PlanningTimer &) = delete;
  PlanningTimer & operator=(const PlanningTimer &) = delete;
  static void event(rclcpp::Logger logger, const std::string & scope,
    const char * event, const std::string & details = {})
  {
    RCLCPP_INFO(logger,
      "TASK TIMING: context=%s scope=%s event=%s steady_ns=%lld parent=%llu %s",
      PlanningTimingContext::current().c_str(), scope.c_str(), event,
      static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count()),
      static_cast<unsigned long long>(current_id_), details.c_str());
  }
private:
  using Clock = std::chrono::steady_clock;
  static double milliseconds(Clock::duration elapsed)
  {return std::chrono::duration<double, std::milli>(elapsed).count();}
  void log(const char * phase, Clock::time_point now, double elapsed) const
  {
    RCLCPP_INFO(logger_,
      "PLANNING TIMING: scope=%s phase=%s wall_ms=%.3f context=%s "
      "id=%llu parent=%llu steady_ns=%lld",
      scope_.c_str(), phase, elapsed, context_.c_str(),
      static_cast<unsigned long long>(id_), static_cast<unsigned long long>(parent_),
      static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count()));
  }
  rclcpp::Logger logger_;
  std::string scope_;
  std::string context_;
  Clock::time_point start_, last_;
  std::uint64_t id_, parent_;
  inline static std::atomic<std::uint64_t> next_id_{0U};
  inline static thread_local std::uint64_t current_id_{0U};
};
}
