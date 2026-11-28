#ifndef MASSAGE_MOTION__PLANNING_BUDGET_HPP_
#define MASSAGE_MOTION__PLANNING_BUDGET_HPP_

#include <algorithm>
#include <chrono>
#include <future>
#include "massage_motion/planning_reuse_scope.hpp"
#include "massage_motion/steady_deadline.hpp"

namespace massage_motion
{
// 嵌套规划共用父调用期限；不改变 IK 复用代次，只在当前同步线程生效。
class PlanningDeadlineScope
{
public:
  explicit PlanningDeadlineScope(double remaining) : previous_(deadline_)
  {deadline_ = std::min(previous_, detail::steady_deadline(remaining));}
  ~PlanningDeadlineScope() {deadline_ = previous_;}
  PlanningDeadlineScope(const PlanningDeadlineScope &) = delete;
  PlanningDeadlineScope & operator=(const PlanningDeadlineScope &) = delete;
  static double remaining()
  {return std::max(0.0, std::chrono::duration<double>(deadline_ - Clock::now()).count());}
  static bool expired() {return Clock::now() >= deadline_;}
private:
  using Clock = std::chrono::steady_clock;
  Clock::time_point previous_;
  inline static thread_local Clock::time_point deadline_{Clock::time_point::max()};
};

// 从进入 plan 起计算总预算，服务发现、反馈和规划响应共用剩余时间。
// 等待采用短轮询以响应上层规划取消；本地退出不等同于远端请求已撤销。
class PlanningBudget
{
public:
  explicit PlanningBudget(double timeout) : timeout_(timeout), started_(Clock::now()) {}
  double elapsed() const {return std::chrono::duration<double>(Clock::now() - started_).count();}
  double remaining() const {return std::min(std::max(0.0, timeout_ - elapsed()),
    PlanningDeadlineScope::remaining());}
  bool stopped() const {return remaining() <= 0.0 || PlanningReuseScope::stopped();}

  template<typename Client>
  bool wait_for_service(Client & client) const
  {
    while (!stopped()) {
      if (client->wait_for_service(std::chrono::duration<double>(std::min(remaining(), 0.05))))
        return !stopped();
    }
    return false;
  }

  template<typename Client, typename Future>
  bool wait_for_response(Client & client, Future & future) const
  {
    try {
      while (!stopped()) {
        if (future.wait_for(std::chrono::duration<double>(std::min(remaining(), 0.05))) == std::future_status::ready)
          return true;
      }
    } catch (...) {
      client->remove_pending_request(future);
      throw;
    }
    client->remove_pending_request(future);
    return false;
  }
private:
  using Clock = std::chrono::steady_clock;
  double timeout_;
  Clock::time_point started_;
};
}  // namespace massage_motion
#endif  // MASSAGE_MOTION__PLANNING_BUDGET_HPP_
