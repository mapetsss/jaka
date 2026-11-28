#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <cstdint>
#include <utility>

namespace massage_motion
{
// 每次完整预规划或重建分配新代次，不跨 Goal 复用；上下文只属于当前线程。
class PlanningReuseScope
{
public:
  PlanningReuseScope(std::function<bool()> canceled = {},
    std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::time_point::max())
  : previous_(current_)
  {current_ = {++next_, std::move(canceled), deadline};}
  ~PlanningReuseScope() {current_ = std::move(previous_);}
  PlanningReuseScope(const PlanningReuseScope &) = delete;
  PlanningReuseScope & operator=(const PlanningReuseScope &) = delete;
  static std::uint64_t generation() {return current_.generation;}
  static double remaining()
  {return std::max(0.0, std::chrono::duration<double>(current_.deadline - std::chrono::steady_clock::now()).count());}
  static bool expired() {return std::chrono::steady_clock::now() >= current_.deadline;}
  static bool canceled() {return current_.canceled && current_.canceled();}
  static bool stopped() {return expired() || canceled();}
private:
  struct Context
  {
    std::uint64_t generation;
    std::function<bool()> canceled;
    std::chrono::steady_clock::time_point deadline;
  };
  Context previous_;
  inline static std::atomic<std::uint64_t> next_{0};
  inline static thread_local Context current_{0, {}, std::chrono::steady_clock::time_point::max()};
};
}  // namespace massage_motion
