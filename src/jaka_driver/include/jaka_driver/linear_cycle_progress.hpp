#pragma once
#include <chrono>
#include <cstddef>

namespace jaka_driver
{
enum class LinearCyclePhase {MovingToTarget, Holding, Returning, Completed};

// Construct at the existing valid-input/first-command-success boundary.
// This context owns acknowledged progress, never delivery attempts or leases.
class LinearCycleProgress
{
public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  LinearCycleProgress(std::size_t cycles, double hold_seconds) noexcept
  : total_(cycles ? 2U * cycles : 1U), hold_seconds_(hold_seconds) {}

  LinearCyclePhase phase() const noexcept {return phase_;}
  bool holding() const noexcept {return phase_ == LinearCyclePhase::Holding;}
  bool hold_cycles() const noexcept {return hold_seconds_ > 0.0;}
  std::size_t total_commands() const noexcept {return total_;}
  std::size_t submitted_commands() const noexcept {return submitted_;}
  unsigned arrival_samples() const noexcept {return arrivals_;}
  Time hold_started() const noexcept {return hold_started_;}
  bool needs_hold_timestamp(bool arrived) const noexcept
  {
    return hold_cycles() && phase_ == LinearCyclePhase::MovingToTarget &&
      submitted_ < total_ && arrived && arrivals_ >= 1U;
  }
  void observe_arrival(bool arrived, Time now) noexcept
  {
    if (phase_ == LinearCyclePhase::Completed) return;
    last_arrived_ = arrived;
    if (holding()) return;
    arrivals_ = arrived ? arrivals_ + 1U : 0U;
    if (submitted_ == total_) {
      if (arrived && (!hold_cycles() || arrivals_ >= 2U)) phase_ = LinearCyclePhase::Completed;
    } else if (hold_cycles() && phase_ == LinearCyclePhase::MovingToTarget && arrivals_ >= 2U) {
      phase_ = LinearCyclePhase::Holding;
      hold_started_ = now;
    }
  }
  bool return_ready(Time now) const noexcept
  {
    if (submitted_ >= total_ || submitted_ % 2U == 0U) return false;
    if (!hold_cycles()) return phase_ == LinearCyclePhase::MovingToTarget;
    return holding() && last_arrived_ &&
      std::chrono::duration<double>(now - hold_started_).count() >= hold_seconds_;
  }
  bool advance_ready() const noexcept
  {
    return phase_ == LinearCyclePhase::Returning && submitted_ < total_ &&
      (!hold_cycles() || arrivals_ >= 2U);
  }
  bool record_return_submitted(Time checked_at) noexcept
  {
    if (!return_ready(checked_at)) return false;
    ++submitted_; phase_ = LinearCyclePhase::Returning; reset_arrival(); return true;
  }
  bool record_next_target_submitted() noexcept
  {
    if (!advance_ready()) return false;
    ++submitted_; phase_ = LinearCyclePhase::MovingToTarget; reset_arrival(); return true;
  }
private:
  void reset_arrival() noexcept {arrivals_ = 0U; last_arrived_ = false;}
  std::size_t total_, submitted_{1U};
  double hold_seconds_;
  unsigned arrivals_{0U};
  bool last_arrived_{false};
  Time hold_started_{};
  LinearCyclePhase phase_{LinearCyclePhase::MovingToTarget};
};
} // namespace jaka_driver
