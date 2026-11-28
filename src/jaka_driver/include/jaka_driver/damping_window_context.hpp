#ifndef JAKA_DRIVER__DAMPING_WINDOW_CONTEXT_HPP_
#define JAKA_DRIVER__DAMPING_WINDOW_CONTEXT_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

namespace jaka_driver
{

struct NativeDampingBounds
{
  double minimum{0}, maximum{0}, maximum_step{0}, maximum_rate{0};
  double minimum_interval_s{0}, window_duration_s{0}, operation_timeout_s{0};
};

// Serial value state, guarded by the owning session's existing mutex. Closing
// the optional revokes numeric authorization without reusing its generation.
struct DampingWindowContext
{
  using Clock = std::chrono::steady_clock;

  struct Window
  {
    int axis;
    NativeDampingBounds bounds;
    uint64_t revision;
    Clock::time_point opened_at;
    Clock::time_point last_updated_at;

    // A short-lived view of the original relative double-duration deadline.
    // It must not outlive the Window. No rounded time_point or second mutable
    // timeout is stored; equality expires exactly as in the original check.
    struct DeadlineView
    {
      const Clock::time_point &opened_at;
      const double &duration_s;

      bool expired(Clock::time_point now) const noexcept
      {
        return std::chrono::duration<double>(now - opened_at).count() >= duration_s;
      }
    };

    DeadlineView deadline() const noexcept
    {
      return {opened_at, bounds.window_duration_s};
    }
  };

  uint64_t generation{0};
  std::optional<Window> window;

  void close() noexcept
  {
    window.reset();
  }

  bool accepts(uint64_t expected_generation, uint64_t revision,
               Clock::time_point now) const noexcept
  {
    return window && generation == expected_generation && window->revision == revision &&
           !window->deadline().expired(now);
  }
};

} // namespace jaka_driver
#endif
