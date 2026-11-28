#pragma once
// Test overlay only. Never included by the installed driver headers/sources.
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace state_bench {
using Clock = std::chrono::steady_clock;
struct Counts {
  std::uint64_t allocations{}, sdk_calls{}, sdk_reads{}, threads{}, locks{};
};
extern thread_local unsigned depth;
extern thread_local std::uint64_t excluded_ns;
extern thread_local unsigned pause_depth;
extern bool measurement_invalid;
extern Counts counts;
extern std::uint64_t elapsed_ns, regions;
// Observer forwarding is deliberately disabled while recording a fixed-size
// SDK-double event; it must not disable counting of the production invocation.
struct Suspend {
  unsigned saved;
  Suspend() noexcept : saved(depth) {depth = 0;}
  ~Suspend() {depth = saved;}
};
struct Region {
  Clock::time_point started;
  std::uint64_t excluded_at_start;
  bool outer;
  explicit Region(const char *) noexcept : started(Clock::now()), excluded_at_start(excluded_ns), outer(depth++ == 0) {}
  ~Region() {
    --depth;
    if (outer) {
      const auto span = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - started).count();
      const auto excluded = excluded_ns - excluded_at_start;
      if (span < 0 || excluded > static_cast<std::uint64_t>(span)) measurement_invalid = true;
      else elapsed_ns += static_cast<std::uint64_t>(span) - excluded;
      ++regions;
    }
  }
};
struct Pause {
  Clock::time_point started{Clock::now()};
  Suspend suspend;
  bool outer{pause_depth++ == 0};
  ~Pause() {
    --pause_depth;
    // Nested observer/injection pauses form a union, never a sum of overlapping
    // intervals. Only the outermost pause contributes to Region subtraction.
    if (outer) excluded_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - started).count();
  }
};
// These observation hooks do not change the branch outcome or its inputs.
void sdk(const char * name, bool read = false, int a = 0, int b = 0, int c = 0) noexcept;
void decision(const char * name) noexcept;
// Deterministic test input delivery at a loop boundary. Calls only the existing
// public request_stop API when a fixed cancel scenario has reached hold.
void iteration() noexcept;
}
