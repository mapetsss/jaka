#ifndef MASSAGE_MSGS__CURRENT_TECHNIQUE_SCHEDULE_HPP_
#define MASSAGE_MSGS__CURRENT_TECHNIQUE_SCHEDULE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include "massage_msgs/msg/current_technique_parameters.hpp"

namespace massage_msgs::current_technique
{
// Shared protocol/configuration ceiling, also used as the client's conservative
// per-segment wait allowance when the server stretches adaptive execution.
inline constexpr double kMaximumOperationDurationSeconds = 86400.0;

struct Schedule
{
  double period_s{0.0};
  std::uint32_t cycles{0U};
  std::string error;
};

inline bool cadence_requested(double frequency_per_min, double run_duration_s)
{
  return frequency_per_min != 0.0 || run_duration_s != 0.0;
}

inline Schedule schedule(double frequency_per_min, double run_duration_s)
{
  Schedule result;
  if (!std::isfinite(frequency_per_min) || frequency_per_min <= 0.0)
    result.error = "frequency_per_min must be finite > 0 cycles/min; actual=" +
        std::to_string(frequency_per_min);
  else if (!std::isfinite(run_duration_s) || run_duration_s <= 0.0 ||
      run_duration_s > kMaximumOperationDurationSeconds)
    result.error = "run_duration_s must be finite in (0,86400] s; actual=" +
        std::to_string(run_duration_s);
  if (!result.error.empty()) return result;
  result.period_s = 60.0 / frequency_per_min;
  if (!std::isfinite(result.period_s) || result.period_s <= 0.0)
  {
    result.error = "frequency_per_min produces an invalid cycle period";
    return result;
  }
  // Correct only floating arithmetic at an integral boundary, never round a partial cycle up.
  double count = run_duration_s / result.period_s;
  const double nearest = std::round(count);
  if (std::isfinite(count) && std::abs(count - nearest) <=
      8.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(count)))
    count = nearest;
  if (!std::isfinite(count) || count >= 257.0)
    result.error = "derived cycles exceed 256; reduce frequency_per_min or run_duration_s";
  else if (count < 1.0)
    result.error = "run_duration_s must cover at least one complete cycle; period_s=" +
        std::to_string(result.period_s);
  else
    result.cycles = static_cast<std::uint32_t>(std::floor(count));
  return result;
}

inline std::string validate_cadence_parameters(
    const msg::CurrentTechniqueParameters &p, std::uint8_t technique)
{
  const auto timing = schedule(p.frequency_per_min, p.run_duration_s);
  if (!timing.error.empty()) return timing.error;
  if (p.cycles || p.duration_s != 0.0 || p.speed_mm_s != 0.0 || p.press_mode)
    return "cadence parameters cannot mix cycles, duration_s, speed_mm_s or press_mode overrides";
  if (!std::isfinite(p.force_n) || p.force_n < 0.0)
    return "force_n must be finite >= 0 N; 0 selects the configured target";
  if (!std::isfinite(p.radius_mm) || (technique == 2U ? p.radius_mm <= 0.0 : p.radius_mm != 0.0))
    return "radius_mm must be positive for KNEAD and zero for PRESS/PUSH";
  if (!std::isfinite(p.stroke_mm) || (technique == 0U ? p.stroke_mm <= 0.0 : p.stroke_mm != 0.0))
    return "stroke_mm must be positive for PUSH and zero for PRESS/KNEAD";
  return {};
}
}  // namespace massage_msgs::current_technique
#endif
