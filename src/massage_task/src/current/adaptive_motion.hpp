#ifndef MASSAGE_TASK_CURRENT_ADAPTIVE_MOTION_HPP_
#define MASSAGE_TASK_CURRENT_ADAPTIVE_MOTION_HPP_

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include "massage_task/current_technique.hpp"

namespace massage_task::adaptive_motion
{
struct Motion
{
  double duration_s{0.0};
  double speed_m_s{0.0};
  double acceleration_m_s2{0.0};
};

inline double linear_minimum_time(double distance, double speed, double acceleration)
{
  if (!(distance >= 0 && std::isfinite(distance) && speed > 0 && std::isfinite(speed) &&
        acceleration > 0 && std::isfinite(acceleration)))
    return NAN;
  return distance >= speed * speed / acceleration ? distance / speed + speed / acceleration :
      2 * std::sqrt(distance / acceleration);
}

// Rest-to-rest trapezoid/triangle. A longer request reduces the selected values;
// an impossible request is time-scaled, never commanded above either bound.
inline Motion linear(double distance, double requested_s, double speed, double acceleration)
{
  Motion result;
  const double minimum = linear_minimum_time(distance, speed, acceleration);
  if (!std::isfinite(minimum) || !std::isfinite(requested_s)) return result;
  result.duration_s = std::max(requested_s, minimum);
  if (!std::isfinite(result.duration_s)) return Motion{};
  if (distance == 0) return result;
  if (!(result.duration_s > 0)) return Motion{};
  result.speed_m_s = std::min(speed, 2 * distance / result.duration_s);
  const double denominator = result.speed_m_s * result.duration_s - distance;
  if (!(denominator > 0)) return Motion{};
  result.acceleration_m_s2 = std::min(acceleration,
      result.speed_m_s * result.speed_m_s / denominator);
  return result;
}

inline Motion quintic(double requested_s, double first, double second,
                      double speed, double acceleration)
{
  Motion result;
  if (!(std::isfinite(requested_s) && std::isfinite(first) && first > 0 &&
        std::isfinite(second) && second >= 0 && std::isfinite(speed) && speed > 0 &&
        std::isfinite(acceleration) && acceleration > 0)) return result;
  const double velocity_coefficient = 1.875 * first;
  const double acceleration_coefficient = 3.515625 * second + 5.774 * first;
  // Keep a few arithmetic ULPs inside the bounds. A rounded sqrt followed by
  // squaring can otherwise produce a peak just above the very same limit.
  constexpr double roundoff_margin = 1 + 8 * std::numeric_limits<double>::epsilon();
  result.duration_s = std::max({requested_s, roundoff_margin * velocity_coefficient / speed,
      roundoff_margin * std::sqrt(acceleration_coefficient / acceleration)});
  if (!std::isfinite(result.duration_s)) return Motion{};
  result.speed_m_s = std::min(speed, velocity_coefficient / result.duration_s);
  result.acceleration_m_s2 = std::min(acceleration,
      acceleration_coefficient / (result.duration_s * result.duration_s));
  return result;
}

inline std::pair<double, double> spiral_bounds(double radius, double turns)
{
  constexpr double pi = 3.14159265358979323846;
  const double angle = 4 * pi * turns;
  const double first = radius * std::hypot(pi, angle);
  const double a = 2 * pi * pi + angle * angle / 2;
  const double b = -angle * angle / 2;
  const double c = 2 * pi * angle;
  const auto square = [&](double x) {
    return (a * x + b) * (a * x + b) + c * c * (1 - x * x);
  };
  double second = std::max(square(-1), square(1));
  if (a * a < c * c)
  {
    const double vertex = -a * b / (a * a - c * c);
    if (std::abs(vertex) < 1) second = std::max(second, square(vertex));
  }
  return {first, radius * std::sqrt(second)};
}

inline std::string report(const CurrentTechniqueRequest &request)
{
  if (!request.adaptive_motion) return {};
  const auto &t = *request.adaptive_motion;
  std::ostringstream out;
  out << std::setprecision(6) << "requested_frequency_per_min=" << request.frequency_per_min
      << " planned_frequency_per_min=" << 60 / t.period_s
      << " planned_speed_mm_s=" << 1000 * t.speed_m_s
      << " planned_acceleration_mm_s2=" << 1000 * t.acceleration_m_s2
      << " speed_limit_mm_s=" << 1000 * t.speed_limit_m_s
      << " acceleration_limit_mm_s2=" << 1000 * t.acceleration_limit_m_s2
      << " requested_cycles=" << request.cycles
      << " requested_duration_s=" << request.run_duration_s
      << " planned_duration_s=" << t.planned_duration_s
      << " limited=" << (t.limited ? "true" : "false");
  if (!t.reason.empty()) out << " reason=" << t.reason;
  return out.str();
}
}  // namespace massage_task::adaptive_motion
#endif
