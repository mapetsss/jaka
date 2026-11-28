#ifndef MASSAGE_MSGS__KNEAD_PROFILE_HPP_
#define MASSAGE_MSGS__KNEAD_PROFILE_HPP_
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace massage_msgs::knead
{
// Shared, ROS-independent SI contract. Explicit versions prevent silently
// reinterpreting the retired per-circle envelope as a whole-action envelope.
inline constexpr std::uint8_t kUniform = 0U;
inline constexpr std::uint8_t kPerCircle = 1U;
inline constexpr std::uint8_t kWholeAction = 2U;

struct Defaults
{
  double radius_m{0.0125};
  double peak_speed_m_s{0.050};
  double ramp_duration_s{0.2};
};
struct Profile
{
  double radius_m{0.0};
  double peak_speed_m_s{0.0};
  double ramp_duration_s{0.0};
  std::uint32_t cycles{0U};
  double circumference_m{0.0};
  double total_distance_m{0.0};
  double acceleration_m_s2{0.0};
  double cruise_duration_s{0.0};
  double total_duration_s{0.0};

  // t is absolute time from the start of the entire action, including all N circles.
  double speed(double t) const
  {
    t = std::clamp(t, 0.0, total_duration_s);
    return t < ramp_duration_s ? acceleration_m_s2 * t :
      t < total_duration_s - ramp_duration_s ? peak_speed_m_s :
      acceleration_m_s2 * (total_duration_s - t);
  }

  double distance(double t) const
  {
    t = std::clamp(t, 0.0, total_duration_s);
    if (t < ramp_duration_s) return 0.5 * acceleration_m_s2 * t * t;
    if (t < total_duration_s - ramp_duration_s)
      return peak_speed_m_s * (t - 0.5 * ramp_duration_s);
    const double remaining = total_duration_s - t;
    return total_distance_m - 0.5 * acceleration_m_s2 * remaining * remaining;
  }

  double time_at_distance(double s) const
  {
    s = std::clamp(s, 0.0, total_distance_m);
    const double ramp_distance = 0.5 * peak_speed_m_s * ramp_duration_s;
    if (s < ramp_distance) return std::sqrt(2.0 * s / acceleration_m_s2);
    if (s > total_distance_m - ramp_distance)
      return total_duration_s - std::sqrt(2.0 * (total_distance_m - s) / acceleration_m_s2);
    return s / peak_speed_m_s + 0.5 * ramp_duration_s;
  }
};

// Returns true for the whole-action envelope and false for legacy uniform input.
inline bool check_profile_fields(std::uint8_t profile_version, double peak_speed_m_s,
  double ramp_duration_s, double cycle_duration_s, double action_duration_s)
{
  if (profile_version == kPerCircle ||
    (profile_version == kUniform && (peak_speed_m_s != 0.0 || ramp_duration_s != 0.0)))
    throw std::invalid_argument(
      "retired per-circle knead profile: migrate to version 2 whole-action profile; "
      "set legacy cycle_duration to zero and supply action_duration separately");
  if (profile_version == kUniform)
  {
    if (!std::isfinite(cycle_duration_s) || cycle_duration_s <= 0.0 || action_duration_s != 0.0)
      throw std::invalid_argument(
        "uniform knead version 0 requires finite positive legacy cycle_duration and zero action_duration");
    return false;
  }
  if (profile_version != kWholeAction)
    throw std::invalid_argument("unsupported knead profile version; supported versions are 0 and 2");
  if (!std::isfinite(peak_speed_m_s) || peak_speed_m_s <= 0.0 ||
    !std::isfinite(ramp_duration_s) || ramp_duration_s <= 0.0 || cycle_duration_s != 0.0 ||
    !std::isfinite(action_duration_s) || action_duration_s < 0.0)
    throw std::invalid_argument(
      "whole-action knead version 2 requires finite positive peak/ramp, zero legacy "
      "cycle_duration and finite nonnegative action_duration (m/s, s)");
  return true;
}

inline Profile make_profile(double radius_m, double peak_speed_m_s, double ramp_duration_s,
  std::uint32_t cycles,
  double speed_limit_m_s = 0.5, double acceleration_limit_m_s2 = 0.5)
{
  for (double value : {radius_m, peak_speed_m_s, ramp_duration_s,
      speed_limit_m_s, acceleration_limit_m_s2})
    if (!std::isfinite(value) || value <= 0.0)
      throw std::invalid_argument("knead radius/peak/ramp/limits must be finite >0 (m, m/s, s)");
  if (cycles < 1U || cycles > 20U)
    throw std::invalid_argument("knead cycles must be an integer in [1,20]");
  const double circumference = 2.0 * std::acos(-1.0) * radius_m;
  const double total_distance = cycles * circumference;
  const double cruise = total_distance / peak_speed_m_s - ramp_duration_s;
  const double ramp_distance = 0.5 * peak_speed_m_s * ramp_duration_s;
  const double acceleration = peak_speed_m_s / ramp_duration_s;
  const double centripetal = peak_speed_m_s * peak_speed_m_s / radius_m;
  if (!std::isfinite(circumference) || !std::isfinite(total_distance) ||
    !std::isfinite(cruise) || cruise < 0.0)
    throw std::invalid_argument("knead peak unreachable: N*C/V - ramp must be >=0; request not reduced");
  if (!std::isfinite(ramp_distance) || ramp_distance <= 0.0 || ramp_distance > circumference)
    throw std::invalid_argument(
      "knead ramp distance V*ramp/2 must be finite positive and fit inside the first and last circle");
  if (peak_speed_m_s > speed_limit_m_s ||
    !std::isfinite(acceleration) || acceleration <= 0.0 || !std::isfinite(centripetal) ||
    std::hypot(acceleration, centripetal) > acceleration_limit_m_s2)
    throw std::invalid_argument("knead peak speed or combined tangential/centripetal acceleration exceeds limit");
  const double duration = total_distance / peak_speed_m_s + ramp_duration_s;
  if (!std::isfinite(duration) || duration <= 0.0)
    throw std::invalid_argument("knead derived duration overflow");
  return {radius_m, peak_speed_m_s, ramp_duration_s, cycles, circumference,
    total_distance, acceleration, cruise, duration};
}

inline void check_action_duration(const Profile & profile, double action_duration_s)
{
  if (!std::isfinite(action_duration_s) || (action_duration_s != 0.0 &&
    std::abs(action_duration_s - profile.total_duration_s) > 1e-9 * profile.total_duration_s))
    throw std::invalid_argument(
      "knead action_duration must be zero (derive) or equal N*C/V + ramp; legacy cycle_duration stays zero");
}
}  // namespace massage_msgs::knead
#endif
