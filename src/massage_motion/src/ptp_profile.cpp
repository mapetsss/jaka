#include "massage_motion/ptp_profile.hpp"
#include "massage_motion/validation_checks.hpp"
#include <algorithm>
#include <limits>

namespace massage_motion
{
ValidationResult make_ptp_profile(double length, double speed, double acceleration, PtpProfile & profile)
{
  const auto invalid = [](const std::string & message) {
    return ValidationResult{false, MotionError::kInvalidRequest, message};
  };
  profile = {};
  if (!std::isfinite(length) || length < 0.0)
    return invalid("length=" + detail::number(length) + " rad required finite >=0");
  if (!std::isfinite(speed) || speed <= 0.0)
    return invalid("speed=" + detail::number(speed) + " rad/s required finite >0");
  if (!std::isfinite(acceleration) || acceleration <= 0.0)
    return invalid("acceleration=" + detail::number(acceleration) + " rad/s2 required finite >0");
  PtpProfile candidate;
  candidate.length = length;
  candidate.acceleration = acceleration;
  // 分开开方避免 length*acceleration 的中间乘积溢出。
  candidate.peak_speed = std::min(speed, std::sqrt(length) * std::sqrt(acceleration));
  if (length > 0.0 && candidate.peak_speed <= 0.0)
    return invalid("nonzero length has unrepresentable peak_speed");
  candidate.ramp_duration = candidate.peak_speed / acceleration;
  candidate.cruise_duration = length > 0.0 ?
    std::max(0.0, length / candidate.peak_speed - candidate.ramp_duration) : 0.0;
  candidate.duration = 2.0 * candidate.ramp_duration + candidate.cruise_duration;
  if (!std::isfinite(candidate.duration) || candidate.duration > std::numeric_limits<std::int32_t>::max())
    return invalid("duration=" + detail::number(candidate.duration) + " s exceeds ROS Duration range");
  const double intervals = std::max(1.0, std::ceil(std::max(candidate.duration / 0.02, length / 0.002)));
  if (!std::isfinite(intervals) || intervals > 100000.0)
    return invalid("sampling intervals=" + detail::number(intervals) + " required<=100000; duration=" +
      detail::number(candidate.duration) + " s length=" + detail::number(length) + " rad");
  candidate.intervals = static_cast<std::size_t>(intervals);
  profile = candidate;
  return {true, MotionError::kNone, "valid"};
}
}  // namespace massage_motion
