#ifndef MASSAGE_MOTION__PTP_PROFILE_HPP_
#define MASSAGE_MOTION__PTP_PROFILE_HPP_

#include <cstddef>
#include "massage_motion/motion_types.hpp"

namespace massage_motion
{
// 同步关节直线路径使用统一的标量梯形曲线；距离为最大关节位移，单位 rad。
struct PtpProfile
{
  double length{0.0};
  double acceleration{0.0};
  double peak_speed{0.0};
  double ramp_duration{0.0};
  double cruise_duration{0.0};
  double duration{0.0};
  std::size_t intervals{1};
};

// 先验证浮点范围和资源预算，再进行整数转换。最多 100000 个区间，
// 时间间隔不超过 20 ms、关节空间间隔不超过 0.002 rad；超限明确失败。
ValidationResult make_ptp_profile(double length, double speed, double acceleration, PtpProfile & profile);
}  // namespace massage_motion
#endif  // MASSAGE_MOTION__PTP_PROFILE_HPP_
