#ifndef JAKA_DRIVER__NATIVE_FORCE_GEOMETRY_HPP_
#define JAKA_DRIVER__NATIVE_FORCE_GEOMETRY_HPP_
#include <array>
#include <cmath>
#include <optional>
#include "jaka_driver/jktypes.h"
namespace jaka_driver
{
inline std::array<double, 9> rpy_rotation(const Rpy & r)
{
  const double cr=std::cos(r.rx), sr=std::sin(r.rx), cp=std::cos(r.ry), sp=std::sin(r.ry);
  const double cy=std::cos(r.rz), sy=std::sin(r.rz);
  return {cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr,
    sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, -sp, cp*sr, cp*cr};
}
// SDK data_type=3 follows the cabinet force frame. A sensor-centre moment
// cannot be shifted using the flange offset without a calibrated lever arm.
inline std::optional<std::array<double, 6>> configured_wrench_at_tcp(
  const CartesianPose & actual, const std::array<double, 6> & w,
  int force_frame, int torque_reference)
{
  if (torque_reference != 1 || (force_frame != 0 && force_frame != 1))
    return std::nullopt;
  for (double value : w) if (!std::isfinite(value)) return std::nullopt;
  if (!std::isfinite(actual.rpy.rx) || !std::isfinite(actual.rpy.ry) ||
    !std::isfinite(actual.rpy.rz)) return std::nullopt;
  if (force_frame == 1) return w;
  const auto r=rpy_rotation(actual.rpy);
  std::array<double,6> out{};
  for (int i=0;i<3;++i) for (int j=0;j<3;++j) {
    out[i]+=r[3*i+j]*w[j]; out[i+3]+=r[3*i+j]*w[j+3];
  }
  return out;
}
}
#endif
