#ifndef JAKA_DRIVER__CONVERSION_H_
#define JAKA_DRIVER__CONVERSION_H_

#include "Eigen/Geometry"
#include "jaka_driver/jktypes.h"
#include <cmath>

// SDK adapter: rotation-vector angle is in radians; SDK RotMatrix stores columns.
// Keep the existing function names and signatures for the legacy callers.
inline RotMatrix Angaxis2Rot(Eigen::Vector3d &rotation_vector)
{
  if (rotation_vector[0] == 0.0 && rotation_vector[1] == 0.0 && rotation_vector[2] == 0.0)
  {
    return {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  }

  const double angle = std::sqrt(std::pow(rotation_vector[0], 2) + std::pow(rotation_vector[1], 2) +
                                 std::pow(rotation_vector[2], 2));
  const Eigen::Vector3d axis(rotation_vector[0] / angle, rotation_vector[1] / angle,
                             rotation_vector[2] / angle);
  const Eigen::Matrix3d matrix = Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
  return {{matrix(0, 0), matrix(1, 0), matrix(2, 0)},
          {matrix(0, 1), matrix(1, 1), matrix(2, 1)},
          {matrix(0, 2), matrix(1, 2), matrix(2, 2)}};
}

inline Eigen::Vector3d Rot2Angaxis(RotMatrix &rotation)
{
  Eigen::Matrix3d matrix;
  matrix << rotation.x.x, rotation.y.x, rotation.z.x, rotation.x.y, rotation.y.y, rotation.z.y,
      rotation.x.z, rotation.y.z, rotation.z.z;
  const Eigen::AngleAxisd angle_axis(matrix);
  return angle_axis.angle() * angle_axis.axis();
}

#endif // JAKA_DRIVER__CONVERSION_H_
