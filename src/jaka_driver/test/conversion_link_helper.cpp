#include "jaka_driver/conversion.h"

RotMatrix conversion_from_another_translation_unit(Eigen::Vector3d vector)
{
  return Angaxis2Rot(vector);
}
