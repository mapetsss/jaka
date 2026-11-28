#include "jaka_driver/conversion.h"
#include <gtest/gtest.h>

RotMatrix conversion_from_another_translation_unit(Eigen::Vector3d vector);

TEST(SdkRotationConversion, ZeroVectorIsIdentityAcrossTranslationUnits)
{
  auto rotation = conversion_from_another_translation_unit(Eigen::Vector3d::Zero());
  EXPECT_DOUBLE_EQ(rotation.x.x, 1);
  EXPECT_DOUBLE_EQ(rotation.y.y, 1);
  EXPECT_DOUBLE_EQ(rotation.z.z, 1);
  EXPECT_DOUBLE_EQ(rotation.x.y, 0);
  EXPECT_DOUBLE_EQ(rotation.y.z, 0);
  EXPECT_DOUBLE_EQ(rotation.z.x, 0);
  EXPECT_EQ(Rot2Angaxis(rotation).norm(), 0);
}

TEST(SdkRotationConversion, QuarterTurnUsesSdkColumnLayoutAndRadians)
{
  Eigen::Vector3d vector(0, 0, std::acos(-1.0) / 2);
  auto rotation = Angaxis2Rot(vector);
  EXPECT_NEAR(rotation.x.x, 0, 1e-12);
  EXPECT_NEAR(rotation.x.y, 1, 1e-12);
  EXPECT_NEAR(rotation.y.x, -1, 1e-12);
  EXPECT_NEAR(rotation.y.y, 0, 1e-12);
  EXPECT_DOUBLE_EQ(rotation.z.z, 1);
  EXPECT_NEAR((Rot2Angaxis(rotation) - vector).norm(), 0, 1e-12);
}
