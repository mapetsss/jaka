#include <gtest/gtest.h>
#include "jaka_driver/motion_capability_read.hpp"
TEST(MotionCapabilityRead, UsesActualControllerApproachLimitWithoutASettingCall)
{
  int rapid_reads=0,approach_reads=0;
  const auto r=jaka_driver::read_motion_capability(
    [&](double *v){++rapid_reads;*v=.2;return 0;},
    [&](double *v,double *w){++approach_reads;*v=7.5;*w=.1;return 0;});
  EXPECT_TRUE(r.rate_valid);EXPECT_TRUE(r.approach_valid);EXPECT_DOUBLE_EQ(r.approach_mm_s,7.5);
  EXPECT_EQ(rapid_reads,1);EXPECT_EQ(approach_reads,1);
}
TEST(MotionCapabilityRead, MissingControllerValueIsNotReplacedWithACatalogueGuess)
{
  const auto r=jaka_driver::read_motion_capability([](double *v){*v=1;return 0;},[](double *,double *){return -7;});
  EXPECT_TRUE(r.rate_valid);EXPECT_FALSE(r.approach_valid);
}
TEST(MotionCapabilityRead, ZeroAngularLimitDoesNotBlockFixedOrientationTranslation)
{
  const auto r=jaka_driver::read_motion_capability([](double *v){*v=1;return 0;},[](double *v,double *w){*v=7.5;*w=0;return 0;});
  EXPECT_TRUE(r.approach_valid);EXPECT_DOUBLE_EQ(r.approach_mm_s,7.5);
}
