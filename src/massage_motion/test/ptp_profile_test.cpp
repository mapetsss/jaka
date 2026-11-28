#include <gtest/gtest.h>
#include <limits>
#include <cmath>
#include "massage_motion/ptp_profile.hpp"

using namespace massage_motion;

TEST(PtpProfile, NormalAndZeroMotion)
{
  PtpProfile profile;
  ASSERT_TRUE(make_ptp_profile(0.1, 0.2, 0.5, profile).valid);
  EXPECT_NEAR(profile.duration, 0.9, 1e-12);
  EXPECT_EQ(profile.intervals, 50U);
  ASSERT_TRUE(make_ptp_profile(0.0, 0.2, 0.5, profile).valid);
  EXPECT_EQ(profile.duration, 0.0);
  EXPECT_EQ(profile.intervals, 1U);
}

TEST(PtpProfile, RejectsTinySpeedBeforeIntegerConversion)
{
  PtpProfile profile;
  const auto result = make_ptp_profile(0.1, 1e-20, 0.5, profile);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message.find("duration="), std::string::npos);
  EXPECT_EQ(profile.duration, 0.0);
}

TEST(PtpProfile, RejectsExcessiveSamplesAndNonfiniteValues)
{
  PtpProfile profile;
  const auto result = make_ptp_profile(0.1, 1e-6, 0.5, profile);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message.find("sampling intervals="), std::string::npos);
  for (double value : {0.0, -1.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_FALSE(make_ptp_profile(0.1, value, 0.5, profile).valid);
    EXPECT_FALSE(make_ptp_profile(0.1, 0.2, value, profile).valid);
  }
  EXPECT_FALSE(make_ptp_profile(std::numeric_limits<double>::max(), 0.2, 0.5, profile).valid);
}

TEST(PtpProfile, HandlesTriangularProfileAndResourceBoundary)
{
  PtpProfile profile;
  ASSERT_TRUE(make_ptp_profile(0.01, 0.2, 0.5, profile).valid);
  EXPECT_NEAR(profile.duration, 2 * std::sqrt(0.01 / 0.5), 1e-12);
  EXPECT_EQ(profile.cruise_duration, 0.0);
  EXPECT_TRUE(make_ptp_profile(200.0, 1.0, 1.0, profile).valid);
  EXPECT_EQ(profile.intervals, 100000U);
  EXPECT_FALSE(make_ptp_profile(200.002, 1.0, 1.0, profile).valid);
}
