#include <cmath>

#include "gtest/gtest.h"

#include "massage_bringup/default_targets.hpp"

namespace
{

constexpr double kTolerance = 1e-12;

TEST(DefaultTargets, HomeUsesScreenshotMeasuredRadiansForAllSixJoints)
{
  const std::vector<double> expected{
    -3.134116, 1.571907, -1.574643, 1.575459, 1.600975, -0.003258};
  const auto home = massage_bringup::make_massage_home_target();

  EXPECT_EQ(home.positions, expected);
  EXPECT_EQ(home.positions, std::vector<double>(
      massage_motion::kMassageHomeJointPositions.begin(),
      massage_motion::kMassageHomeJointPositions.end()));
}

TEST(DefaultTargets, SelectsPositiveBranchNearPositiveStart)
{
  const auto work = massage_bringup::nearest_massage_work_positions(
    1.5707963267948966);
  const auto start = massage_bringup::nearest_massage_start_positions(
    3.141592653589793);

  EXPECT_NEAR(work[0], 3.141592653589793, kTolerance);
  EXPECT_NEAR(start[0], 1.5707963267948966, kTolerance);
}

TEST(DefaultTargets, SelectsNegativeBranchNearNegativeWork)
{
  const auto start = massage_bringup::nearest_massage_start_positions(
    -3.141592653589793);
  const auto work = massage_bringup::nearest_massage_work_positions(
    -4.71238898038469);

  EXPECT_NEAR(start[0], -4.71238898038469, kTolerance);
  EXPECT_NEAR(work[0], -3.141592653589793, kTolerance);
}

TEST(DefaultTargets, PreservesConfirmedNonWrappingJointTargets)
{
  const auto start = massage_bringup::nearest_massage_start_positions(0.0);
  const auto work = massage_bringup::nearest_massage_work_positions(0.0);

  for (std::size_t index = 1; index < start.size(); ++index) {
    EXPECT_NEAR(
      start[index], massage_bringup::kMassageStartJointPositions[index],
      kTolerance);
    EXPECT_NEAR(
      work[index], massage_bringup::kMassageWorkJointPositions[index],
      kTolerance);
  }
}

}  // namespace
