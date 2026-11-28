#include "massage_task/ft_baseline_monitor.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace
{
using massage_task::FtBaselineMonitor;
constexpr std::int64_t kZero = 1000000000;
constexpr std::int64_t kSample = kZero + 1000000;
const std::array<double, 6> kGood{0.1, 0.0, 0.0, 0.01, 0.0, 0.0};

FtBaselineMonitor monitor(std::size_t count = 2U)
{
  return FtBaselineMonitor({"world", 0.5, 0.05, count});
}

TEST(FtBaselineMonitor, RequiresSamplesAfterSuccessfulZero)
{
  auto baseline = monitor();
  ASSERT_TRUE(baseline.observe(kZero - 1, kZero, "world", kGood));
  baseline.begin_after_zero(kZero);
  EXPECT_FALSE(baseline.observe(kZero, kZero, "world", kGood));
  EXPECT_FALSE(baseline.result().success);
  ASSERT_TRUE(baseline.observe(kSample, kSample, "world", kGood));
  EXPECT_FALSE(baseline.has_required_samples());
  ASSERT_TRUE(baseline.observe(kSample + 1, kSample + 1, "world", kGood));
  EXPECT_TRUE(baseline.result().success);
  EXPECT_DOUBLE_EQ(baseline.result().maximum_component, 0.1);
}

TEST(FtBaselineMonitor, RejectsDuplicateOutOfOrderFutureAndStaleFeedback)
{
  auto baseline = monitor();
  baseline.begin_after_zero(kZero);
  ASSERT_TRUE(baseline.observe(kSample, kSample, "world", kGood));
  EXPECT_FALSE(baseline.observe(kSample, kSample + 1, "world", kGood));
  EXPECT_FALSE(baseline.observe(kSample - 1, kSample + 1, "world", kGood));
  EXPECT_FALSE(baseline.observe(kSample + 1, kSample, "world", kGood));
  EXPECT_FALSE(baseline.observe(kSample + 1, kSample + 200000002, "world", kGood));
  EXPECT_FALSE(baseline.has_required_samples());
  // Exactly 200 ms remains accepted; rejected stamps did not advance state.
  ASSERT_TRUE(baseline.observe(kSample + 1, kSample + 200000001, "world", kGood));
  EXPECT_TRUE(baseline.result().success);
}

TEST(FtBaselineMonitor, KeepsBadFrameLatchedDespiteLaterGoodFeedback)
{
  auto baseline = monitor();
  baseline.begin_after_zero(kZero);
  ASSERT_TRUE(baseline.observe(kSample, kSample, "tool", kGood));
  EXPECT_EQ(baseline.result().message, "timed out waiting for world-frame FT feedback");
  ASSERT_TRUE(baseline.observe(kSample + 1, kSample + 1, "world", kGood));
  EXPECT_FALSE(baseline.result().success);
  EXPECT_EQ(baseline.result().message, "real FT baseline exceeded");
  EXPECT_TRUE(std::isinf(baseline.result().maximum_component));
}

TEST(FtBaselineMonitor, ReportsLatestBadFrame)
{
  auto baseline = monitor(1U);
  baseline.begin_after_zero(kZero);
  ASSERT_TRUE(baseline.observe(kSample, kSample, "tool", kGood));
  EXPECT_FALSE(baseline.result().success);
  EXPECT_EQ(baseline.result().message, "unexpected FT frame: tool");
}

TEST(FtBaselineMonitor, NonFiniteComponentsLatchFailureUntilNextZero)
{
  for (std::size_t axis = 0; axis < 6U; ++axis)
  {
    for (double bad :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    {
      auto baseline = monitor(1U);
      baseline.begin_after_zero(kZero);
      auto wrench = kGood;
      wrench[axis] = bad;
      ASSERT_TRUE(baseline.observe(kSample, kSample, "world", wrench));
      EXPECT_EQ(baseline.result().message, "FT feedback contains a non-finite value");
      ASSERT_TRUE(baseline.observe(kSample + 1, kSample + 1, "world", kGood));
      EXPECT_FALSE(baseline.result().success);
      baseline.begin_after_zero(kSample + 2);
      ASSERT_TRUE(baseline.observe(kSample + 3, kSample + 3, "world", kGood));
      EXPECT_TRUE(baseline.result().success);
    }
  }
}

TEST(FtBaselineMonitor, ChecksVectorNormsAndForceTorqueLimitsIndependently)
{
  auto baseline = monitor(1U);
  baseline.begin_after_zero(kZero);
  // Each force component is below 0.5 N, but their norm exceeds it.
  ASSERT_TRUE(baseline.observe(kSample, kSample, "world", {0.4, 0.4, 0.0, 0.0, 0.0, 0.0}));
  EXPECT_FALSE(baseline.result().success);
  baseline.begin_after_zero(kSample + 1);
  ASSERT_TRUE(
      baseline.observe(kSample + 2, kSample + 2, "world", {0.0, 0.0, 0.0, 0.04, 0.04, 0.0}));
  EXPECT_FALSE(baseline.result().success);
  baseline.begin_after_zero(kSample + 3);
  ASSERT_TRUE(baseline.observe(kSample + 4, kSample + 4, "world", {0.5, 0.0, 0.0, 0.05, 0.0, 0.0}));
  EXPECT_TRUE(baseline.result().success);
}

TEST(FtBaselineMonitor, NewWindowResetsPeaksButPreservesMonotonicTimestamps)
{
  auto baseline = monitor(1U);
  baseline.begin_after_zero(kZero);
  ASSERT_TRUE(baseline.observe(kSample, kSample, "world", {1.0, 0.0, 0.0, 0.0, 0.0, 0.0}));
  EXPECT_FALSE(baseline.result().success);
  // Clock moved backwards at zero completion; old sample must not count again.
  baseline.begin_after_zero(kSample - 1);
  EXPECT_FALSE(baseline.observe(kSample, kSample, "world", kGood));
  EXPECT_FALSE(baseline.has_required_samples());
  ASSERT_TRUE(baseline.observe(kSample + 1, kSample + 1, "world", kGood));
  EXPECT_TRUE(baseline.result().success);
}
} // namespace
