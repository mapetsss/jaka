#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "massage_msgs/descent_force_policy.hpp"

using Policy = massage_msgs::DescentForcePolicy;
using Mode = Policy::Mode;

TEST(DescentForcePolicyRevision, UncontactedLargeGapStartsAtFifteen) {
  Policy p(10.0, 0.0);
  EXPECT_DOUBLE_EQ(p.update(0.0, true).signed_velocity_mm_s, -15.0);
}
TEST(DescentForcePolicyRevision, ContactAndSmallGapStartAtFive) {
  Policy contacted(10.0, 3.1);
  EXPECT_DOUBLE_EQ(contacted.update(3.1, true).signed_velocity_mm_s, -5.0);
  Policy small(2.5, 0.5);
  EXPECT_DOUBLE_EQ(small.update(0.5, true).signed_velocity_mm_s, -5.0);
}
TEST(DescentForcePolicyRevision, ContactPhaseDecreasesFromFiveTowardThree) {
  Policy p(10.0, 3.5);
  EXPECT_DOUBLE_EQ(p.update(3.5, true).signed_velocity_mm_s, -5.0);
  EXPECT_DOUBLE_EQ(p.update(6.75, false).signed_velocity_mm_s, -4.0);
  EXPECT_NEAR(p.update(9.35, false).signed_velocity_mm_s, -3.2, 1e-12);
  EXPECT_GE(std::abs(p.update(9.999, false).signed_velocity_mm_s), 3.0);
}
TEST(DescentForcePolicyRevision, NewContactAnchorsFiveThenDecreases) {
  Policy p(10.0, 0.0);
  p.update(0.0, true);
  EXPECT_DOUBLE_EQ(p.update(3.0, false).signed_velocity_mm_s, -15.0);
  EXPECT_DOUBLE_EQ(p.update(4.0, false).signed_velocity_mm_s, -5.0);
  EXPECT_DOUBLE_EQ(p.update(7.0, false).signed_velocity_mm_s, -4.0);
  EXPECT_DOUBLE_EQ(p.update(0.0, false).signed_velocity_mm_s, -4.0);
}
TEST(DescentForcePolicyRevision, AbsoluteOneNewtonOvershootIsAcceptedAtRest) {
  for (double target : {0.5, 5.0, 10.0}) {
    Policy p(target, target + 1.0);
    EXPECT_TRUE(p.update(target + 1.0, true).complete);
  }
}
TEST(DescentForcePolicyRevision, RetreatContinuesTenMillimetersDespiteForceDropping) {
  Policy p(5.0, 6.1);
  EXPECT_EQ(p.update(6.1, true, 100.0).mode, Mode::MovingUp);
  EXPECT_DOUBLE_EQ(p.update(0.0, false, 101.0).signed_velocity_mm_s, 5.0);
  EXPECT_EQ(p.update(0.0, false, 109.9).mode, Mode::MovingUp);
  EXPECT_EQ(p.update(0.0, false, 110.0).mode, Mode::Stop);
  EXPECT_EQ(p.update(0.0, false, 110.0).mode, Mode::Stop);
  EXPECT_DOUBLE_EQ(p.update(0.0, true, 110.0).signed_velocity_mm_s, -3.0);
}
TEST(DescentForcePolicyRevision, TransientOvershootStillRetreatsAfterRest) {
  Policy p(5.0, 0.0);
  p.update(0.0, true, 100.0);
  EXPECT_EQ(p.update(6.1, false, 99.0).mode, Mode::Stop);
  EXPECT_EQ(p.update(5.0, true, 98.9).mode, Mode::MovingUp);
  EXPECT_EQ(p.update(0.0, false, 108.8).mode, Mode::MovingUp);
  EXPECT_EQ(p.update(0.0, false, 108.9).mode, Mode::Stop);
}

TEST(DescentForcePolicy, StartsAtFifteenForUncontactedLargeGap) {
  Policy p(10.0, 0.0);
  const auto d = p.update(0.0, true);
  EXPECT_EQ(d.mode, Mode::MovingDown);
  EXPECT_DOUBLE_EQ(d.signed_velocity_mm_s, -15.0);
  EXPECT_FALSE(d.complete);
}
TEST(DescentForcePolicy, InitialContactAndSmallGapUseFive) {
  Policy contacted(10.0, 3.00001);
  EXPECT_DOUBLE_EQ(contacted.update(3.00001, true).signed_velocity_mm_s, -5.0);
  Policy gap(5.0, 3.0);
  EXPECT_DOUBLE_EQ(gap.update(3.0, true).signed_velocity_mm_s, -5.0);
  Policy boundary(5.00001, 3.0);
  EXPECT_DOUBLE_EQ(boundary.update(3.0, true).signed_velocity_mm_s, -15.0);
}
TEST(DescentForcePolicy, LinearSpeedUsesFrozenInitialForce) {
  Policy p(10.0, 3.5);
  EXPECT_DOUBLE_EQ(p.update(3.5, true).signed_velocity_mm_s, -5.0);
  EXPECT_DOUBLE_EQ(p.update(6.75, false).signed_velocity_mm_s, -4.0);
  EXPECT_NEAR(p.update(9.35, false).signed_velocity_mm_s, -3.2, 1e-12);
}
TEST(DescentForcePolicy, ContactCapAppliesStrictlyAboveThreeNewtons) {
  Policy p(10.0, 0.0);
  EXPECT_DOUBLE_EQ(p.update(0.0, true).signed_velocity_mm_s, -15.0);
  EXPECT_DOUBLE_EQ(p.update(2.99999, false).signed_velocity_mm_s, -15.0);
  EXPECT_DOUBLE_EQ(p.update(3.0, false).signed_velocity_mm_s, -15.0);
  EXPECT_DOUBLE_EQ(p.update(3.00001, false).signed_velocity_mm_s, -5.0);
}
TEST(DescentForcePolicy, FallingForceCannotIncreaseDownwardSpeed) {
  Policy p(10.0, 3.5);
  p.update(3.5, true);
  EXPECT_DOUBLE_EQ(p.update(6.75, false).signed_velocity_mm_s, -4.0);
  EXPECT_DOUBLE_EQ(p.update(-3.0, false).signed_velocity_mm_s, -4.0);
}
TEST(DescentForcePolicy, InitialContactUsesTheSameStrictThreeNewtonBoundary)
{
  for (const double force : {2.99999, 3.0, 3.00001})
  {
    Policy p(10.0, force);
    EXPECT_DOUBLE_EQ(p.update(force, true).signed_velocity_mm_s,
                     force > 3.0 ? -5.0 : -15.0);
  }
}
TEST(DescentForcePolicy, LowTargetsStartSlowAndKeepTheirOriginalAcceptanceBand)
{
  for (const double target : {0.1, 0.5, 2.0, 2.00001, 2.5, 2.99999, 3.0})
  {
    SCOPED_TRACE(target);
    Policy p(target, 0.0);
    EXPECT_DOUBLE_EQ(p.update(0.0, true).signed_velocity_mm_s, -5.0);
    EXPECT_NEAR(p.update(target / 2.0, false).signed_velocity_mm_s, -4.0, 1e-12);
    EXPECT_NEAR(p.update(0.0, false).signed_velocity_mm_s, -4.0, 1e-12);
    const auto stop = p.update(target, false);
    EXPECT_EQ(stop.mode, Mode::Stop);
    EXPECT_DOUBLE_EQ(stop.signed_velocity_mm_s, 0.0);
    EXPECT_FALSE(stop.complete);
    EXPECT_FALSE(p.update(target, false).complete);
    EXPECT_TRUE(p.update(0.95 * target, true).complete);
    EXPECT_TRUE(Policy::stopped_force_acceptable(target, target + 1.0));
    EXPECT_FALSE(Policy::stopped_force_acceptable(target, 0.95 * target - 0.00001));
    EXPECT_FALSE(Policy::stopped_force_acceptable(target, target + 1.00001));
  }
}
TEST(DescentForcePolicy, SmallInitialGapUsesSlowRampEvenBelowContactThreshold)
{
  Policy p(4.0, 2.0);
  EXPECT_DOUBLE_EQ(p.update(2.0, true).signed_velocity_mm_s, -5.0);
  EXPECT_DOUBLE_EQ(p.update(3.0, false).signed_velocity_mm_s, -4.0);
  EXPECT_DOUBLE_EQ(p.update(1.0, false).signed_velocity_mm_s, -4.0);
}
TEST(DescentForcePolicy, FourNewtonApproachAnchorsRampAtActualContactForce)
{
  Policy p(4.0, 0.0);
  EXPECT_DOUBLE_EQ(p.update(0.0, true).signed_velocity_mm_s, -15.0);
  // The 2 N rule applies at entry; it is not a moving remaining-gap switch.
  EXPECT_DOUBLE_EQ(p.update(2.5, false).signed_velocity_mm_s, -15.0);
  EXPECT_DOUBLE_EQ(p.update(3.0, false).signed_velocity_mm_s, -15.0);
  EXPECT_DOUBLE_EQ(p.update(3.2, false).signed_velocity_mm_s, -5.0);
  EXPECT_NEAR(p.update(3.6, false).signed_velocity_mm_s, -4.0, 1e-12);
  EXPECT_NEAR(p.update(2.0, false).signed_velocity_mm_s, -4.0, 1e-12);
  EXPECT_EQ(p.update(4.0, false).mode, Mode::Stop);
  EXPECT_TRUE(p.update(3.8, true).complete);
}
TEST(DescentForcePolicy, CrossingContactAndTargetInOneObservationStopsImmediately)
{
  Policy p(4.0, 0.0);
  p.update(0.0, true);
  EXPECT_DOUBLE_EQ(p.update(3.0, false).signed_velocity_mm_s, -15.0);
  const auto stop = p.update(4.0, false);
  EXPECT_EQ(stop.mode, Mode::Stop);
  EXPECT_DOUBLE_EQ(stop.signed_velocity_mm_s, 0.0);
  EXPECT_FALSE(stop.complete);
  EXPECT_TRUE(p.update(5.0, true).complete);
}
TEST(DescentForcePolicy, TargetRequestsStopAndWaitsForRest) {
  Policy p(10.0, 0.0);
  p.update(0.0, true);
  const auto stop = p.update(10.0, false);
  EXPECT_EQ(stop.mode, Mode::Stop);
  EXPECT_DOUBLE_EQ(stop.signed_velocity_mm_s, 0.0);
  EXPECT_FALSE(stop.complete);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(p.update(10.1, false).mode, Mode::Stop);
  }
  EXPECT_TRUE(p.update(10.1, true).complete);
}
TEST(DescentForcePolicy, OvershootWaitsForRestBeforeRetreating) {
  Policy p(10.0, 0.0);
  p.update(0.0, true);
  EXPECT_EQ(p.update(11.1, false).mode, Mode::Stop);
  EXPECT_EQ(p.update(11.1, false).mode, Mode::Stop);
  const auto up = p.update(11.1, true);
  EXPECT_EQ(up.mode, Mode::MovingUp);
  EXPECT_DOUBLE_EQ(up.signed_velocity_mm_s, 5.0);
  EXPECT_EQ(p.update(10.2, false, 5).mode, Mode::MovingUp);
  EXPECT_EQ(p.update(10.0, false, 10).mode, Mode::Stop);
  EXPECT_FALSE(p.update(10.0, false, 10).complete);
  EXPECT_EQ(p.update(10.0, true, 10).mode, Mode::Complete);
}
TEST(DescentForcePolicy, UndershootAfterRetreatWaitsThenCorrectsAtThree) {
  Policy p(10.0, 11.1);
  EXPECT_EQ(p.update(11.1, true).mode, Mode::MovingUp);
  EXPECT_EQ(p.update(9.0, false, 10).mode, Mode::Stop);
  EXPECT_EQ(p.update(9.0, false, 10).mode, Mode::Stop);
  const auto down = p.update(9.0, true, 10);
  EXPECT_EQ(down.mode, Mode::MovingDown);
  EXPECT_DOUBLE_EQ(down.signed_velocity_mm_s, -3.0);
  EXPECT_DOUBLE_EQ(p.update(8.0, false).signed_velocity_mm_s, -3.0);
  EXPECT_EQ(p.update(10.0, false).mode, Mode::Stop);
  EXPECT_TRUE(p.update(9.5, true).complete);
}
TEST(DescentForcePolicy, StoppedAcceptanceIncludesBothBoundaries) {
  for (const double force : {9.5, 11.0}) {
    Policy p(10.0, 0.0);
    p.update(0.0, true);
    p.update(10.0, false);
    EXPECT_TRUE(p.update(force, true).complete);
  }
}
TEST(DescentForcePolicy, InitialAtTargetOrMildOvershootCompletesOnlyAtRest) {
  for (const double force : {10.0, 11.0}) {
    Policy p(10.0, force);
    EXPECT_EQ(p.update(force, false).mode, Mode::Stop);
    EXPECT_TRUE(p.update(force, true).complete);
  }
}
TEST(DescentForcePolicy, InitialAboveUpperBandRetreatsAndBelowTargetDescends) {
  Policy high(10.0, 11.00001);
  EXPECT_DOUBLE_EQ(high.update(11.00001, true).signed_velocity_mm_s, 5.0);
  Policy low(10.0, 9.8);
  EXPECT_EQ(low.update(9.8, true).mode, Mode::MovingDown);
}
TEST(DescentForcePolicy, InitialMotionMustBeConfirmedStoppedBeforeStarting) {
  Policy p(10.0, 0.0);
  EXPECT_EQ(p.update(0.0, false).mode, Mode::Stop);
  EXPECT_EQ(p.update(0.0, true).mode, Mode::MovingDown);
}
TEST(DescentForcePolicy, HasNoIterationOrRetryLimit) {
  Policy p(10.0, 0.0);
  p.update(0.0, true);
  for (int i = 0; i < 100000; ++i) {
    EXPECT_EQ(p.update(0.0, false).mode, Mode::MovingDown);
  }
  p.update(10.0, false);
  for (int i = 0; i < 1000; ++i) {
    EXPECT_EQ(p.update(11.1, true, 10.0*i).mode, Mode::MovingUp);
    EXPECT_EQ(p.update(9.0, false, 10.0*(i+1)).mode, Mode::Stop);
    EXPECT_EQ(p.update(9.0, true, 10.0*(i+1)).mode, Mode::MovingDown);
    EXPECT_EQ(p.update(10.0, false, 10.0*(i+1)).mode, Mode::Stop);
  }
  EXPECT_TRUE(p.update(10.0, true).complete);
}
TEST(DescentForcePolicy, ValidatesTargetAndFiniteForce) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double target : {0.0, -1.0, 13.0, 14.0, nan, inf}) {
    EXPECT_THROW(Policy(target, 0.0), std::invalid_argument);
  }
  EXPECT_THROW(Policy(10.0, nan), std::invalid_argument);
  EXPECT_THROW(Policy(10.0, inf), std::invalid_argument);
  Policy p(10.0, 0.0);
  EXPECT_THROW(p.update(nan, true), std::invalid_argument);
  EXPECT_THROW(p.update(inf, false), std::invalid_argument);
  EXPECT_EQ(p.update(0.0, true).mode, Mode::MovingDown);
}
