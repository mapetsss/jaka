// Pure value contracts: no ROS initialization, robot object or SDK library.
// Missing requested headers/API are the explicitly authorized D1 compile RED.
#include <gtest/gtest.h>
#include <chrono>
#include <type_traits>
#include <utility>
#include "jaka_driver/servo_cleanup_context.hpp"
#include "jaka_driver/linear_cycle_progress.hpp"

using namespace jaka_driver;
using namespace std::chrono_literals;
using ProgressClock = std::chrono::steady_clock;

static_assert(std::is_enum_v<CleanupResponsibility>);
static_assert(noexcept(std::declval<ServoCleanupContext &>().mark_servo_requested()));
static_assert(noexcept(std::declval<ServoCleanupContext &>().mark_edg_requested()));
static_assert(noexcept(std::declval<ServoCleanupContext &>().confirm_servo_exit()));
static_assert(noexcept(std::declval<ServoCleanupContext &>().confirm_edg_exit()));
static_assert(noexcept(std::declval<const ServoCleanupContext &>().resolved()));

TEST(ServoCleanupContextTest, ServoRequestRetainsDebtUntilExplicitExit)
{
  ServoCleanupContext cleanup;
  EXPECT_TRUE(cleanup.resolved());
  cleanup.mark_servo_requested();
  EXPECT_FALSE(cleanup.resolved());
  cleanup.confirm_servo_exit();
  EXPECT_TRUE(cleanup.resolved());
  // A later possibly-applied enable is a new responsibility, even after exit.
  cleanup.mark_servo_requested();
  EXPECT_FALSE(cleanup.resolved());
}

TEST(ServoCleanupContextTest, EdgRequestRetainsDebtUntilExplicitExit)
{
  ServoCleanupContext cleanup;
  cleanup.mark_edg_requested();
  EXPECT_FALSE(cleanup.resolved());
  cleanup.confirm_edg_exit();
  EXPECT_TRUE(cleanup.resolved());
  cleanup.mark_edg_requested();
  EXPECT_FALSE(cleanup.resolved());
}

TEST(ServoCleanupContextTest, ServoExitCannotDischargeEdgResponsibility)
{
  ServoCleanupContext cleanup;
  cleanup.mark_servo_requested();
  cleanup.mark_edg_requested();
  cleanup.confirm_servo_exit();
  EXPECT_FALSE(cleanup.resolved());
  cleanup.confirm_edg_exit();
  EXPECT_TRUE(cleanup.resolved());
}

TEST(ServoCleanupContextTest, EdgExitCannotDischargeServoResponsibility)
{
  ServoCleanupContext cleanup;
  cleanup.mark_servo_requested();
  cleanup.mark_edg_requested();
  cleanup.confirm_edg_exit();
  EXPECT_FALSE(cleanup.resolved());
  cleanup.confirm_servo_exit();
  EXPECT_TRUE(cleanup.resolved());
}

static_assert(noexcept(std::declval<LinearCycleProgress &>().observe_arrival(
  false, std::declval<ProgressClock::time_point>())));
static_assert(noexcept(std::declval<const LinearCycleProgress &>().return_ready(
  std::declval<ProgressClock::time_point>())));
static_assert(noexcept(std::declval<const LinearCycleProgress &>().advance_ready()));
static_assert(noexcept(std::declval<LinearCycleProgress &>().record_return_submitted(
  std::declval<ProgressClock::time_point>())));
static_assert(noexcept(std::declval<LinearCycleProgress &>().record_next_target_submitted()));

TEST(LinearCycleProgressTest, FirstArrivalAndInterruptedPairCannotStartHold)
{
  const ProgressClock::time_point origin{};
  // The context is constructed only after the real first target submission
  // succeeds; command 1 is already acknowledged, not a command to send again.
  LinearCycleProgress progress(2U, 2.0);
  EXPECT_EQ(progress.submitted_commands(), 1U);
  EXPECT_EQ(progress.total_commands(), 4U);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::MovingToTarget);
  progress.observe_arrival(true, origin);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::MovingToTarget);
  EXPECT_FALSE(progress.return_ready(origin + 5s));
  EXPECT_FALSE(progress.record_return_submitted(origin + 5s));
  progress.observe_arrival(false, origin + 1s);
  progress.observe_arrival(true, origin + 2s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::MovingToTarget);
  EXPECT_FALSE(progress.return_ready(origin + 5s));
  progress.observe_arrival(true, origin + 3s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Holding);
  EXPECT_FALSE(progress.return_ready(origin + 4s));
  EXPECT_TRUE(progress.return_ready(origin + 5s));
  EXPECT_EQ(progress.submitted_commands(), 1U);
}

TEST(LinearCycleProgressTest, HoldReadinessDoesNotCommitAndRepeatedObservationsDoNotRestartHold)
{
  const ProgressClock::time_point origin{};
  LinearCycleProgress progress(1U, 2.0);
  progress.observe_arrival(true, origin);
  progress.observe_arrival(true, origin + 1s);
  progress.observe_arrival(true, origin + 2s);
  EXPECT_FALSE(progress.return_ready(origin + 2s));
  EXPECT_FALSE(progress.record_return_submitted(origin + 2s));
  EXPECT_TRUE(progress.return_ready(origin + 3s));
  EXPECT_TRUE(progress.return_ready(origin + 4s));
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Holding);
  EXPECT_EQ(progress.submitted_commands(), 1U);
  // This commit corresponds to a successful SDK return command. An SDK error
  // or cancellation never calls it; readiness alone cannot claim delivery.
  EXPECT_TRUE(progress.record_return_submitted(origin + 4s));
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Returning);
  EXPECT_EQ(progress.submitted_commands(), 2U);
  EXPECT_FALSE(progress.record_return_submitted(origin + 4s));
  EXPECT_EQ(progress.submitted_commands(), 2U);
  EXPECT_FALSE(progress.advance_ready());
  EXPECT_FALSE(progress.record_next_target_submitted());
}

TEST(LinearCycleProgressTest, TwoPositiveHoldCyclesRequireReturnArrivalBeforeNextTarget)
{
  const ProgressClock::time_point origin{};
  LinearCycleProgress progress(2U, 2.0);
  EXPECT_FALSE(progress.advance_ready());
  EXPECT_FALSE(progress.record_next_target_submitted());
  progress.observe_arrival(true, origin);
  progress.observe_arrival(true, origin + 1s);
  ASSERT_TRUE(progress.record_return_submitted(origin + 3s));
  progress.observe_arrival(true, origin + 4s);
  EXPECT_FALSE(progress.advance_ready());
  progress.observe_arrival(false, origin + 5s);
  progress.observe_arrival(true, origin + 6s);
  EXPECT_FALSE(progress.advance_ready());
  progress.observe_arrival(true, origin + 7s);
  ASSERT_TRUE(progress.advance_ready());
  EXPECT_EQ(progress.submitted_commands(), 2U);
  ASSERT_TRUE(progress.record_next_target_submitted());
  EXPECT_EQ(progress.phase(), LinearCyclePhase::MovingToTarget);
  EXPECT_EQ(progress.submitted_commands(), 3U);
  EXPECT_FALSE(progress.record_next_target_submitted());
  progress.observe_arrival(true, origin + 8s);
  progress.observe_arrival(true, origin + 9s);
  EXPECT_FALSE(progress.return_ready(origin + 10s));
  ASSERT_TRUE(progress.record_return_submitted(origin + 11s));
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Returning);
  EXPECT_EQ(progress.submitted_commands(), 4U);
  EXPECT_FALSE(progress.advance_ready());
  progress.observe_arrival(true, origin + 12s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Returning);
  progress.observe_arrival(true, origin + 13s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Completed);
  EXPECT_FALSE(progress.return_ready(origin + 14s));
  EXPECT_FALSE(progress.record_return_submitted(origin + 14s));
  EXPECT_FALSE(progress.record_next_target_submitted());
  EXPECT_EQ(progress.submitted_commands(), 4U);
}

TEST(LinearCycleProgressTest, ZeroHoldKeepsLookaheadAndNeedsPostSubmissionFinalEvidence)
{
  const ProgressClock::time_point origin{};
  LinearCycleProgress progress(2U, 0.0);
  // Queue capacity/cancel checks stay in the real server. This value object
  // must not impose a positive-hold arrival barrier on zero-hold lookahead.
  EXPECT_TRUE(progress.return_ready(origin));
  ASSERT_TRUE(progress.record_return_submitted(origin));
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Returning);
  ASSERT_TRUE(progress.advance_ready());
  ASSERT_TRUE(progress.record_next_target_submitted());
  EXPECT_EQ(progress.submitted_commands(), 3U);
  progress.observe_arrival(true, origin + 1s);
  ASSERT_TRUE(progress.record_return_submitted(origin + 1s));
  EXPECT_EQ(progress.submitted_commands(), 4U);
  // The true observation above preceded command 4 and cannot complete it.
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Returning);
  EXPECT_FALSE(progress.advance_ready());
  progress.observe_arrival(false, origin + 2s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Returning);
  progress.observe_arrival(true, origin + 3s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Completed);
  EXPECT_FALSE(progress.record_return_submitted(origin + 4s));
  EXPECT_FALSE(progress.record_next_target_submitted());
}

TEST(LinearCycleProgressTest, OneWayMoveCompletesOnlyFromNewTargetEvidence)
{
  const ProgressClock::time_point origin{};
  LinearCycleProgress progress(0U, 0.0);
  EXPECT_EQ(progress.total_commands(), 1U);
  EXPECT_EQ(progress.submitted_commands(), 1U);
  EXPECT_FALSE(progress.return_ready(origin));
  EXPECT_FALSE(progress.advance_ready());
  progress.observe_arrival(false, origin);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::MovingToTarget);
  progress.observe_arrival(true, origin + 1s);
  EXPECT_EQ(progress.phase(), LinearCyclePhase::Completed);
}
