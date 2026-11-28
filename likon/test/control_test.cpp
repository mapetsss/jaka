#include "test_support.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace likon_native_force::test
{
TEST(Validation, MissingSpeedAndNoHumanDefaults)
{
  EXPECT_FALSE(validate(Request{}).success);
  auto value = request();
  value.speed_m_s = 0.0;
  EXPECT_NE(validate(value).message.find("speed_m_s"), std::string::npos);
  value.speed_m_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate(value).success);
}

TEST(Validation, ForceTimingReferenceAndDirection)
{
  auto value = request();
  value.inward_normal = {0.0, 0.0, -2.0};
  EXPECT_FALSE(validate(value).success);
  value = request();
  value.target.massage_n = 5.0;
  EXPECT_FALSE(validate(value).success);
  value.target.transition_s = 0.1;
  value.target.maximum_rate_n_s = 1.0;
  EXPECT_FALSE(validate(value).success);
  value = request();
  value.loss_force_n = value.regain_force_n;
  EXPECT_FALSE(validate(value).success);
  value = request();
  value.force_reference.clear();
  EXPECT_FALSE(validate(value).success);
}

TEST(Validation, UnknownCapabilitiesRejectBeforeAnyCommand)
{
  Fixture fixture;
  EXPECT_FALSE(fixture.control.start(fixture.config, {}, fixture.observation,
                                     fixture.now_s).success);
  EXPECT_FALSE(fixture.control.take_command());
  EXPECT_FALSE(fixture.control.snapshot().recovery_required);
  auto available = capabilities();
  available.source_freshness = false;
  EXPECT_FALSE(preflight(fixture.config, available).success);
  available = capabilities();
  available.local_target_schedule = false;
  EXPECT_TRUE(preflight(fixture.config, available).success);  // Constant hold.
  fixture.config.target.amplitude_n = 1.0;
  fixture.config.target.period_s = 1.0;
  EXPECT_FALSE(preflight(fixture.config, available).success);
}

TEST(Target, SmoothTransitionAndBoundedRhythm)
{
  const TargetProfile profile{4.0, 6.0, 1.0, 2.0, 2.0, 4.0};
  EXPECT_DOUBLE_EQ(target_force(profile, -1.0), 4.0);
  EXPECT_DOUBLE_EQ(target_force(profile, 0.0), 4.0);
  EXPECT_DOUBLE_EQ(target_force(profile, 0.5), 5.0);
  EXPECT_DOUBLE_EQ(target_force(profile, 1.0), 6.0);
  EXPECT_DOUBLE_EQ(target_force(profile, 2.0), 8.0);
  EXPECT_DOUBLE_EQ(target_force(profile, 3.0), 6.0);
  double previous = target_force(profile, 0.0);
  for (int i = 1; i <= 4000; ++i)
  {
    const double force = target_force(profile, i * 0.001);
    EXPECT_LE(std::abs(force - previous) / 0.001, 4.0);
    previous = force;
  }
}

TEST(Target, RelativeTargetDoesNotDoubleContactForce)
{
  EXPECT_DOUBLE_EQ(cabinet_relative_target(4.0, 0.0, -1.0), -4.0);
  EXPECT_DOUBLE_EQ(cabinet_target(4.0, -1.0), -4.0);
}

TEST(Budget, TotalPathIsNotDoubleSidedTravel)
{
  EventBudget budget;
  ASSERT_TRUE(budget.begin(0.0, {}, {0.0, 0.0, 1.0}).success);
  ASSERT_TRUE(budget.update(1.0, {0.0, 0.0, 0.025}).success);
  EXPECT_FALSE(budget.begin(1.0, {}, {0.0, 0.0, 1.0}).success);
  EXPECT_FALSE(budget.update(2.0, {0.0, 0.0, 0.009}).success);
  EXPECT_NEAR(budget.distance_m(), 0.041, 1e-12);
}

TEST(Budget, RepeatedEpisodesAccumulateAndTangentialMotionIsExcluded)
{
  EventBudget budget;
  ASSERT_TRUE(budget.begin(0.0, {}, {0.0, 0.0, 1.0}).success);
  ASSERT_TRUE(budget.update(2.0, {0.5, 0.0, 0.01}).success);
  budget.close();
  ASSERT_TRUE(budget.begin(10.0, {}, {0.0, 0.0, 1.0}).success);
  EXPECT_FALSE(budget.update(13.0, {}).success);
  EXPECT_DOUBLE_EQ(budget.elapsed_s(), 5.0);
  EXPECT_DOUBLE_EQ(budget.distance_m(), 0.01);
  budget.close();
  EXPECT_FALSE(budget.begin(14.0, {}, {0.0, 0.0, 1.0}).success);
}

TEST(Budget, FutureContactSessionsShareOneTaskRecoveryLedger)
{
  EventBudget task_ledger;
  ASSERT_TRUE(task_ledger.begin(0.0, {}, {0.0, 0.0, -1.0}).success);
  ASSERT_TRUE(task_ledger.update(1.0, {0.0, 0.0, -0.025}).success);
  task_ledger.close();
  Fixture input;
  Supervisor first(task_ledger);
  ASSERT_TRUE(first.start(input.config, capabilities(), input.observation, input.now_s).success);
  EXPECT_DOUBLE_EQ(first.recovery_budget().distance_m(), 0.025);
  EXPECT_DOUBLE_EQ(first.recovery_budget().elapsed_s(), 1.0);
  Supervisor next_contact(task_ledger);
  EXPECT_EQ(&next_contact.recovery_budget(), &first.recovery_budget());
  ASSERT_TRUE(task_ledger.begin(10.0, {}, {0.0, 0.0, -1.0}).success);
  EXPECT_FALSE(task_ledger.update(11.0, {0.0, 0.0, -0.016}).success);
  EXPECT_GE(next_contact.recovery_budget().distance_m(), 0.040);
}

TEST(Validation, SharedActiveOrExhaustedRecoveryLedgerRejectsStart)
{
  Fixture input;
  EventBudget task_ledger;
  ASSERT_TRUE(task_ledger.begin(0.0, {}, input.config.inward_normal).success);
  Supervisor during_event(task_ledger);
  const auto active =
      during_event.start(input.config, capabilities(), input.observation, input.now_s);
  EXPECT_FALSE(active.success);
  EXPECT_NE(active.message.find("still active"), std::string::npos);
  EXPECT_FALSE(during_event.take_command());

  EXPECT_FALSE(task_ledger.update(5.0, {}).success);
  task_ledger.close();
  Supervisor after_exhaustion(task_ledger);
  const auto exhausted =
      after_exhaustion.start(input.config, capabilities(), input.observation, input.now_s);
  EXPECT_FALSE(exhausted.success);
  EXPECT_NE(exhausted.message.find("exhausted"), std::string::npos);
  EXPECT_FALSE(after_exhaustion.take_command());
}

TEST(Supervision, EnablingDoesNotProveContactOrAdvanceWithoutReceipt)
{
  Fixture fixture;
  ASSERT_TRUE(fixture.control.start(fixture.config, capabilities(), fixture.observation,
                                    fixture.now_s).success);
  fixture.dispatch(false);
  fixture.observation.force_enabled = true;
  fixture.tick(0.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kPreparation);
  EXPECT_FALSE(fixture.control.snapshot().baseline_n);
}

TEST(Supervision, ConstantPressCompleteOnlyAfterIndependentReleaseEvidence)
{
  Fixture fixture;
  fixture.config.reverse_n = 0.3;
  fixture.massage();
  EXPECT_DOUBLE_EQ(*fixture.control.snapshot().baseline_n, 4.0);
  for (int i = 0; i < 20 && fixture.control.snapshot().stage == Stage::kMassage; ++i)
    fixture.tick(4.0);
  ASSERT_EQ(fixture.control.snapshot().stage, Stage::kStopping);
  EXPECT_TRUE(fixture.control.snapshot().recovery_required);
  EXPECT_FALSE(fixture.control.snapshot().success);
  fixture.finish_release();
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kComplete);
  EXPECT_TRUE(fixture.control.snapshot().success);
  EXPECT_FALSE(fixture.control.snapshot().recovery_required);
}

TEST(Supervision, OrdinaryVariationDoesNotResetOrPauseMassage)
{
  Fixture fixture;
  fixture.massage();
  for (int i = 0; i < 10; ++i)
    fixture.tick(i % 2 == 0 ? 3.5 : 4.5);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kMassage);
  EXPECT_NEAR(fixture.control.snapshot().effective_s, 0.2, 1e-10);
  EXPECT_EQ(std::count(fixture.commands.begin(), fixture.commands.end(), CommandKind::kMassage), 1);
}

TEST(Supervision, TangentialAcceptanceDoesNotProveContinuousMotion)
{
  Fixture fixture;
  fixture.config.tangent_required = true;
  fixture.massage();
  fixture.tick(4.0);
  EXPECT_DOUBLE_EQ(fixture.control.snapshot().effective_s, 0.0);
  fixture.observation.tangent_active = true;
  fixture.tick(4.0);
  EXPECT_DOUBLE_EQ(fixture.control.snapshot().effective_s, 0.0);
  fixture.tick(4.0);
  EXPECT_GT(fixture.control.snapshot().effective_s, 0.0);
}

TEST(Supervision, ContactLossRecoveryHasHysteresisAndCumulativeOrigin)
{
  Fixture fixture;
  fixture.massage();
  for (int i = 0; i < 6 && fixture.control.snapshot().stage != Stage::kRecovery; ++i)
    fixture.tick(i == 0 ? 0.5 : 1.5);
  ASSERT_EQ(fixture.control.snapshot().stage, Stage::kRecovery);
  const double elapsed = fixture.control.recovery_budget().elapsed_s();
  const double effective = fixture.control.snapshot().effective_s;
  fixture.tick(1.5);
  EXPECT_DOUBLE_EQ(fixture.control.snapshot().effective_s, effective);
  for (int i = 0; i < 5 && fixture.control.snapshot().stage != Stage::kMassage; ++i)
    fixture.tick(4.0);
  ASSERT_EQ(fixture.control.snapshot().stage, Stage::kMassage);
  EXPECT_GT(fixture.control.recovery_budget().elapsed_s(), elapsed);
  const double used = fixture.control.recovery_budget().elapsed_s();
  fixture.tick(0.5);
  fixture.tick(0.5);
  EXPECT_GT(fixture.control.recovery_budget().elapsed_s(), used);
}

TEST(Supervision, NormalFollowInsufficiencyIsNotImmediateContactLoss)
{
  Fixture fixture;
  fixture.config.massage_duration_s = 1.0;
  fixture.massage();
  for (int i = 0; i < 15 && !fixture.control.snapshot().fault_latched; ++i)
    fixture.tick(7.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_NE(fixture.control.snapshot().reason.find("insufficient"), std::string::npos);
}

TEST(Supervision, NativeNormalSpeedUsesCurrentRequest)
{
  Fixture fixture;
  fixture.massage();
  fixture.observation.velocity_m_s[2] = -0.011;
  fixture.tick(4.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
}

TEST(Supervision, ReverseHasDwellHysteresisAndCannotBeRebaselined)
{
  Fixture fixture;
  fixture.config.reverse_n = 1.0;
  fixture.massage();
  fixture.tick(2.8);
  fixture.tick(3.1);  // In hysteresis band; original candidate persists.
  fixture.tick(2.8);
  fixture.tick(2.8);
  EXPECT_TRUE(fixture.control.snapshot().reverse_latched);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_DOUBLE_EQ(*fixture.control.snapshot().baseline_n, 4.0);
  EXPECT_FALSE(fixture.control.start(fixture.config, capabilities(), fixture.observation,
                                     fixture.now_s).success);
}

TEST(Supervision, IntentionalTargetReductionIsNotReverseExit)
{
  Fixture fixture;
  fixture.config.target = {4.0, 3.0, 0.3, 0.0, 0.0, 10.0};
  fixture.config.reverse_n = 0.3;
  fixture.start();
  fixture.observation.force_enabled = true;
  for (int i = 0; i < 12 && fixture.control.snapshot().stage != Stage::kTransition; ++i)
    fixture.tick(4.0);
  ASSERT_EQ(fixture.control.snapshot().stage, Stage::kTransition);
  const double transition_start = fixture.now_s;
  for (int i = 0; i < 30 && fixture.control.snapshot().stage == Stage::kTransition; ++i)
    fixture.tick(target_force(fixture.config.target, fixture.now_s + 0.02 - transition_start));
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kMassage);
  EXPECT_FALSE(fixture.control.snapshot().reverse_latched);
}

TEST(Supervision, RepeatedCachedFeedbackCannotAccrueTimeOrBeRelabeled)
{
  Fixture fixture;
  fixture.massage();
  const double effective = fixture.control.snapshot().effective_s;
  fixture.control.step(fixture.observation, fixture.now_s + 0.01);
  EXPECT_DOUBLE_EQ(fixture.control.snapshot().effective_s, effective);
  fixture.observation.acquisition_s = fixture.now_s + 0.009;
  fixture.observation.read_finished_s = fixture.now_s + 0.009;
  fixture.observation.host_received_s = fixture.now_s + 0.009;
  fixture.control.step(fixture.observation, fixture.now_s + 0.01);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
}

TEST(Supervision, HostReceiveCannotReplaceControllerAcquisition)
{
  Fixture fixture;
  fixture.observation.acquisition_s.reset();
  EXPECT_FALSE(fixture.control.start(fixture.config, capabilities(), fixture.observation,
                                     fixture.now_s).success);
}

TEST(Supervision, FeedbackLossCannotProveSeparationOrStop)
{
  Fixture fixture;
  fixture.massage();
  fixture.control.step(fixture.observation, fixture.now_s + 0.2);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  fixture.control.step(fixture.observation, fixture.now_s + 0.21);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kUnknown);
  EXPECT_TRUE(fixture.control.snapshot().recovery_required);
  EXPECT_FALSE(fixture.control.snapshot().success);
}

TEST(Supervision, ReaderRestartAndForeignSessionDoNotResume)
{
  Fixture fixture;
  fixture.massage();
  fixture.observation.reader_epoch = "reconnected";
  fixture.tick(4.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  Fixture other;
  other.massage();
  other.observation.session_id = "other";
  other.tick(4.0);
  EXPECT_EQ(other.control.snapshot().stage, Stage::kAbnormalStop);
}

TEST(Supervision, BlockedCommandAndStopFailureRemainUnknown)
{
  Fixture fixture;
  fixture.start();
  Receipt receipt;
  receipt.command = *fixture.command;
  receipt.outcome = Outcome::kAccepted;
  receipt.submitted_s = fixture.now_s;
  receipt.returned_s = fixture.now_s + 3.0;
  // Already accepted duplicate is ignored. Exercise a new, unacknowledged start.
  Fixture waiting;
  ASSERT_TRUE(waiting.control.start(waiting.config, capabilities(), waiting.observation,
                                    waiting.now_s).success);
  waiting.dispatch(false);
  receipt.command = *waiting.command;
  waiting.control.ack(receipt);
  waiting.dispatch(false);
  ASSERT_EQ(waiting.control.snapshot().stage, Stage::kAbnormalStop);
  receipt.command = *waiting.command;
  receipt.outcome = Outcome::kUnknown;
  receipt.submitted_s = receipt.command.issued_s;
  receipt.returned_s = receipt.submitted_s;
  waiting.control.ack(receipt);
  EXPECT_EQ(waiting.control.snapshot().stage, Stage::kUnknown);
  EXPECT_TRUE(waiting.control.snapshot().recovery_required);
}

TEST(Supervision, CancelLatchesAndDoesNotClaimStop)
{
  Fixture fixture;
  fixture.massage();
  fixture.control.cancel();
  fixture.tick(4.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_FALSE(fixture.control.snapshot().success);
  EXPECT_TRUE(fixture.control.snapshot().recovery_required);
}

TEST(Supervision, CanceledTaskCanReleaseButCannotBecomeSuccessful)
{
  Fixture fixture;
  fixture.massage();
  fixture.control.cancel();
  fixture.tick(4.0);
  fixture.observation.force_enabled = false;
  fixture.finish_release();
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kComplete);
  EXPECT_FALSE(fixture.control.snapshot().success);
  EXPECT_FALSE(fixture.control.snapshot().recovery_required);
  EXPECT_TRUE(fixture.control.snapshot().canceled);
}

TEST(Supervision, ApproachSearchTimesOutWithoutResettingAtContactConfirmation)
{
  Fixture fixture;
  fixture.config.stage_timeout_s = 8.0;
  fixture.start();
  fixture.observation.force_enabled = true;
  fixture.tick(0.0);
  for (int i = 0; i < 260 && !fixture.control.snapshot().fault_latched; ++i)
    fixture.tick(i % 2 == 0 ? 4.0 : 0.0);  // Alternating cannot certify contact.
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_GE(fixture.control.approach_budget().elapsed_s(), 5.0);
  EXPECT_FALSE(fixture.control.snapshot().baseline_n);
}

TEST(Supervision, ApproachPathIncludesBothDirectionsAndSubcommands)
{
  Fixture fixture;
  fixture.start();
  fixture.observation.force_enabled = true;
  fixture.tick(0.0);
  fixture.observation.tcp_m[2] = -0.025;
  fixture.tick(0.0);
  fixture.observation.tcp_m[2] = -0.009;
  fixture.tick(0.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_GE(fixture.control.approach_budget().distance_m(), 0.04);
}

TEST(Supervision, AbsoluteWrenchLimitRemainsIndependentOfSoftwareBaseline)
{
  Fixture fixture;
  fixture.massage();
  fixture.observation.compensated_world_wrench[3] = 11.0;
  fixture.tick(4.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_DOUBLE_EQ(*fixture.control.snapshot().baseline_n, 4.0);
}

TEST(Supervision, StopAcceptedWithoutObservedPhysicalStopCannotUnload)
{
  Fixture fixture;
  fixture.massage();
  fixture.control.cancel();
  fixture.tick(4.0);
  fixture.observation.motion_stopped = false;
  fixture.observation.force_enabled = false;
  fixture.tick(4.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
  EXPECT_NE(fixture.command->kind, CommandKind::kUnload);
}

TEST(Supervision, RetreatNeverKeepsMassageForceEnabled)
{
  Fixture fixture;
  fixture.massage();
  while (fixture.control.snapshot().stage == Stage::kMassage)
    fixture.tick(4.0);
  fixture.tick(4.0);
  fixture.observation.unloaded = true;
  fixture.tick(0.0);
  fixture.observation.force_enabled = false;
  fixture.tick(0.0);
  fixture.tick(0.0);
  ASSERT_EQ(fixture.control.snapshot().stage, Stage::kRetreat);
  fixture.observation.force_enabled = true;
  fixture.tick(0.0);
  EXPECT_EQ(fixture.control.snapshot().stage, Stage::kAbnormalStop);
}

TEST(Supervision, CabinetReverseEventIsNotClearedByLowForceOrCancelRecovery)
{
  Fixture fixture;
  fixture.massage();
  fixture.observation.cabinet_reverse_latched = true;
  fixture.tick(4.0);
  EXPECT_TRUE(fixture.control.snapshot().reverse_latched);
  fixture.observation.force_enabled = false;
  fixture.tick(0.0);
  EXPECT_TRUE(fixture.control.snapshot().reverse_latched);
  EXPECT_TRUE(fixture.control.snapshot().fault_latched);
}

TEST(Recording, SeparateTimesRawBaselineAndCommandErrorArePreserved)
{
  Fixture fixture;
  fixture.start();
  std::ostringstream samples;
  write_csv_header(samples);
  ASSERT_TRUE(write_csv_sample(samples, fixture.config, fixture.observation,
      fixture.control.snapshot(), fixture.now_s, "test,quoted\"event"));
  EXPECT_NE(samples.str().find("acquisition_s"), std::string::npos);
  EXPECT_NE(samples.str().find("read_start_s"), std::string::npos);
  EXPECT_NE(samples.str().find("test,quoted\"\"event"), std::string::npos);
  Receipt receipt;
  receipt.command = *fixture.command;
  receipt.backend_error = -99;
  receipt.message = "SDK failure";
  std::ostringstream events;
  EXPECT_TRUE(write_csv_receipt(events, receipt));
  EXPECT_NE(events.str().find("-99"), std::string::npos);
}
} // namespace likon_native_force::test
