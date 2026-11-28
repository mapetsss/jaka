// Pure in-process test doubles; no ROS context, SDK, transport or robot nodes.
#include "current_technique_test_support.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/current_native_backend.hpp"
#include "massage_task/current_native_recovery_ros.hpp"
#include <gtest/gtest.h>
#include <thread>
using namespace std::chrono_literals;
using namespace massage_task;
using namespace massage_motion;
#include "native_current_backend_test_support.hpp"
using native_current_test::NativeRig;

TEST(NativeCurrentStages, LoadHasMeasuredTargetAndSameBatchActual)
{
  NativeRig r;
  auto v = r.run(CurrentTechniqueStage::kLoad);
  ASSERT_TRUE(v.success) << v.message;
  ASSERT_TRUE(v.force_feedback);
  EXPECT_TRUE(v.force_target_confirmed);
  EXPECT_EQ(v.actual.sequence, v.force_feedback->read_batch.batch_id);
  EXPECT_EQ(v.actual.source, r.plan.origin.source);
  EXPECT_TRUE(v.actual.recovery_required);
  EXPECT_EQ(r.force->starts, 1);
  EXPECT_EQ(r.scene->prepares, 1);
}

TEST(NativeCurrentStages, TargetExcessAloneDoesNotStopLoadOrCurrentHold)
{
  NativeRig r;
  r.force->force = 1.6;  // Target is 1 N; this remains below the independent frozen profile cap.
  const auto loaded = r.run(CurrentTechniqueStage::kLoad);
  ASSERT_TRUE(loaded.success) << loaded.message;
  const auto held = r.run(CurrentTechniqueStage::kHold);
  ASSERT_TRUE(held.success) << held.message;
  EXPECT_TRUE(held.force_target_confirmed);
  EXPECT_GE(held.maximum_force_n, 1.6);
  EXPECT_EQ(r.force->stops, 0);
  EXPECT_DOUBLE_EQ(r.request.force_n, 1.0);
}

TEST(NativeCurrentStages, AdaptiveReferenceSlowsAtCapAndReachesEndpointWithoutStop)
{
  NativeRig r;
  r.request.frequency_per_min = 3000;
  r.request.run_duration_s = .04;
  r.request.stroke_m = .0005;
  r.config.force_profile.compliance_speed = .005;
  CurrentTechniqueRunner resolver(r.flow(), r.config, r.backend);
  r.request = resolver.resolve_request(r.request);
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  CurrentStagePlan stage;
  stage.stage = CurrentTechniqueStage::kPush;
  stage.requested_duration_s = .02;
  stage.speed_limit_m_s = .005;
  auto end = r.force->pose;
  end.pose.position.x = .0005;
  stage.references = {{r.force->pose, 0, 0}, {end, .02, 0}};
  const auto receipt = r.backend->execute(r.request, r.config, r.plan, stage, {},
      std::chrono::steady_clock::now() + 1s);
  ASSERT_TRUE(receipt.success) << receipt.message;
  EXPECT_NEAR(r.force->pose.pose.position.x, .0005, 1e-12);
  EXPECT_GT(receipt.actual_duration_s, .1);
  EXPECT_GE(receipt.effective_duration_s, .1);
  EXPECT_LE(receipt.effective_duration_s, receipt.actual_duration_s);
  EXPECT_EQ(r.force->stops, 0);
}

TEST(NativeCurrentStages, AdaptiveExtensionStillHonorsCancellationAndSensorFailure)
{
  for (int fault = 0; fault < 3; ++fault)
  {
    NativeRig r;
    r.request.frequency_per_min = 3000;
    r.request.run_duration_s = .04;
    r.request.stroke_m = .0005;
    r.config.force_profile.compliance_speed = .005;
    CurrentTechniqueRunner resolver(r.flow(), r.config, r.backend);
    r.request = resolver.resolve_request(r.request);
    ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
    auto token = std::make_shared<ExecutionCancellation>();
    r.contact->on_reference = [&] {
      if (fault == 0) token->cancel();
      if (fault == 1) r.force->healthy = false;
      if (fault == 2) r.force->stale = true;
    };
    CurrentStagePlan stage;
    stage.stage = CurrentTechniqueStage::kPush;
    stage.requested_duration_s = .02;
    stage.speed_limit_m_s = .005;
    auto end = r.force->pose;
    end.pose.position.x = .0005;
    stage.references = {{r.force->pose, 0, 0}, {end, .02, 0}};
    const auto receipt = r.backend->execute(r.request, r.config, r.plan, stage, token,
        std::chrono::steady_clock::now() + 1s);
    EXPECT_FALSE(receipt.success) << fault;
    EXPECT_TRUE(receipt.recovery_required) << fault;
    EXPECT_FALSE(receipt.message.empty());
  }
}

TEST(NativeCurrentStages, AdaptiveReadLatencyShiftsTimeWithoutRaisingCommandedProfiles)
{
  std::vector<PlannedMotionSegment> commands;
  for (int delay_ms : {0, 8})
  {
    NativeRig r;
    r.request.frequency_per_min = 60;
    r.request.run_duration_s = 1;
    r.request.stroke_m = .0001;
    r.config.force_profile.hold_wall_margin = .5;
    CurrentTechniqueRunner resolver(r.flow(), r.config, r.backend);
    r.request = resolver.resolve_request(r.request);
    ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
    r.force->feedback_delay_ms = delay_ms;
    CurrentStagePlan stage;
    stage.stage = CurrentTechniqueStage::kPush;
    stage.requested_duration_s = .1;
    stage.speed_limit_m_s = .01;
    auto end = r.force->pose;
    end.pose.position.x = .0001;
    stage.references = {{r.force->pose, 0, 0}, {end, .1, 0}};
    const auto out = r.backend->execute(r.request, r.config, r.plan, stage, {},
        std::chrono::steady_clock::now() + 1s);
    ASSERT_TRUE(out.success) << out.message;
    ASSERT_EQ(r.contact->reference_segments.size(), 1U);
    commands.push_back(r.contact->reference_segments.front());
  }
  EXPECT_LE(commands[1].desired_cartesian_speed_m_s,
      1.02 * commands[0].desired_cartesian_speed_m_s);
  EXPECT_LE(commands[1].desired_cartesian_acceleration_m_s2,
      1.02 * commands[0].desired_cartesian_acceleration_m_s2);
}

TEST(NativeCurrentStages, AdaptiveSlowMonitoredMotionExtendsBeforeHoldWallTimeout)
{
  NativeRig r;
  r.request.frequency_per_min = 3000;
  r.request.run_duration_s = .04;
  r.request.stroke_m = .0005;
  r.config.force_profile.compliance_speed = .005;
  CurrentTechniqueRunner resolver(r.flow(), r.config, r.backend);
  r.request = resolver.resolve_request(r.request);
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  r.contact->reference_motion_ms = 300;
  CurrentStagePlan stage;
  stage.stage = CurrentTechniqueStage::kPush;
  stage.requested_duration_s = .02;
  stage.speed_limit_m_s = .005;
  auto end = r.force->pose;
  end.pose.position.x = .0005;
  stage.references = {{r.force->pose, 0, 0}, {end, .02, 0}};
  const auto out = r.backend->execute(r.request, r.config, r.plan, stage, {},
      std::chrono::steady_clock::now() + 1s);
  ASSERT_TRUE(out.success) << out.message;
  EXPECT_GE(out.actual_duration_s, .3);
  EXPECT_GE(out.effective_duration_s, .3);
  EXPECT_LE(out.effective_duration_s, out.actual_duration_s);
  EXPECT_NEAR(r.force->pose.pose.position.x, .0005, 1e-12);
  EXPECT_EQ(r.force->stops, 0);
}

TEST(NativeCurrentStages, CadenceWaitMonitorsContactWithoutCreditingTreatmentTime)
{
  NativeRig r;
  r.request.technique = TechniquePathType::kKnead;
  r.request.radius_m = .001;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  const auto before = r.force->feedback().read_batch.batch_id;
  CurrentStagePlan wait;
  wait.stage = CurrentTechniqueStage::kCadenceWait;
  const auto began = std::chrono::steady_clock::now();
  wait.cadence_until = began + 30ms;
  const auto out = r.backend->execute(r.request, r.config, r.plan, wait, {}, began + 1s);
  ASSERT_TRUE(out.success) << out.message;
  EXPECT_GE(std::chrono::steady_clock::now() - began, 30ms);
  EXPECT_GT(out.actual.sequence, before);
  EXPECT_DOUBLE_EQ(out.effective_duration_s, 0.0);
  EXPECT_FALSE(out.control_released);
  EXPECT_TRUE(out.force_target_confirmed);
}

TEST(NativeCurrentStages, FullCadenceKneadKeepsTargetExcessWithoutCallingStop)
{
  NativeRig r;
  r.request.technique = TechniquePathType::kKnead;
  r.request.frequency_per_min = 30;
  r.request.run_duration_s = 4.1;
  r.request.radius_m = .0001;
  r.config.sample_period_s = .05;
  r.force->force = 1.6;
  CurrentTechniqueRunner runner(r.flow(), r.config, r.backend);
  const auto out = runner.run(r.request);
  ASSERT_TRUE(out.success) << out.message;
  EXPECT_EQ(out.completed_cycles, 2U);
  EXPECT_GE(out.actual_run_duration_s, 4.1);
  EXPECT_DOUBLE_EQ(out.requested_duration_s, 4.1);
  EXPECT_GE(out.maximum_force_n, 1.6);
  EXPECT_GT(out.effective_duration_s, 3.0);
}

TEST(NativeCurrentStages, FullCadencePushIncludesResetAndWaitsAfterFinalRelease)
{
  NativeRig r;
  r.request.frequency_per_min = 15;
  r.request.run_duration_s = 8.2;
  r.request.stroke_m = .0005;
  r.config.sample_period_s = .05;
  CurrentTechniqueRunner runner(r.flow(), r.config, r.backend);
  const auto out = runner.run(r.request);
  ASSERT_TRUE(out.success) << out.message;
  EXPECT_EQ(out.completed_cycles, 2U);
  EXPECT_GE(out.actual_run_duration_s, 8.2);
  EXPECT_DOUBLE_EQ(out.requested_duration_s, 8.2);
  EXPECT_EQ(r.force->starts, 2);
  EXPECT_EQ(r.force->completes, 2);
  EXPECT_FALSE(r.backend->pending_identity().pending);
}
TEST(NativeCurrentStages, PrecontactStaleAndHealthFaultNeverStart)
{
  for (int i = 0; i < 2; ++i)
  {
    NativeRig r;
    if (i)
      r.force->healthy = false;
    else
      r.force->stale = true;
    auto v = r.run(CurrentTechniqueStage::kLoad);
    EXPECT_FALSE(v.success);
    EXPECT_EQ(r.force->starts, 0);
    EXPECT_EQ(r.contact->calls, 0);
    EXPECT_FALSE(v.message.empty());
  }
}
TEST(NativeCurrentStages, CanceledLoadNeverStarts)
{
  NativeRig r;
  auto c = std::make_shared<ExecutionCancellation>();
  c->cancel();
  auto v = r.run(CurrentTechniqueStage::kLoad, c);
  EXPECT_FALSE(v.success);
  EXPECT_EQ(r.force->starts, 0);
}
TEST(NativeCurrentStages, UnreachedAndOverforceDoNotReportLoadSuccess)
{
  for (double f : {0., 12.})
  {
    NativeRig r;
    r.force->force = f;
    auto v = r.run(CurrentTechniqueStage::kLoad);
    EXPECT_FALSE(v.success);
    EXPECT_FALSE(v.force_target_confirmed);
    EXPECT_TRUE(v.recovery_required);
    r.backend->abort();
    EXPECT_GT(r.force->stops, 0);
  }
}
TEST(NativeCurrentStages, HoldCountsNewReadIntervalsAndDuplicateDoesNotAccrue)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  auto v = r.run(CurrentTechniqueStage::kHold);
  ASSERT_TRUE(v.success) << v.message;
  EXPECT_GE(v.effective_duration_s, r.request.duration_s);
  EXPECT_LE(v.effective_duration_s, v.actual_duration_s + .005);
  r.force->duplicate = true;
  v = r.run(CurrentTechniqueStage::kHold);
  EXPECT_FALSE(v.success);
  EXPECT_LT(v.effective_duration_s, r.request.duration_s);
}
TEST(NativeCurrentStages, UnknownStartKeepsResponsibilityAndNeverReplaysForDifferentTask)
{
  NativeRig r;
  r.force->fail_start = true;
  r.force->fail_stop = true;
  auto v = r.run(CurrentTechniqueStage::kLoad);
  EXPECT_FALSE(v.success);
  EXPECT_TRUE(v.recovery_required);
  v = r.backend->abort();
  EXPECT_TRUE(v.recovery_required);
  r.request.task_id = "different";
  v = r.run(CurrentTechniqueStage::kLoad);
  EXPECT_FALSE(v.success);
  EXPECT_EQ(r.force->starts, 1);
  EXPECT_EQ(r.free->calls, 0);
}
TEST(NativeCurrentStages, ReleaseRestoresOnlyAfterMeasuredSeparationAndOriginalRecoveryIdentity)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  r.force->fail_begin = true;
  auto v = r.run(CurrentTechniqueStage::kReleaseLift);
  EXPECT_FALSE(v.success);
  EXPECT_TRUE(v.recovery_required);
  int calls = r.contact->calls;
  v = r.backend->recover("foreign", 1, {}, std::chrono::steady_clock::now() + 1s);
  EXPECT_FALSE(v.success);
  EXPECT_EQ(r.contact->calls, calls);
  r.force->fail_begin = false;
  v = r.backend->recover(r.request.task_id, r.request.revision, {},
                         std::chrono::steady_clock::now() + 1s);
  ASSERT_TRUE(v.success) << v.message;
  EXPECT_TRUE(v.unloaded);
  EXPECT_TRUE(v.separated);
  EXPECT_TRUE(v.configuration_restored);
  EXPECT_FALSE(v.recovery_required);
  EXPECT_EQ(r.force->starts, 1);
  EXPECT_GT(r.scene->restores, 0);
}

TEST(NativeCurrentStages, PushAndSpiralUseTimedLinAndActualZWithoutReopeningForce)
{
  for (auto type : {CurrentTechniqueStage::kPush, CurrentTechniqueStage::kSpiral})
  {
    NativeRig r;
    ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
    CurrentStagePlan stage;
    stage.stage = type;
    stage.requested_duration_s = r.request.duration_s;
    stage.speed_limit_m_s = .01;
    auto end = r.force->pose;
    end.pose.position.x = .0001;
    end.pose.position.z = -.004;
    stage.references = {{r.force->pose, 0, 0}, {end, r.request.duration_s, 0}};
    const auto result = r.backend->execute(r.request, r.config, r.plan, stage, {},
                                           std::chrono::steady_clock::now() + 1s);
    EXPECT_TRUE(result.success) << result.message;
    EXPECT_GE(result.effective_duration_s, r.request.duration_s);
    ASSERT_FALSE(r.planner->requests.empty());
    const auto target = std::get<PoseTarget>(r.planner->requests.back().target).pose;
    EXPECT_DOUBLE_EQ(target.pose.position.z, .02);
    EXPECT_EQ(r.force->starts, 1);
  }
}
TEST(NativeCurrentStages, TimedReferenceStartsAtItsIndependentForceReadAfterAcquisitionDelay)
{
  for (const auto kind : {CurrentTechniqueStage::kPush, CurrentTechniqueStage::kSpiral})
  {
    NativeRig r;
    r.request.duration_s = .05;
    r.config.sample_period_s = .02;
    ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
    r.force->feedback_delay_ms = 5; // timestamp is assigned after acquisition, never retimestamped
    CurrentStagePlan stage;
    stage.stage = kind;
    stage.requested_duration_s = r.request.duration_s;
    stage.speed_limit_m_s = .01;
    auto end = r.force->pose;
    end.pose.position.x = .0001;
    stage.references = {{r.force->pose, 0, 0}, {end, r.request.duration_s, 0}};
    const auto receipt = r.backend->execute(r.request, r.config, r.plan, stage, {},
        std::chrono::steady_clock::now() + 500ms);
    ASSERT_TRUE(receipt.success) << receipt.message;
    EXPECT_GE(receipt.effective_duration_s, r.request.duration_s);
    EXPECT_LE(receipt.effective_duration_s, r.request.duration_s + r.config.sample_period_s);
    EXPECT_GE(receipt.actual_duration_s, receipt.effective_duration_s);
    EXPECT_DOUBLE_EQ(r.force->pose.pose.position.x, end.pose.position.x);
  }
}

TEST(NativeCurrentStages, IndependentSeedForceLossCannotBeCreditedAfterForceReturns)
{
  NativeRig r;
  r.request.duration_s = .05;
  r.config.sample_period_s = .02;
  r.config.force_profile.stable_duration = .015; // strictly below unchanged .02s build timeout
  const auto loaded = r.run(CurrentTechniqueStage::kLoad);
  ASSERT_TRUE(loaded.success) << loaded.message;
  r.force->feedback_delay_ms = 5;
  r.force->drop_force_on_delayed_read = 2; // independent seed only; later batches recover to target
  CurrentStagePlan stage;
  stage.stage = CurrentTechniqueStage::kPush;
  stage.requested_duration_s = r.request.duration_s;
  stage.speed_limit_m_s = .01;
  auto end = r.force->pose;
  end.pose.position.x = .0001;
  stage.references = {{r.force->pose, 0, 0}, {end, r.request.duration_s, 0}};
  const auto receipt = r.backend->execute(r.request, r.config, r.plan, stage, {},
      std::chrono::steady_clock::now() + 500ms);
  EXPECT_FALSE(receipt.success);
  EXPECT_LT(receipt.effective_duration_s, r.request.duration_s);
  EXPECT_TRUE(receipt.recovery_required);
}

TEST(NativeCurrentStages, LateClosingReadCannotReplaceForceTimeLostInsideReferenceWindow)
{
  for (const bool lose_seed_force : {false, true})
  {
    NativeRig r;
    r.request.duration_s = .1;
    r.config.sample_period_s = .03;
    r.config.force_profile.stable_duration = .008;
    const auto loaded = r.run(CurrentTechniqueStage::kLoad);
    ASSERT_TRUE(loaded.success) << loaded.message;
    r.force->feedback_delay_ms = 3;
    r.force->drop_force_on_delayed_read = lose_seed_force ? 2 : 0;
    r.force->late_closing_delay_ms = 20;
    r.force->timed_reference_duration_s = r.request.duration_s;
    CurrentStagePlan stage;
    stage.stage = CurrentTechniqueStage::kPush;
    stage.requested_duration_s = r.request.duration_s;
    stage.speed_limit_m_s = .01;
    auto end = r.force->pose;
    end.pose.position.x = .0001;
    stage.references = {{r.force->pose, 0, 0}, {end, r.request.duration_s, 0}};
    const auto receipt = r.backend->execute(r.request, r.config, r.plan, stage, {},
        std::chrono::steady_clock::now() + 1000ms);
    const auto reference_end = r.force->timed_seed_read_ns +
        static_cast<int64_t>(r.request.duration_s * 1e9);
    ASSERT_GT(r.force->late_closing_read_ns, reference_end); // actual late physical acquisition happened
    EXPECT_LT((r.force->late_closing_read_ns - r.force->late_closing_previous_read_ns) * 1e-9,
        r.config.force_profile.feedback_timeout); // no gap rejection masks the credit assertion
    EXPECT_LT(receipt.actual_duration_s, r.request.duration_s + r.config.force_profile.hold_wall_margin);
    if (lose_seed_force)
    {
      EXPECT_FALSE(receipt.success) << receipt.message;
      EXPECT_LT(receipt.effective_duration_s, r.request.duration_s);
      EXPECT_NE(receipt.message.find("有效达力时间不足"), std::string::npos) << receipt.message;
    }
    else
    {
      EXPECT_TRUE(receipt.success) << receipt.message;
      EXPECT_GE(receipt.effective_duration_s, r.request.duration_s);
    }
  }
}

TEST(NativeCurrentStages, AcquisitionCannotExtendOriginalStageWallOrCallerDeadline)
{
  for (const bool expire_wall : {true, false})
  {
    NativeRig r;
    r.request.duration_s = .05;
    r.config.sample_period_s = .02;
    ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
    r.force->feedback_delay_ms = expire_wall ? 50 : 5;
    CurrentStagePlan stage;
    stage.stage = CurrentTechniqueStage::kPush;
    stage.requested_duration_s = r.request.duration_s;
    stage.speed_limit_m_s = .01;
    auto end = r.force->pose;
    end.pose.position.x = .0001;
    stage.references = {{r.force->pose, 0, 0}, {end, r.request.duration_s, 0}};
    const auto deadline = std::chrono::steady_clock::now() + (expire_wall ? 1000ms : 10ms);
    const auto receipt = r.backend->execute(r.request, r.config, r.plan, stage, {}, deadline);
    EXPECT_FALSE(receipt.success);
    EXPECT_TRUE(receipt.recovery_required);
    EXPECT_LT(receipt.effective_duration_s, r.request.duration_s);
    EXPECT_EQ(r.force->starts, 1);
    EXPECT_EQ(r.free->calls, 0);
    if (expire_wall)
      EXPECT_NE(receipt.message.find("墙钟超时"), std::string::npos) << receipt.message;
    else
      EXPECT_NE(receipt.message.find("deadline"), std::string::npos) << receipt.message;
  }
}

TEST(NativeCurrentStages, LateReferenceAndWrongTimeCannotBecomeSuccessfulDuration)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  CurrentStagePlan stage;
  stage.stage = CurrentTechniqueStage::kPush;
  stage.requested_duration_s = .02;
  stage.speed_limit_m_s = .01;
  auto end = r.force->pose;
  end.pose.position.x = .0001;
  stage.references = {{r.force->pose, 0, 0}, {end, .02, 0}};
  r.contact->reference_delay_ms = 40;
  auto v = r.backend->execute(r.request, r.config, r.plan, stage, {},
                              std::chrono::steady_clock::now() + 1s);
  EXPECT_FALSE(v.success);
  EXPECT_TRUE(v.recovery_required);
  stage.references.back().time_s = -1;
  v = r.backend->execute(r.request, r.config, r.plan, stage, {},
                         std::chrono::steady_clock::now() + 1s);
  EXPECT_FALSE(v.success);
}
TEST(NativeCurrentStages, CompletedForceReleaseKeepsOriginalIdentityUntilSceneRecovery)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  const auto identity = r.backend->pending_identity();
  EXPECT_TRUE(identity.pending);
  EXPECT_EQ(identity.force_session_id, r.force->id);
  r.scene->restore_ok = false;
  auto v = r.run(CurrentTechniqueStage::kReleaseLift);
  EXPECT_FALSE(v.success);
  EXPECT_TRUE(v.recovery_required);
  EXPECT_TRUE(r.force->id.empty());
  EXPECT_EQ(r.backend->pending_identity().force_session_id, identity.force_session_id);
  r.scene->restore_ok = true;
  v = r.backend->recover(r.request.task_id, r.request.revision, {},
                         std::chrono::steady_clock::now() + 1s);
  EXPECT_TRUE(v.success) << v.message;
  EXPECT_FALSE(v.recovery_required);
  EXPECT_FALSE(r.backend->pending_identity().pending);
  EXPECT_EQ(r.force->starts, 1);
}
TEST(NativeCurrentRecoveryAdmission, ProbeConfirmationAndIdentityAreLocalFailClosedChecks)
{
  NativeCurrentTechniqueBackend::PendingIdentity pending{true, "task", 7, "lease"};
  massage_msgs::action::RecoverPressContact::Goal g;
  g.recovery_id = "recovery";
  g.task_id = "task";
  g.expected_revision = 7;
  g.force_session_id = "lease";
  g.execute = g.parameters_confirmed = true;
  EXPECT_TRUE(validate_current_recovery_goal(g, pending).empty());
  g.communication_probe = true;
  EXPECT_FALSE(validate_current_recovery_goal(g, pending).empty());
  g.communication_probe = false;
  g.force_session_id = "foreign";
  EXPECT_FALSE(validate_current_recovery_goal(g, pending).empty());
  g.force_session_id = "lease";
  g.parameters_confirmed = false;
  EXPECT_FALSE(validate_current_recovery_goal(g, pending).empty());
}

TEST(NativeCurrentStages, PreStopCachedBatchCannotConfirmPostMotionEndpoint)
{
  NativeRig r;
  r.contact->freeze_after_stop = true;
  const auto result = r.run(CurrentTechniqueStage::kLoad);
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.recovery_required);
}

TEST(NativeCurrentRecoveryAdmission,
     FrozenIdentityQueryEscapesArbitraryTaskAndDoesNotClaimMeasurement)
{
  NativeCurrentTechniqueBackend::PendingIdentity p{true, "task\"\n\\", 7, "lease"};
  const auto value = current_recovery_identity_json(p);
  EXPECT_NE(value.find("frozen_recovery_responsibility_not_measurement"), std::string::npos);
  EXPECT_NE(value.find("\\\""), std::string::npos);
  EXPECT_NE(value.find("\\u000a"), std::string::npos);
  EXPECT_EQ(value.find('\n'), std::string::npos);
  EXPECT_NE(value.find("\"pending\":true"), std::string::npos);
}

TEST(NativeCurrentStages, FrozenJointDisplacementBudgetCannotBeBypassedByHealthyBatch)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  r.force->joint_shift = 1;
  const auto receipt = r.run(CurrentTechniqueStage::kHold);
  EXPECT_FALSE(receipt.success);
  EXPECT_TRUE(receipt.recovery_required);
}

TEST(NativeCurrentReview, SceneOnlyFailureRecoversWithoutForceCommandsOrMotion)
{
  for (bool prepare_failure : {true, false})
  {
    NativeRig r;
    r.scene->prepare_ok = !prepare_failure;
    r.scene->allow_ok = prepare_failure;
    const auto failed = r.run(CurrentTechniqueStage::kLoad);
    EXPECT_FALSE(failed.success);
    EXPECT_TRUE(failed.recovery_required);
    EXPECT_EQ(r.force->starts, 0);
    r.backend->abort();
    const auto recovered = r.backend->recover(r.request.task_id, r.request.revision, {},
                                              std::chrono::steady_clock::now() + 1s);
    EXPECT_TRUE(recovered.success) << recovered.message;
    EXPECT_FALSE(recovered.recovery_required);
    EXPECT_EQ(r.force->starts, 0);
    EXPECT_EQ(r.force->begins, 0);
    EXPECT_EQ(r.force->completes, 0);
    EXPECT_EQ(r.force->stops, 0);
    EXPECT_EQ(r.contact->calls, 0);
    EXPECT_EQ(r.free->calls, 0);
    EXPECT_EQ(r.scene->restores, 1);
    EXPECT_FALSE(r.backend->pending_identity().pending);
  }
}
TEST(NativeCurrentReview, SuccessfulCompleteCacheMustBeFollowedByIndependentState)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  r.force->cached_complete_snapshot = true;
  const auto released = r.run(CurrentTechniqueStage::kReleaseLift);
  EXPECT_TRUE(released.success) << released.message;
  EXPECT_FALSE(released.recovery_required);
  ASSERT_TRUE(released.force_feedback);
  EXPECT_EQ(released.force_feedback->feedback_source, "state_sdk");
  EXPECT_FALSE(released.force_feedback->stale);
  EXPECT_EQ(r.force->completes, 1);
}
TEST(NativeCurrentReview, MissingPostCompleteStateRetainsPhaseAndNeverBeginsOrMovesAgain)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  r.force->cached_complete_snapshot = true;
  r.force->block_post_complete_state = true;
  auto released = r.run(CurrentTechniqueStage::kReleaseLift);
  EXPECT_FALSE(released.success);
  EXPECT_TRUE(released.recovery_required);
  EXPECT_TRUE(r.force->id.empty());
  const auto begins = r.force->begins, completes = r.force->completes, moves = r.contact->calls;
  r.force->block_post_complete_state = false;
  released = r.backend->recover(r.request.task_id, r.request.revision, {},
                                std::chrono::steady_clock::now() + 1s);
  EXPECT_TRUE(released.success) << released.message;
  EXPECT_FALSE(released.recovery_required);
  EXPECT_EQ(r.force->begins, begins);
  EXPECT_EQ(r.force->completes, completes);
  EXPECT_EQ(r.contact->calls, moves);
}
TEST(NativeCurrentReview, NewLoadRecoversAtCurrentXyInsteadOfPriorEpisodeReleasePlan)
{
  NativeRig r;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kReleaseLift).success);
  r.force->pose.pose.position.z = .02;
  r.request.task_id = "second_contact_episode";
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  r.force->pose.pose.position.x = .003;
  const auto recovered = r.backend->recover(r.request.task_id, r.request.revision, {},
                                            std::chrono::steady_clock::now() + 1s);
  EXPECT_TRUE(recovered.success) << recovered.message;
  EXPECT_FALSE(recovered.recovery_required);
  EXPECT_DOUBLE_EQ(r.force->pose.pose.position.x, .003);
  EXPECT_EQ(r.force->starts, 2);
}

TEST(NativeCurrentReview, ActualRunnerFinalObservationFailureKeepsRecoveryIdentity)
{
  NativeRig r;
  r.configure_timed_push_runner();
  r.request.cycles = 1;
  bool fail_final = true;
  auto flow = r.flow(
      [&]
      {
        auto o = r.observe();
        if (fail_final && r.force->completes > 0)
          o.valid = false;
        return o;
      });
  CurrentTechniqueRunner runner(flow, r.config, r.backend);
  ASSERT_TRUE(runner.preflight_at(r.request, r.observe()).empty());
  const auto result = runner.run(r.request);
  ASSERT_TRUE(result.motion_submitted) << result.message;
  ASSERT_GT(r.force->completes, 0) << result.message;
  EXPECT_FALSE(result.success) << result.message;
  EXPECT_TRUE(flow->blocked());
  EXPECT_TRUE(r.backend->pending_identity().pending);
  const auto moves = r.contact->calls, starts = r.force->starts, begins = r.force->begins;
  fail_final = false;
  const auto recovered = r.backend->recover(r.request.task_id, r.request.revision, {},
                                            std::chrono::steady_clock::now() + 1s);
  EXPECT_TRUE(recovered.success) << recovered.message;
  EXPECT_FALSE(recovered.recovery_required);
  EXPECT_EQ(r.contact->calls, moves);
  EXPECT_EQ(r.force->starts, starts);
  EXPECT_EQ(r.force->begins, begins);
}
TEST(NativeCurrentReview, ActualRunnerCancellationAfterReleaseRetainsHandoffOnlyDebt)
{
  NativeRig r;
  r.configure_timed_push_runner();
  r.request.cycles = 1;
  auto token = std::make_shared<ExecutionCancellation>();
  r.scene->on_restore = [&] { token->cancel(); };
  auto flow = r.flow();
  CurrentTechniqueRunner runner(flow, r.config, r.backend);
  ASSERT_TRUE(runner.preflight_at(r.request, r.observe()).empty());
  const auto result = runner.run(r.request, token);
  ASSERT_TRUE(result.motion_submitted) << result.message;
  ASSERT_GT(r.force->completes, 0) << result.message;
  EXPECT_FALSE(result.success) << result.message;
  EXPECT_TRUE(flow->blocked());
  EXPECT_TRUE(r.backend->pending_identity().pending);
  r.scene->on_restore = {};
  const auto starts = r.force->starts, moves = r.contact->calls;
  const auto recovered = r.backend->recover(r.request.task_id, r.request.revision, {},
                                            std::chrono::steady_clock::now() + 1s);
  EXPECT_TRUE(recovered.success) << recovered.message;
  EXPECT_EQ(r.force->starts, starts);
  EXPECT_EQ(r.contact->calls, moves);
}

TEST(NativeCurrentReview, PartialPushCancellationInNextEpisodeRecoversOnlyFromActualXy)
{
  NativeRig r;
  r.config.translation_tolerance_m = .000001;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kReleaseLift).success);
  r.force->pose.pose.position.z = .02;
  r.request.technique = TechniquePathType::kPush;
  ASSERT_TRUE(r.run(CurrentTechniqueStage::kLoad).success);
  auto token = std::make_shared<ExecutionCancellation>();
  r.contact->on_reference = [&] { token->cancel(); };
  CurrentStagePlan stage;
  stage.stage = CurrentTechniqueStage::kPush;
  stage.requested_duration_s = r.request.duration_s;
  stage.speed_limit_m_s = .01;
  auto end = r.force->pose;
  end.pose.position.x = .0001;
  stage.references = {{r.force->pose, 0, 0}, {end, r.request.duration_s, 0}};
  const auto partial = r.backend->execute(r.request, r.config, r.plan, stage, token,
                                          std::chrono::steady_clock::now() + 1s);
  EXPECT_FALSE(partial.success);
  EXPECT_TRUE(partial.recovery_required);
  ASSERT_DOUBLE_EQ(r.force->pose.pose.position.x, .0001);
  r.backend->abort();
  r.contact->on_reference = {};
  const auto recovered = r.backend->recover(r.request.task_id, r.request.revision, {},
                                            std::chrono::steady_clock::now() + 1s);
  EXPECT_TRUE(recovered.success) << recovered.message;
  EXPECT_FALSE(recovered.recovery_required);
  EXPECT_DOUBLE_EQ(r.force->pose.pose.position.x, .0001);
  EXPECT_EQ(r.force->starts, 2);
}
