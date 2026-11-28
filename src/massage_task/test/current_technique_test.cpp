#include <algorithm>
#include <thread>
#include "gtest/gtest.h"
#include "current_technique_test_support.hpp"
#include "massage_task/current_technique_dispatcher.hpp"
#include "massage_task/technique_task_orchestrator.hpp"
#include "massage_task/technique_task_ros_conversions.hpp"
#include "massage_task/technique_task_validator.hpp"
#include "../src/current/adaptive_motion.hpp"

namespace
{
using namespace massage_task;
using Type = massage_motion::TechniquePathType;
using Stage = CurrentTechniqueStage;

class CurrentTechniqueTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    current_test::identify(rig);
    flow = rig.flow();
    backend = std::make_shared<current_test::Backend>(rig);
  }
  std::shared_ptr<CurrentTechniqueRunner> runner()
  {
    return std::make_shared<CurrentTechniqueRunner>(flow, config, backend);
  }
  void fast_cadence_fixture()
  {
    // Toy plant timing only; these values never reach a robot or site profile.
    config.press_maximum_travel_m = .008;
    config.force_profile.load_speed = config.force_profile.release_speed = .5;
    config.return_speed_m_s = .5;
    config.acceleration_m_s2 = 100;
    config.force_profile.load_acceleration = config.force_profile.release_acceleration = 100;
    config.force_profile.feedback_timeout = .02;
    config.sample_period_s = .005;
  }
  flow_test::Rig rig;
  CurrentTechniqueConfig config{current_test::config()};
  std::shared_ptr<MotionFlow> flow;
  std::shared_ptr<current_test::Backend> backend;
};
}  // namespace

TEST_F(CurrentTechniqueTest, BoundaryUnitsAndEveryParameterReachConsumer)
{
  massage_msgs::msg::CurrentTechniqueParameters parameters;
  parameters.enabled = true;
  parameters.cycles = 3U;
  parameters.force_n = 1.5;
  parameters.duration_s = 7.0;  // 完整外展内收比旧单外展路径更长。
  parameters.speed_mm_s = 12.0;
  parameters.radius_mm = 1.5;
  const auto value = current_request("units", 7U, Type::kKnead, parameters);
  const auto result = runner()->run(value);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles, 3U);
  EXPECT_DOUBLE_EQ(result.requested_duration_s, 21.0);
  EXPECT_DOUBLE_EQ(result.effective_duration_s, 21.0);
  EXPECT_GT(result.actual_duration_s, result.effective_duration_s);
  ASSERT_FALSE(backend->requests.empty());
  for (const auto &consumed : backend->requests)
  {
    EXPECT_EQ(consumed.cycles, 3U);
    EXPECT_EQ(consumed.revision, 7U);
    EXPECT_DOUBLE_EQ(consumed.force_n, 1.5);
    EXPECT_DOUBLE_EQ(consumed.duration_s, 7.0);
    EXPECT_DOUBLE_EQ(consumed.speed_m_s, 0.012);
    EXPECT_DOUBLE_EQ(consumed.radius_m, 0.0015);
  }
  EXPECT_TRUE(rig.executions.empty());  // 单独运行没有全局初始位/预备位绕行。
}

TEST_F(CurrentTechniqueTest, CadenceDerivesWholeCyclesAndAutomaticSpeed)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.enabled = true;
  p.frequency_per_min = 6.0;
  p.run_duration_s = 35.0;
  p.force_n = 1.25;
  const auto parsed = current_request("cadence", 2U, Type::kPress, p);
  const auto value = runner()->resolve_request(parsed);
  EXPECT_TRUE(validate_current_request(value).empty());
  EXPECT_EQ(value.cycles, 3U);
  EXPECT_DOUBLE_EQ(value.duration_s, 10.0);
  EXPECT_DOUBLE_EQ(value.frequency_per_min, 6.0);
  EXPECT_DOUBLE_EQ(value.run_duration_s, 35.0);
  EXPECT_DOUBLE_EQ(value.force_n, 1.25);
  EXPECT_GT(value.speed_m_s, 0.0);
  EXPECT_LT(value.speed_m_s, config.force_profile.load_speed);
  EXPECT_EQ(value.press_mode, 1U);
}

TEST_F(CurrentTechniqueTest, CadenceSlowerFrequencySelectsLowerMotionSpeed)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 6;
  p.run_duration_s = 30;
  p.force_n = 1;
  auto fast = runner()->resolve_request(current_request("auto_fast", 1, Type::kPress, p));
  p.frequency_per_min = 3;
  auto slow = runner()->resolve_request(current_request("auto_slow", 1, Type::kPress, p));
  EXPECT_LT(slow.speed_m_s, fast.speed_m_s);
}

TEST_F(CurrentTechniqueTest, CadenceSpeedSaturationPreservesOriginalCyclesAndExtendsPeriod)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 600;
  p.run_duration_s = .2;
  p.force_n = 1;
  auto value = runner()->resolve_request(current_request("limited", 1, Type::kPress, p));
  EXPECT_EQ(value.cycles, 2U);
  EXPECT_GT(value.duration_s, .1);
  EXPECT_GT(value.speed_m_s, 0);
  EXPECT_LE(value.speed_m_s, config.force_profile.load_speed);
  EXPECT_TRUE(validate_current_request(value).empty());
}

TEST_F(CurrentTechniqueTest, CadencePushAndKneadDeriveSpeedFromGeometryAndPeriod)
{
  for (auto type : {Type::kPush, Type::kKnead})
  {
    massage_msgs::msg::CurrentTechniqueParameters p;
    p.frequency_per_min = 6; p.run_duration_s = 30; p.force_n = 1;
    p.stroke_mm = type == Type::kPush ? 1 : 0;
    p.radius_mm = type == Type::kKnead ? .1 : 0;
    const auto value = runner()->resolve_request(current_request("auto_geometry", 1, type, p));
    EXPECT_GT(value.speed_m_s, 0);
    EXPECT_LT(value.speed_m_s, config.force_profile.compliance_speed);
    EXPECT_EQ(value.cycles, 3U);
  }
}

TEST(AdaptiveMotion, LinearSelectsTriangleAndSaturatesBothBounds)
{
  const auto slow = adaptive_motion::linear(.01, 10, .01, .1);
  EXPECT_DOUBLE_EQ(slow.duration_s, 10);
  EXPECT_NEAR(slow.speed_m_s, .002, 1e-12);
  EXPECT_NEAR(slow.acceleration_m_s2, .0004, 1e-12);
  const auto limited = adaptive_motion::linear(.01, .1, .01, .1);
  EXPECT_NEAR(limited.duration_s, 1.1, 1e-12);
  EXPECT_NEAR(limited.speed_m_s, .01, 1e-12);
  EXPECT_NEAR(limited.acceleration_m_s2, .1, 1e-12);
}

TEST(AdaptiveMotion, QuinticHonorsVelocityAndAccelerationIndependently)
{
  const auto velocity = adaptive_motion::quintic(.1, .01, 0, .01, 1);
  EXPECT_NEAR(velocity.duration_s, 1.875, 1e-12);
  EXPECT_NEAR(velocity.speed_m_s, .01, 1e-12);
  const auto acceleration = adaptive_motion::quintic(.1, .01, 0, 1, .01);
  EXPECT_NEAR(acceleration.duration_s, 2.402914896, 1e-6);
  EXPECT_NEAR(acceleration.acceleration_m_s2, .01, 1e-12);
  EXPECT_DOUBLE_EQ(adaptive_motion::quintic(1, .01, 0, 0, .1).duration_s, 0);
}

TEST_F(CurrentTechniqueTest, CadenceCannotMixLegacyOverrides)
{
  for (int field = 0; field < 4; ++field)
  {
    massage_msgs::msg::CurrentTechniqueParameters p;
    p.frequency_per_min = 6;
    p.run_duration_s = 30;
    p.force_n = 1;
    if (field == 0) p.cycles = 2;
    if (field == 1) p.duration_s = 10;
    if (field == 2) p.speed_mm_s = 5;
    if (field == 3) p.press_mode = 1;
    const auto error = runner()->preflight(current_request("mixed", 1, Type::kPress, p));
    EXPECT_NE(error.find("cannot mix"), std::string::npos) << error;
    EXPECT_TRUE(backend->stages.empty());
  }
}

TEST_F(CurrentTechniqueTest, CadenceRejectsIncompleteAndUnboundedWindowsByParameterName)
{
  struct Case { double frequency, seconds; const char *name; };
  for (const auto &item : {Case{6, 9, "run_duration_s"}, Case{0, 30, "frequency_per_min"},
       Case{-6, 30, "frequency_per_min"}, Case{NAN, 30, "frequency_per_min"},
       Case{6, INFINITY, "run_duration_s"}, Case{600, 30, "cycles"}})
  {
    massage_msgs::msg::CurrentTechniqueParameters p;
    p.frequency_per_min = item.frequency;
    p.run_duration_s = item.seconds;
    p.force_n = 1;
    const auto error = runner()->preflight(current_request("invalid", 1, Type::kPress, p));
    EXPECT_NE(error.find(item.name), std::string::npos) << error;
    EXPECT_TRUE(backend->stages.empty());
  }
}

TEST_F(CurrentTechniqueTest, CadenceUsesRequestedPushStrokeAndIncludesTailInRegionLimit)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 2;
  p.run_duration_s = 60;
  p.force_n = 1;
  p.stroke_mm = 7;
  const auto value = runner()->resolve_request(current_request("stroke", 1, Type::kPush, p));
  EXPECT_DOUBLE_EQ(value.stroke_m, .007);
  CurrentTechniquePlan plan;
  const auto error = prepare_current(value, config, rig.observe(), plan);
  ASSERT_TRUE(error.empty()) << error;
  const auto push = std::find_if(plan.cycle.begin(), plan.cycle.end(),
      [](const auto &stage) { return stage.stage == Stage::kPush; });
  ASSERT_NE(push, plan.cycle.end());
  EXPECT_NEAR(push->references.back().pose.pose.position.x -
      plan.origin.tcp->pose.position.x, .007, 1e-12);
  p.frequency_per_min = 6;
  p.run_duration_s = 305;
  config.force_profile.maximum_cycles = 256;
  const auto capped = runner()->preflight(current_request("region", 1, Type::kPush, p));
  EXPECT_NE(capped.find("maximum_requested_duration_s"), std::string::npos) << capped;
}

TEST_F(CurrentTechniqueTest, SlowPushKeepsContactWithinEachSessionAndWaitsOutsideContact)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 2;
  p.run_duration_s = 60;
  p.force_n = 1;
  p.stroke_mm = 7;
  const auto value = runner()->resolve_request(current_request("slow_push", 1, Type::kPush, p));
  ASSERT_TRUE(value.adaptive_motion);
  EXPECT_EQ(value.cycles, 2U);
  EXPECT_DOUBLE_EQ(value.adaptive_motion->period_s, 30);
  const auto &profile = config.force_profile;
  EXPECT_LT(value.adaptive_motion->active_s + profile.search_timeout +
      profile.build_timeout + profile.release_timeout, profile.session_timeout);
  CurrentTechniquePlan plan;
  ASSERT_TRUE(prepare_current(value, config, rig.observe(), plan).empty());
  const auto push = std::find_if(plan.cycle.begin(), plan.cycle.end(),
      [](const auto &stage) { return stage.stage == Stage::kPush; });
  ASSERT_NE(push, plan.cycle.end());
  EXPECT_DOUBLE_EQ(push->requested_duration_s, value.adaptive_motion->active_s);
}

TEST_F(CurrentTechniqueTest, CadencePacesFastPressReturnsAndMonitorsLastPartialPeriod)
{
  fast_cadence_fixture();
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 600;
  p.run_duration_s = .25;
  p.force_n = 1;
  config.sample_period_s = .005;
  std::vector<std::chrono::steady_clock::time_point> starts;
  std::size_t waits = 0;
  backend->on_execute = [&](const auto &stage, const auto &, const auto &) {
    if (stage.stage == Stage::kPressRoundTrip) starts.push_back(std::chrono::steady_clock::now());
    if (stage.stage == Stage::kCadenceWait)
    {
      ASSERT_TRUE(stage.cadence_until);
      ++waits;
      std::this_thread::sleep_until(*stage.cadence_until);
    }
  };
  const auto began = std::chrono::steady_clock::now();
  const auto result = runner()->run(current_request("paced", 1, Type::kPress, p));
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(starts.size(), 2U);
  EXPECT_GE(std::chrono::duration<double>(starts[1] - starts[0]).count(), .095);
  EXPECT_GE(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), .25);
  EXPECT_EQ(waits, 2U);
  EXPECT_EQ(result.completed_cycles, 2U);
  EXPECT_DOUBLE_EQ(result.requested_duration_s, .25);
  EXPECT_GE(result.actual_run_duration_s, .25);
  EXPECT_EQ(backend->stages.back(), Stage::kFinalRelease);
}

TEST_F(CurrentTechniqueTest, CadenceCancellationDuringWaitNeverStartsAnotherCycle)
{
  fast_cadence_fixture();
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 600;
  p.run_duration_s = .2;
  p.force_n = 1;
  auto token = std::make_shared<massage_motion::ExecutionCancellation>();
  backend->on_execute = [&](const auto &stage, const auto &, const auto &) {
    if (stage.stage == Stage::kCadenceWait) token->cancel();
  };
  const auto result = runner()->run(current_request("cancel_wait", 1, Type::kPress, p), token);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, FlowError::kCanceled);
  EXPECT_EQ(std::count(backend->stages.begin(), backend->stages.end(), Stage::kPressRoundTrip), 1);
  EXPECT_EQ(backend->aborts, 1U);
}

TEST_F(CurrentTechniqueTest, CadencePreservesCyclesAndExtendsAfterAnOverrun)
{
  fast_cadence_fixture();
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 600;
  p.run_duration_s = .2;
  p.force_n = 1;
  config.sample_period_s = .005;
  backend->on_execute = [&](const auto &stage, const auto &, const auto &) {
    if (stage.stage == Stage::kPressRoundTrip)
      std::this_thread::sleep_for(std::chrono::milliseconds(130));
  };
  const auto result = runner()->run(current_request("late_cycle", 1, Type::kPress, p));
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles, 2U);
  EXPECT_GT(result.actual_run_duration_s, .25);
  EXPECT_NE(result.message.find("requested_cycles=2"), std::string::npos) << result.message;
  EXPECT_EQ(backend->aborts, 0U);
}

TEST_F(CurrentTechniqueTest, CadenceExtendsPushWhenResetCannotFitOriginalPeriod)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 30;
  p.run_duration_s = 4;
  p.force_n = 1;
  p.stroke_mm = 7;
  CurrentTechniquePlan plan;
  const auto value = runner()->resolve_request(current_request("push_period", 1, Type::kPush, p));
  const auto error = prepare_current(value, config, rig.observe(), plan);
  EXPECT_TRUE(error.empty()) << error;
  EXPECT_GT(value.duration_s, 2);
  EXPECT_EQ(value.cycles, 2U);
}

TEST_F(CurrentTechniqueTest, CadenceWaitCannotReplaceTheOriginalPositionGuardIdentity)
{
  fast_cadence_fixture();
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 600;
  p.run_duration_s = .1;
  p.force_n = 1;
  backend->on_execute = [](const auto &stage, const auto &, const auto &) {
    if (stage.cadence_until) std::this_thread::sleep_until(*stage.cadence_until);
  };
  backend->amend = [](auto stage, auto &receipt) {
    if (stage == Stage::kCadenceWait) receipt.position_guard_id = "foreign_guard";
  };
  const auto result = runner()->run(current_request("foreign_wait", 1, Type::kPress, p));
  EXPECT_FALSE(result.success);
  EXPECT_EQ(backend->aborts, 1U);
}

TEST_F(CurrentTechniqueTest, CadenceMissingSpeedNamesTheConfiguredProfileField)
{
  for (const auto type : {Type::kPress, Type::kKnead})
  {
    massage_msgs::msg::CurrentTechniqueParameters p;
    p.frequency_per_min = 6;
    p.run_duration_s = 30;
    p.force_n = 1;
    p.radius_mm = type == Type::kKnead ? 1 : 0;
    config.force_profile.load_speed = config.force_profile.compliance_speed = 0;
    const auto error = runner()->preflight(current_request("missing_speed", 1, type, p));
    EXPECT_NE(error.find(type == Type::kPress ? "press_force.load_speed" :
                                             "press_force.compliance_speed"), std::string::npos) << error;
  }
}

TEST_F(CurrentTechniqueTest, CadenceDurationExcludesFailedReleaseAndFailedFinalObservation)
{
  fast_cadence_fixture();
  for (bool observation_failure : {false, true})
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto device = std::make_shared<current_test::Backend>(local);
    bool final_release_done = false;
    auto ownership = std::make_shared<MotionFlow>(local.config, local.planner, local.executor, [&] {
      if (observation_failure && final_release_done)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        local.actual.valid = false;
      }
      return local.observe();
    });
    device->on_execute = [&](const auto &stage, const auto &, const auto &) {
      if (stage.cadence_until) std::this_thread::sleep_until(*stage.cadence_until);
      if (!observation_failure && stage.stage == Stage::kFinalRelease)
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    };
    device->amend = [&](auto stage, auto &receipt) {
      if (stage == Stage::kFinalRelease)
      {
        final_release_done = true;
        if (!observation_failure) receipt.success = false;
      }
    };
    massage_msgs::msg::CurrentTechniqueParameters p;
    p.frequency_per_min = 600;
    p.run_duration_s = .1;
    p.force_n = 1;
    CurrentTechniqueRunner local_runner(ownership, config, device);
    const auto result = local_runner.run(current_request("late_exit", 1, Type::kPress, p));
    EXPECT_FALSE(result.success);
    EXPECT_GE(result.actual_run_duration_s, .1);
    EXPECT_LT(result.actual_run_duration_s, result.actual_duration_s - .025);
  }
}

TEST_F(CurrentTechniqueTest, InvalidParametersAndRadiusAreRejected)
{
  const auto base = current_test::request(Type::kKnead);
  for (int field = 0; field < 5; ++field)
  {
    auto value = base;
    if (field == 0)
      value.cycles = 0U;
    if (field == 1)
      value.force_n = NAN;
    if (field == 2)
      value.duration_s = -1.0;
    if (field == 3)
      value.speed_m_s = 0.0;
    if (field == 4)
      value.radius_m = INFINITY;
    EXPECT_FALSE(runner()->run(value).success);
  }
  auto value = current_test::request(Type::kPress);
  value.radius_m = 0.001;
  EXPECT_FALSE(runner()->run(value).success);
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MbsForceCapsRejectBeforeAnyBackendStage)
{
  config.force_profile.maximum_target_force = 70.0;
  config.force_profile.maximum_normal_force = 80.0;
  config.force_profile.maximum_wrench = config.force_profile.maximum_sensor_wrench =
      {80.0, 80.0, 80.0, 10.0, 10.0, 10.0};
  for (const auto type : {Type::kPress, Type::kKnead})
  {
    auto request = current_test::request(type);
    request.force_n = type == Type::kPress ? 50.0 : 25.0;
    EXPECT_TRUE(runner()->preflight(request).empty());
    request.force_n += 0.001;
    const auto result = runner()->run(request);
    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find(type == Type::kPress ?
        "limits.press.maximum_force_n" : "limits.knead.maximum_force_n"), std::string::npos)
        << result.message;
  }
  EXPECT_TRUE(backend->stages.empty());
  EXPECT_TRUE(rig.executions.empty());
}

TEST_F(CurrentTechniqueTest, MbsGeometryCapsApplyWithoutExpandingSiteBudgets)
{
  config.force_profile.maximum_lateral = 0.7;
  config.force_profile.maximum_total_displacement = 0.8;
  config.force_profile.fixture_size = {2.0, 2.0, 0.1}; // Synthetic wide fixture.
  config.push_length_m = 0.5;
  auto request = current_test::request(Type::kPush);
  EXPECT_TRUE(runner()->preflight(request).empty());
  config.push_length_m = 0.500001;
  EXPECT_NE(runner()->preflight(request).find("limits.push.maximum_length_mm"), std::string::npos);
  config.push_length_m = 0.003;
  request = current_test::request(Type::kKnead);
  request.radius_m = 0.05;
  EXPECT_TRUE(runner()->preflight(request).empty());
  request.radius_m = 0.050001;
  EXPECT_NE(runner()->preflight(request).find("limits.knead.maximum_radius_mm"), std::string::npos);
  // A workbook cap never replaces a smaller calibrated profile.
  request.radius_m = 0.02;
  config.force_profile.maximum_lateral = 0.01;
  EXPECT_FALSE(runner()->preflight(request).empty());
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MbsRegionTimeCapCountsEveryRequestedCycle)
{
  for (const auto type : {Type::kPush, Type::kKnead})
  {
    auto request = current_test::request(type);
    request.cycles = 2;
    request.duration_s = 150.0;
    EXPECT_TRUE(runner()->preflight(request).empty());
    request.duration_s = 150.001;
    EXPECT_NE(runner()->preflight(request).find("maximum_requested_duration_s"), std::string::npos);
  }
  // PRESS duration is a round-trip budget, not the sheet's sustained hold time.
  auto press = current_test::request(Type::kPress);
  press.duration_s = 30.0;
  EXPECT_TRUE(runner()->preflight(press).empty());
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MbsCapsAreEditableAndMissingLimitsAreNotUnlimited)
{
  auto request = current_test::request(Type::kPress);
  config.limits.press_maximum_force_n = 0.9;
  EXPECT_FALSE(runner()->preflight(request).empty());
  struct LimitCase {Type type; double CurrentTechniqueLimits::*field; const char *name;};
  const LimitCase cases[] = {
      {Type::kPress, &CurrentTechniqueLimits::press_maximum_force_n, "limits.press.maximum_force_n"},
      {Type::kPush, &CurrentTechniqueLimits::push_maximum_length_m, "limits.push.maximum_length_mm"},
      {Type::kPush, &CurrentTechniqueLimits::push_maximum_requested_duration_s,
          "limits.push.maximum_requested_duration_s"},
      {Type::kKnead, &CurrentTechniqueLimits::knead_maximum_force_n, "limits.knead.maximum_force_n"},
      {Type::kKnead, &CurrentTechniqueLimits::knead_maximum_radius_m, "limits.knead.maximum_radius_mm"},
      {Type::kKnead, &CurrentTechniqueLimits::knead_maximum_requested_duration_s,
          "limits.knead.maximum_requested_duration_s"}};
  for (const auto &test : cases)
  {
    for (const double cap : {0.0, -1.0, static_cast<double>(NAN), static_cast<double>(INFINITY)})
    {
      config = current_test::config();
      config.limits.*(test.field) = cap;
      const auto value = current_test::request(test.type);
      EXPECT_NE(runner()->preflight(value).find(test.name), std::string::npos);
      EXPECT_NE(runner()->preflight_at(value, rig.observe()).find(test.name), std::string::npos);
    }
  }
  config = current_test::config();
  config.default_force_n = 1.0;
  request.force_n = 0.0;
  EXPECT_TRUE(runner()->preflight(request).empty());
  request.force_n = 4.0; // The site's existing 3N profile remains more restrictive.
  EXPECT_FALSE(runner()->preflight(request).empty());
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MissingMotionBudgetsNameEveryInvalidConfiguredField)
{
  config.return_speed_m_s = config.acceleration_m_s2 = config.sample_period_s = 0.0;
  const auto error = runner()->preflight(current_test::request(Type::kPress));
  for (const auto *field : {"return_speed_mm_s", "acceleration_mm_s2", "sample_period_s"})
    EXPECT_NE(error.find(field), std::string::npos) << error;
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MbsCapsAlsoRejectDirectNominalGeometryPreparation)
{
  config.limits.press_maximum_force_n = config.limits.knead_maximum_force_n = 0.9;
  config.limits.push_maximum_length_m = 0.002;
  for (const auto type : {Type::kPress, Type::kPush, Type::kKnead})
  {
    const auto request = current_test::request(type);
    const auto admission = runner()->preflight(request);
    ASSERT_FALSE(admission.empty());
    CurrentTechniquePlan plan;
    EXPECT_EQ(prepare_current(request, config, rig.observe(), plan), admission);
    EXPECT_TRUE(plan.cycle.empty());
  }
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, FeedbackAndAdmissionRejectBeforeAnyStage)
{
  for (int condition = 0; condition < 7; ++condition)
  {
    flow_test::Rig local;
    current_test::identify(local);
    if (condition == 0)
      local.actual.powered = false;
    if (condition == 1)
      local.actual.enabled = false;
    if (condition == 2)
      local.stale = true;
    if (condition == 3)
      local.actual.valid = false;
    if (condition == 4)
      local.actual.tool_valid = false;
    if (condition == 5)
      local.actual.force_disabled = false;
    if (condition == 6)
      local.actual.recovery_required = true;
    auto fake = std::make_shared<current_test::Backend>(local);
    CurrentTechniqueRunner module(local.flow(), config, fake);
    EXPECT_FALSE(module.run(current_test::request(Type::kPress)).success) << condition;
    EXPECT_TRUE(fake->stages.empty());
  }
}

TEST_F(CurrentTechniqueTest, SubmissionRechecksTcpJointsAndToolIdentity)
{
  for (int change = 0; change < 4; ++change)
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto fake = std::make_shared<current_test::Backend>(local);
    fake->on_prepare = [&] {
      if (change == 0)
        local.actual.tcp->pose.position.z += 0.01;
      if (change == 1)
        local.actual.state.joint_state.position[0] += 0.1;
      if (change == 2)
        local.actual.tool_id = 3;
      if (change == 3)
        local.actual.tool_tcp_mm_rad[2] = 55.0;
    };
    CurrentTechniqueRunner module(local.flow(), config, fake);
    EXPECT_FALSE(module.run(current_test::request(Type::kPress)).success) << change;
    EXPECT_TRUE(fake->stages.empty());
  }
}

TEST_F(CurrentTechniqueTest, SpiralExpandsContractsWithoutReversingAndPreservesPose)
{
  CurrentTechniquePlan plan;
  auto value = current_test::request(Type::kKnead);
  // 使用非 world-Z 法向检验公式，不允许实现偷偷换成世界 Z。
  config.normal = {0.0, 1.0, 0.0};
  config.tangent = {1.0, 0.0, 0.0};
  const auto origin = rig.observe();
  ASSERT_TRUE(prepare_current(value, config, origin, plan).empty());
  const auto &path = plan.cycle.at(0U).references;
  ASSERT_GT(path.size(), 256U);
  const auto &p0 = origin.tcp->pose.position;
  double last_radius = 0.0;
  double maximum_radius = 0.0;
  double angle_sum = 0.0;
  double previous_angle = 0.0;
  bool angular_sample = false;
  std::array<double, 3> previous_velocity{};
  for (std::size_t index = 0U; index < path.size(); ++index)
  {
    const auto &point = path[index];
    const double x = point.pose.pose.position.x - p0.x;
    const double v = -(point.pose.pose.position.z - p0.z);
    const double radius = std::hypot(x, v);
    if (index <= path.size() / 2U)
      EXPECT_GE(radius + 1e-12, last_radius);
    else
      EXPECT_LE(radius, last_radius + 1e-12);
    maximum_radius = std::max(maximum_radius, radius);
    EXPECT_LE(point.speed_m_s, value.speed_m_s);
    EXPECT_DOUBLE_EQ(point.pose.pose.position.y, p0.y);
    EXPECT_EQ(point.pose.pose.orientation, origin.tcp->pose.orientation);
    if (index > 0U)
    {
      const auto &last = path[index - 1U];
      const double dt = point.time_s - last.time_s;
      const auto &a = point.pose.pose.position;
      const auto &b = last.pose.pose.position;
      const std::array<double, 3> velocity{(a.x - b.x) / dt, (a.y - b.y) / dt,
                                           (a.z - b.z) / dt};
      EXPECT_LE(std::hypot(std::hypot(velocity[0], velocity[1]), velocity[2]),
                value.speed_m_s + 1e-9);
      if (index > 1U)
        EXPECT_LE(std::hypot(std::hypot(velocity[0] - previous_velocity[0],
            velocity[1] - previous_velocity[1]), velocity[2] - previous_velocity[2]) / dt,
            config.acceleration_m_s2 + 1e-9);
      previous_velocity = velocity;
    }
    // 极近圆心时坐标相减已丢失角度精度，仅用可分辨的半径核验旋转方向。
    if (radius > 1e-10 && angular_sample)
    {
      const double difference = std::remainder(std::atan2(v, x) - previous_angle,
                                                2.0 * std::acos(-1.0));
      EXPECT_LE(difference, 1e-9);
      angle_sum += difference;
    }
    if (radius > 1e-10)
    {
      previous_angle = std::atan2(v, x);
      angular_sample = true;
    }
    last_radius = radius;
  }
  EXPECT_EQ(path.front().pose.pose.position, p0);
  EXPECT_NEAR(maximum_radius, value.radius_m, 1e-12);
  EXPECT_NEAR(last_radius, 0.0, 1e-12);
  EXPECT_NEAR(angle_sum, -8.0 * std::acos(-1.0), 0.01);
  EXPECT_DOUBLE_EQ(path.back().time_s, value.duration_s);
  EXPECT_DOUBLE_EQ(plan.cycle.at(0U).requested_duration_s, value.duration_s);
  EXPECT_DOUBLE_EQ(path.front().speed_m_s, 0.0);
  EXPECT_DOUBLE_EQ(path.back().speed_m_s, 0.0);
  for (std::size_t index = 2U; index < plan.cycle.size(); ++index)
    EXPECT_EQ(plan.cycle[index - 1U].references.back().pose,
              plan.cycle[index].references.front().pose);
}

TEST_F(CurrentTechniqueTest, AdaptiveSpiralChordsPreserveFullOutwardInwardShape)
{
  constexpr double pi = 3.14159265358979323846;
  config.normal = {0, 1, 0};
  config.tangent = {1, 0, 0};
  const auto origin = rig.observe();
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.frequency_per_min = 30;
  p.run_duration_s = 2;
  p.radius_mm = 1;
  p.force_n = 1;
  for (bool clockwise : {false, true})
  {
    config.spiral_clockwise = clockwise;
    const auto value = runner()->resolve_request(current_request("shape", 1, Type::kKnead, p));
    CurrentTechniquePlan plan;
    const auto error = prepare_current(value, config, origin, plan);
    ASSERT_TRUE(error.empty()) << error;
    const auto &path = plan.cycle.front().references;
    ASSERT_GT(path.size(), 2U);
    EXPECT_LT(path.size(), 513U);  // Fewer LIN RPCs than the legacy two-turn path.
    const auto &center = origin.tcp->pose.position;
    EXPECT_NEAR(std::hypot(path[path.size()/2].pose.pose.position.x - center.x,
        path[path.size()/2].pose.pose.position.z - center.z), .001, 1e-12);
    const auto q_at = [](double s) { return s*s*s*(10+s*(-15+6*s)); };
    const auto tolerance = std::min(config.translation_tolerance_m,
        config.force_profile.position_tolerance);
    for (std::size_t i = 1; i < path.size(); ++i)
    {
      const double start = path[i-1].time_s / value.adaptive_motion->active_s;
      const double end = path[i].time_s / value.adaptive_motion->active_s;
      EXPECT_LE(8*pi*(q_at(end)-q_at(start)), pi/8 + 1e-12);
      for (int j = 0; j <= 10; ++j)
      {
        const double t = j/10.0;
        const double q = q_at(start + t*(end-start));
        const double radius = .001*std::pow(std::sin(pi*q), 2);
        const double exact_x = center.x + radius*std::cos(8*pi*q);
        const double exact_z = center.z + (clockwise ? 1 : -1)*radius*std::sin(8*pi*q);
        const auto &a = path[i-1].pose.pose.position;
        const auto &b = path[i].pose.pose.position;
        const double chord_x = a.x + t*(b.x-a.x);
        const double chord_z = a.z + t*(b.z-a.z);
        EXPECT_LE(std::hypot(chord_x-exact_x, chord_z-exact_z), tolerance + 1e-12);
        EXPECT_DOUBLE_EQ(path[i].pose.pose.position.y, center.y);
        EXPECT_EQ(path[i].pose.pose.orientation, origin.tcp->pose.orientation);
      }
    }
    EXPECT_NEAR(path.back().pose.pose.position.x, center.x, 1e-12);
    EXPECT_NEAR(path.back().pose.pose.position.z, center.z, 1e-12);
  }
}

TEST_F(CurrentTechniqueTest, LiftReturnAndFullCycleCountingKeepFixedCenter)
{
  const auto p0 = *rig.actual.tcp;
  const auto result = runner()->run(current_test::request(Type::kKnead));
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles, 2U);
  const std::vector<Stage> expected{Stage::kLoad, Stage::kSpiral, Stage::kSpiral,
                                  Stage::kFinalRelease};
  EXPECT_EQ(backend->stages, expected);
  for (const auto &origin : backend->origins) EXPECT_EQ(origin, p0);
  EXPECT_NEAR(rig.actual.tcp->pose.position.z, p0.pose.position.z + config.lift_m, 1e-12);
  ASSERT_TRUE(result.handoff);
  EXPECT_TRUE(result.handoff->separated);
}

TEST_F(CurrentTechniqueTest, FinalPushDoesNotReturnToOldOrigin)
{
  const auto origin = *rig.actual.tcp;
  const auto result = runner()->run(current_test::request(Type::kPush));
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles, 2U);
  EXPECT_EQ(std::count(backend->stages.begin(), backend->stages.end(), Stage::kReturnOrigin), 1);
  EXPECT_NEAR(rig.actual.tcp->pose.position.x,
              origin.pose.position.x + config.push_length_m, 1e-12);
}

TEST_F(CurrentTechniqueTest, EveryIncompleteStagePreventsCycleCountAndBlocksUnknownStop)
{
  for (Stage failure : {Stage::kLoad, Stage::kPressRoundTrip, Stage::kSpiral,
       Stage::kReleaseLift, Stage::kReturnOrigin})
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto local_flow = local.flow();
    auto fake = std::make_shared<current_test::Backend>(local);
    fake->amend = [failure](Stage stage, auto &receipt) {
      if (stage == failure)
        receipt.success = false;
    };
    CurrentTechniqueRunner module(local_flow, config, fake);
    const auto result = module.run(current_test::request(
        failure == Stage::kPressRoundTrip ? Type::kPress :
        (failure == Stage::kReleaseLift || failure == Stage::kReturnOrigin) ? Type::kPush : Type::kKnead));
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.completed_cycles, 0U);
    EXPECT_EQ(fake->aborts, 1U);
    EXPECT_TRUE(local_flow->blocked());
    EXPECT_FALSE(local_flow->acquire());
  }
}

TEST_F(CurrentTechniqueTest, ForceModeUnloadSeparationAndStopAreIndependent)
{
  for (int missing = 0; missing < 8; ++missing)
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto fake = std::make_shared<current_test::Backend>(local);
    fake->amend = [missing](Stage stage, auto &receipt) {
      if (missing == 0 && stage == Stage::kPressRoundTrip)
        receipt.force_target_confirmed = false;
      if (stage != Stage::kFinalRelease)
        return;
      if (missing == 1)
        receipt.mode_exited = false;
      if (missing == 2)
        receipt.unloaded = false;
      if (missing == 3)
        receipt.separated = false;
      if (missing == 4)
        receipt.motion_ended = false;
      if (missing == 5)
        receipt.control_released = false;
      if (missing == 6)
        receipt.configuration_restored = false;
      if (missing == 7)
        receipt.stop_confirmed = false;
    };
    CurrentTechniqueRunner module(local.flow(), config, fake);
    const auto result = module.run(current_test::request(Type::kPress));
    EXPECT_FALSE(result.success) << missing;
    EXPECT_EQ(result.completed_cycles, missing == 0 ? 0U : 2U);
  }
}

TEST_F(CurrentTechniqueTest, CancellationAtEverySpiralStageDoesNotCountPartialCycle)
{
  for (Stage canceled : {Stage::kLoad, Stage::kSpiral, Stage::kFinalRelease})
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto fake = std::make_shared<current_test::Backend>(local);
    fake->on_execute = [canceled](const auto &stage, const auto &token, auto) {
      if (stage.stage == canceled)
        token->cancel();
    };
    CurrentTechniqueRunner module(local.flow(), config, fake);
    const auto result = module.run(current_test::request(Type::kKnead));
    EXPECT_EQ(result.error, FlowError::kCanceled);
    EXPECT_EQ(result.completed_cycles, canceled == Stage::kFinalRelease ? 2U : 0U);
    EXPECT_EQ(fake->aborts, 1U);
    EXPECT_EQ(fake->stages.back(), canceled);
  }
}

TEST_F(CurrentTechniqueTest, LoadOnceDeadlineReportsTimeoutAndRetainsUnknownStop)
{
  config.operation_timeout_s = .03;
  backend->on_execute = [](const auto &stage, const auto &, auto) {
    if (stage.stage == Stage::kLoad)
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
  };
  const auto result = runner()->run(current_test::request(Type::kKnead));
  ASSERT_TRUE(result.motion_submitted) << result.message;
  ASSERT_EQ(backend->stages.size(), 1U);
  EXPECT_EQ(backend->stages.front(), Stage::kLoad);
  EXPECT_EQ(result.error, FlowError::kTimeout);
  EXPECT_EQ(result.completed_cycles, 0U);
  EXPECT_EQ(backend->aborts, 1U);
  EXPECT_TRUE(flow->blocked());
  EXPECT_TRUE(result.recovery_required);
}

TEST_F(CurrentTechniqueTest, BusyPreCanceledTimeoutAndRepeatedOwnerCannotSubmit)
{
  auto owner = flow->acquire();
  EXPECT_EQ(runner()->run(current_test::request(Type::kPress)).error, FlowError::kBusy);
  EXPECT_FALSE(flow->acquire());
  owner.reset();
  auto token = std::make_shared<massage_motion::ExecutionCancellation>();
  token->cancel();
  EXPECT_EQ(runner()->run(current_test::request(Type::kPress), token).error, FlowError::kCanceled);
  EXPECT_TRUE(backend->stages.empty());
  config.operation_timeout_s = 0.001;
  backend->on_execute = [](const auto &, const auto &, auto) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  };
  const auto result = runner()->run(current_test::request(Type::kPress));
  EXPECT_EQ(result.error, FlowError::kTimeout);
  EXPECT_EQ(result.completed_cycles, 0U);
  EXPECT_TRUE(flow->blocked());
}

TEST_F(CurrentTechniqueTest, TimeSpeedAccelerationAndResourceConflictsRejectBeforeMotion)
{
  for (int conflict = 0; conflict < 5; ++conflict)
  {
    auto local_config = config;
    auto value = current_test::request(Type::kKnead);
    if (conflict == 0)
      value.duration_s = 0.01;
    if (conflict == 1)
      value.speed_m_s = 1e-6;
    if (conflict == 2)
      local_config.acceleration_m_s2 = 1e-9;
    if (conflict == 3)
      local_config.maximum_points = 4U;
    if (conflict == 4)
      local_config.spiral_turns = 1e100;
    CurrentTechniqueRunner module(flow, local_config, backend);
    EXPECT_FALSE(module.run(value).success) << conflict;
  }
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MissingGeometryAndUnsupportedNativeNeverFallBackToPosition)
{
  for (int missing = 0; missing < 5; ++missing)
  {
    auto local_config = config;
    if (missing == 0)
      local_config.normal.reset();
    if (missing == 1)
      local_config.tangent.reset();
    if (missing == 2)
      local_config.lift_m = 0.0;
    if (missing == 3)
      local_config.push_length_m = 0.0;
    if (missing == 4)
      local_config.spiral_turns = 0.0;
    CurrentTechniqueRunner module(flow, local_config, backend);
    const auto value = current_test::request(missing == 3 ? Type::kPush : Type::kKnead);
    EXPECT_FALSE(module.run(value).success);
  }
  auto native = std::make_shared<ExistingNativeTechniqueBackend>(nullptr);
  for (Type type : {Type::kPress, Type::kPush, Type::kKnead})
  {
    CurrentTechniqueRunner module(flow, config, native);
    const auto result = module.run(current_test::request(type));
    EXPECT_EQ(result.error, FlowError::kUnsupported);
    EXPECT_FALSE(result.motion_submitted);
  }
  EXPECT_TRUE(backend->stages.empty());
  EXPECT_TRUE(rig.executions.empty());
}

TEST_F(CurrentTechniqueTest, ActualEndpointAndEffectiveTimeCannotBeInventedFromSuccess)
{
  for (int missing = 0; missing < 4; ++missing)
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto fake = std::make_shared<current_test::Backend>(local);
    fake->amend = [missing](Stage stage, auto &receipt) {
      if (stage != Stage::kSpiral)
        return;
      if (missing == 0)
        receipt.actual.tcp->pose.position.x += 0.1;
      if (missing == 1)
        receipt.actual.sampled_at -= std::chrono::seconds(1);
      if (missing == 2)
        receipt.effective_duration_s = 0.0;
      if (missing == 3)
        receipt.feedback_valid = false;
    };
    CurrentTechniqueRunner module(local.flow(), config, fake);
    EXPECT_FALSE(module.run(current_test::request(Type::kKnead)).success);
  }
}

namespace
{
class Legacy final : public ITechniqueSegmentDispatcher
{
public:
  TechniqueSegmentDispatchResult execute(const TechniqueTaskRequest &, const TechniqueSegment &,
      std::size_t, TechniqueSegmentExecutionOptions) override
  {
    ++calls;
    return TechniqueSegmentDispatchResult();
  }
  bool cancel() override
  {
    return true;
  }
  bool reset_after_segment() override
  {
    return true;
  }
  int calls{0};
};

TechniqueFlowContract current_contract(flow_test::Rig &rig, double x, double y,
    double destination_x, double destination_y)
{
  auto result = rig.contract(x, y, destination_x, destination_y);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.orientation.w = 1.0;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  result.entry_target = massage_motion::PoseTarget{pose};
  result.entry_path->back().target = *result.entry_target;
  if (destination_x != 0.1 || destination_y != 0.2)
  {
    pose.pose.position.x = destination_x;
    pose.pose.position.y = destination_y;
    result.exit_route.path->back().target = massage_motion::PoseTarget{pose};
  }
  return result;
}

std::vector<double> target_coordinates(const massage_motion::MotionTarget &target)
{
  if (const auto *joint = std::get_if<massage_motion::JointTarget>(&target))
    return joint->positions;
  const auto &pose = std::get<massage_motion::PoseTarget>(target).pose.pose.position;
  return {pose.x, pose.y};
}

TechniqueTaskRequest composite()
{
  TechniqueTaskRequest task;
  task.task_id = "offline_composite_current";
  task.revision = 1U;
  task.execution_mode = TechniqueTaskExecutionMode::kCompliantContact;
  task.execute = task.parameters_confirmed = true;
  for (int index = 0; index < 3; ++index)
  {
    TechniqueSegment segment;
    segment.segment_id = "current_" + std::to_string(index);
    segment.technique = static_cast<Type>(index);
    segment.current.enabled = true;
    segment.current.cycles = 2U;
    segment.current.force_n = 1.0;
    segment.current.duration_s = 5.0;
    segment.current.speed_mm_s = 10.0;
    segment.current.radius_mm = index == 2 ? 1.0 : 0.0;
    segment.current.press_mode = index == 1 ? 1U : 0U;
    segment.work_point.target_id = segment.segment_id;
    segment.work_point.position.x = 0.5 + index * 0.1;
    segment.work_point.position.y = 0.6 + index * 0.1;
    segment.direction.surface_normal.z = 1.0;
    segment.direction.tangent_direction.x = 1.0;
    segment.transition_policy = TechniqueTransitionPolicy::kRequireRelease;
    task.segments.push_back(segment);
  }
  return task;
}
}  // namespace

TEST_F(CurrentTechniqueTest, CompositeUsesSharedOwnerTransitionsAndOneFinalInitialReturn)
{
  auto legacy = std::make_shared<Legacy>();
  const auto contracts = [&](const TechniqueTaskRequest &task, std::size_t index, std::size_t) {
    const auto &point = task.segments.at(index).work_point.position;
    const bool following = index + 1U < task.segments.size();
    return current_contract(rig, point.x, point.y,
        following ? task.segments[index + 1U].work_point.position.x : 0.1,
        following ? task.segments[index + 1U].work_point.position.y : 0.2);
  };
  auto dispatcher = std::make_shared<CurrentTechniqueDispatcher>(legacy, runner(), flow, contracts);
  TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
  backend->on_execute = [&](const auto &, const auto &, auto) {
    EXPECT_FALSE(flow->acquire());
  };
  TechniqueTaskResult result;
  const auto started = orchestrator.start(composite(), {},
      [&](const auto &value) { result = value; });
  ASSERT_TRUE(started.accepted) << started.message;
  orchestrator.wait();
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_segments, 3U);
  EXPECT_EQ(result.completed_cycles, 6U);
  EXPECT_EQ(legacy->calls, 0);
  // 启动→预备→首入口→两次独立转场→最后回初始，段间没有全局回位。
  ASSERT_EQ(rig.executions.size(), 6U);
  const auto goal_at = [&](std::size_t index) {
    return target_coordinates(rig.executions.at(index).motion_target);
  };
  EXPECT_EQ(goal_at(0U), (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(goal_at(1U), (std::vector<double>{0.3, 0.4}));
  EXPECT_NEAR(goal_at(3U)[0], 0.6, 1e-12);
  EXPECT_NEAR(goal_at(4U)[0], 0.7, 1e-12);
  EXPECT_EQ(goal_at(5U), (std::vector<double>{0.1, 0.2}));
}

TEST_F(CurrentTechniqueTest, CadenceCompositeUsesTheSameSchedulerAndReportsDerivedCycles)
{
  auto task = composite();
  task.segments = {task.segments[1]};
  auto &p = task.segments.front().current;
  p = massage_msgs::msg::CurrentTechniqueParameters{};
  p.enabled = true;
  p.frequency_per_min = 600;
  p.run_duration_s = .2;
  p.force_n = 1;
  auto legacy = std::make_shared<Legacy>();
  auto dispatcher = std::make_shared<CurrentTechniqueDispatcher>(legacy, runner(), flow,
      [&](const auto &value, std::size_t index, std::size_t) {
        const auto &point = value.segments[index].work_point.position;
        return current_contract(rig, point.x, point.y, .1, .2);
      });
  backend->on_execute = [](const auto &stage, const auto &, const auto &) {
    if (stage.cadence_until) std::this_thread::sleep_until(*stage.cadence_until);
  };
  TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
  TechniqueTaskResult result;
  const auto started = orchestrator.start(task, {}, [&](const auto &value) { result = value; });
  ASSERT_TRUE(started.accepted) << started.message;
  orchestrator.wait();
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles, 2U);
  EXPECT_EQ(result.completed_segments, 1U);
  EXPECT_EQ(legacy->calls, 0);
  EXPECT_NE(result.message.find("requested_cycles=2"), std::string::npos) << result.message;
}

TEST_F(CurrentTechniqueTest, CompositeReturnFailureCannotReportTaskSuccess)
{
  auto legacy = std::make_shared<Legacy>();
  auto dispatcher = std::make_shared<CurrentTechniqueDispatcher>(legacy, runner(), flow,
      [&](const auto &task, std::size_t index, std::size_t) {
        const auto &point = task.segments[index].work_point.position;
        return current_contract(rig, point.x, point.y, 0.1, 0.2);
      });
  TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
  auto task = composite();
  task.segments.resize(1U);
  rig.on_execute = [&](const auto &execution) {
    if (rig.executions.size() > 3U &&
        target_coordinates(execution.motion_target)[0] == 0.1)
      rig.execution_fails = true;
  };
  TechniqueTaskResult result;
  ASSERT_TRUE(orchestrator.start(task, {}, [&](const auto &value) { result = value; }).accepted);
  orchestrator.wait();
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(flow->blocked());
}

TEST_F(CurrentTechniqueTest, MissingCompositeContractRejectsBeforeInitialMovement)
{
  auto dispatcher = std::make_shared<CurrentTechniqueDispatcher>(
      std::make_shared<Legacy>(), runner(), flow);
  TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
  TechniqueTaskResult result;
  const auto started = orchestrator.start(composite(), {},
      [&](const auto &value) { result = value; });
  ASSERT_TRUE(started.accepted);
  orchestrator.wait();
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueTest, MbsCapsRejectCompositePreflightAndWholeTaskPreplanning)
{
  auto legacy = std::make_shared<Legacy>();
  const auto task = composite();
  for (const double cap : {0.9, 0.0, static_cast<double>(NAN)})
  {
    config.limits.press_maximum_force_n = cap;
    CurrentTechniqueDispatcher dispatcher(legacy, runner(), flow,
        [&](const auto &value, std::size_t index, std::size_t) {
          const auto &point = value.segments[index].work_point.position;
          return current_contract(rig, point.x, point.y, 0.1, 0.2);
        });
    const auto preflight = dispatcher.preflight(task, 0U, {});
    EXPECT_FALSE(preflight.accepted);
    EXPECT_NE(preflight.message.find("limits.press.maximum_force_n"), std::string::npos)
        << preflight.message;
    const auto plan = dispatcher.plan_flow_remaining(task, 0U, 0U, {});
    EXPECT_FALSE(plan.accepted);
    EXPECT_NE(plan.message.find("limits.press.maximum_force_n"), std::string::npos)
        << plan.message;
  }
  EXPECT_TRUE(backend->stages.empty());
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_EQ(legacy->calls, 0);
}

TEST_F(CurrentTechniqueTest, CompositeBoundaryPreservesUnitsAndRejectsDoubleRepetitions)
{
  auto task = composite();
  ASSERT_TRUE(validate_technique_task(task).valid) << validate_technique_task(task).message();
  for (const auto &segment : task.segments)
  {
    TechniqueSegment restored;
    std::string error;
    ASSERT_TRUE(from_ros(to_ros(segment), &restored, &error)) << error;
    EXPECT_EQ(restored.current, segment.current);
    EXPECT_EQ(restored.technique, segment.technique);
  }
  task.segments[0].repetitions = 2U;
  EXPECT_FALSE(validate_technique_task(task).valid);
}

TEST_F(CurrentTechniqueTest, UpdatedDestinationVersionIsLockedAcrossTransitionAndFinish)
{
  auto legacy = std::make_shared<Legacy>();
  auto dispatcher = std::make_shared<CurrentTechniqueDispatcher>(legacy, runner(), flow,
      [&](const auto &task, std::size_t index, std::size_t) {
        const auto &entry = task.segments[index].work_point.position;
        const bool following = index + 1U < task.segments.size();
        return current_contract(rig, entry.x, entry.y,
            following ? task.segments[index + 1U].work_point.position.x : 0.1,
            following ? task.segments[index + 1U].work_point.position.y : 0.2);
      });
  TechniqueTaskOrchestrator orchestrator(dispatcher, false, {}, flow);
  auto task = composite();
  bool updated = false;
  bool transition_checked = false;
  bool finish_checked = false;
  backend->on_execute = [&](const auto &, const auto &, auto) {
    if (updated)
      return;
    auto next = task.segments;
    next[1].work_point.position.x = 0.9;
    TechniqueTaskUpdateRequest update;
    update.task_id = task.task_id;
    update.expected_revision = 1U;
    update.first_replaced_segment = 1U;
    update.replacement_segments = {next[1], next[2]};
    std::string message;
    std::uint64_t revision = 0U;
    EXPECT_TRUE(orchestrator.update(update, &message, &revision)) << message;
    EXPECT_EQ(revision, 2U);
    updated = true;
  };
  rig.on_plan = [&](const auto &motion) {
    const double target = target_coordinates(motion.target)[0];
    if (!updated || (target != 0.9 && target != 0.1))
      return;
    TechniqueTaskUpdateRequest update;
    update.task_id = task.task_id;
    update.expected_revision = 2U;
    update.first_replaced_segment = 3U;
    std::string message;
    EXPECT_FALSE(orchestrator.update(update, &message));
    EXPECT_NE(message.find("锁定"), std::string::npos);
    if (target == 0.9)
      transition_checked = true;
    else
      finish_checked = true;
  };
  TechniqueTaskResult result;
  ASSERT_TRUE(orchestrator.start(task, {}, [&](const auto &value) { result = value; }).accepted);
  orchestrator.wait();
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.task_revision, 2U);
  EXPECT_TRUE(updated && transition_checked && finish_checked);
  ASSERT_FALSE(backend->requests.empty());
  EXPECT_EQ(backend->requests.front().revision, 1U);
  EXPECT_EQ(backend->requests.back().revision, 2U);
}

TEST_F(CurrentTechniqueTest, FinalExitIsIndependentlyObservedBeforeHandoff)
{
  backend->amend = [&](Stage stage, auto &) {
    if (stage == Stage::kFinalRelease)
      rig.actual.tcp->pose.position.z += 0.02;
  };
  auto value = current_test::request(Type::kPush);
  value.cycles = 1U;
  const auto result = runner()->run(value);
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.handoff);
  EXPECT_EQ(result.completed_cycles, 0U);
  EXPECT_TRUE(flow->blocked());
}

TEST_F(CurrentTechniqueTest, ForceBooleanCannotReplaceMeasuredNativeBatch)
{
  for (int invalid = 0; invalid < 6; ++invalid)
  {
    flow_test::Rig local;
    current_test::identify(local);
    auto fake = std::make_shared<current_test::Backend>(local);
    fake->amend = [invalid](Stage stage, auto &receipt) {
      if (stage != Stage::kPush)
        return;
      auto &force = *receipt.force_feedback;
      if (invalid == 0)
        force.wrench[2] = 0.0;
      if (invalid == 1)
        force.read_batch.boot_id = "other_boot";
      if (invalid == 2)
        force.read_batch.torque_reference = 0;
      if (invalid == 3)
        force.force_enabled = false;
      if (invalid == 4)
        force.read_batch.batch_id -= 1U;
      if (invalid == 5)
        receipt.force_feedback.reset();
    };
    CurrentTechniqueRunner module(local.flow(), config, fake);
    const auto result = module.run(current_test::request(Type::kPush));
    EXPECT_FALSE(result.success) << invalid;
    EXPECT_EQ(result.completed_cycles, 0U);
  }
}

namespace
{
class ForceCapability final : public massage_motion::IComplianceController
{
public:
  massage_motion::ComplianceCapabilities capabilities() const override
  {
    return {false, true};
  }
  massage_motion::ComplianceOperationResult start(
      const massage_motion::ComplianceRequest &) override
  {
    ADD_FAILURE() << "capability rejection must precede START";
    return massage_motion::ComplianceOperationResult();
  }
  massage_motion::ComplianceOperationResult stop() override
  {
    ADD_FAILURE() << "capability rejection must not touch another force session";
    return massage_motion::ComplianceOperationResult();
  }
  massage_motion::ComplianceFeedback feedback() const override
  {
    return massage_motion::unavailable_compliance_feedback();
  }
  massage_motion::ComplianceStatus status() const override
  {
    return massage_motion::ComplianceStatus::kIdle;
  }
};
}  // namespace

TEST_F(CurrentTechniqueTest, ExistingNativeForceCapabilityDoesNotInventCurrentEntryOrSpiralSupport)
{
  auto native = std::make_shared<ExistingNativeTechniqueBackend>(
      std::make_shared<ForceCapability>());
  for (Type type : {Type::kPress, Type::kPush, Type::kKnead})
  {
    CurrentTechniqueRunner module(flow, config, native);
    const auto result = module.run(current_test::request(type));
    EXPECT_EQ(result.error, FlowError::kUnsupported);
    EXPECT_FALSE(result.motion_submitted);
  }
  EXPECT_TRUE(rig.executions.empty());
}

TEST_F(CurrentTechniqueTest, ForeignRecoveryReceiptCannotReleaseUnknownResponsibility)
{
  backend->amend = [](Stage, auto &receipt) { receipt.success = false; };
  backend->on_abort = [&] {
    CurrentStageReceipt receipt;
    receipt.success = receipt.feedback_valid = receipt.motion_ended = receipt.stop_confirmed = true;
    receipt.control_released = receipt.mode_exited = receipt.configuration_restored = true;
    receipt.unloaded = receipt.separated = true;
    receipt.recovery_required = false;
    receipt.actual = rig.observe();
    receipt.actual.source = "foreign_recovery";
    return receipt;
  };
  const auto result = runner()->run(current_test::request(Type::kPress));
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.recovery_required);
  EXPECT_TRUE(flow->blocked());
}

TEST_F(CurrentTechniqueTest, SpiralDirectionChangesRotationButNotRadialCycleOrDuration)
{
  auto value = current_test::request(Type::kKnead);
  CurrentTechniquePlan clockwise, counterclockwise;
  const auto origin = rig.observe();
  ASSERT_TRUE(prepare_current(value, config, origin, clockwise).empty());
  config.spiral_clockwise = false;
  ASSERT_TRUE(prepare_current(value, config, origin, counterclockwise).empty());
  const auto &a = clockwise.cycle.at(0U).references;
  const auto &b = counterclockwise.cycle.at(0U).references;
  ASSERT_EQ(a.size(), b.size());
  for (std::size_t index = 0U; index < a.size(); ++index)
  {
    EXPECT_DOUBLE_EQ(a[index].time_s, b[index].time_s);
    EXPECT_DOUBLE_EQ(a[index].pose.pose.position.x, b[index].pose.pose.position.x);
    EXPECT_NEAR(a[index].pose.pose.position.y + b[index].pose.pose.position.y,
                2.0 * origin.tcp->pose.position.y, 1e-12);
  }
}
