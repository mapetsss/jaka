#include <limits>
#include "massage_task_client/press_hold_budget.hpp"
#include "gtest/gtest.h"

#include "massage_task_client/task_request_client.hpp"

namespace
{

using Action = massage_task_client::TaskRequestClient::Action;
using Segment = massage_msgs::msg::TechniqueSegment;

Segment valid_segment(const std::string & id)
{
  Segment segment;
  segment.segment_id = id;
  segment.work_point.target_id = id + "_target";
  segment.work_point.revision = 1U;
  segment.work_point.position.x = -0.47;
  segment.work_point.position.y = 0.15;
  segment.work_point.position.z = 0.28;
  segment.work_point.frame_id = "world";
  segment.work_point.source = "manual_test";
  segment.direction.revision = 1U;
  segment.direction.surface_normal.z = 1.0;
  segment.direction.tangent_direction.y = 1.0;
  segment.direction.profile = "world_z_y";
  segment.repetitions = 1U;
  segment.technique = Segment::TECHNIQUE_PRESS;
  segment.press_stroke = 0.002;
  segment.press_cycle_duration = 0.6;
  segment.press_cycles = 1U;
  segment.press_sample_period = 0.02;
  segment.press_maximum_speed = 0.02;
  return segment;
}

Action::Goal valid_goal()
{
  Action::Goal goal;
  goal.task_id = "validation_task";
  goal.revision = 1U;
  goal.environment = Action::Goal::ENVIRONMENT_SIMULATION;
  goal.execution_mode = Action::Goal::EXECUTION_PLAN_ONLY;
  goal.execute = false;
  goal.segments.push_back(valid_segment("segment_0"));
  return goal;
}

}  // namespace

TEST(TaskRequestClientValidation, AcceptsStaticWorldGoal)
{
  const auto result = massage_task_client::TaskRequestClient::validate_goal(valid_goal());
  EXPECT_TRUE(result.valid) << result.message();
}

TEST(TaskRequestClientValidation, AcceptsMultipleCyclesWithinOneSegment)
{
  auto goal = valid_goal();
  goal.segments.front().press_cycles = 4U;
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_TRUE(result.valid) << result.message();
}

TEST(TaskRequestClientValidation, RejectsCycleAndSegmentRepetitionMultiplication)
{
  auto goal = valid_goal();
  goal.segments.front().press_cycles = 4U;
  goal.segments.front().repetitions = 2U;
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("段重复次数为 1"), std::string::npos);
}

TEST(TaskRequestClientValidation, RejectsLegacyRepetitionsInGoalsAndUpdates)
{
  auto goal = valid_goal();
  massage_task_client::TaskRequestClient::UpdateService::Request update;
  update.task_id = goal.task_id;
  update.expected_revision = goal.revision;
  for (const auto count : {0U, 2U, 100U})
  {
    goal.segments.front().repetitions = count;
    const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
    EXPECT_FALSE(result.valid);
    EXPECT_NE(result.message().find("repetitions=" + std::to_string(count)), std::string::npos);
    update.replacement_segments = goal.segments;
    EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_update(update).valid);
    EXPECT_THROW(massage_task_client::press_hold_budget(goal.segments), std::invalid_argument);
  }
}

TEST(TaskRequestClientValidation, RejectsCycleOutsideBound)
{
  auto goal = valid_goal();
  goal.segments.front().press_cycles = 21U;
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("周期"), std::string::npos);
}

TEST(TaskRequestClientValidation, ValidatesPushCycleField)
{
  auto goal = valid_goal();
  auto & segment = goal.segments.front();
  segment.technique = Segment::TECHNIQUE_PUSH;
  segment.push_direction_y = 1.0;
  segment.push_length = 0.08;
  segment.push_speed = 0.01;
  segment.push_sample_period = 0.02;
  segment.push_maximum_speed = 0.02;
  segment.push_cycles = 3U;
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  segment.push_cycles = 0U;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
}

TEST(TaskRequestClientValidation, WholeActionKneadChecksVersionAndFrozenTotalInGoalAndUpdate)
{
  auto goal = valid_goal();
  auto & segment = goal.segments.front();
  segment.technique = Segment::TECHNIQUE_KNEAD;
  segment.knead_initial_direction_x = 1.0;
  segment.knead_radius = 0.0125;
  segment.knead_peak_speed_m_s = 0.05;
  segment.knead_ramp_duration_s = 0.2;
  segment.knead_cycles = 3U;
  segment.knead_profile_version = 2U;
  segment.knead_action_duration_s = 4.91238898038469;
  segment.knead_sample_period = 0.02;
  segment.knead_maximum_speed = 0.5;
  massage_task_client::TaskRequestClient::UpdateService::Request update;
  update.task_id = goal.task_id;
  update.expected_revision = goal.revision;
  const auto check_validity = [&](bool expected) {
    update.replacement_segments = goal.segments;
    EXPECT_EQ(massage_task_client::TaskRequestClient::validate_goal(goal).valid, expected);
    EXPECT_EQ(massage_task_client::TaskRequestClient::validate_update(update).valid, expected);
  };
  check_validity(true);
  segment.knead_action_duration_s = 5.31238898038469;  // Old three-per-circle total.
  check_validity(false);
  segment.knead_action_duration_s = 4.91238898038469;
  segment.knead_cycle_duration = 1.7707963267948966;
  check_validity(false);
  segment.knead_cycle_duration = 0;
  for (const auto version : {0U, 1U, 255U}) {
    segment.knead_profile_version = version;
    check_validity(false);
  }
}

TEST(TaskRequestClientValidation, KeepsLegacyUniformPeriodAndRejectsAmbiguousProfilePayload)
{
  auto goal = valid_goal();
  auto & segment = goal.segments.front();
  segment.technique = Segment::TECHNIQUE_KNEAD;
  segment.knead_initial_direction_x = 1;
  segment.knead_radius = 0.0125;
  segment.knead_cycle_duration = 2;
  segment.knead_cycles = 3U;
  segment.knead_sample_period = 0.02;
  segment.knead_maximum_speed = 0.5;
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  segment.knead_action_duration_s = 6;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  segment.knead_action_duration_s = 0;
  segment.knead_peak_speed_m_s = 0.05;
  segment.knead_ramp_duration_s = 0.2;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
}

TEST(TaskRequestClientValidation, RejectsNonWorldFrame)
{
  auto goal = valid_goal();
  goal.segments.front().work_point.frame_id = "camera_link";
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("world"), std::string::npos);
}

TEST(TaskRequestClientValidation, RejectsExpiredPoint)
{
  auto goal = valid_goal();
  goal.segments.front().work_point.stamp.sec = 1;
  goal.segments.front().work_point.validity_seconds = 1.0;
  rclcpp::Clock clock(RCL_SYSTEM_TIME);
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal, &clock);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("过期"), std::string::npos);
}

TEST(TaskRequestClientValidation, RejectsUnconfirmedRealExecution)
{
  auto goal = valid_goal();
  goal.environment = Action::Goal::ENVIRONMENT_REAL;
  goal.execution_mode = Action::Goal::EXECUTION_FREE_SPACE;
  goal.execute = true;
  goal.parameters_confirmed = false;
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("parameters_confirmed"), std::string::npos);
}

TEST(TaskRequestClientValidation, RejectsDuplicateSegmentIds)
{
  auto goal = valid_goal();
  goal.segments.push_back(valid_segment("segment_0"));
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("重复"), std::string::npos);
}

TEST(TaskRequestClientValidation, AcceptsValidUpdate)
{
  massage_task_client::TaskRequestClient::UpdateService::Request request;
  request.task_id = "validation_task";
  request.expected_revision = 1U;
  request.first_replaced_segment = 1U;
  request.replacement_segments.push_back(valid_segment("replacement"));
  const auto result = massage_task_client::TaskRequestClient::validate_update(request);
  EXPECT_TRUE(result.valid) << result.message();
}

TEST(TaskRequestClientValidation, RejectsInvalidUpdateFrame)
{
  massage_task_client::TaskRequestClient::UpdateService::Request request;
  request.task_id = "validation_task";
  request.expected_revision = 1U;
  request.replacement_segments.push_back(valid_segment("replacement"));
  request.replacement_segments.front().work_point.frame_id = "camera_link";
  const auto result = massage_task_client::TaskRequestClient::validate_update(request);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("world"), std::string::npos);
}

TEST(TaskRequestClientValidation, PressHoldBoundsAndCycleWorkBudget)
{
  auto goal = valid_goal();
  for (double h : {0., 2., 2.5, 5.})
  {
    goal.segments.front().press_hold_duration = h;
    EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  }
  for (double h : {-1., 5.01, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
  {
    goal.segments.front().press_hold_duration = h;
    EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  }
  goal.segments.front().press_hold_duration = 5;
  goal.segments.front().press_cycles = 20;
  EXPECT_DOUBLE_EQ(massage_task_client::press_hold_budget(goal.segments), 100);
  goal.segments.clear();
  for (int i = 0; i < 64; ++i)
  {
    auto s = valid_segment("s" + std::to_string(i));
    s.press_hold_duration = 5;
    goal.segments.push_back(s);
  }
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  EXPECT_DOUBLE_EQ(massage_task_client::press_hold_budget(goal.segments), 320);
  goal.segments.clear();
  for (int i = 0; i < 12; ++i)
  {
    auto s = valid_segment("s" + std::to_string(i));
    s.press_cycles = 20;
    s.press_hold_duration = 5;
    goal.segments.push_back(s);
  }
  auto last = valid_segment("last");
  last.press_cycles = 16;
  last.press_hold_duration = 5;
  goal.segments.push_back(last);
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  EXPECT_DOUBLE_EQ(massage_task_client::press_hold_budget(goal.segments), 1280);
  auto replacement = std::vector<Segment>{last};
  replacement[0].press_hold_duration = 2;
  EXPECT_DOUBLE_EQ(massage_task_client::press_hold_budget(goal.segments) + massage_task_client::press_hold_budget(replacement), 1312);
  // 256 周期边界允许；增加一个合法周期后必须在客户端拒绝。
  goal.segments.back().press_cycles = 17;
  const auto over_budget = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(over_budget.valid);
  EXPECT_NE(over_budget.message().find("总工作量超过 256"), std::string::npos);
  goal.segments.back().press_cycles = 16;
  goal.segments.front().technique = Segment::TECHNIQUE_PUSH;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
}

TEST(TaskRequestClientValidation, ReportsEachInvalidFieldAndRejectsUnknownTransition)
{
  auto goal = valid_goal();
  auto & segment = goal.segments.front();
  segment.press_stroke = -0.004;
  segment.press_sample_period = 0;
  segment.transition_policy = 255;
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("press_stroke=-0.004 m"), std::string::npos);
  EXPECT_NE(result.message().find("press_sample_period=0 s"), std::string::npos);
  EXPECT_NE(result.message().find("transition_policy=255"), std::string::npos);
}

TEST(TaskRequestClientValidation, MalformedTimestampReturnsLocatedIssueWithoutThrowing)
{
  auto goal = valid_goal();
  auto & point = goal.segments.front().work_point;
  point.stamp.sec = -1;
  point.stamp.nanosec = 1000000000;
  point.validity_seconds = 1;
  rclcpp::Clock clock(RCL_SYSTEM_TIME);
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal, &clock);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("stamp.sec=-1"), std::string::npos);
  EXPECT_NE(result.message().find("stamp.nanosec=1000000000"), std::string::npos);
}

TEST(TaskRequestClientValidation, RecoveryCollectsIdentityAndConfirmationErrors)
{
  using Client = massage_task_client::TaskRequestClient;
  const auto invalid = Client::validate_recovery(Client::Recovery::Goal{});
  EXPECT_FALSE(invalid.valid);
  EXPECT_NE(invalid.message().find("task_id"), std::string::npos);
  EXPECT_NE(invalid.message().find("force_session_id"), std::string::npos);
  EXPECT_NE(invalid.message().find("parameters_confirmed"), std::string::npos);
  Client::Recovery::Goal recovery;
  recovery.recovery_id = "recovery";
  recovery.task_id = "original";
  recovery.expected_revision = 1;
  recovery.force_session_id = "original_session";
  recovery.execute = true;
  recovery.parameters_confirmed = true;
  EXPECT_TRUE(Client::validate_recovery(recovery).valid);
}

namespace {
Action::Goal current_goal()
{
  auto goal = valid_goal();
  goal.environment = Action::Goal::ENVIRONMENT_REAL;
  goal.execution_mode = Action::Goal::EXECUTION_COMPLIANT_CONTACT;
  goal.execute = goal.parameters_confirmed = true;
  auto &segment = goal.segments.front();
  segment.press_stroke = segment.press_cycle_duration = segment.press_sample_period = 0.0;
  segment.press_maximum_speed = 0.0;
  segment.press_cycles = 0U;
  segment.push_cycles = 0U;
  segment.current.enabled = true;
  segment.current.press_mode = massage_msgs::msg::CurrentTechniqueParameters::PRESS_FORCE_ROUND_TRIP;
  segment.current.cycles = 2U;
  segment.current.force_n = 0.0;  // Only a request sentinel; server resolves the canonical default.
  segment.current.duration_s = 5.0;
  segment.current.speed_mm_s = 10.0;
  segment.transition_policy = Segment::TRANSITION_REQUIRE_RELEASE;
  return goal;
}
}

TEST(TaskRequestClientValidation, CurrentContactAcceptsDefaultForceAndMultipleOrderedTechniques)
{
  auto goal = current_goal();
  auto push = goal.segments.front();
  push.segment_id = "push";
  push.technique = Segment::TECHNIQUE_PUSH;
  push.current.press_mode = 0U;
  auto knead = push;
  knead.segment_id = "knead";
  knead.technique = Segment::TECHNIQUE_KNEAD;
  knead.current.radius_mm = 1.0;
  goal.segments.push_back(push);
  goal.segments.push_back(knead);
  const auto result = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_TRUE(result.valid) << result.message();
  EXPECT_DOUBLE_EQ(massage_task_client::press_hold_budget(goal.segments), 30.0);
  goal.segments.front().push_cycles = 1U;  // Neutral schema default remains compatible.
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  goal.segments.front().push_cycles = 2U;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
}

TEST(TaskRequestClientValidation, CadenceResultWaitAllowsCyclesToFinishAfterSpeedSaturation)
{
  auto goal = current_goal();
  auto &p = goal.segments.front().current;
  p = massage_msgs::msg::CurrentTechniqueParameters{};
  p.enabled = true;
  p.frequency_per_min = 6;
  p.run_duration_s = 35;
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  double budget = 0;
  EXPECT_NO_THROW(budget = massage_task_client::press_hold_budget(goal.segments));
  // A permitted slower execution can exceed both the requested window and
  // the real client's old 900 s base timeout, without losing any cycles.
  EXPECT_GE(budget, 1200.0);
}

TEST(TaskRequestClientValidation, CurrentRejectsSimulationWrongModeMixedAndUnrelatedParameters)
{
  for (int condition = 0; condition < 9; ++condition)
  {
    auto goal = current_goal();
    if (condition == 0) goal.environment = Action::Goal::ENVIRONMENT_SIMULATION;
    if (condition == 1) goal.execution_mode = Action::Goal::EXECUTION_PLAN_ONLY;
    if (condition == 2) goal.execution_mode = Action::Goal::EXECUTION_FREE_SPACE;
    if (condition == 3) goal.segments.push_back(valid_segment("legacy"));
    if (condition == 4) goal.segments.front().press_force.enabled = true;
    if (condition == 5) goal.segments.front().push_length = 0.01;
    if (condition == 6) goal.segments.front().press_cycles = 1U;
    if (condition == 7) goal.segments.front().current.radius_mm = 1.0;
    if (condition == 8) goal.segments.front().current.force_n = -1.0;
    EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid) << condition;
  }
}

TEST(TaskRequestClientValidation, CurrentParameterBoundsAndWorkloadUseCurrentFields)
{
  for (int condition = 0; condition < 7; ++condition)
  {
    auto goal = current_goal();
    auto &current = goal.segments.front().current;
    if (condition == 0) current.cycles = 0U;
    if (condition == 1) current.cycles = 257U;
    if (condition == 2) current.force_n = NAN;
    if (condition == 3) current.duration_s = 0.0;
    if (condition == 4) current.speed_mm_s = 0.0;
    if (condition == 5) current.radius_mm = NAN;
    if (condition == 6) { goal.segments.front().technique = Segment::TECHNIQUE_KNEAD; current.radius_mm = 0.0; }
    EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid) << condition;
  }
  auto goal = current_goal();
  goal.segments.front().current.cycles = 20U;
  for (int index = 1; index < 13; ++index)
  {
    auto segment = goal.segments.front();
    segment.segment_id = "current_" + std::to_string(index);
    goal.segments.push_back(segment);
  }
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
}

TEST(TaskRequestClientValidation, OfflineCurrentDraftNeverChangesStrictExecutionValidation)
{
  auto goal = current_goal();
  goal.execute = goal.parameters_confirmed = false;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  const auto offline = massage_task_client::TaskRequestClient::validate_goal(goal, nullptr, true);
  EXPECT_TRUE(offline.valid) << offline.message();
  EXPECT_FALSE(goal.execute);
  EXPECT_FALSE(goal.parameters_confirmed);
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  goal.environment = Action::Goal::ENVIRONMENT_SIMULATION;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal, nullptr, true).valid);
  goal.environment = Action::Goal::ENVIRONMENT_REAL;
  goal.segments.front().current.force_n = -1.0;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal, nullptr, true).valid);
}

TEST(TaskRequestClientValidation, CurrentPressRequiresExplicitRoundTripMode)
{
  auto goal = current_goal();
  goal.segments.front().current.press_mode = 0U;
  const auto legacy = massage_task_client::TaskRequestClient::validate_goal(goal);
  EXPECT_FALSE(legacy.valid);
  EXPECT_NE(legacy.message().find("press_mode"), std::string::npos);
  goal.segments.front().current.press_mode = 1U;
  EXPECT_TRUE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
  goal.segments.front().current.press_mode = 2U;
  EXPECT_FALSE(massage_task_client::TaskRequestClient::validate_goal(goal).valid);
}
