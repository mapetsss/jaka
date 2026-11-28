#include <limits>
#include <cmath>
#include <string>

#include "gtest/gtest.h"

#include "massage_task/technique_task_ros_conversions.hpp"

namespace
{

massage_task::TechniqueSegment make_segment(
  massage_motion::TechniquePathType technique)
{
  massage_task::TechniqueSegment segment;
  segment.segment_id = "segment_" + std::to_string(static_cast<int>(technique));
  segment.technique = technique;
  segment.work_point.target_id = "target_17";
  segment.work_point.revision = 9U;
  segment.work_point.position.x = 0.75;
  segment.work_point.position.y = -0.02;
  segment.work_point.position.z = 0.106382015840;
  segment.work_point.frame_id = "world";
  segment.work_point.stamp.sec = 12;
  segment.work_point.stamp.nanosec = 34U;
  segment.work_point.validity_seconds = 1.5;
  segment.work_point.source = "conversion_test";
  segment.direction.revision = 10U;
  segment.direction.surface_normal.z = 1.0;
  segment.direction.tangent_direction.y = 1.0;
  segment.direction.profile = "world_z_y";
  segment.repetitions = 3U;
  segment.transition_policy =
    massage_task::TechniqueTransitionPolicy::kRequireRelease;

  if (technique == massage_motion::TechniquePathType::kPush)
  {
    massage_motion::PushPathRequest parameters;
    parameters.direction_x = 0.1;
    parameters.direction_y = 0.9;
    parameters.length = 0.08;
    parameters.speed = 0.005;
    parameters.sample_period = 0.02;
    parameters.maximum_speed = 0.01;
    segment.parameters = parameters;
  }
  else if (technique == massage_motion::TechniquePathType::kPress)
  {
    massage_motion::PressPathRequest parameters;
    parameters.hold_duration = 2.5;
    parameters.stroke = 0.004;
    parameters.cycle_duration = 3.0;
    parameters.cycles = 2U;
    parameters.sample_period = 0.02;
    parameters.maximum_speed = 0.01;
    segment.parameters = parameters;
  }
  else
  {
    massage_motion::KneadPathRequest parameters;
    parameters.initial_direction_x = 0.8;
    parameters.initial_direction_y = 0.2;
    parameters.radius = 0.01;
    parameters.cycle_duration = 4.0;
    parameters.cycles = 2U;
    parameters.sample_period = 0.02;
    parameters.maximum_speed = 0.02;
    segment.parameters = parameters;
  }
  return segment;
}

void expect_equal(
  const massage_task::TechniqueSegment & expected,
  const massage_task::TechniqueSegment & actual)
{
  EXPECT_EQ(actual.segment_id, expected.segment_id);
  EXPECT_EQ(actual.technique, expected.technique);
  EXPECT_EQ(actual.work_point.target_id, expected.work_point.target_id);
  EXPECT_EQ(actual.work_point.revision, expected.work_point.revision);
  EXPECT_DOUBLE_EQ(actual.work_point.position.x, expected.work_point.position.x);
  EXPECT_DOUBLE_EQ(actual.work_point.position.y, expected.work_point.position.y);
  EXPECT_DOUBLE_EQ(actual.work_point.position.z, expected.work_point.position.z);
  EXPECT_EQ(actual.work_point.frame_id, expected.work_point.frame_id);
  EXPECT_EQ(actual.work_point.stamp.sec, expected.work_point.stamp.sec);
  EXPECT_EQ(actual.work_point.stamp.nanosec, expected.work_point.stamp.nanosec);
  EXPECT_DOUBLE_EQ(
    actual.work_point.validity_seconds, expected.work_point.validity_seconds);
  EXPECT_EQ(actual.work_point.source, expected.work_point.source);
  EXPECT_EQ(actual.direction.revision, expected.direction.revision);
  EXPECT_DOUBLE_EQ(
    actual.direction.surface_normal.z, expected.direction.surface_normal.z);
  EXPECT_DOUBLE_EQ(
    actual.direction.tangent_direction.y,
    expected.direction.tangent_direction.y);
  EXPECT_EQ(actual.direction.profile, expected.direction.profile);
  EXPECT_EQ(actual.repetitions, expected.repetitions);
  EXPECT_EQ(actual.push_cycles, expected.push_cycles);
  EXPECT_EQ(actual.transition_policy, expected.transition_policy);

  if (expected.technique == massage_motion::TechniquePathType::kPush)
  {
    const auto & expected_parameters =
      std::get<massage_motion::PushPathRequest>(expected.parameters);
    const auto & actual_parameters =
      std::get<massage_motion::PushPathRequest>(actual.parameters);
    EXPECT_DOUBLE_EQ(actual_parameters.direction_x, expected_parameters.direction_x);
    EXPECT_DOUBLE_EQ(actual_parameters.direction_y, expected_parameters.direction_y);
    EXPECT_DOUBLE_EQ(actual_parameters.length, expected_parameters.length);
    EXPECT_DOUBLE_EQ(actual_parameters.speed, expected_parameters.speed);
  }
  else if (expected.technique == massage_motion::TechniquePathType::kPress)
  {
    const auto & expected_parameters =
      std::get<massage_motion::PressPathRequest>(expected.parameters);
    const auto & actual_parameters =
      std::get<massage_motion::PressPathRequest>(actual.parameters);
    EXPECT_DOUBLE_EQ(actual_parameters.hold_duration, expected_parameters.hold_duration);
    EXPECT_DOUBLE_EQ(actual_parameters.stroke, expected_parameters.stroke);
    EXPECT_DOUBLE_EQ(
      actual_parameters.cycle_duration, expected_parameters.cycle_duration);
    EXPECT_EQ(actual_parameters.cycles, expected_parameters.cycles);
  }
  else
  {
    const auto & expected_parameters =
      std::get<massage_motion::KneadPathRequest>(expected.parameters);
    const auto & actual_parameters =
      std::get<massage_motion::KneadPathRequest>(actual.parameters);
    EXPECT_DOUBLE_EQ(
      actual_parameters.initial_direction_x,
      expected_parameters.initial_direction_x);
    EXPECT_DOUBLE_EQ(actual_parameters.radius, expected_parameters.radius);
    EXPECT_EQ(actual_parameters.cycles, expected_parameters.cycles);
    EXPECT_EQ(actual_parameters.profile_version, expected_parameters.profile_version);
    EXPECT_DOUBLE_EQ(actual_parameters.action_duration_s, expected_parameters.action_duration_s);
  }
}

}  // 匿名命名空间

TEST(TechniqueTaskRosConversionsTest, RoundTripsAllTechniqueSegments)
{
  for (const auto technique : {
      massage_motion::TechniquePathType::kPush,
      massage_motion::TechniquePathType::kPress,
      massage_motion::TechniquePathType::kKnead})
  {
    const auto original = make_segment(technique);
    const auto message = massage_task::to_ros(original);
    massage_task::TechniqueSegment converted;
    std::string error;
    ASSERT_TRUE(massage_task::from_ros(message, &converted, &error)) << error;
    expect_equal(original, converted);
  }
}

TEST(TechniqueTaskRosConversionsTest, RoundTripsWholeActionKneadProfileWithoutChangingUnits)
{
  auto original = make_segment(massage_motion::TechniquePathType::kKnead);
  auto & parameters = std::get<massage_motion::KneadPathRequest>(original.parameters);
  parameters.radius = 0.0125;
  parameters.cycle_duration = 0.0;
  parameters.peak_speed_m_s = 0.04;
  parameters.ramp_duration_s = 0.2;
  parameters.cycles = 3U;
  parameters.profile_version = 2U;
  parameters.action_duration_s = 6.090486225480862;
  const auto message = massage_task::to_ros(original);
  EXPECT_DOUBLE_EQ(message.knead_peak_speed_m_s, 0.04);
  EXPECT_DOUBLE_EQ(message.knead_ramp_duration_s, 0.2);
  EXPECT_EQ(message.knead_profile_version, 2U);
  EXPECT_DOUBLE_EQ(message.knead_action_duration_s, 6.090486225480862);
  EXPECT_EQ(message.knead_cycles, 3U);
  massage_task::TechniqueSegment converted;
  std::string error;
  ASSERT_TRUE(massage_task::from_ros(message, &converted, &error)) << error;
  const auto & decoded = std::get<massage_motion::KneadPathRequest>(converted.parameters);
  EXPECT_DOUBLE_EQ(decoded.radius, 0.0125);
  EXPECT_DOUBLE_EQ(decoded.cycle_duration, 0.0);
  EXPECT_DOUBLE_EQ(decoded.peak_speed_m_s, 0.04);
  EXPECT_DOUBLE_EQ(decoded.ramp_duration_s, 0.2);
  EXPECT_EQ(decoded.profile_version, 2U);
  EXPECT_DOUBLE_EQ(decoded.action_duration_s, 6.090486225480862);
  EXPECT_EQ(decoded.cycles, 3U);
}

TEST(TechniqueTaskRosConversionsTest, ConvertsGoalAndRejectsUnknownEnums)
{
  massage_msgs::action::ExecuteTechniqueTask::Goal goal;
  goal.task_id = "conversion_task";
  goal.revision = 4U;
  goal.environment =
    massage_msgs::action::ExecuteTechniqueTask::Goal::ENVIRONMENT_SIMULATION;
  goal.execution_mode =
    massage_msgs::action::ExecuteTechniqueTask::Goal::EXECUTION_PLAN_ONLY;
  goal.segments.push_back(
    massage_task::to_ros(make_segment(massage_motion::TechniquePathType::kPush)));

  massage_task::TechniqueTaskRequest converted;
  std::string error;
  ASSERT_TRUE(massage_task::from_ros(goal, &converted, &error)) << error;
  ASSERT_EQ(converted.segments.size(), 1U);
  EXPECT_EQ(converted.task_id, goal.task_id);
  EXPECT_EQ(converted.revision, goal.revision);

  goal.environment = 99U;
  EXPECT_FALSE(massage_task::from_ros(goal, &converted, &error));
  EXPECT_NE(error.find("未知执行环境"), std::string::npos);

  auto segment_message = goal.segments.front();
  segment_message.technique = 99U;
  EXPECT_FALSE(massage_task::from_ros(segment_message, &converted.segments.front(), &error));
  EXPECT_NE(error.find("未知手法"), std::string::npos);
}

TEST(TechniqueTaskRosConversionsTest, MapsFeedbackAndResultFields)
{
  massage_task::TechniqueTaskFeedback feedback;
  feedback.phase = massage_task::TechniqueTaskPhase::kRunning;
  feedback.task_id = "task";
  feedback.task_revision = 3U;
  feedback.current_segment_index = 2U;
  feedback.current_segment_id = "push";
  feedback.current_repetition = 1U;
  feedback.completed_segments = 1U;
  feedback.stop_confirmed = true;
  feedback.recovery_confirmed = true;
  feedback.message = "running";
  const auto feedback_message = massage_task::to_ros(feedback);
  EXPECT_EQ(feedback_message.task_revision, 3U);
  EXPECT_EQ(feedback_message.current_segment_id, "push");
  EXPECT_TRUE(feedback_message.stop_confirmed);

  massage_task::TechniqueTaskResult result;
  result.success = true;
  result.final_phase = massage_task::TechniqueTaskPhase::kCompleted;
  result.task_id = "task";
  result.task_revision = 3U;
  result.completed_segments = 3U;
  result.completed_repetitions = 5U;
  result.completed_cycles = 7U;
  result.planned_cycles = 4U;
  result.recovery_confirmed = true;
  result.message = "done";
  const auto result_message = massage_task::to_ros(result);
  EXPECT_TRUE(result_message.success);
  EXPECT_EQ(result_message.completed_repetitions, 5U);
  EXPECT_EQ(result_message.completed_cycles, 7U);
  EXPECT_EQ(result_message.planned_cycles, 4U);
  EXPECT_TRUE(result_message.recovery_confirmed);
}

TEST(PressHoldConversionsTest, RejectsInvalidAndNonPressFields)
{
  auto message = massage_task::to_ros(make_segment(massage_motion::TechniquePathType::kPress));
  massage_task::TechniqueSegment decoded; std::string error;
  for (double hold : {-1.0, 5.1, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    message.press_hold_duration = hold;
    EXPECT_FALSE(massage_task::from_ros(message, &decoded, &error));
  }
  message.press_hold_duration = 1; message.technique = message.TECHNIQUE_PUSH;
  EXPECT_FALSE(massage_task::from_ros(message, &decoded, &error));
}

TEST(TechniqueTaskRosConversionsTest, CurrentRejectsLegacyFieldsBeforeOtherTechniqueFieldsAreDropped)
{
  massage_msgs::msg::TechniqueSegment message;
  message.segment_id = "current";
  message.technique = message.TECHNIQUE_PRESS;
  message.current.enabled = true;
  message.current.press_mode = 1U;
  message.current.cycles = 1U;
  message.current.force_n = 0.0;
  message.current.duration_s = 5.0;
  message.current.speed_mm_s = 10.0;
  message.repetitions = 1U;
  message.transition_policy = message.TRANSITION_REQUIRE_RELEASE;
  massage_task::TechniqueSegment converted;
  std::string error;
  ASSERT_TRUE(massage_task::from_ros(message, &converted, &error)) << error; // default push_cycles=1 neutral
  message.push_cycles = 0U;
  ASSERT_TRUE(massage_task::from_ros(message, &converted, &error)) << error;
  for (int condition = 0; condition < 6; ++condition)
  {
    auto invalid = message;
    if (condition == 0) invalid.push_length = 0.01;
    if (condition == 1) invalid.knead_radius = 0.01;
    if (condition == 2) invalid.press_hold_duration = 1.0;
    if (condition == 3) invalid.press_force.profile_id = "old_profile";
    if (condition == 4) invalid.push_cycles = 2U;
    if (condition == 5) invalid.knead_peak_speed_m_s = NAN;
    EXPECT_FALSE(massage_task::from_ros(invalid, &converted, &error)) << condition;
    EXPECT_NE(error.find("current"), std::string::npos) << error;
  }
}
