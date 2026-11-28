#include <cmath>
#include <variant>

#include "gtest/gtest.h"

#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_task/technique_task_validator.hpp"

namespace
{

massage_task::WorkPoint work_point(const std::string & id)
{
  massage_task::WorkPoint point;
  point.target_id = id;
  point.position.x = 0.75;
  point.position.y = -0.02;
  point.position.z = 0.106382015840;
  point.frame_id = "world";
  point.source = "test";
  return point;
}

massage_task::DirectionConfig direction()
{
  massage_task::DirectionConfig value;
  value.profile = "world_z_y";
  value.surface_normal.z = 1.0;
  value.tangent_direction.y = 1.0;
  return value;
}

massage_task::TechniqueSegment push_segment(const std::string & id)
{
  massage_task::TechniqueSegment segment;
  segment.segment_id = id;
  segment.technique = massage_motion::TechniquePathType::kPush;
  segment.work_point = work_point(id + "_target");
  segment.direction = direction();
  massage_motion::PushPathRequest parameters;
  parameters.direction_y = 1.0;
  parameters.length = 0.08;
  parameters.speed = 0.005;
  parameters.sample_period = 0.02;
  parameters.maximum_speed = 0.01;
  segment.parameters = parameters;
  return segment;
}

massage_task::TechniqueSegment press_segment(const std::string & id)
{
  auto segment = push_segment(id);
  segment.technique = massage_motion::TechniquePathType::kPress;
  massage_motion::PressPathRequest parameters;
  parameters.stroke = 0.004;
  parameters.cycle_duration = 3.0;
  parameters.cycles = 3U;
  parameters.sample_period = 0.02;
  parameters.maximum_speed = 0.01;
  segment.parameters = parameters;
  return segment;
}

massage_task::TechniqueSegment knead_segment(const std::string & id)
{
  auto segment = push_segment(id);
  segment.technique = massage_motion::TechniquePathType::kKnead;
  massage_motion::KneadPathRequest parameters;
  parameters.initial_direction_x = 1.0;
  parameters.radius = 0.01;
  parameters.cycle_duration = 8.0;
  parameters.cycles = 2U;
  parameters.sample_period = 0.02;
  parameters.maximum_speed = 0.01;
  segment.parameters = parameters;
  return segment;
}

massage_task::TechniqueTaskRequest valid_task()
{
  massage_task::TechniqueTaskRequest task;
  task.task_id = "contract_test";
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kPlanOnly;
  task.execute = false;
  task.segments = {
    push_segment("push"), press_segment("press"), knead_segment("knead")};
  return task;
}

}  // 匿名命名空间

TEST(TechniqueTaskContractTest, AcceptsAllThreeTechniquesInOneTask)
{
  const auto result = massage_task::validate_technique_task(valid_task());
  EXPECT_TRUE(result.valid) << result.message();
  EXPECT_TRUE(result.issues.empty());
}

TEST(TechniqueTaskContractTest, RejectsUnboundedOrMultipliedCycles)
{
  auto task = valid_task();
  task.segments[0].push_cycles = 21U;
  EXPECT_FALSE(massage_task::validate_technique_task(task).valid);
  task.segments[0].push_cycles = 3U;
  task.segments[0].repetitions = 2U;
  EXPECT_NE(massage_task::validate_technique_task(task).message().find(
    "段重复次数为 1"), std::string::npos);
  task.segments[0].repetitions = 1U;
  EXPECT_TRUE(massage_task::validate_technique_task(task).valid);
}

TEST(TechniqueTaskContractTest, EnforcesAirTechniqueSpeedLimits)
{
  auto task = valid_task();
  std::get<massage_motion::PushPathRequest>(task.segments[0].parameters).maximum_speed = 0.5;
  std::get<massage_motion::PressPathRequest>(task.segments[1].parameters).maximum_speed = 0.05;
  std::get<massage_motion::KneadPathRequest>(task.segments[2].parameters).maximum_speed = 0.5;
  EXPECT_TRUE(massage_task::validate_technique_task(task).valid);

  for (std::size_t index = 0U; index < task.segments.size(); ++index)
  {
    auto above_limit = task;
    if (index == 0U)
      std::get<massage_motion::PushPathRequest>(
        above_limit.segments[index].parameters).maximum_speed = 0.5001;
    else if (index == 1U)
      std::get<massage_motion::PressPathRequest>(
        above_limit.segments[index].parameters).maximum_speed = 0.0501;
    else
      std::get<massage_motion::KneadPathRequest>(
        above_limit.segments[index].parameters).maximum_speed = 0.5001;
    EXPECT_FALSE(massage_task::validate_technique_task(above_limit).valid);
  }
}

TEST(TechniqueTaskContractTest, WholeActionKneadRejectsStaleAndAmbiguousTimingAtServer)
{
  auto task = valid_task();
  auto & knead = std::get<massage_motion::KneadPathRequest>(task.segments.back().parameters);
  knead.radius = 0.0125;
  knead.peak_speed_m_s = 0.05;
  knead.ramp_duration_s = 0.2;
  knead.cycles = 3U;
  knead.maximum_speed = 0.5;
  knead.profile_version = 2U;
  knead.cycle_duration = 0;
  knead.action_duration_s = 4.91238898038469;
  EXPECT_TRUE(massage_task::validate_technique_task(task).valid);
  knead.action_duration_s = 5.31238898038469;  // Old independently ramped circles.
  EXPECT_FALSE(massage_task::validate_technique_task(task).valid);
  knead.action_duration_s = 4.91238898038469;
  knead.cycle_duration = 1.7707963267948966;
  EXPECT_FALSE(massage_task::validate_technique_task(task).valid);
  knead.cycle_duration = 0;
  for (const auto version : {0U, 1U, 255U}) {
    knead.profile_version = version;
    EXPECT_FALSE(massage_task::validate_technique_task(task).valid);
  }
  // Genuine v0 payloads keep the old uniform per-circle period contract.
  knead.profile_version = 0U;
  knead.peak_speed_m_s = 0;
  knead.ramp_duration_s = 0;
  knead.action_duration_s = 0;
  knead.cycle_duration = 2;
  EXPECT_TRUE(massage_task::validate_technique_task(task).valid);
}

TEST(TechniqueTaskContractTest, RejectsNonWorldWorkPoint)
{
  auto task = valid_task();
  task.segments.front().work_point.frame_id = "base_link";

  const auto result = massage_task::validate_technique_task(task);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("world"), std::string::npos);
}

TEST(TechniqueTaskContractTest, RejectsUnsupportedDirectionProfile)
{
  auto task = valid_task();
  task.segments.front().direction.profile = "surface_frame";

  const auto result = massage_task::validate_technique_task(task);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("world +Z"), std::string::npos);
}

TEST(TechniqueTaskContractTest, RejectsDuplicateSegmentIds)
{
  auto task = valid_task();
  task.segments[1].segment_id = task.segments[0].segment_id;

  const auto result = massage_task::validate_technique_task(task);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("重复"), std::string::npos);
}

TEST(TechniqueTaskContractTest, RejectsRealExecutionWithoutConfirmation)
{
  auto task = valid_task();
  task.environment = massage_task::TechniqueTaskEnvironment::kReal;
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  task.execute = true;
  task.parameters_confirmed = false;

  const auto result = massage_task::validate_technique_task(task);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message().find("parameters_confirmed"), std::string::npos);
}

TEST(TechniqueTaskContractTest, MapsWorkPointAccordingToTechnique)
{
  massage_task::TechniqueTaskRequest task = valid_task();
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  task.execute = true;
  task.segments[0].push_cycles = 3U;
  massage_task::TechniqueTaskDispatcherConfig config;
  config.base_request.execution_timing.margin = 2.0;

  const auto push = massage_task::TechniqueTaskDispatcher::make_request(
    task, task.segments[0], config);
  EXPECT_EQ(push.technique, massage_motion::TechniquePathType::kPush);
  EXPECT_EQ(push.contact_pose.header.frame_id, "world");
  EXPECT_TRUE(push.direct_joint_transfer);
  EXPECT_EQ(push.push_repetitions, 3U);
  EXPECT_DOUBLE_EQ(push.contact_pose.pose.position.x, 0.75);
  EXPECT_DOUBLE_EQ(push.push.start_pose.pose.position.y, -0.02);

  const auto press = massage_task::TechniqueTaskDispatcher::make_request(
    task, task.segments[1], config);
  EXPECT_EQ(press.technique, massage_motion::TechniquePathType::kPress);
  EXPECT_TRUE(press.direct_joint_transfer);
  EXPECT_DOUBLE_EQ(press.press.contact_pose.pose.position.z, 0.106382015840);
  EXPECT_DOUBLE_EQ(press.press.surface_normal_z, 1.0);

  const auto knead = massage_task::TechniqueTaskDispatcher::make_request(
    task, task.segments[2], config);
  EXPECT_EQ(knead.technique, massage_motion::TechniquePathType::kKnead);
  EXPECT_TRUE(knead.direct_joint_transfer);
  EXPECT_DOUBLE_EQ(knead.knead.center_pose.pose.position.x, 0.75);
  EXPECT_DOUBLE_EQ(knead.knead.center_pose.pose.position.y, -0.02);
}

TEST(TechniqueTaskContractTest, CollectsIndependentFieldErrorsWithSegmentIdentity)
{
  auto task = valid_task();
  auto & parameters = std::get<massage_motion::PushPathRequest>(task.segments.front().parameters);
  parameters.length = -1;
  parameters.speed = -1;
  const auto result = massage_task::validate_technique_task(task);
  EXPECT_FALSE(result.valid);
  EXPECT_GE(result.issues.size(), 2U);
  EXPECT_NE(result.message().find("push.length"), std::string::npos);
  EXPECT_NE(result.message().find("push.speed"), std::string::npos);
  EXPECT_NE(result.message().find("segment=push"), std::string::npos);
}

TEST(TechniqueTaskContractTest, RejectsExpiredFutureAndInvalidTimedWorkPoints)
{
  rclcpp::Clock clock(RCL_SYSTEM_TIME);
  auto task = valid_task();
  auto &point = task.segments.front().work_point;
  point.validity_seconds = 1.0;
  point.stamp = (clock.now() - rclcpp::Duration::from_seconds(2.0));
  EXPECT_FALSE(massage_task::validate_technique_task(task, &clock).valid);
  point.stamp = clock.now() + rclcpp::Duration::from_seconds(2.0);
  EXPECT_FALSE(massage_task::validate_technique_task(task, &clock).valid);
  point.stamp = clock.now();
  EXPECT_TRUE(massage_task::validate_technique_task(task, &clock).valid);
  point.validity_seconds = -1.0;
  EXPECT_FALSE(massage_task::validate_technique_task(task, &clock).valid);
  point.validity_seconds = 0.0; point.stamp = {};
  EXPECT_TRUE(massage_task::validate_technique_task(task, &clock).valid);
}

TEST(TechniqueTaskContractTest, CurrentDefaultForceSentinelIsAcceptedOnlyAtRequestBoundary)
{
  auto task = valid_task();
  task.revision = 1U;
  task.environment = massage_task::TechniqueTaskEnvironment::kReal;
  task.execution_mode = massage_task::TechniqueTaskExecutionMode::kCompliantContact;
  task.execute = task.parameters_confirmed = true;
  task.segments.resize(1U);
  auto &segment = task.segments.front();
  segment.current.enabled = true;
  segment.current.press_mode = segment.technique == massage_motion::TechniquePathType::kPress ? 1U : 0U;
  segment.current.cycles = 1U;
  segment.current.force_n = 0.0;
  segment.current.duration_s = 5.0;
  segment.current.speed_mm_s = 10.0;
  segment.transition_policy = massage_task::TechniqueTransitionPolicy::kRequireRelease;
  const auto request = massage_task::current_request(task.task_id, task.revision,
      segment.technique, segment.current);
  EXPECT_FALSE(massage_task::validate_current_request(request).empty());
  EXPECT_TRUE(massage_task::validate_current_request(request, true).empty());
  const auto validation = massage_task::validate_technique_task(task);
  EXPECT_TRUE(validation.valid) << validation.message();
  segment.current.force_n = -1.0;
  EXPECT_FALSE(massage_task::validate_technique_task(task).valid);
}
