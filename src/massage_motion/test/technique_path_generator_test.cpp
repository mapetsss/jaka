#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "gtest/gtest.h"

#include "massage_motion/technique_path_generator.hpp"

namespace
{

massage_motion::PushPathRequest valid_request()
{
  massage_motion::PushPathRequest request;
  request.start_pose.header.frame_id = "world";
  request.start_pose.header.stamp.sec = 123;
  request.start_pose.header.stamp.nanosec = 456U;
  request.start_pose.pose.position.x = 0.4;
  request.start_pose.pose.position.y = -0.2;
  request.start_pose.pose.position.z = 0.3;
  request.start_pose.pose.orientation.x = 0.0;
  request.start_pose.pose.orientation.y = 0.0;
  request.start_pose.pose.orientation.z = std::sqrt(0.5);
  request.start_pose.pose.orientation.w = std::sqrt(0.5);
  request.direction_x = 3.0;
  request.direction_y = 4.0;
  request.length = 0.1;
  request.speed = 0.02;
  request.sample_period = 0.2;
  request.maximum_speed = 0.03;
  return request;
}

TEST(TechniquePathGeneratorTest, GeneratesBoundedWorldXyPush)
{
  const auto request = valid_request();
  const auto result =
    massage_motion::TechniquePathGenerator::generate_push(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.error, massage_motion::TechniquePathError::kNone);
  EXPECT_EQ(result.path.type, massage_motion::TechniquePathType::kPush);
  EXPECT_EQ(result.path.reference_frame, "world");
  EXPECT_EQ(result.path.reference_stamp, request.start_pose.header.stamp);
  EXPECT_DOUBLE_EQ(result.path.duration, 5.0);
  EXPECT_DOUBLE_EQ(result.path.nominal_speed, request.speed);
  ASSERT_EQ(result.path.points.size(), 26U);

  const auto & first = result.path.points.front();
  const auto & last = result.path.points.back();
  EXPECT_DOUBLE_EQ(first.time_from_start, 0.0);
  EXPECT_NEAR(last.time_from_start, 5.0, 1.0e-12);
  EXPECT_NEAR(last.pose.position.x, 0.46, 1.0e-12);
  EXPECT_NEAR(last.pose.position.y, -0.12, 1.0e-12);
  EXPECT_DOUBLE_EQ(last.pose.position.z, request.start_pose.pose.position.z);

  for (std::size_t index = 0; index < result.path.points.size(); ++index)
  {
    const auto & point = result.path.points[index];
    EXPECT_DOUBLE_EQ(point.pose.position.z, request.start_pose.pose.position.z);
    EXPECT_EQ(point.pose.orientation, request.start_pose.pose.orientation);
    if (index == 0U)
    {
      continue;
    }

    const auto & previous = result.path.points[index - 1U];
    const double dx = point.pose.position.x - previous.pose.position.x;
    const double dy = point.pose.position.y - previous.pose.position.y;
    const double dt = point.time_from_start - previous.time_from_start;
    ASSERT_GT(dt, 0.0);
    EXPECT_LE(dt, request.sample_period + 1.0e-12);
    EXPECT_NEAR(std::hypot(dx, dy) / dt, request.speed, 1.0e-12);
    EXPECT_LE(std::hypot(dx, dy) / dt, request.maximum_speed);
  }
}

TEST(TechniquePathGeneratorTest, IncludesExactEndpointForNonIntegralPeriod)
{
  auto request = valid_request();
  request.length = 0.095;
  request.sample_period = 0.3;

  const auto result =
    massage_motion::TechniquePathGenerator::generate_push(request);

  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(result.path.points.size(), 17U);
  const auto & last = result.path.points.back();
  EXPECT_NEAR(last.time_from_start, 4.75, 1.0e-12);
  EXPECT_NEAR(last.pose.position.x, 0.457, 1.0e-12);
  EXPECT_NEAR(last.pose.position.y, -0.124, 1.0e-12);
}

TEST(TechniquePathGeneratorTest, SupportsNegativeDirections)
{
  auto request = valid_request();
  request.direction_x = -1.0;
  request.direction_y = 0.0;

  const auto result =
    massage_motion::TechniquePathGenerator::generate_push(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_NEAR(result.path.points.back().pose.position.x, 0.3, 1.0e-12);
  EXPECT_DOUBLE_EQ(
    result.path.points.back().pose.position.y,
    request.start_pose.pose.position.y);
}

TEST(TechniquePathGeneratorTest, RejectsInvalidFramePoseAndDirection)
{
  auto request = valid_request();
  request.start_pose.header.frame_id.clear();
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);

  request = valid_request();
  request.start_pose.pose.position.z =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);

  request = valid_request();
  request.start_pose.pose.orientation.w = 0.5;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);

  request = valid_request();
  request.direction_x = 0.0;
  request.direction_y = 0.0;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);
}

TEST(TechniquePathGeneratorTest, RejectsInvalidTimingAndSpeedLimit)
{
  auto request = valid_request();
  request.length = 0.0;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);

  request = valid_request();
  request.speed = request.maximum_speed + 0.001;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);

  request = valid_request();
  request.sample_period = -0.1;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);
}

TEST(TechniquePathGeneratorTest, RejectsExcessivePointCount)
{
  auto request = valid_request();
  request.length = 100.0;
  request.speed = 0.001;
  request.maximum_speed = 0.001;
  request.sample_period = 0.001;

  const auto result =
    massage_motion::TechniquePathGenerator::generate_push(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_motion::TechniquePathError::kPathTooLarge);
  EXPECT_TRUE(result.path.points.empty());
}

TEST(TechniquePathGeneratorTest, ProvidesStableDiagnosticNames)
{
  EXPECT_EQ(
    massage_motion::to_string(massage_motion::TechniquePathType::kPush),
    "push");
  EXPECT_EQ(
    massage_motion::to_string(massage_motion::TechniquePathError::kPathTooLarge),
    "path_too_large");
  EXPECT_EQ(
    massage_motion::to_string(massage_motion::TechniquePathType::kPress),
    "press");
  EXPECT_EQ(
    massage_motion::to_string(massage_motion::TechniquePathType::kKnead),
    "knead");
}

TEST(TechniquePathGeneratorTest, GeneratesPressIntoSurfaceWithoutLiftingOff)
{
  massage_motion::PressPathRequest request;
  request.contact_pose = valid_request().start_pose;
  request.surface_normal_z = 2.0;
  request.stroke = 0.004;
  request.cycle_duration = 2.0;
  request.cycles = 3U;
  request.sample_period = 0.1;
  request.maximum_speed = 0.01;

  const auto result = massage_motion::TechniquePathGenerator::generate_press(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.path.type, massage_motion::TechniquePathType::kPress);
  EXPECT_NEAR(result.path.duration, 6.0, 1.0e-12);
  EXPECT_NEAR(result.path.points.front().pose.position.z, 0.3, 1.0e-12);
  EXPECT_NEAR(result.path.points.back().pose.position.z, 0.3, 1.0e-12);
  double minimum_z = std::numeric_limits<double>::infinity();
  for (const auto & point : result.path.points)
  {
    minimum_z = std::min(minimum_z, point.pose.position.z);
    EXPECT_LE(point.pose.position.z, 0.3 + 1.0e-12);
    EXPECT_EQ(point.pose.orientation, request.contact_pose.pose.orientation);
  }
  EXPECT_NEAR(minimum_z, 0.296, 1.0e-12);
}

TEST(TechniquePathGeneratorTest, RejectsPressSpeedAboveLimit)
{
  massage_motion::PressPathRequest request;
  request.contact_pose = valid_request().start_pose;
  request.stroke = 0.01;
  request.cycle_duration = 1.0;
  request.cycles = 1U;
  request.sample_period = 0.1;
  request.maximum_speed = 0.02;
  const auto result =
    massage_motion::TechniquePathGenerator::generate_press(request);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("nominal_speed="), std::string::npos);
  EXPECT_NE(result.message.find("maximum_speed="), std::string::npos);
}

TEST(TechniquePathGeneratorTest, GeneratesClosedWorldXyKnead)
{
  massage_motion::KneadPathRequest request;
  request.center_pose = valid_request().start_pose;
  request.initial_direction_x = 3.0;
  request.initial_direction_y = 4.0;
  request.radius = 0.01;
  request.cycle_duration = 4.0;
  request.cycles = 3U;
  request.sample_period = 0.1;
  request.maximum_speed = 0.02;

  const auto result = massage_motion::TechniquePathGenerator::generate_knead(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.path.type, massage_motion::TechniquePathType::kKnead);
  ASSERT_EQ(result.path.points.size(), 121U);
  const auto & first = result.path.points.front().pose;
  const auto & last = result.path.points.back().pose;
  EXPECT_NEAR(first.position.x, 0.406, 1.0e-12);
  EXPECT_NEAR(first.position.y, -0.192, 1.0e-12);
  EXPECT_NEAR(last.position.x, first.position.x, 1.0e-12);
  EXPECT_NEAR(last.position.y, first.position.y, 1.0e-12);
  for (const auto & point : result.path.points)
  {
    EXPECT_NEAR(point.pose.position.z, request.center_pose.pose.position.z, 1.0e-12);
    EXPECT_NEAR(
      std::hypot(
        point.pose.position.x - request.center_pose.pose.position.x,
        point.pose.position.y - request.center_pose.pose.position.y),
      request.radius, 1.0e-12);
  }
}

TEST(TechniquePathGeneratorTest, RejectsInvalidKneadGeometry)
{
  massage_motion::KneadPathRequest request;
  request.center_pose = valid_request().start_pose;
  request.radius = 0.01;
  request.cycle_duration = 2.0;
  request.cycles = 1U;
  request.sample_period = 0.1;
  request.maximum_speed = 0.1;
  request.initial_direction_x = 0.0;
  request.initial_direction_y = 0.0;
  EXPECT_FALSE(
    massage_motion::TechniquePathGenerator::generate_knead(request).success);
}

TEST(TechniquePathGeneratorTest, ReportsKneadSamplingValuesOnSpeedFailure)
{
  massage_motion::KneadPathRequest request;
  request.center_pose = valid_request().start_pose;
  request.radius = 0.01;
  request.cycle_duration = 1.0;
  request.cycles = 3U;
  request.sample_period = 0.02;
  request.maximum_speed = 0.01;

  const auto result =
    massage_motion::TechniquePathGenerator::generate_knead(request);

  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("duration="), std::string::npos);
  EXPECT_NE(result.message.find("sample_period="), std::string::npos);
  EXPECT_NE(result.message.find("nominal_speed="), std::string::npos);
  EXPECT_NE(result.message.find("maximum_speed="), std::string::npos);
}


TEST(TechniquePathGeneratorTest, RejectsGeneratedOverflowAndNonUnitQuaternion)
{
  auto request = valid_request();
  request.direction_x = 1.0; request.direction_y = 0.0;
  request.start_pose.pose.position.x = 1e308;
  request.length = 1e308; request.speed = 1e308; request.maximum_speed = 1e308;
  request.sample_period = 1.0;
  auto result = massage_motion::TechniquePathGenerator::generate_push(request);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("overflow"), std::string::npos);
  request = valid_request(); request.start_pose.pose.orientation.w *= 1.0001;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_push(request).success);
}

}  // namespace

TEST(TechniquePathGeneratorTest, NonIntegralPeriodsPreserveEveryCycleAndExtremum)
{
  massage_motion::PressPathRequest press;
  press.contact_pose.header.frame_id = "world";
  press.contact_pose.pose.orientation.w = 1.0;
  press.stroke = 0.004;
  press.cycle_duration = std::acos(-1.0) * 4.0 / 4.2;
  press.cycles = 3;
  press.sample_period = 0.02;
  press.maximum_speed = 0.05;
  auto result = massage_motion::TechniquePathGenerator::generate_press(press);
  ASSERT_TRUE(result.success) << result.message;
  auto span = (result.path.points.size() - 1) / press.cycles;
  for (std::size_t cycle = 0; cycle < press.cycles; ++cycle) {
    EXPECT_NEAR(result.path.points[(cycle + 1) * span].pose.position.z, 0.0, 1e-12);
    EXPECT_NEAR(result.path.points[cycle * span + span / 2].pose.position.z, -0.004, 1e-12);
    EXPECT_NEAR(result.path.points[(cycle + 1) * span].time_from_start,
      (cycle + 1) * press.cycle_duration, 1e-12);
  }
  massage_motion::KneadPathRequest knead;
  knead.center_pose = press.contact_pose;
  knead.radius = 0.020;
  knead.cycle_duration = 2.0 * std::acos(-1.0) * 20.0 / 15.7;
  knead.cycles = 2;
  knead.sample_period = 0.02;
  knead.maximum_speed = 0.05;
  result = massage_motion::TechniquePathGenerator::generate_knead(knead);
  ASSERT_TRUE(result.success) << result.message;
  span = (result.path.points.size() - 1) / knead.cycles;
  for (std::size_t cycle = 0; cycle < knead.cycles; ++cycle) {
    const auto & end = result.path.points[(cycle + 1) * span].pose.position;
    EXPECT_NEAR(end.x, 0.020, 1e-12);
    EXPECT_NEAR(end.y, 0.0, 1e-12);
    const auto & quarter = result.path.points[cycle * span + span / 4].pose.position;
    EXPECT_NEAR(quarter.x, 0.0, 1e-12);
    EXPECT_NEAR(quarter.y, 0.020, 1e-12);
  }
}

TEST(PressHoldPathTest, EveryCycleHasIndependentHoldAndUnchangedNominalSpeed)
{
  massage_motion::PressPathRequest request;
  request.contact_pose.header.frame_id = "world";
  request.contact_pose.pose.orientation.w = 1.0;
  request.stroke = .004; request.cycle_duration = 2.0;
  request.cycles = 20; request.sample_period = .1; request.maximum_speed = .05;
  const auto zero = massage_motion::TechniquePathGenerator::generate_press(request);
  ASSERT_TRUE(zero.success); EXPECT_TRUE(zero.path.holds.empty());
  for (double hold : {0.0, 2.0, 2.5, 5.0}) {
    request.hold_duration = hold;
    const auto result = massage_motion::TechniquePathGenerator::generate_press(request);
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_DOUBLE_EQ(result.path.duration, 20 * (2.0 + hold));
    EXPECT_DOUBLE_EQ(result.path.nominal_speed, zero.path.nominal_speed);
    EXPECT_EQ(result.path.holds.size(), hold > 0.0 ? 20U : 0U);
    EXPECT_EQ(result.path.points.size(), zero.path.points.size() + result.path.holds.size());
    for (const auto & h : result.path.holds) {
      const auto & a = result.path.points[h.point_index];
      const auto & b = result.path.points[h.point_index + 1U];
      EXPECT_EQ(a.pose, b.pose); EXPECT_NEAR(a.pose.position.z, -.004, 1e-12);
      EXPECT_NEAR(b.time_from_start - a.time_from_start, hold, 1e-12);
    }
    for (size_t i = 1; i < result.path.points.size(); ++i)
      EXPECT_GT(result.path.points[i].time_from_start, result.path.points[i-1].time_from_start);
    EXPECT_NEAR(result.path.points.back().pose.position.z, 0.0, 1e-12);
  }
  for (double invalid : {-1.0, 5.001, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    request.hold_duration = invalid;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_press(request).success);
  }
}

TEST(KneadProfileTest, IndependentIntegralClosureAndTimeLinearSpeed)
{
  struct Expected
  {
    double peak;
    std::size_t cycles;
    double duration;
  };
  // Independent numerical values: T is N*C/V + ramp, never N times a single-circle T.
  const std::array<Expected, 4> cases{{
    {0.050, 3U, 4.912388980384690}, {0.040, 3U, 6.090486225480862},
    {0.050, 1U, 1.770796326794897}, {0.040, 1U, 2.163495408493621}}};
  constexpr double circumference = 0.07853981633974483;
  constexpr double radius = 0.0125;
  constexpr double ramp = 0.2;
  for (const auto & expected : cases)
  {
    massage_motion::KneadPathRequest request;
    request.center_pose.header.frame_id = "world";
    request.center_pose.pose.orientation.w = 1.0;
    request.radius = radius;
    request.profile_version = massage_msgs::knead::kWholeAction;
    request.peak_speed_m_s = expected.peak;
    request.ramp_duration_s = ramp;
    request.sample_period = 0.02;
    request.maximum_speed = 0.5;
    request.cycles = expected.cycles;
    const auto result = massage_motion::TechniquePathGenerator::generate_knead(request);
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_NEAR(result.path.duration, expected.duration, 1e-12);
    ASSERT_TRUE(result.path.knead_profile.has_value());
    EXPECT_EQ(result.path.knead_profile->cycles, expected.cycles);
    EXPECT_NEAR(result.path.knead_profile->circumference_m, circumference, 1e-12);
    EXPECT_NEAR(result.path.knead_profile->total_distance_m, expected.cycles * circumference, 1e-12);
    EXPECT_DOUBLE_EQ(result.path.points.front().tangential_speed_m_s, 0.0);
    EXPECT_DOUBLE_EQ(result.path.points.back().tangential_speed_m_s, 0.0);
    ASSERT_EQ(result.path.knead_circle_points.size(), expected.cycles);
    double previous_angle = 0.0;
    double previous_time = -1.0;
    for (const auto & point : result.path.points)
    {
      const double time = point.time_from_start;
      EXPECT_GT(point.time_from_start, previous_time);
      if (previous_time >= 0.0)
      {
        EXPECT_GT(std::llround(time * 1e9), std::llround(previous_time * 1e9));
        EXPECT_LE(time - previous_time, request.sample_period + 1e-12);
      }
      EXPECT_NEAR(std::hypot(point.pose.position.x, point.pose.position.y), radius, 1e-12);
      double angle = std::atan2(point.pose.position.y, point.pose.position.x);
      while (angle < previous_angle - 1e-10)
        angle += 2 * std::acos(-1.0);
      EXPECT_GE(angle, previous_angle - 1e-10);
      previous_angle = angle;
      previous_time = time;
      // Numerical midpoint integration of the independently specified linear v(t),
      // splitting at the two ramp transitions instead of resetting at circle boundaries.
      double integral = 0.0;
      const std::array<double, 4> cuts{
        0.0, std::min(time, ramp), std::min(time, expected.duration - ramp), time};
      for (std::size_t part = 1U; part < cuts.size(); ++part)
      {
        const double dt = (cuts[part] - cuts[part - 1U]) / 100.0;
        for (int sample = 0; sample < 100; ++sample)
        {
          const double t = cuts[part - 1U] + (sample + 0.5) * dt;
          const double speed = t < ramp ? expected.peak * t / ramp :
            t < expected.duration - ramp ? expected.peak :
            expected.peak * (expected.duration - t) / ramp;
          integral += speed * dt;
        }
      }
      EXPECT_NEAR(point.pose.position.x, radius * std::cos(integral / radius), 2e-8);
      EXPECT_NEAR(point.pose.position.y, radius * std::sin(integral / radius), 2e-8);
      const double speed = time < ramp ? expected.peak * time / ramp :
        time < expected.duration - ramp ? expected.peak :
        std::max(0.0, expected.peak * (expected.duration - time) / ramp);
      EXPECT_NEAR(point.tangential_speed_m_s, speed, 1e-12);
    }
    EXPECT_NEAR(previous_angle, expected.cycles * 2 * std::acos(-1.0), 1e-10);
    const auto & points = result.path.points;
    for (std::size_t cycle = 0U; cycle < expected.cycles; ++cycle)
    {
      const auto & boundary = result.path.knead_circle_points[cycle];
      EXPECT_NEAR(points[boundary[1]].pose.position.x, 0.0, 1e-12);
      EXPECT_NEAR(points[boundary[1]].pose.position.y, radius, 1e-12);
      EXPECT_NEAR(points[boundary[2]].pose.position.x, -radius, 1e-12);
      EXPECT_NEAR(points[boundary[3]].pose.position.y, -radius, 1e-12);
      if (cycle + 1U < expected.cycles)
      {
        EXPECT_EQ(boundary.back(), result.path.knead_circle_points[cycle + 1U].front());
        EXPECT_NEAR(points[boundary.back()].time_from_start,
          circumference * (cycle + 1U) / expected.peak + 0.1, 1e-12);
        EXPECT_DOUBLE_EQ(points[boundary.back()].tangential_speed_m_s, expected.peak);
      }
    }
    const auto ramp_start = std::find_if(points.begin(), points.end(), [&](const auto & point)
      {return std::abs(point.time_from_start - ramp) < 1e-12;});
    const auto ramp_end = std::find_if(points.begin(), points.end(), [&](const auto & point)
      {return std::abs(point.time_from_start - (expected.duration - ramp)) < 1e-12;});
    ASSERT_NE(ramp_start, points.end());
    ASSERT_NE(ramp_end, points.end());
    EXPECT_NEAR(radius * std::atan2(ramp_start->pose.position.y, ramp_start->pose.position.x),
      expected.peak == 0.05 ? 0.005 : 0.004, 1e-12);
    EXPECT_DOUBLE_EQ(ramp_start->tangential_speed_m_s, expected.peak);
    EXPECT_NEAR(ramp_end->tangential_speed_m_s, expected.peak, 1e-12);
    EXPECT_NEAR(result.path.knead_profile->distance(expected.duration),
      expected.cycles * circumference, 1e-12);
    if (expected.cycles == 3U && expected.peak == 0.05)
    {
      EXPECT_NEAR(points[result.path.knead_circle_points[0].back()].time_from_start,
        1.670796326794897, 1e-12);
      EXPECT_NEAR(points[result.path.knead_circle_points[1].back()].time_from_start,
        3.241592653589793, 1e-12);
    }
  }
}
TEST(KneadProfileTest, RejectsUnreachableNonfiniteCapsAndBudgetWithoutClamping)
{
  massage_motion::KneadPathRequest request;
  request.center_pose.header.frame_id = "world";
  request.center_pose.pose.orientation.w = 1.0;
  request.radius = 0.0125;
  request.peak_speed_m_s = 0.05;
  request.ramp_duration_s = 0.2;
  request.maximum_speed = 0.5;
  request.sample_period = 0.02;
  request.cycles = 3U;
  request.profile_version = massage_msgs::knead::kWholeAction;
  for (double bad : {0.0, -1.0, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    auto invalid = request;
    invalid.radius = bad;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
    invalid = request;
    invalid.peak_speed_m_s = bad;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
    invalid = request;
    invalid.ramp_duration_s = bad;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
    invalid = request;
    invalid.sample_period = bad;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
    invalid = request;
    invalid.maximum_speed = bad;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  }
  auto invalid = request;
  invalid.ramp_duration_s = 3.2;  // Each ramp would cover 80 mm, beyond one 78.54 mm circle.
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  invalid = request;
  invalid.cycles = 1U;
  invalid.ramp_duration_s = 2.0;  // Negative cruise duration in the N=1 case.
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  invalid = request;
  invalid.ramp_duration_s = 0.01;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  invalid = request;
  invalid.maximum_speed = 0.04;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  invalid = request;
  invalid.peak_speed_m_s = 0.6;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  invalid = request;
  invalid.sample_period = 1e-5;
  EXPECT_EQ(massage_motion::TechniquePathGenerator::generate_knead(invalid).error,
    massage_motion::TechniquePathError::kPathTooLarge);
  invalid = request;
  invalid.cycle_duration = 1.0;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  for (std::size_t cycles : std::array<std::size_t, 3>{0U, 21U,
    std::numeric_limits<std::size_t>::max()})
  {
    invalid = request;
    invalid.cycles = cycles;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  }
  invalid = request;
  invalid.sample_period = 0.5e-6;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  auto configured = request;
  configured.action_duration_s = 4.91238898038469;
  EXPECT_TRUE(massage_motion::TechniquePathGenerator::generate_knead(configured).success);
  for (double duration : {-1.0, 1.0, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    invalid = request;
    invalid.action_duration_s = duration;
    EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(invalid).success);
  }
  configured = request;
  configured.ramp_duration_s = 2.0;  // Legal for N=3; overlapping only when N=1.
  EXPECT_TRUE(massage_motion::TechniquePathGenerator::generate_knead(configured).success);
  configured = request;
  configured.cycles = 1U;
  configured.ramp_duration_s = 2 * std::acos(-1.0) * configured.radius / configured.peak_speed_m_s;
  const auto triangular = massage_motion::TechniquePathGenerator::generate_knead(configured);
  ASSERT_TRUE(triangular.success) << triangular.message;
  EXPECT_DOUBLE_EQ(triangular.path.knead_profile->cruise_duration_s, 0.0);
  EXPECT_DOUBLE_EQ(triangular.path.knead_profile->speed(configured.ramp_duration_s),
    configured.peak_speed_m_s);
}

TEST(KneadProfileTest, RejectsRetiredOrAmbiguousProfileAndPreservesUniformPeriod)
{
  massage_motion::KneadPathRequest request;
  request.center_pose.header.frame_id = "world";
  request.center_pose.pose.orientation.w = 1.0;
  request.radius = 0.0125;
  request.cycles = 3U;
  request.sample_period = 0.02;
  request.maximum_speed = 0.5;
  request.cycle_duration = 2.0;
  const auto uniform = massage_motion::TechniquePathGenerator::generate_knead(request);
  ASSERT_TRUE(uniform.success) << uniform.message;
  EXPECT_DOUBLE_EQ(uniform.path.duration, 6.0);
  EXPECT_FALSE(uniform.path.knead_profile.has_value());

  request.peak_speed_m_s = 0.05;
  request.ramp_duration_s = 0.2;
  for (std::uint8_t version : {massage_msgs::knead::kUniform, massage_msgs::knead::kPerCircle})
  {
    request.profile_version = version;
    const auto rejected = massage_motion::TechniquePathGenerator::generate_knead(request);
    EXPECT_FALSE(rejected.success);
    EXPECT_NE(rejected.message.find("migrate"), std::string::npos);
  }
  request.profile_version = 3U;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(request).success);
  request.profile_version = massage_msgs::knead::kWholeAction;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(request).success);
  request.cycle_duration = 0.0;
  EXPECT_TRUE(massage_motion::TechniquePathGenerator::generate_knead(request).success);
  request.profile_version = massage_msgs::knead::kUniform;
  request.peak_speed_m_s = 0.0;
  request.ramp_duration_s = 0.0;
  request.cycle_duration = 2.0;
  request.action_duration_s = 6.0;
  EXPECT_FALSE(massage_motion::TechniquePathGenerator::generate_knead(request).success);
}
