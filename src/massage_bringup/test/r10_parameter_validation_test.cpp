#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <utility>

#include "massage_bringup/r10_parameter_validation.hpp"

namespace
{
using Parameters = massage_bringup::R10PrecontactParameters;
using Group = massage_bringup::R10ParameterGroup;
using massage_bringup::validate_r10_parameters;

// Original startup profile with finite software-only coordinates. No ROS,
// planning or motion runs in these tests.
Parameters valid_profile()
{
  return {3, 32, 8, 0.0, 0.0, 0.0, 0.002, 0.050,
    0.05, 0.05, 3.5, 0.002, 3.0, 30.0, 15.0, 5.0, 0.2};
}

struct DoubleField
{
  const char * name;
  double Parameters::* member;
  Group group;
  const char * requirement;
  bool accepts_negative_zero;
};

// Explicit contract data, not a second implementation of the validator.
const std::array<DoubleField, 14> double_fields{{
  {"contact_x", &Parameters::contact_x, Group::ContactGeometry, "finite", true},
  {"contact_y", &Parameters::contact_y, Group::ContactGeometry, "finite", true},
  {"contact_z", &Parameters::contact_z, Group::ContactGeometry, "finite", true},
  {"precontact_clearance", &Parameters::precontact_clearance, Group::ContactGeometry,
    "finite and 0.001 <= value <= 0.020", false},
  {"work_ready_clearance", &Parameters::work_ready_clearance, Group::ContactGeometry,
    "finite and 0.020 <= value <= 0.150", false},
  {"velocity_scale", &Parameters::velocity_scale, Group::MotionLimits,
    "finite and 0 < value <= 0.20", false},
  {"acceleration_scale", &Parameters::acceleration_scale, Group::MotionLimits,
    "finite and 0 < value <= 0.20", false},
  {"maximum_joint_travel", &Parameters::maximum_joint_travel, Group::MotionLimits,
    "finite and value > 0", false},
  {"endpoint_tolerance", &Parameters::endpoint_tolerance, Group::MotionLimits,
    "finite and 0 < value <= 0.005", false},
  {"maximum_axis_error_degrees", &Parameters::maximum_axis_error_degrees, Group::MotionLimits,
    "finite and 0 < value <= 5.0", false},
  {"planning_timeout", &Parameters::planning_timeout, Group::Timeouts,
    "finite and value > 0", false},
  {"execution_timeout_margin", &Parameters::execution_timeout_margin, Group::Timeouts,
    "finite and value >= 10.0", false},
  {"state_timeout", &Parameters::state_timeout, Group::Timeouts, "finite and value > 0", false},
  {"feedback_timeout", &Parameters::feedback_timeout, Group::Timeouts, "finite and value > 0", false}
}};

void expect_only_issue(const Parameters & p, const char * name, Group group,
  double actual, const char * requirement)
{
  const auto issues = validate_r10_parameters(p);
  ASSERT_EQ(issues.size, 1U);
  EXPECT_FALSE(issues.empty());
  const auto & issue = issues.values[0];
  EXPECT_EQ(issue.group, group);
  EXPECT_STREQ(issue.parameter, name);
  EXPECT_STREQ(issue.requirement, requirement);
  if (std::isnan(actual)) {
    EXPECT_TRUE(std::isnan(issue.actual));
  } else {
    EXPECT_EQ(issue.actual, actual);
    EXPECT_EQ(std::signbit(issue.actual), std::signbit(actual));
  }
}

void check_double(const DoubleField & field, double value, bool accepted)
{
  SCOPED_TRACE(field.name);
  SCOPED_TRACE(value);
  auto p = valid_profile();
  p.*(field.member) = value;
  if (accepted) {
    EXPECT_TRUE(validate_r10_parameters(p).empty());
  } else {
    expect_only_issue(p, field.name, field.group, value, field.requirement);
  }
}
}  // namespace

TEST(R10ParameterValidation, OriginalProfileWithFiniteContactIsAccepted)
{
  const auto issues = validate_r10_parameters(valid_profile());
  EXPECT_TRUE(issues.empty());
  EXPECT_EQ(issues.size, 0U);
}

TEST(R10ParameterValidation, PlanningIntegerEndpointsAndAdjacentValues)
{
  struct Field
  {
    const char * name;
    int Parameters::* member;
    int upper;
    const char * requirement;
  };
  const Field fields[] = {
    {"planning_attempts", &Parameters::planning_attempts, 10, "1 <= value <= 10"},
    {"maximum_ik_attempts", &Parameters::maximum_ik_attempts, 128, "1 <= value <= 128"},
    {"maximum_unique_ik_candidates", &Parameters::maximum_unique_ik_candidates, 32,
      "1 <= value <= 32"}
  };
  for (const auto & field : fields) {
    SCOPED_TRACE(field.name);
    const std::pair<int, bool> cases[] = {
      {0, false}, {1, true}, {2, true}, {field.upper - 1, true},
      {field.upper, true}, {field.upper + 1, false},
      {std::numeric_limits<int>::min(), false}, {std::numeric_limits<int>::max(), false}
    };
    for (const auto & item : cases) {
      SCOPED_TRACE(item.first);
      auto p = valid_profile();
      p.*(field.member) = item.first;
      if (item.second) {
        EXPECT_TRUE(validate_r10_parameters(p).empty());
      } else {
        expect_only_issue(p, field.name, Group::Planning, item.first, field.requirement);
      }
    }
  }
}

TEST(R10ParameterValidation, ContactCoordinatesHaveNoAdditionalFiniteRange)
{
  const double values[] = {std::numeric_limits<double>::lowest(),
    -std::numeric_limits<double>::denorm_min(), -0.0, 0.0,
    std::numeric_limits<double>::denorm_min(), std::numeric_limits<double>::max()};
  for (std::size_t i : {0U, 1U, 2U}) {
    for (double value : values) {
      check_double(double_fields[i], value, true);
    }
  }
}

TEST(R10ParameterValidation, ClearanceEndpointsAreInclusiveAndNeighboursAreDistinct)
{
  struct Range {std::size_t field; double lower, upper;};
  const Range ranges[] = {{3, 0.001, 0.020}, {4, 0.020, 0.150}};
  const double infinity = std::numeric_limits<double>::infinity();
  for (const auto & range : ranges) {
    const auto & field = double_fields[range.field];
    check_double(field, std::nextafter(range.lower, -infinity), false);
    check_double(field, range.lower, true);
    check_double(field, std::nextafter(range.lower, infinity), true);
    check_double(field, std::nextafter(range.upper, -infinity), true);
    check_double(field, range.upper, true);
    check_double(field, std::nextafter(range.upper, infinity), false);
  }
}

TEST(R10ParameterValidation, CappedMotionLimitsExcludeZeroAndIncludeUpperEndpoint)
{
  struct Limit {std::size_t field; double upper;};
  const Limit limits[] = {{5, 0.20}, {6, 0.20}, {8, 0.005}, {9, 5.0}};
  const double infinity = std::numeric_limits<double>::infinity();
  for (const auto & limit : limits) {
    const auto & field = double_fields[limit.field];
    check_double(field, std::nextafter(0.0, -infinity), false);
    check_double(field, 0.0, false);
    check_double(field, std::nextafter(0.0, infinity), true);
    check_double(field, std::nextafter(limit.upper, -infinity), true);
    check_double(field, limit.upper, true);
    check_double(field, std::nextafter(limit.upper, infinity), false);
  }
}

TEST(R10ParameterValidation, PositiveTravelAndTimeoutsHaveNoNewUpperLimit)
{
  const double infinity = std::numeric_limits<double>::infinity();
  for (std::size_t i : {7U, 10U, 12U, 13U}) {
    check_double(double_fields[i], std::nextafter(0.0, -infinity), false);
    check_double(double_fields[i], 0.0, false);
    check_double(double_fields[i], std::nextafter(0.0, infinity), true);
    check_double(double_fields[i], std::numeric_limits<double>::max(), true);
  }
}

TEST(R10ParameterValidation, ExecutionMarginIncludesTenAndHasNoNewUpperLimit)
{
  const auto & field = double_fields[11];
  const double infinity = std::numeric_limits<double>::infinity();
  check_double(field, std::nextafter(10.0, -infinity), false);
  check_double(field, 10.0, true);
  check_double(field, std::nextafter(10.0, infinity), true);
  check_double(field, std::numeric_limits<double>::max(), true);
}

TEST(R10ParameterValidation, EveryDoubleFieldRejectsNaNAndBothInfinities)
{
  const double nonfinite[] = {std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
  for (const auto & field : double_fields) {
    for (double value : nonfinite) {
      check_double(field, value, false);
    }
  }
}

TEST(R10ParameterValidation, NegativeZeroKeepsOriginalValidityAndDiagnosticSign)
{
  for (const auto & field : double_fields) {
    check_double(field, -0.0, field.accepts_negative_zero);
  }
}

TEST(R10ParameterValidation, AllSeventeenInvalidFieldsAreReportedOnceWithTheirGroups)
{
  auto p = valid_profile();
  p.planning_attempts = p.maximum_ik_attempts = p.maximum_unique_ik_candidates = 0;
  p.contact_x = p.contact_y = p.contact_z = std::numeric_limits<double>::quiet_NaN();
  for (std::size_t i = 3; i < double_fields.size(); ++i) {
    p.*(double_fields[i].member) = 0.0;
  }
  const auto issues = validate_r10_parameters(p);
  ASSERT_EQ(issues.size, 17U);
  const char * planning_names[] = {
    "planning_attempts", "maximum_ik_attempts", "maximum_unique_ik_candidates"};
  const char * planning_requirements[] = {
    "1 <= value <= 10", "1 <= value <= 128", "1 <= value <= 32"};
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(issues.values[i].group, Group::Planning);
    EXPECT_STREQ(issues.values[i].parameter, planning_names[i]);
    EXPECT_EQ(issues.values[i].actual, 0.0);
    EXPECT_STREQ(issues.values[i].requirement, planning_requirements[i]);
  }
  for (std::size_t i = 0; i < double_fields.size(); ++i) {
    const auto & field = double_fields[i];
    const auto & issue = issues.values[i + 3];
    SCOPED_TRACE(field.name);
    EXPECT_EQ(issue.group, field.group);
    EXPECT_STREQ(issue.parameter, field.name);
    EXPECT_STREQ(issue.requirement, field.requirement);
    if (i < 3) {
      EXPECT_TRUE(std::isnan(issue.actual));
    } else {
      EXPECT_EQ(issue.actual, 0.0);
    }
  }
}

TEST(R10ParameterValidation, MultiInvalidPlanningMotionAndTimeoutAreAllCollected)
{
  auto p = valid_profile();
  p.planning_attempts = 0;
  p.velocity_scale = 0.0;
  p.feedback_timeout = 0.0;
  const auto issues = validate_r10_parameters(p);
  ASSERT_EQ(issues.size, 3U);
  EXPECT_STREQ(issues.values[0].parameter, "planning_attempts");
  EXPECT_EQ(issues.values[0].group, Group::Planning);
  EXPECT_STREQ(issues.values[1].parameter, "velocity_scale");
  EXPECT_EQ(issues.values[1].group, Group::MotionLimits);
  EXPECT_STREQ(issues.values[2].parameter, "feedback_timeout");
  EXPECT_EQ(issues.values[2].group, Group::Timeouts);
}
