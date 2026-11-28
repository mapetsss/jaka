#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <set>
#include <string>
#include <variant>

#include "massage_bringup/home_parameter_validation.hpp"

namespace
{
using namespace massage_bringup;
using Group = HomeParameterGroup;
ReturnHomeParameters return_profile()
{
  // Source get_parameter_or defaults, including 0.2 scales and 0.55 travel.
  return {3, 0.2, 0.2, 5.0, 15.0, 3.0, 60.0, 1.0,
    0.55, 0.002, "native_joint_move"};
}
HomeSegmentParameters segment_profile()
{
  return {0.25, 3, 0.02, 0.02, 5.0, 3.0, 0.15};
}
struct ReturnField
{
  const char * name;
  double ReturnHomeParameters::* member;
  Group group;
  const char * requirement;
};
struct SegmentField
{
  const char * name;
  double HomeSegmentParameters::* member;
  Group group;
  const char * requirement;
};
// Explicit contract data; the tables contain no duplicate validator predicates.
const std::array<ReturnField, 9> return_fields{{
  {"velocity_scale", &ReturnHomeParameters::velocity_scale, Group::Planning,
    "finite and 0 < value <= 1"},
  {"acceleration_scale", &ReturnHomeParameters::acceleration_scale, Group::Planning,
    "finite and 0 < value <= 1"},
  {"planning_timeout", &ReturnHomeParameters::planning_timeout, Group::Planning,
    "finite and value > 0"},
  {"execution_timeout_margin", &ReturnHomeParameters::execution_timeout_margin, Group::Waiting,
    "finite and value >= 0"},
  {"state_timeout", &ReturnHomeParameters::state_timeout, Group::Waiting,
    "finite and value > 0"},
  {"readiness_timeout", &ReturnHomeParameters::readiness_timeout, Group::Waiting,
    "finite and value > 0"},
  {"feedback_timeout", &ReturnHomeParameters::feedback_timeout, Group::Waiting,
    "finite and value > 0"},
  {"maximum_joint_travel", &ReturnHomeParameters::maximum_joint_travel, Group::JointEndpoint,
    "finite and value > 0"},
  {"endpoint_tolerance", &ReturnHomeParameters::endpoint_tolerance, Group::JointEndpoint,
    "finite and value > 0"}
}};
const std::array<SegmentField, 6> segment_fields{{
  {"segment_ratio", &HomeSegmentParameters::segment_ratio, Group::SegmentGeometry,
    "finite and 0 < value <= 1"},
  {"velocity_scale", &HomeSegmentParameters::velocity_scale, Group::Planning,
    "finite and 0 < value <= 1"},
  {"acceleration_scale", &HomeSegmentParameters::acceleration_scale, Group::Planning,
    "finite and 0 < value <= 1"},
  {"planning_timeout", &HomeSegmentParameters::planning_timeout, Group::Planning,
    "finite and value > 0"},
  {"joint_state_timeout", &HomeSegmentParameters::joint_state_timeout, Group::Waiting,
    "finite and value > 0"},
  {"maximum_joint_travel", &HomeSegmentParameters::maximum_joint_travel, Group::SegmentGeometry,
    "finite and value > 0"}
}};
void expect_actual(double actual, double expected)
{
  if (std::isnan(expected)) EXPECT_TRUE(std::isnan(actual));
  else {
    EXPECT_EQ(actual, expected);
    EXPECT_EQ(std::signbit(actual), std::signbit(expected));
  }
}
void expect_numeric(const HomeNumericIssue & issue, const char * name, Group group,
  double actual, const char * requirement)
{
  EXPECT_STREQ(issue.parameter, name);
  EXPECT_EQ(issue.group, group);
  expect_actual(issue.actual, actual);
  EXPECT_STREQ(issue.requirement, requirement);
}
void check_return(const ReturnField & field, double value, bool accepted)
{
  SCOPED_TRACE(field.name);
  SCOPED_TRACE(value);
  auto p = return_profile(); p.*(field.member) = value;
  const auto issues = validate_return_home_parameters(p);
  if (accepted) EXPECT_TRUE(issues.empty());
  else {
    ASSERT_EQ(issues.size, 1U);
    const auto * issue = std::get_if<HomeNumericIssue>(&issues.values[0]);
    ASSERT_NE(issue, nullptr);
    expect_numeric(*issue, field.name, field.group, value, field.requirement);
  }
}
void check_segment(const SegmentField & field, double value, bool accepted)
{
  SCOPED_TRACE(field.name);
  SCOPED_TRACE(value);
  auto p = segment_profile(); p.*(field.member) = value;
  const auto issues = validate_home_segment_parameters(p);
  if (accepted) EXPECT_TRUE(issues.empty());
  else {
    ASSERT_EQ(issues.size, 1U);
    expect_numeric(issues.values[0], field.name, field.group, value, field.requirement);
  }
}
}  // namespace

TEST(HomeParameterValidation, SourceProfilesAndBothOriginalBackends)
{
  EXPECT_TRUE(validate_return_home_parameters(return_profile()).empty());
  EXPECT_TRUE(validate_home_segment_parameters(segment_profile()).empty());
  auto p = return_profile(); p.real_ptp_backend = "moveit_servo";
  EXPECT_TRUE(validate_return_home_parameters(p).empty());
  // The different launch travel default remains legal, without changing either default.
  p.maximum_joint_travel = 2.55;
  EXPECT_TRUE(validate_return_home_parameters(p).empty());
  for (const auto backend : {std::string_view(""), std::string_view("unsupported")}) {
    p.real_ptp_backend = backend;
    const auto issues = validate_return_home_parameters(p);
    ASSERT_EQ(issues.size, 1U);
    const auto * issue = std::get_if<HomeBackendIssue>(&issues.values[0]);
    ASSERT_NE(issue, nullptr);
    EXPECT_EQ(issue->actual, backend);
  }
}

TEST(HomeParameterValidation, AttemptsIncludeOneAndTenAndRejectOuterIntegers)
{
  for (const int value : {1, 10}) {
    auto r = return_profile(); r.planning_attempts = value;
    auto s = segment_profile(); s.planning_attempts = value;
    EXPECT_TRUE(validate_return_home_parameters(r).empty());
    EXPECT_TRUE(validate_home_segment_parameters(s).empty());
  }
  for (const int value : {0, 11, std::numeric_limits<int>::min(), std::numeric_limits<int>::max()}) {
    auto r = return_profile(); r.planning_attempts = value;
    auto s = segment_profile(); s.planning_attempts = value;
    const auto ri = validate_return_home_parameters(r);
    const auto si = validate_home_segment_parameters(s);
    ASSERT_EQ(ri.size, 1U); ASSERT_EQ(si.size, 1U);
    const auto * issue = std::get_if<HomeNumericIssue>(&ri.values[0]);
    ASSERT_NE(issue, nullptr);
    expect_numeric(*issue, "planning_attempts", Group::Planning, value, "1 <= value <= 10");
    expect_numeric(si.values[0], "planning_attempts", Group::Planning, value, "1 <= value <= 10");
  }
}

TEST(HomeParameterValidation, UnitScalesAndRatioHaveInclusiveOneAndStrictZero)
{
  const double infinity = std::numeric_limits<double>::infinity();
  for (std::size_t i : {0U, 1U}) {
    check_return(return_fields[i], std::nextafter(0.0, infinity), true);
    check_return(return_fields[i], std::nextafter(1.0, 0.0), true);
    check_return(return_fields[i], 1.0, true);
    check_return(return_fields[i], std::nextafter(1.0, infinity), false);
  }
  for (std::size_t i : {0U, 1U, 2U}) {
    check_segment(segment_fields[i], std::nextafter(0.0, infinity), true);
    check_segment(segment_fields[i], std::nextafter(1.0, 0.0), true);
    check_segment(segment_fields[i], 1.0, true);
    check_segment(segment_fields[i], std::nextafter(1.0, infinity), false);
  }
}

TEST(HomeParameterValidation, SignedZeroAndNegativeValuesRespectOriginalMarginException)
{
  for (std::size_t i = 0; i < return_fields.size(); ++i) {
    for (double value : {0.0, -0.0}) check_return(return_fields[i], value, i == 3);
    check_return(return_fields[i], -1.0, false);
  }
  for (const auto & field : segment_fields) {
    for (double value : {0.0, -0.0, -1.0}) check_segment(field, value, false);
  }
  check_return(return_fields[3], std::nextafter(0.0, -1.0), false);
  check_return(return_fields[3], std::nextafter(0.0, 1.0), true);
}

TEST(HomeParameterValidation, EveryDoubleRejectsNaNAndBothInfinities)
{
  const double infinity = std::numeric_limits<double>::infinity();
  for (const double value : {std::numeric_limits<double>::quiet_NaN(), infinity, -infinity}) {
    for (const auto & field : return_fields) check_return(field, value, false);
    for (const auto & field : segment_fields) check_segment(field, value, false);
  }
}

TEST(HomeParameterValidation, PositiveTimeoutsAndTravelHaveNoNewUpperBound)
{
  const double maximum = std::numeric_limits<double>::max();
  for (std::size_t i : {2U, 3U, 4U, 5U, 6U}) {
    check_return(return_fields[i], std::nextafter(0.0, 1.0), true);
    check_return(return_fields[i], maximum, true);
  }
  check_return(return_fields[7], maximum, true);
  for (std::size_t i : {3U, 4U, 5U}) {
    check_segment(segment_fields[i], std::nextafter(0.0, 1.0), true);
    check_segment(segment_fields[i], maximum, true);
  }
}

TEST(HomeParameterValidation, EndpointRelationIsStrictAndUsesBothActualValues)
{
  auto p = return_profile();
  for (double endpoint : {std::nextafter(0.0, 1.0),
      std::nextafter(p.maximum_joint_travel, 0.0)}) {
    p.endpoint_tolerance = endpoint;
    EXPECT_TRUE(validate_return_home_parameters(p).empty());
  }
  for (double endpoint : {p.maximum_joint_travel,
      std::nextafter(p.maximum_joint_travel, 1.0)}) {
    p.endpoint_tolerance = endpoint;
    const auto issues = validate_return_home_parameters(p);
    ASSERT_EQ(issues.size, 1U);
    const auto * issue = std::get_if<HomeEndpointRelationIssue>(&issues.values[0]);
    ASSERT_NE(issue, nullptr);
    EXPECT_EQ(issue->endpoint_tolerance, endpoint);
    EXPECT_EQ(issue->maximum_joint_travel, 0.55);
  }
  p.maximum_joint_travel = std::numeric_limits<double>::max();
  p.endpoint_tolerance = std::nextafter(p.maximum_joint_travel, 0.0);
  EXPECT_TRUE(validate_return_home_parameters(p).empty());
}

TEST(HomeParameterValidation, InvalidRelatedMaximumDoesNotCreateDuplicateEndpointIssue)
{
  for (double maximum : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()}) {
    auto p = return_profile(); p.maximum_joint_travel = maximum;
    auto issues = validate_return_home_parameters(p);
    ASSERT_EQ(issues.size, 1U);
    const auto * max_issue = std::get_if<HomeNumericIssue>(&issues.values[0]);
    ASSERT_NE(max_issue, nullptr);
    expect_numeric(*max_issue, "maximum_joint_travel", Group::JointEndpoint,
      maximum, "finite and value > 0");
    p.endpoint_tolerance = -0.0;
    issues = validate_return_home_parameters(p);
    ASSERT_EQ(issues.size, 2U);
    const auto * endpoint_issue = std::get_if<HomeNumericIssue>(&issues.values[1]);
    ASSERT_NE(endpoint_issue, nullptr);
    expect_numeric(*endpoint_issue, "endpoint_tolerance", Group::JointEndpoint,
      -0.0, "finite and value > 0");
  }
}

TEST(HomeParameterValidation, FullAndRepresentativeMultiErrorsAreUniqueAndOrdered)
{
  const ReturnHomeParameters r{0, 0, 0, 0, -1, 0, 0, 0, 0, 0, "unsupported"};
  const auto ri = validate_return_home_parameters(r);
  ASSERT_EQ(ri.size, 11U);
  const char * return_names[] = {"planning_attempts", "velocity_scale", "acceleration_scale",
    "planning_timeout", "execution_timeout_margin", "state_timeout", "readiness_timeout",
    "feedback_timeout", "maximum_joint_travel", "endpoint_tolerance"};
  std::set<std::string> names;
  for (std::size_t i = 0; i < 10; ++i) {
    const auto * issue = std::get_if<HomeNumericIssue>(&ri.values[i]);
    ASSERT_NE(issue, nullptr);
    EXPECT_STREQ(issue->parameter, return_names[i]);
    EXPECT_EQ(issue->actual, i == 4 ? -1.0 : 0.0);
    EXPECT_TRUE(names.insert(issue->parameter).second);
    if (i == 0) {
      expect_numeric(*issue, return_names[i], Group::Planning, 0, "1 <= value <= 10");
    } else {
      const auto & field = return_fields[i - 1];
      expect_numeric(*issue, field.name, field.group, i == 4 ? -1.0 : 0.0, field.requirement);
    }
  }
  const auto * backend = std::get_if<HomeBackendIssue>(&ri.values[10]);
  ASSERT_NE(backend, nullptr); EXPECT_EQ(backend->actual, "unsupported");
  EXPECT_TRUE(names.insert("real_ptp_backend").second); EXPECT_EQ(names.size(), 11U);

  const HomeSegmentParameters s{1.1, 0, 0, 0, 0, 0, 0};
  const auto si = validate_home_segment_parameters(s);
  ASSERT_EQ(si.size, 7U); names.clear();
  const std::size_t field_indices[] = {0, 5, 0, 1, 2, 3, 4};
  for (std::size_t i = 0; i < si.size; ++i) {
    const auto & issue = si.values[i];
    EXPECT_TRUE(names.insert(issue.parameter).second);
    if (i == 2) expect_numeric(issue, "planning_attempts", Group::Planning, 0, "1 <= value <= 10");
    else {
      const auto & field = segment_fields[field_indices[i]];
      expect_numeric(issue, field.name, field.group, i == 0 ? 1.1 : 0, field.requirement);
    }
  }
  EXPECT_EQ(names.size(), 7U);

  auto mixed = return_profile(); mixed.planning_attempts = 0;
  mixed.endpoint_tolerance = mixed.maximum_joint_travel; mixed.real_ptp_backend = "";
  const auto issues = validate_return_home_parameters(mixed);
  ASSERT_EQ(issues.size, 3U);
  EXPECT_TRUE(std::holds_alternative<HomeNumericIssue>(issues.values[0]));
  EXPECT_TRUE(std::holds_alternative<HomeEndpointRelationIssue>(issues.values[1]));
  EXPECT_TRUE(std::holds_alternative<HomeBackendIssue>(issues.values[2]));
}
