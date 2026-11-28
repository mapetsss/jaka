#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <string_view>
#include <variant>

namespace massage_bringup
{
enum class HomeParameterGroup {Planning, Waiting, JointEndpoint, Backend, SegmentGeometry};

struct ReturnHomeParameters
{
  int planning_attempts;
  double velocity_scale, acceleration_scale, planning_timeout;
  double execution_timeout_margin, state_timeout, readiness_timeout, feedback_timeout;
  double maximum_joint_travel, endpoint_tolerance;
  std::string_view real_ptp_backend;
};

struct HomeSegmentParameters
{
  double segment_ratio;
  int planning_attempts;
  double velocity_scale, acceleration_scale, planning_timeout;
  double joint_state_timeout, maximum_joint_travel;
};

struct HomeNumericIssue
{
  HomeParameterGroup group{};
  const char * parameter{};
  double actual{};
  const char * requirement{};
};
// Separate types keep numeric, relational and string actual values unambiguous.
struct HomeEndpointRelationIssue {double endpoint_tolerance, maximum_joint_travel;};
struct HomeBackendIssue {std::string_view actual;};
using ReturnHomeIssue = std::variant<HomeNumericIssue, HomeEndpointRelationIssue, HomeBackendIssue>;

struct ReturnHomeParameterIssues
{
  std::array<ReturnHomeIssue, 11> values{};
  std::size_t size{0};
  bool empty() const noexcept {return size == 0;}
  void add(ReturnHomeIssue issue)
  {
    // One issue per field; checked access rejects a future capacity mistake.
    values.at(size) = issue;
    ++size;
  }
};

struct HomeSegmentParameterIssues
{
  std::array<HomeNumericIssue, 7> values{};
  std::size_t size{0};
  bool empty() const noexcept {return size == 0;}
  void add(HomeNumericIssue issue)
  {
    values.at(size) = issue;
    ++size;
  }
};

inline const char * home_parameter_group_name(HomeParameterGroup group) noexcept
{
  switch (group) {
    case HomeParameterGroup::Planning: return "planning";
    case HomeParameterGroup::Waiting: return "waiting";
    case HomeParameterGroup::JointEndpoint: return "joint_endpoint";
    case HomeParameterGroup::Backend: return "backend";
    case HomeParameterGroup::SegmentGeometry: return "segment_geometry";
  }
  return "unknown";
}

inline ReturnHomeParameterIssues validate_return_home_parameters(const ReturnHomeParameters & p)
{
  ReturnHomeParameterIssues issues;
  // Planning: source defaults and original inclusive unit upper bound.
  if (p.planning_attempts < 1 || p.planning_attempts > 10) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Planning, "planning_attempts",
      static_cast<double>(p.planning_attempts), "1 <= value <= 10"});
  }
  if (!std::isfinite(p.velocity_scale) || p.velocity_scale <= 0 || p.velocity_scale > 1) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Planning, "velocity_scale",
      p.velocity_scale, "finite and 0 < value <= 1"});
  }
  if (!std::isfinite(p.acceleration_scale) || p.acceleration_scale <= 0 || p.acceleration_scale > 1) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Planning, "acceleration_scale",
      p.acceleration_scale, "finite and 0 < value <= 1"});
  }
  if (!std::isfinite(p.planning_timeout) || p.planning_timeout <= 0) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Planning, "planning_timeout",
      p.planning_timeout, "finite and value > 0"});
  }
  // Waiting: margin includes signed zero; the other original timeouts do not.
  if (!std::isfinite(p.execution_timeout_margin) || p.execution_timeout_margin < 0) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Waiting, "execution_timeout_margin",
      p.execution_timeout_margin, "finite and value >= 0"});
  }
  if (!std::isfinite(p.state_timeout) || p.state_timeout <= 0) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Waiting, "state_timeout",
      p.state_timeout, "finite and value > 0"});
  }
  if (!std::isfinite(p.readiness_timeout) || p.readiness_timeout <= 0) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Waiting, "readiness_timeout",
      p.readiness_timeout, "finite and value > 0"});
  }
  if (!std::isfinite(p.feedback_timeout) || p.feedback_timeout <= 0) {
    issues.add(HomeNumericIssue{HomeParameterGroup::Waiting, "feedback_timeout",
      p.feedback_timeout, "finite and value > 0"});
  }
  // Intrinsic endpoint errors take priority over the single cross-field issue.
  const bool maximum_valid = std::isfinite(p.maximum_joint_travel) && p.maximum_joint_travel > 0;
  const bool endpoint_valid = std::isfinite(p.endpoint_tolerance) && p.endpoint_tolerance > 0;
  if (!maximum_valid) {
    issues.add(HomeNumericIssue{HomeParameterGroup::JointEndpoint, "maximum_joint_travel",
      p.maximum_joint_travel, "finite and value > 0"});
  }
  if (!endpoint_valid) {
    issues.add(HomeNumericIssue{HomeParameterGroup::JointEndpoint, "endpoint_tolerance",
      p.endpoint_tolerance, "finite and value > 0"});
  } else if (maximum_valid && p.endpoint_tolerance >= p.maximum_joint_travel) {
    issues.add(HomeEndpointRelationIssue{p.endpoint_tolerance, p.maximum_joint_travel});
  }
  if (p.real_ptp_backend != "native_joint_move" && p.real_ptp_backend != "moveit_servo") {
    issues.add(HomeBackendIssue{p.real_ptp_backend});
  }
  return issues;
}

inline HomeSegmentParameterIssues validate_home_segment_parameters(const HomeSegmentParameters & p)
{
  HomeSegmentParameterIssues issues;
  // Segment geometry, then planning, then state waiting; one issue per field.
  if (!std::isfinite(p.segment_ratio) || p.segment_ratio <= 0 || p.segment_ratio > 1) {
    issues.add({HomeParameterGroup::SegmentGeometry, "segment_ratio",
      p.segment_ratio, "finite and 0 < value <= 1"});
  }
  if (!std::isfinite(p.maximum_joint_travel) || p.maximum_joint_travel <= 0) {
    issues.add({HomeParameterGroup::SegmentGeometry, "maximum_joint_travel",
      p.maximum_joint_travel, "finite and value > 0"});
  }
  if (p.planning_attempts < 1 || p.planning_attempts > 10) {
    issues.add({HomeParameterGroup::Planning, "planning_attempts",
      static_cast<double>(p.planning_attempts), "1 <= value <= 10"});
  }
  if (!std::isfinite(p.velocity_scale) || p.velocity_scale <= 0 || p.velocity_scale > 1) {
    issues.add({HomeParameterGroup::Planning, "velocity_scale",
      p.velocity_scale, "finite and 0 < value <= 1"});
  }
  if (!std::isfinite(p.acceleration_scale) || p.acceleration_scale <= 0 || p.acceleration_scale > 1) {
    issues.add({HomeParameterGroup::Planning, "acceleration_scale",
      p.acceleration_scale, "finite and 0 < value <= 1"});
  }
  if (!std::isfinite(p.planning_timeout) || p.planning_timeout <= 0) {
    issues.add({HomeParameterGroup::Planning, "planning_timeout",
      p.planning_timeout, "finite and value > 0"});
  }
  if (!std::isfinite(p.joint_state_timeout) || p.joint_state_timeout <= 0) {
    issues.add({HomeParameterGroup::Waiting, "joint_state_timeout",
      p.joint_state_timeout, "finite and value > 0"});
  }
  return issues;
}
}  // namespace massage_bringup
