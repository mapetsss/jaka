#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace massage_bringup
{
enum class R10ParameterGroup {Planning, ContactGeometry, MotionLimits, Timeouts};

struct R10PrecontactParameters
{
  int planning_attempts;
  int maximum_ik_attempts;
  int maximum_unique_ik_candidates;
  double contact_x, contact_y, contact_z;
  double precontact_clearance, work_ready_clearance;
  double velocity_scale, acceleration_scale, maximum_joint_travel;
  double endpoint_tolerance, maximum_axis_error_degrees;
  double planning_timeout, execution_timeout_margin, state_timeout, feedback_timeout;
};

struct R10ParameterIssue
{
  R10ParameterGroup group;
  const char * parameter;
  double actual;
  const char * requirement;
};

struct R10ParameterIssues
{
  std::array<R10ParameterIssue, 17> values{};
  std::size_t size{0};

  bool empty() const noexcept {return size == 0;}

  void add(R10ParameterGroup group, const char * parameter, double actual,
    const char * requirement)
  {
    // One issue per field fits exactly; checked access also guards future edits.
    values.at(size) = {group, parameter, actual, requirement};
    ++size;
  }
};

inline const char * r10_parameter_group_name(R10ParameterGroup group) noexcept
{
  switch (group) {
    case R10ParameterGroup::Planning: return "planning";
    case R10ParameterGroup::ContactGeometry: return "contact_geometry";
    case R10ParameterGroup::MotionLimits: return "motion_limits";
    case R10ParameterGroup::Timeouts: return "timeouts";
  }
  return "unknown";
}

inline void validate_r10_planning(const R10PrecontactParameters & p, R10ParameterIssues & issues)
{
  constexpr auto group = R10ParameterGroup::Planning;
  if (p.planning_attempts < 1 || p.planning_attempts > 10) {
    issues.add(group, "planning_attempts", p.planning_attempts, "1 <= value <= 10");
  }
  if (p.maximum_ik_attempts < 1 || p.maximum_ik_attempts > 128) {
    issues.add(group, "maximum_ik_attempts", p.maximum_ik_attempts, "1 <= value <= 128");
  }
  if (p.maximum_unique_ik_candidates < 1 || p.maximum_unique_ik_candidates > 32) {
    issues.add(group, "maximum_unique_ik_candidates", p.maximum_unique_ik_candidates,
      "1 <= value <= 32");
  }
}

inline void validate_r10_contact_geometry(
  const R10PrecontactParameters & p, R10ParameterIssues & issues)
{
  constexpr auto group = R10ParameterGroup::ContactGeometry;
  if (!std::isfinite(p.contact_x)) {
    issues.add(group, "contact_x", p.contact_x, "finite");
  }
  if (!std::isfinite(p.contact_y)) {
    issues.add(group, "contact_y", p.contact_y, "finite");
  }
  if (!std::isfinite(p.contact_z)) {
    issues.add(group, "contact_z", p.contact_z, "finite");
  }
  if (!std::isfinite(p.precontact_clearance) ||
    p.precontact_clearance < 0.001 || p.precontact_clearance > 0.020)
  {
    issues.add(group, "precontact_clearance", p.precontact_clearance,
      "finite and 0.001 <= value <= 0.020");
  }
  if (!std::isfinite(p.work_ready_clearance) ||
    p.work_ready_clearance < 0.020 || p.work_ready_clearance > 0.150)
  {
    issues.add(group, "work_ready_clearance", p.work_ready_clearance,
      "finite and 0.020 <= value <= 0.150");
  }
}

inline void validate_r10_motion_limits(
  const R10PrecontactParameters & p, R10ParameterIssues & issues)
{
  constexpr auto group = R10ParameterGroup::MotionLimits;
  if (!std::isfinite(p.velocity_scale) || p.velocity_scale <= 0.0 || p.velocity_scale > 0.20) {
    issues.add(group, "velocity_scale", p.velocity_scale, "finite and 0 < value <= 0.20");
  }
  if (!std::isfinite(p.acceleration_scale) ||
    p.acceleration_scale <= 0.0 || p.acceleration_scale > 0.20)
  {
    issues.add(group, "acceleration_scale", p.acceleration_scale, "finite and 0 < value <= 0.20");
  }
  if (!std::isfinite(p.maximum_joint_travel) || p.maximum_joint_travel <= 0.0) {
    issues.add(group, "maximum_joint_travel", p.maximum_joint_travel, "finite and value > 0");
  }
  if (!std::isfinite(p.endpoint_tolerance) ||
    p.endpoint_tolerance <= 0.0 || p.endpoint_tolerance > 0.005)
  {
    issues.add(group, "endpoint_tolerance", p.endpoint_tolerance, "finite and 0 < value <= 0.005");
  }
  if (!std::isfinite(p.maximum_axis_error_degrees) ||
    p.maximum_axis_error_degrees <= 0.0 || p.maximum_axis_error_degrees > 5.0)
  {
    issues.add(group, "maximum_axis_error_degrees", p.maximum_axis_error_degrees,
      "finite and 0 < value <= 5.0");
  }
}

inline void validate_r10_timeouts(const R10PrecontactParameters & p, R10ParameterIssues & issues)
{
  constexpr auto group = R10ParameterGroup::Timeouts;
  if (!std::isfinite(p.planning_timeout) || p.planning_timeout <= 0.0) {
    issues.add(group, "planning_timeout", p.planning_timeout, "finite and value > 0");
  }
  if (!std::isfinite(p.execution_timeout_margin) || p.execution_timeout_margin < 10.0) {
    issues.add(group, "execution_timeout_margin", p.execution_timeout_margin, "finite and value >= 10.0");
  }
  if (!std::isfinite(p.state_timeout) || p.state_timeout <= 0.0) {
    issues.add(group, "state_timeout", p.state_timeout, "finite and value > 0");
  }
  if (!std::isfinite(p.feedback_timeout) || p.feedback_timeout <= 0.0) {
    issues.add(group, "feedback_timeout", p.feedback_timeout, "finite and value > 0");
  }
}

inline R10ParameterIssues validate_r10_parameters(const R10PrecontactParameters & parameters)
{
  R10ParameterIssues issues;
  validate_r10_planning(parameters, issues);
  validate_r10_contact_geometry(parameters, issues);
  validate_r10_motion_limits(parameters, issues);
  validate_r10_timeouts(parameters, issues);
  return issues;
}
}  // namespace massage_bringup
