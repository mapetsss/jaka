/**
 * @file press_force_profile.cpp
 * @brief 定义并加载恒力按压现场配置，校验参数、确认标志和保护预算。
 */

#include "massage_task/press_force_profile.hpp"
#include "../validation_support.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace massage_task
{
namespace
{
using detail::invalid_value;
using detail::positive_value_error;
using detail::relation_error;

std::string validate_profile_identity(const PressForceProfile &profile)
{
  if (!profile.ready)
    return "press_force.ready 必须确认";
  if (profile.id.empty())
    return "press_force.id 不能为空";
  if (profile.revision == 0)
    return "press_force.revision 必须大于 0";
  if (profile.point_id.empty())
    return "press_force.point_id 不能为空";
  if (profile.tool_id < 0)
    return "press_force.tool_id 必须非负";
  if (!profile.scene_confirmed)
    return "press_force.scene_confirmed 必须确认";
  if (!profile.no_contact_confirmed)
    return "press_force.no_contact_confirmed 必须确认";
  if (!profile.mode_switch_confirmed)
    return "press_force.mode_switch_confirmed 必须确认";
  if (!profile.sensor_frame_confirmed)
    return "press_force.sensor_frame_confirmed 必须确认";
  if (profile.scene_object_id.empty())
    return "press_force.scene_object_id 不能为空";
  return {};
}

std::string validate_profile_values(const PressForceProfile &profile)
{
  const char *axes[] = {"x", "y", "z"};
  for (std::size_t axis = 0; axis < 3; ++axis)
  {
    const auto suffix = std::string(".") + axes[axis];
    if (!std::isfinite(profile.surface[axis]))
      return invalid_value("press_force.surface" + suffix, profile.surface[axis], "有限数", "m");
    if (!std::isfinite(profile.fixture_center[axis]))
      return invalid_value("press_force.fixture_center" + suffix, profile.fixture_center[axis],
                           "有限数", "m");
    if (!std::isfinite(profile.fixture_size[axis]) || profile.fixture_size[axis] <= 0)
      return invalid_value("press_force.fixture_size" + suffix, profile.fixture_size[axis],
                           "正有限数", "m");
  }
  struct NamedValue
  {
    const char *name;
    double value;
    const char *unit;
  };
  const NamedValue positive_values[] = {
      {"press_force.point_tolerance", profile.point_tolerance, "m"},
      {"press_force.margin", profile.margin, "m"},
      {"press_force.clearance", profile.clearance, "m"},
      {"press_force.position_tolerance", profile.position_tolerance, "m"},
      {"press_force.minimum_clearance", profile.minimum_clearance, "m"},
      {"press_force.maximum_depth", profile.maximum_depth, "m"},
      {"press_force.maximum_lateral", profile.maximum_lateral, "m"},
      {"press_force.maximum_joint_displacement", profile.maximum_joint_displacement, "rad"},
      {"press_force.maximum_total_displacement", profile.maximum_total_displacement, "m"},
      {"press_force.maximum_release_distance", profile.maximum_release_distance, "m"},
      {"press_force.minimum_force", profile.minimum_force, "N"},
      {"press_force.maximum_target_force", profile.maximum_target_force, "N"},
      {"press_force.maximum_normal_force", profile.maximum_normal_force, "N"},
      {"press_force.contact_threshold", profile.contact_threshold, "N"},
      {"press_force.release_threshold", profile.release_threshold, "N"},
      {"press_force.release_torque_threshold", profile.release_torque_threshold, "N*m"},
      {"press_force.contact_duration", profile.contact_duration, "s"},
      {"press_force.stable_tolerance", profile.stable_tolerance, "N"},
      {"press_force.stable_duration", profile.stable_duration, "s"},
      {"press_force.hold_tolerance", profile.hold_tolerance, "N"},
      {"press_force.unstable_grace", profile.unstable_grace, "s"},
      {"press_force.hold_wall_margin", profile.hold_wall_margin, "s"},
      {"press_force.release_confirmation_duration", profile.release_confirmation_duration, "s"},
      {"press_force.search_timeout", profile.search_timeout, "s"},
      {"press_force.build_timeout", profile.build_timeout, "s"},
      {"press_force.release_timeout", profile.release_timeout, "s"},
      {"press_force.session_timeout", profile.session_timeout, "s"},
      {"press_force.feedback_timeout", profile.feedback_timeout, "s"},
      {"press_force.load_speed", profile.load_speed, "m/s"},
      {"press_force.load_acceleration", profile.load_acceleration, "m/s^2"},
      {"press_force.release_speed", profile.release_speed, "m/s"},
      {"press_force.release_acceleration", profile.release_acceleration, "m/s^2"},
      {"press_force.compliance_speed", profile.compliance_speed, "m/s"},
      {"press_force.angular_speed", profile.angular_speed, "rad/s"},
      {"press_force.damping", profile.damping, "柜端原生单位"}};
  for (const auto &field : positive_values)
  {
    const auto error = positive_value_error(field.name, field.value, field.unit);
    if (!error.empty())
      return error;
  }
  const NamedValue nonnegative_values[] = {
      {"press_force.surface_uncertainty", profile.surface_uncertainty, "m"},
      {"press_force.tcp_uncertainty", profile.tcp_uncertainty, "m"},
      {"press_force.rebound", profile.rebound, "柜端原生单位"}};
  for (const auto &field : nonnegative_values)
  {
    if (!std::isfinite(field.value) || field.value < 0)
      return invalid_value(field.name, field.value, "非负有限数", field.unit);
  }
  const char *wrench_axes[] = {"Fx", "Fy", "Fz", "Tx", "Ty", "Tz"};
  for (std::size_t axis = 0; axis < 6; ++axis)
  {
    const char *unit = axis < 3 ? "N" : "N*m";
    const auto sensor_error = positive_value_error(
        (std::string("press_force.maximum_sensor_wrench.") + wrench_axes[axis]).c_str(),
        profile.maximum_sensor_wrench[axis], unit);
    if (!sensor_error.empty())
      return sensor_error;
    const auto world_error = positive_value_error(
        (std::string("press_force.maximum_wrench.") + wrench_axes[axis]).c_str(),
        profile.maximum_wrench[axis], unit);
    if (!world_error.empty())
      return world_error;
  }
  if (profile.compressive_force_sign != 1 && profile.compressive_force_sign != -1)
    return invalid_value("press_force.compressive_force_sign", profile.compressive_force_sign,
                         "+1 或 -1");
  if (profile.native_force_sign != 1 && profile.native_force_sign != -1)
    return invalid_value("press_force.native_force_sign", profile.native_force_sign, "+1 或 -1");
  return {};
}

std::string validate_profile_geometry(const PressForceProfile &p)
{
  // 误差预算只约束名义几何，不能直接证明物理压入或释放的安全上界。
  const double uncertainty = p.surface_uncertainty + p.tcp_uncertainty;
  if (!(std::abs(p.surface[0] - p.fixture_center[0]) + p.maximum_lateral < p.fixture_size[0] / 2))
    return relation_error("fixture.x 覆盖范围 < fixture_size.x/2",
                          std::abs(p.surface[0] - p.fixture_center[0]) + p.maximum_lateral,
                          p.fixture_size[0] / 2, "m");
  if (!(std::abs(p.surface[1] - p.fixture_center[1]) + p.maximum_lateral < p.fixture_size[1] / 2))
    return relation_error("fixture.y 覆盖范围 < fixture_size.y/2",
                          std::abs(p.surface[1] - p.fixture_center[1]) + p.maximum_lateral,
                          p.fixture_size[1] / 2, "m");
  if (!(p.surface[2] <= p.fixture_center[2] + p.fixture_size[2] / 2 + p.surface_uncertainty))
    return relation_error("surface.z <= 工装上界及表面误差", p.surface[2],
                          p.fixture_center[2] + p.fixture_size[2] / 2 + p.surface_uncertainty, "m");
  if (!(p.surface[2] - p.maximum_depth >= p.fixture_center[2] - p.fixture_size[2] / 2))
    return relation_error("最大压入终点 >= 工装下界", p.surface[2] - p.maximum_depth,
                          p.fixture_center[2] - p.fixture_size[2] / 2, "m");
  if (!(p.clearance > p.position_tolerance + uncertainty + p.margin))
    return relation_error("clearance > position_tolerance + uncertainty + margin", p.clearance,
                          p.position_tolerance + uncertainty + p.margin, "m");
  if (!(p.minimum_clearance > uncertainty + p.margin))
    return relation_error("minimum_clearance > uncertainty + margin", p.minimum_clearance,
                          uncertainty + p.margin, "m");
  if (!(p.clearance - p.position_tolerance >= p.minimum_clearance))
    return relation_error("clearance - position_tolerance >= minimum_clearance",
                          p.clearance - p.position_tolerance, p.minimum_clearance, "m");
  if (!(p.maximum_release_distance >= p.clearance + p.maximum_depth + uncertainty))
    return relation_error("maximum_release_distance >= clearance + maximum_depth + uncertainty",
                          p.maximum_release_distance, p.clearance + p.maximum_depth + uncertainty,
                          "m");
  if (!(p.maximum_total_displacement >= p.clearance + p.maximum_depth + uncertainty))
    return relation_error("maximum_total_displacement >= clearance + maximum_depth + uncertainty",
                          p.maximum_total_displacement, p.clearance + p.maximum_depth + uncertainty,
                          "m");
  return {};
}

std::string validate_profile_force(const PressForceProfile &p, double force)
{
  const auto error = detail::range_error("target_normal_force", force, p.minimum_force,
                                         p.maximum_target_force, "N");
  if (!error.empty())
    return error;
  if (!(p.release_threshold < p.contact_threshold))
    return relation_error("release_threshold < contact_threshold", p.release_threshold,
                          p.contact_threshold, "N");
  if (!(p.contact_threshold < force))
    return relation_error("contact_threshold < target_normal_force", p.contact_threshold, force,
                          "N");
  if (!(force + p.hold_tolerance < p.maximum_normal_force))
    return relation_error("target_normal_force + hold_tolerance < maximum_normal_force",
                          force + p.hold_tolerance, p.maximum_normal_force, "N");
  if (!(p.stable_tolerance <= p.hold_tolerance))
    return relation_error("stable_tolerance <= hold_tolerance", p.stable_tolerance,
                          p.hold_tolerance, "N");
  if (!(p.maximum_wrench[2] >= p.maximum_normal_force))
    return relation_error("maximum_wrench.Fz >= maximum_normal_force", p.maximum_wrench[2],
                          p.maximum_normal_force, "N");
  return {};
}

std::string validate_profile_timing(const PressForceProfile &p)
{
  const auto error = detail::range_error("press_force.maximum_cycles", p.maximum_cycles, 1, 20);
  if (!error.empty())
    return error;
  if (!(p.feedback_timeout <= 1.0))
    return relation_error("feedback_timeout <= 1", p.feedback_timeout, 1.0, "s");
  if (!(p.contact_duration <= p.search_timeout))
    return relation_error("contact_duration <= search_timeout", p.contact_duration,
                          p.search_timeout, "s");
  if (!(p.stable_duration < p.build_timeout))
    return relation_error("stable_duration < build_timeout", p.stable_duration, p.build_timeout,
                          "s");
  if (!(p.release_confirmation_duration < p.release_timeout))
    return relation_error("release_confirmation_duration < release_timeout",
                          p.release_confirmation_duration, p.release_timeout, "s");
  if (!(p.hold_wall_margin <= 5.0))
    return relation_error("hold_wall_margin <= 5", p.hold_wall_margin, 5.0, "s");
  if (!(p.session_timeout >=
        p.search_timeout + p.build_timeout + 5.0 + p.hold_wall_margin + p.release_timeout))
    return relation_error(
        "session_timeout >= search_timeout + build_timeout + 5 + hold_wall_margin + "
        "release_timeout",
        p.session_timeout,
        p.search_timeout + p.build_timeout + 5.0 + p.hold_wall_margin + p.release_timeout, "s");
  return {};
}
} // namespace

std::string PressForceProfile::validate(double force) const
{
  auto error = validate_profile_identity(*this);
  if (!error.empty())
    return error;
  error = validate_profile_values(*this);
  if (!error.empty())
    return error;
  error = validate_profile_geometry(*this);
  if (!error.empty())
    return error;
  error = validate_profile_force(*this, force);
  if (!error.empty())
    return error;
  return validate_profile_timing(*this);
}
std::string PressForceProfile::summary() const
{
  std::ostringstream s;
  s << std::setprecision(17) << id << '@' << revision << ";point=" << point_id
    << ";surface=" << surface[0] << ',' << surface[1] << ',' << surface[2]
    << ";clearance=" << clearance << ";depth=" << maximum_depth
    << ";force_limit=" << maximum_normal_force << ";cycles=" << maximum_cycles
    << ";ready=" << ready;
#define FIELD(name) s << ";" #name "=" << name
  FIELD(point_tolerance);
  FIELD(surface_uncertainty);
  FIELD(tcp_uncertainty);
  FIELD(margin);
  FIELD(position_tolerance);
  FIELD(minimum_clearance);
  FIELD(maximum_lateral);
  FIELD(maximum_joint_displacement);
  FIELD(maximum_total_displacement);
  FIELD(maximum_release_distance);
  FIELD(minimum_force);
  FIELD(maximum_target_force);
  FIELD(contact_threshold);
  FIELD(release_threshold);
  FIELD(release_torque_threshold);
  FIELD(contact_duration);
  FIELD(stable_tolerance);
  FIELD(stable_duration);
  FIELD(hold_tolerance);
  FIELD(unstable_grace);
  FIELD(hold_wall_margin);
  FIELD(release_confirmation_duration);
  FIELD(search_timeout);
  FIELD(build_timeout);
  FIELD(release_timeout);
  FIELD(session_timeout);
  FIELD(feedback_timeout);
  FIELD(load_speed);
  FIELD(load_acceleration);
  FIELD(release_speed);
  FIELD(release_acceleration);
  FIELD(compliance_speed);
  FIELD(angular_speed);
  FIELD(damping);
  FIELD(rebound);
  FIELD(compressive_force_sign);
  FIELD(native_force_sign);
  FIELD(tool_id);
  FIELD(return_to_standby);
#undef FIELD
  for (double x : fixture_center)
    s << ";fixture_center=" << x;
  for (double x : fixture_size)
    s << ";fixture_size=" << x;
  for (double x : maximum_wrench)
    s << ";world_limit=" << x;
  for (double x : maximum_sensor_wrench)
    s << ";sensor_limit=" << x;
  return s.str();
}
} // namespace massage_task
