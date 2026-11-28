#include "massage_task/press_force_profile.hpp"
#include "rclcpp/rclcpp.hpp"
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>

namespace massage_task
{
PressForceProfile load_press_force_profile(const rclcpp::Node::SharedPtr &node)
{
  PressForceProfile p;
  const auto read = [&](const char *name, auto &value)
  {
    const auto key = "press_force." + std::string(name);
    if (node->has_parameter(key))
      node->get_parameter(key, value);
    else
      value = node->declare_parameter(key, value);
  };
  read("ready", p.ready);
  read("mode_switch_confirmed", p.mode_switch_confirmed);
  read("sensor_frame_confirmed", p.sensor_frame_confirmed);
  read("scene_confirmed", p.scene_confirmed);
  read("no_contact_confirmed", p.no_contact_confirmed);
  read("id", p.id);
  read("point_id", p.point_id);
  read("scene_object_id", p.scene_object_id);
  const auto revision = (node->has_parameter("press_force.revision")
                             ? node->get_parameter("press_force.revision").as_int()
                             : node->declare_parameter<int64_t>("press_force.revision", 0));
  p.revision = revision > 0 ? static_cast<std::uint64_t>(revision) : 0;
  const auto tool_id = (node->has_parameter("press_force.tool_id")
                            ? node->get_parameter("press_force.tool_id").as_int()
                            : node->declare_parameter<int64_t>("press_force.tool_id", -1));
  if (tool_id < std::numeric_limits<int>::min() || tool_id > std::numeric_limits<int>::max())
    throw std::invalid_argument("press_force.tool_id is outside the int range");
  // -1 remains the unconfigured sentinel; contact-profile validation rejects it.
  p.tool_id = static_cast<int>(tool_id);
  const auto cycles = (node->has_parameter("press_force.maximum_cycles")
                           ? node->get_parameter("press_force.maximum_cycles").as_int()
                           : node->declare_parameter<int64_t>("press_force.maximum_cycles", 1));
  p.maximum_cycles = cycles > 0 && cycles <= 20 ? static_cast<std::uint32_t>(cycles) : 0;
  const auto vector = [&](const char *name, auto &values)
  {
    const auto key = "press_force." + std::string(name);
    const auto v = node->has_parameter(key)
                       ? node->get_parameter(key).as_double_array()
                       : node->declare_parameter<std::vector<double>>(
                             key, std::vector<double>(values.begin(), values.end()));
    if (v.size() != values.size())
      throw std::invalid_argument(std::string(name) + " length mismatch");
    std::copy(v.begin(), v.end(), values.begin());
  };
  vector("surface", p.surface);
  vector("fixture_center", p.fixture_center);
  vector("fixture_size", p.fixture_size);
  vector("maximum_wrench", p.maximum_wrench);
  vector("maximum_sensor_wrench", p.maximum_sensor_wrench);
#define PRESS_READ(field) read(#field, p.field)
  PRESS_READ(point_tolerance);
  PRESS_READ(surface_uncertainty);
  PRESS_READ(tcp_uncertainty);
  PRESS_READ(margin);
  PRESS_READ(clearance);
  PRESS_READ(position_tolerance);
  PRESS_READ(minimum_clearance);
  PRESS_READ(maximum_depth);
  PRESS_READ(maximum_lateral);
  PRESS_READ(maximum_joint_displacement);
  PRESS_READ(maximum_total_displacement);
  PRESS_READ(maximum_release_distance);
  PRESS_READ(minimum_force);
  PRESS_READ(maximum_target_force);
  PRESS_READ(maximum_normal_force);
  PRESS_READ(contact_threshold);
  PRESS_READ(release_threshold);
  PRESS_READ(release_torque_threshold);
  PRESS_READ(contact_duration);
  PRESS_READ(stable_tolerance);
  PRESS_READ(stable_duration);
  PRESS_READ(hold_tolerance);
  PRESS_READ(unstable_grace);
  PRESS_READ(hold_wall_margin);
  PRESS_READ(release_confirmation_duration);
  PRESS_READ(search_timeout);
  PRESS_READ(build_timeout);
  PRESS_READ(release_timeout);
  PRESS_READ(session_timeout);
  PRESS_READ(feedback_timeout);
  PRESS_READ(load_speed);
  PRESS_READ(load_acceleration);
  PRESS_READ(release_speed);
  PRESS_READ(release_acceleration);
  PRESS_READ(compliance_speed);
  PRESS_READ(angular_speed);
  PRESS_READ(damping);
  PRESS_READ(rebound);
  PRESS_READ(compressive_force_sign);
  PRESS_READ(native_force_sign);
  PRESS_READ(return_to_standby);
#undef PRESS_READ
  return p;
}
} // namespace massage_task
