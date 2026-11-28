#ifndef MASSAGE_TASK_CLIENT__MANUAL_SEGMENT_INPUT_HPP_
#define MASSAGE_TASK_CLIENT__MANUAL_SEGMENT_INPUT_HPP_

#include <cstdint>
#include <string>
#include "massage_msgs/knead_profile.hpp"
#include "massage_msgs/msg/technique_segment.hpp"

// Private input preparation: units are world/metres and cycles are per segment.
// No ROS runtime, planner, driver or hardware session is created here.
namespace massage_task_client::manual_input
{
std::uint64_t parse_uint64(const std::string &value, const char *name);
double parse_double(const std::string &value, const char *name);
massage_msgs::msg::TechniqueSegment parse_segment(const std::string &specification,
    const massage_msgs::knead::Defaults & defaults = {});
massage_msgs::msg::TechniqueSegment parse_current_segment(const std::string &specification);
massage_msgs::msg::TechniqueSegment parse_force_segment(
    const std::string &specification, const std::string &profile_id,
    std::uint64_t profile_revision);
}  // namespace massage_task_client::manual_input
#endif
