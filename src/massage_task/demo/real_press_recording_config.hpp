#ifndef MASSAGE_TASK__REAL_PRESS_RECORDING_CONFIG_HPP_
#define MASSAGE_TASK__REAL_PRESS_RECORDING_CONFIG_HPP_

#include "massage_task/press_trial_recorder.hpp"
#include "rclcpp/rclcpp.hpp"
#include <string>

namespace massage_task::real
{
inline PressRecordingConfig load_real_press_recording_config(const rclcpp::Node &node)
{
  PressRecordingConfig config;
  config.required = true;
  // The real node automatically declares YAML overrides. Read them without
  // declaring them again; absent paths remain invalid at recorder begin().
  node.get_parameter_or("press_recording.root", config.root, std::string{});
  node.get_parameter_or("press_recording.context_file", config.context_file, std::string{});
  node.get_parameter_or("press_recording.session_id", config.session_id, std::string{});
  node.get_parameter_or("press_recording.wrench_topics", config.wrench_topics, config.wrench_topics);
  node.get_parameter_or("press_recording.wrench_processing", config.wrench_processing, config.wrench_processing);
  node.get_parameter_or("press_recording.wrench_parents", config.wrench_parents, config.wrench_parents);
  node.get_parameter_or("press_recording.selected_force_min_N", config.selected_force_min_N, -30.0);
  node.get_parameter_or("press_recording.selected_force_max_N", config.selected_force_max_N, 30.0);
  if (config.wrench_topics.size()!=config.wrench_processing.size() ||
      config.wrench_topics.size()!=config.wrench_parents.size())
    throw std::invalid_argument("press_recording wrench source descriptions must match topic count");
  return config;
}
} // namespace massage_task::real

#endif
