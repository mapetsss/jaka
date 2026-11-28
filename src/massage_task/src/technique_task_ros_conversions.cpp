/**
 * @file technique_task_ros_conversions.cpp
 * @brief 在 massage_msgs 消息与内部任务类型之间转换请求、反馈和结果。
 */

#include <cmath>
#include "massage_task/technique_task_ros_conversions.hpp"

#include <utility>

namespace massage_task
{
namespace
{

bool valid_technique(std::uint8_t value)
{
  return value <= static_cast<std::uint8_t>(
           massage_motion::TechniquePathType::kKnead);
}

bool valid_transition(std::uint8_t value)
{
  return value <= static_cast<std::uint8_t>(
           TechniqueTransitionPolicy::kRequireRelease);
}

// current的旧参数不能在按technique分支转换时被静默丢弃。
std::string current_legacy_fields_error(const massage_msgs::msg::TechniqueSegment &message)
{
  const auto &force = message.press_force;
  if (force.enabled || !force.profile_id.empty() || force.profile_revision != 0U ||
      force.target_normal_force != 0.0)
    return "current不得混用旧press_force字段";
  // push_cycles=1是现有schema默认值，仅在其余旧几何字段全零时作为中性值容忍。
  if (message.push_cycles > 1U)
    return "current的旧push_cycles仅允许中性0或schema默认1";
  for (const auto &[field, value] : std::initializer_list<std::pair<const char *, double>>{
       {"push_direction_x", message.push_direction_x}, {"push_direction_y", message.push_direction_y},
       {"push_length", message.push_length}, {"push_speed", message.push_speed},
       {"push_sample_period", message.push_sample_period}, {"push_maximum_speed", message.push_maximum_speed},
       {"press_stroke", message.press_stroke}, {"press_hold_duration", message.press_hold_duration},
       {"press_cycle_duration", message.press_cycle_duration}, {"press_cycles", message.press_cycles},
       {"press_sample_period", message.press_sample_period}, {"press_maximum_speed", message.press_maximum_speed},
       {"knead_initial_direction_x", message.knead_initial_direction_x},
       {"knead_initial_direction_y", message.knead_initial_direction_y}, {"knead_radius", message.knead_radius},
       {"knead_cycle_duration", message.knead_cycle_duration}, {"knead_cycles", message.knead_cycles},
       {"knead_sample_period", message.knead_sample_period}, {"knead_maximum_speed", message.knead_maximum_speed},
       {"knead_profile_version", message.knead_profile_version},
       {"knead_peak_speed_m_s", message.knead_peak_speed_m_s},
       {"knead_ramp_duration_s", message.knead_ramp_duration_s},
       {"knead_action_duration_s", message.knead_action_duration_s}})
    if (value != 0.0)
      return std::string("current的无关旧字段必须为0: ") + field;
  return {};
}

}  // 匿名命名空间

bool from_ros(
  const massage_msgs::msg::TechniqueSegment & message,
  TechniqueSegment * segment, std::string * error)
{
  if (segment == nullptr)
  {
    if (error) *error = "输出段不能为空";
    return false;
  }
  if (!valid_technique(message.technique))
  {
    if (error) *error = "ROS 消息包含未知手法类型";
    return false;
  }
  if (message.current.enabled)
  {
    const auto mixed = current_legacy_fields_error(message);
    if (!mixed.empty())
    {
      if (error) *error = mixed;
      return false;
    }
  }
  if (!std::isfinite(message.press_hold_duration) || message.press_hold_duration < 0.0 ||
    message.press_hold_duration > 5.0 ||
    (message.technique != message.TECHNIQUE_PRESS && message.press_hold_duration != 0.0))
  {
    if (error) *error = "press_hold_duration必须为0至5秒，仅按法可非零";
    return false;
  }
  if (!valid_transition(message.transition_policy))
  {
    if (error) *error = "ROS 消息包含未知段间转换策略";
    return false;
  }

  segment->segment_id = message.segment_id;
  segment->current = message.current;
  segment->press_force={message.press_force.enabled,message.press_force.profile_id,
    message.press_force.profile_revision,message.press_force.target_normal_force};
  segment->technique = static_cast<massage_motion::TechniquePathType>(
    message.technique);
  segment->work_point.target_id = message.work_point.target_id;
  segment->work_point.revision = message.work_point.revision;
  segment->work_point.position = message.work_point.position;
  segment->work_point.frame_id = message.work_point.frame_id;
  segment->work_point.stamp = message.work_point.stamp;
  segment->work_point.validity_seconds = message.work_point.validity_seconds;
  segment->work_point.source = message.work_point.source;
  segment->direction.revision = message.direction.revision;
  segment->direction.surface_normal = message.direction.surface_normal;
  segment->direction.tangent_direction = message.direction.tangent_direction;
  segment->direction.profile = message.direction.profile;
  segment->repetitions = message.repetitions;
  segment->transition_policy = static_cast<TechniqueTransitionPolicy>(
    message.transition_policy);

  switch (segment->technique)
  {
    case massage_motion::TechniquePathType::kPush:
    {
      segment->push_cycles = message.push_cycles;
      massage_motion::PushPathRequest parameters;
      parameters.direction_x = message.push_direction_x;
      parameters.direction_y = message.push_direction_y;
      parameters.length = message.push_length;
      parameters.speed = message.push_speed;
      parameters.sample_period = message.push_sample_period;
      parameters.maximum_speed = message.push_maximum_speed;
      segment->parameters = parameters;
      break;
    }
    case massage_motion::TechniquePathType::kPress:
    {
      massage_motion::PressPathRequest parameters;
      parameters.stroke = message.press_stroke;
      parameters.cycle_duration = message.press_cycle_duration;
      parameters.hold_duration = message.press_hold_duration;
      parameters.cycles = message.press_cycles;
      parameters.sample_period = message.press_sample_period;
      parameters.maximum_speed = message.press_maximum_speed;
      segment->parameters = parameters;
      break;
    }
    case massage_motion::TechniquePathType::kKnead:
    {
      massage_motion::KneadPathRequest parameters;
      parameters.initial_direction_x = message.knead_initial_direction_x;
      parameters.initial_direction_y = message.knead_initial_direction_y;
      parameters.radius = message.knead_radius;
      parameters.peak_speed_m_s = message.knead_peak_speed_m_s;
      parameters.ramp_duration_s = message.knead_ramp_duration_s;
      parameters.profile_version = message.knead_profile_version;
      parameters.action_duration_s = message.knead_action_duration_s;
      parameters.cycle_duration = message.knead_cycle_duration;
      parameters.cycles = message.knead_cycles;
      parameters.sample_period = message.knead_sample_period;
      parameters.maximum_speed = message.knead_maximum_speed;
      segment->parameters = parameters;
      break;
    }
  }
  return true;
}

bool from_ros(
  const massage_msgs::action::ExecuteTechniqueTask::Goal & message,
  TechniqueTaskRequest * request, std::string * error)
{
  if (request == nullptr)
  {
    if (error) *error = "输出任务不能为空";
    return false;
  }
  if (message.environment >
    massage_msgs::action::ExecuteTechniqueTask::Goal::ENVIRONMENT_REAL)
  {
    if (error) *error = "ROS 消息包含未知执行环境";
    return false;
  }
  if (message.execution_mode >
    massage_msgs::action::ExecuteTechniqueTask::Goal::EXECUTION_COMPLIANT_CONTACT)
  {
    if (error) *error = "ROS 消息包含未知执行模式";
    return false;
  }

  TechniqueTaskRequest converted;
  converted.task_id = message.task_id;
  converted.revision = message.revision;
  converted.environment = message.environment ==
    massage_msgs::action::ExecuteTechniqueTask::Goal::ENVIRONMENT_REAL ?
    TechniqueTaskEnvironment::kReal : TechniqueTaskEnvironment::kSimulation;
  converted.execution_mode = static_cast<TechniqueTaskExecutionMode>(
    message.execution_mode);
  converted.execute = message.execute;
  converted.parameters_confirmed = message.parameters_confirmed;
  converted.segments.reserve(message.segments.size());
  for (const auto & segment_message : message.segments)
  {
    TechniqueSegment segment;
    if (!from_ros(segment_message, &segment, error)) return false;
    converted.segments.push_back(std::move(segment));
  }
  *request = std::move(converted);
  return true;
}

massage_msgs::msg::TechniqueSegment to_ros(const TechniqueSegment & segment)
{
  massage_msgs::msg::TechniqueSegment message;
  message.segment_id = segment.segment_id;
  message.current = segment.current;
  message.press_force.enabled=segment.press_force.enabled;
  message.press_force.profile_id=segment.press_force.profile_id;
  message.press_force.profile_revision=segment.press_force.profile_revision;
  message.press_force.target_normal_force=segment.press_force.target_normal_force;
  message.technique = static_cast<std::uint8_t>(segment.technique);
  message.work_point.target_id = segment.work_point.target_id;
  message.work_point.revision = segment.work_point.revision;
  message.work_point.position = segment.work_point.position;
  message.work_point.frame_id = segment.work_point.frame_id;
  message.work_point.stamp = segment.work_point.stamp;
  message.work_point.validity_seconds = segment.work_point.validity_seconds;
  message.work_point.source = segment.work_point.source;
  message.direction.revision = segment.direction.revision;
  message.direction.surface_normal = segment.direction.surface_normal;
  message.direction.tangent_direction = segment.direction.tangent_direction;
  message.direction.profile = segment.direction.profile;
  message.repetitions = static_cast<std::uint32_t>(segment.repetitions);
  message.transition_policy = static_cast<std::uint8_t>(segment.transition_policy);

  if (segment.current.enabled)
    return message;

  switch (segment.technique)
  {
    case massage_motion::TechniquePathType::kPush:
    {
      message.push_cycles = static_cast<std::uint32_t>(segment.push_cycles);
      const auto & parameters = std::get<massage_motion::PushPathRequest>(
        segment.parameters);
      message.push_direction_x = parameters.direction_x;
      message.push_direction_y = parameters.direction_y;
      message.push_length = parameters.length;
      message.push_speed = parameters.speed;
      message.push_sample_period = parameters.sample_period;
      message.push_maximum_speed = parameters.maximum_speed;
      break;
    }
    case massage_motion::TechniquePathType::kPress:
    {
      const auto & parameters = std::get<massage_motion::PressPathRequest>(
        segment.parameters);
      message.press_stroke = parameters.stroke;
      message.press_cycle_duration = parameters.cycle_duration;
      message.press_hold_duration = parameters.hold_duration;
      message.press_cycles = static_cast<std::uint32_t>(parameters.cycles);
      message.press_sample_period = parameters.sample_period;
      message.press_maximum_speed = parameters.maximum_speed;
      break;
    }
    case massage_motion::TechniquePathType::kKnead:
    {
      const auto & parameters = std::get<massage_motion::KneadPathRequest>(
        segment.parameters);
      message.knead_initial_direction_x = parameters.initial_direction_x;
      message.knead_initial_direction_y = parameters.initial_direction_y;
      message.knead_radius = parameters.radius;
      message.knead_peak_speed_m_s = parameters.peak_speed_m_s;
      message.knead_ramp_duration_s = parameters.ramp_duration_s;
      message.knead_profile_version = parameters.profile_version;
      message.knead_action_duration_s = parameters.action_duration_s;
      message.knead_cycle_duration = parameters.cycle_duration;
      message.knead_cycles = static_cast<std::uint32_t>(parameters.cycles);
      message.knead_sample_period = parameters.sample_period;
      message.knead_maximum_speed = parameters.maximum_speed;
      break;
    }
  }
  return message;
}

massage_msgs::action::ExecuteTechniqueTask::Feedback to_ros(
  const TechniqueTaskFeedback & feedback)
{
  massage_msgs::action::ExecuteTechniqueTask::Feedback message;
  message.phase = static_cast<std::uint8_t>(feedback.phase);
  message.contact=feedback.contact;
  message.task_id = feedback.task_id;
  message.task_revision = feedback.task_revision;
  message.current_segment_index = static_cast<std::uint32_t>(
    feedback.current_segment_index);
  message.current_segment_id = feedback.current_segment_id;
  message.current_repetition = static_cast<std::uint32_t>(
    feedback.current_repetition);
  message.completed_cycles = static_cast<std::uint32_t>(feedback.completed_cycles);
  message.total_cycles = static_cast<std::uint32_t>(feedback.total_cycles);
  message.cycle_progress_known = feedback.cycle_progress_known;
  message.completed_segments = static_cast<std::uint32_t>(
    feedback.completed_segments);
  message.stop_confirmed = feedback.stop_confirmed;
  message.recovery_confirmed = feedback.recovery_confirmed;
  message.message = feedback.message;
  return message;
}

massage_msgs::action::ExecuteTechniqueTask::Result to_ros(
  const TechniqueTaskResult & result)
{
  massage_msgs::action::ExecuteTechniqueTask::Result message;
  message.success = result.success;
  message.contact=result.contact;
  message.final_phase = static_cast<std::uint8_t>(result.final_phase);
  message.task_id = result.task_id;
  message.task_revision = result.task_revision;
  message.completed_segments = static_cast<std::uint32_t>(result.completed_segments);
  message.completed_repetitions = static_cast<std::uint32_t>(
    result.completed_repetitions);
  message.completed_cycles = static_cast<std::uint32_t>(result.completed_cycles);
  message.planned_cycles = static_cast<std::uint32_t>(result.planned_cycles);
  message.stop_confirmed = result.stop_confirmed;
  message.recovery_confirmed = result.recovery_confirmed;
  message.recovery_required = result.recovery_required;
  message.message = result.message;
  return message;
}

}  // 命名空间 massage_task
