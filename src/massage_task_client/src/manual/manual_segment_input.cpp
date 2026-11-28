#include "manual_segment_input.hpp"
#include "massage_msgs/current_technique_schedule.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace massage_task_client::manual_input
{
using Segment = massage_msgs::msg::TechniqueSegment;
namespace
{
// 当前人工入口默认推速，沿用既有配置的 112.702 mm/s。
// 数值来源为原 200 mm、每分钟 30 次、500 mm/s² 算例；当前推程为 80 mm，
// 此处不据该速度承诺当前往返频率，修改默认速度须另行确认动作参数。
constexpr double kDefaultPushSpeedMps = 0.11270166537925831;
// 按法默认峰值速度为 8 mm/s，周期时长由当前行程计算。
constexpr double kDefaultPressSpeedMps = 0.008;

std::vector<std::string> split(const std::string &value)
{
  std::vector<std::string> fields;
  std::stringstream stream(value);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}
}  // namespace

std::uint64_t parse_uint64(const std::string & value, const char * name)
{
  const auto invalid = [&]() {
    return std::invalid_argument(std::string("invalid ") + name + "='" + value +
             "': expected unsigned decimal integer within uint64 range");
  };
  if (value.empty() || !std::all_of(value.begin(), value.end(),
    [](unsigned char character) {
      return std::isdigit(character);
    }))
    throw invalid();
  try
  {
    return std::stoull(value);
  } catch (const std::exception & error)
  {
    throw std::invalid_argument(std::string(invalid().what()) + "; parser=" + error.what());
  }
}

double parse_double(const std::string & value, const char * name)
{
  try
  {
    std::size_t consumed = 0U;
    const auto result = std::stod(value, &consumed);
    if (consumed == value.size() && std::isfinite(result))
      return result;
  } catch (const std::exception & error)
  {
    throw std::invalid_argument(std::string("invalid ") + name + "='" + value +
            "': expected finite number; parser=" + error.what());
  }
  throw std::invalid_argument(std::string("invalid ") + name + "='" + value + "': expected finite number");
}

Segment parse_segment(const std::string & specification, const massage_msgs::knead::Defaults & defaults)
{
  const auto fields = split(specification);
  if (fields.size() != 6U && fields.size() != 7U)
  {
    throw std::invalid_argument("segment must be ID,TECHNIQUE,X,Y,Z,CYCLES[,HOLD_SECONDS for press]");
  }
  if (fields.size() == 7U && fields[1] != "press")
    throw std::invalid_argument("hold seconds are only accepted for press");
  Segment segment;
  if (fields.size() == 7U)
    segment.press_hold_duration = parse_double(fields[6], "hold seconds");
  segment.segment_id = fields[0];
  segment.work_point.target_id = fields[0] + "_target";
  segment.work_point.revision = 1U;
  segment.work_point.position.x = parse_double(fields[2], "x");
  segment.work_point.position.y = parse_double(fields[3], "y");
  segment.work_point.position.z = parse_double(fields[4], "z");
  segment.work_point.frame_id = "world";
  segment.work_point.source = "manual";
  segment.direction.revision = 1U;
  segment.direction.surface_normal.z = 1.0;
  segment.direction.tangent_direction.y = 1.0;
  segment.direction.profile = "world_z_y";
  const auto count = parse_uint64(fields[5], "cycles");
  if (count > std::numeric_limits<std::uint32_t>::max())
  {
    throw std::invalid_argument("cycles exceed the message field range");
  }
  // 消息字段保留协议兼容；本客户端只生成一个段内的手法周期。
  segment.repetitions = 1U;
  segment.transition_policy = Segment::TRANSITION_RETURN_TO_STANDBY;

  if (fields[1] == "push")
  {
    segment.technique = Segment::TECHNIQUE_PUSH;
    segment.push_direction_y = 1.0;
    segment.push_length = 0.08;
    segment.push_speed = kDefaultPushSpeedMps;
    segment.push_sample_period = 0.02;
    segment.push_maximum_speed = 0.5;
    segment.push_cycles = static_cast<std::uint32_t>(count);
  }
  else if (fields[1] == "press")
  {
    segment.technique = Segment::TECHNIQUE_PRESS;
    segment.press_stroke = 0.004;
    segment.press_cycle_duration =
      std::acos(-1.0) * segment.press_stroke / kDefaultPressSpeedMps;
    segment.press_cycles = static_cast<std::uint32_t>(count);
    segment.press_sample_period = 0.02;
    segment.press_maximum_speed = 0.05;
  }
  else if (fields[1] == "knead")
  {
    segment.technique = Segment::TECHNIQUE_KNEAD;
    segment.knead_initial_direction_x = 1.0;
    const auto profile = massage_msgs::knead::make_profile(
      defaults.radius_m, defaults.peak_speed_m_s, defaults.ramp_duration_s,
      static_cast<std::uint32_t>(count));
    segment.knead_radius = profile.radius_m;
    segment.knead_peak_speed_m_s = profile.peak_speed_m_s;
    segment.knead_ramp_duration_s = profile.ramp_duration_s;
    segment.knead_profile_version = massage_msgs::knead::kWholeAction;
    // The legacy period retains its per-circle meaning. Freeze the new total separately.
    segment.knead_cycle_duration = 0.0;
    segment.knead_action_duration_s = profile.total_duration_s;
    segment.knead_cycles = profile.cycles;
    segment.knead_sample_period = 0.02;
    // 绝对速度上限与目标峰速分开。
    segment.knead_maximum_speed = 0.5;
  }
  else
  {
    throw std::invalid_argument("technique must be push, press, or knead");
  }
  return segment;
}

Segment parse_current_segment(const std::string &specification)
{
  const auto fields = split(specification);
  const bool cadence = fields.size() == 8U || fields.size() == 9U;
  if ((!cadence && fields.size() != 10U) || specification.empty() || specification.back() == ',')
    throw std::invalid_argument("current-segment must be ID,TECHNIQUE,X,Y,Z,FREQUENCY_PER_MIN,RUN_SECONDS,FORCE_N[,SIZE_MM]; legacy 10-field form remains supported");
  Segment segment;
  segment.segment_id = fields[0];
  if (fields[1] == "push") segment.technique = Segment::TECHNIQUE_PUSH;
  else if (fields[1] == "press") segment.technique = Segment::TECHNIQUE_PRESS;
  else if (fields[1] == "knead") segment.technique = Segment::TECHNIQUE_KNEAD;
  else throw std::invalid_argument("current technique must be push, press, or knead");
  segment.work_point.target_id = fields[0] + "_target";
  segment.work_point.revision = 1U;
  segment.work_point.frame_id = "world";
  segment.work_point.source = "manual_current";
  segment.work_point.position.x = parse_double(fields[2], "current x");
  segment.work_point.position.y = parse_double(fields[3], "current y");
  segment.work_point.position.z = parse_double(fields[4], "current z");
  segment.direction.revision = 1U;
  segment.direction.profile = "world_z_y";
  segment.direction.surface_normal.z = 1.0;
  segment.direction.tangent_direction.y = 1.0;
  segment.repetitions = 1U;
  segment.transition_policy = Segment::TRANSITION_REQUIRE_RELEASE;
  segment.push_cycles = 0U;
  auto &current = segment.current;
  current.enabled = true;
  if (cadence)
  {
    if ((segment.technique == Segment::TECHNIQUE_PRESS) != (fields.size() == 8U))
      throw std::invalid_argument("current press takes no size; push requires stroke_mm and knead requires radius_mm");
    current.frequency_per_min = parse_double(fields[5], "current frequency_per_min");
    current.run_duration_s = parse_double(fields[6], "current run_duration_s");
    current.force_n = parse_double(fields[7], "current force_n");
    if (segment.technique == Segment::TECHNIQUE_PUSH)
      current.stroke_mm = parse_double(fields[8], "current stroke_mm");
    if (segment.technique == Segment::TECHNIQUE_KNEAD)
      current.radius_mm = parse_double(fields[8], "current radius_mm");
    const auto error = massage_msgs::current_technique::validate_cadence_parameters(current, segment.technique);
    if (!error.empty()) throw std::invalid_argument("current: " + error);
    return segment;
  }
  const auto cycles = parse_uint64(fields[5], "current cycles");
  if (cycles == 0U || cycles > 256U)
    throw std::invalid_argument("current cycles must be 1..256; site profile may impose a lower maximum");
  current.cycles = static_cast<std::uint32_t>(cycles);
  current.force_n = parse_double(fields[6], "current force N");
  current.duration_s = parse_double(fields[7], "current duration s");
  current.speed_mm_s = parse_double(fields[8], "current speed mm/s");
  current.radius_mm = parse_double(fields[9], "current radius mm");
  if (current.force_n < 0.0 || current.duration_s <= 0.0 || current.speed_mm_s <= 0.0 ||
      !std::isfinite(current.duration_s * cycles))
    throw std::invalid_argument("current requires force >=0 (0 selects configured default), finite positive duration/speed/total duration");
  if ((segment.technique == Segment::TECHNIQUE_KNEAD && current.radius_mm <= 0.0) ||
      (segment.technique != Segment::TECHNIQUE_KNEAD && current.radius_mm != 0.0))
    throw std::invalid_argument("current radius must be positive only for knead and zero for press/push");
  return segment;
}

Segment parse_force_segment(const std::string & specification, const std::string & profile_id, std::uint64_t profile_revision)
{
  const auto fields = split(specification);
  if (fields.size() != 7)
    throw std::invalid_argument("press-force-segment must be ID,X,Y,Z,FORCE_N,CYCLES,HOLD_SECONDS");
  Segment segment;
  segment.segment_id = fields[0];
  segment.technique = Segment::TECHNIQUE_PRESS;
  segment.work_point.target_id = fields[0] + "_target";
  segment.work_point.revision = 1;
  segment.work_point.frame_id = "world";
  segment.work_point.source = "manual";
  segment.work_point.position.x = parse_double(fields[1], "x");
  segment.work_point.position.y = parse_double(fields[2], "y");
  segment.work_point.position.z = parse_double(fields[3], "z");
  segment.direction.revision = 1;
  segment.direction.profile = "world_z_y";
  segment.direction.surface_normal.z = 1;
  segment.direction.tangent_direction.y = 1;
  segment.repetitions = 1;
  segment.transition_policy = Segment::TRANSITION_RETURN_TO_STANDBY;
  const auto cycles = parse_uint64(fields[5], "cycles");
  if (cycles < 1 || cycles > 20)
    throw std::invalid_argument("contact cycles must be 1..20");
  segment.press_cycles = static_cast<std::uint32_t>(cycles);
  segment.press_hold_duration = parse_double(fields[6], "hold seconds");
  segment.press_force.enabled = true;
  segment.press_force.profile_id = profile_id;
  segment.press_force.profile_revision = profile_revision;
  segment.press_force.target_normal_force = parse_double(fields[4], "target force");
  return segment;
}

}  // namespace massage_task_client::manual_input
