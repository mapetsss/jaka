/**
 * @file technique_task_validator.cpp
 * @brief 校验组合任务的身份、手法参数、方向、周期及执行模式约束。
 */

#include "massage_task/technique_task_validator.hpp"
#include "massage_msgs/current_technique_schedule.hpp"
#include "validation_support.hpp"
#include "massage_task/technique_motion_limits.hpp"
#include "massage_task/current_technique.hpp"

#include <cmath>
#include <sstream>
#include <unordered_set>

namespace massage_task
{
namespace
{

constexpr double kMinimumNorm = 1.0e-9;
constexpr double kOrthogonalityTolerance = 1.0e-6;
constexpr std::size_t kMaximumSegments = 64U;
constexpr std::size_t kMaximumRepetitions = 100U;
constexpr std::size_t kMaximumCycles = 20U;
constexpr std::size_t kMaximumCycleWorkload = 256U;

bool finite(double value)
{
  return std::isfinite(value);
}

bool finite_point(const geometry_msgs::msg::Point & point)
{
  return finite(point.x) && finite(point.y) && finite(point.z);
}

bool finite_vector(const geometry_msgs::msg::Vector3 & value)
{
  return finite(value.x) && finite(value.y) && finite(value.z);
}

double norm(const geometry_msgs::msg::Vector3 & value)
{
  return std::sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
}

double dot(
  const geometry_msgs::msg::Vector3 & left,
  const geometry_msgs::msg::Vector3 & right)
{
  return left.x * right.x + left.y * right.y + left.z * right.z;
}

bool approximately(
  const geometry_msgs::msg::Vector3 & value, double x, double y, double z)
{
  return std::abs(value.x - x) <= kOrthogonalityTolerance &&
         std::abs(value.y - y) <= kOrthogonalityTolerance &&
         std::abs(value.z - z) <= kOrthogonalityTolerance;
}

void add_issue(
  TechniqueTaskValidationResult & result,
  TechniqueTaskValidationCode code,
  const std::string & segment_id,
  const std::string & message)
{
  result.issues.push_back({code, segment_id, message});
}

void validate_parameters(
  const TechniqueSegment & segment, TechniqueTaskValidationResult & result)
{
  // 组合输入保留多问题收集语义；参数类型不匹配时先返回，防止解引用空 variant。
  const auto add_invalid = [&](const std::string & message) {
    if (!message.empty())
      add_issue(result, TechniqueTaskValidationCode::kInvalidTechniqueParameter,
        segment.segment_id, message);
  };
  const auto positive = [&](const char * field, double value, const char * unit) {
    add_invalid(detail::positive_value_error(field, value, unit));
  };
  const auto range = [&](const char * field, double value, double low, double high, const char * unit = "") {
    add_invalid(detail::range_error(field, value, low, high, unit));
  };
  const auto zero = [&](const char * field, double value) {
    if (value != 0)
      add_invalid(detail::invalid_value(field, value, "力控启用时必须为 0，由 profile 限定接触运动"));
  };
  const auto & force = segment.press_force;
  if (segment.current.enabled)
  {
    const auto error = validate_current_request(current_request("validation", 1U,
        segment.technique, segment.current), true);
    if (!error.empty())
      add_invalid(error);
    if (segment.repetitions != 1U)
      add_invalid("当前位置手法 repetitions 必须为 1，次数由 current 频率/时间或旧 cycles 决定");
    if (force.enabled || !force.profile_id.empty() || force.profile_revision != 0U ||
        force.target_normal_force != 0.0)
      add_invalid("当前位置手法不得混用旧 press_force 请求");
    return;
  }
  if (force.enabled)
  {
    const auto * parameters = std::get_if<massage_motion::PressPathRequest>(&segment.parameters);
    if (segment.technique != massage_motion::TechniquePathType::kPress || !parameters)
    {
      add_issue(result, TechniqueTaskValidationCode::kTechniqueParameterMismatch,
        segment.segment_id, "接触按法必须使用 kPress 和 PressPathRequest");
      return;
    }
    if (force.profile_id.empty())
      add_invalid("press_force.profile_id 不能为空");
    if (force.profile_revision == 0)
      add_invalid("press_force.profile_revision 必须大于 0");
    positive("press_force.target_normal_force", force.target_normal_force, "N");
    zero("press.stroke", parameters->stroke);
    zero("press.cycle_duration", parameters->cycle_duration);
    zero("press.sample_period", parameters->sample_period);
    zero("press.maximum_speed", parameters->maximum_speed);
    range("press.hold_duration", parameters->hold_duration, 0, 5, "s");
    range("press.cycles", parameters->cycles, 1, kMaximumCycles);
    range("repetitions", segment.repetitions, 1, 1);
    return;
  }
  if (!force.profile_id.empty())
    add_invalid("禁用力控时 press_force.profile_id 必须为空");
  if (force.profile_revision != 0)
    add_invalid("禁用力控时 press_force.profile_revision 必须为 0");
  if (force.target_normal_force != 0)
    add_invalid("禁用力控时 press_force.target_normal_force 必须为 0");
  const auto limits = technique_motion_limits(segment.technique);
  switch (segment.technique)
  {
    case massage_motion::TechniquePathType::kPush:
    {
      const auto * parameters = std::get_if<massage_motion::PushPathRequest>(&segment.parameters);
      if (!parameters)
      {
        add_issue(result, TechniqueTaskValidationCode::kTechniqueParameterMismatch,
          segment.segment_id, "推法段必须携带 PushPathRequest");
        return;
      }
      range("push_cycles", segment.push_cycles, 1, kMaximumCycles);
      if (!finite(parameters->direction_x) || !finite(parameters->direction_y) ||
        std::hypot(parameters->direction_x, parameters->direction_y) <= kMinimumNorm)
        add_invalid("push.direction 必须为有限向量且长度大于 1e-9");
      positive("push.length", parameters->length, "m");
      positive("push.speed", parameters->speed, "m/s");
      if (parameters->speed > parameters->maximum_speed)
        add_invalid(detail::relation_error("push.speed <= push.maximum_speed",
          parameters->speed, parameters->maximum_speed, "m/s"));
      positive("push.sample_period", parameters->sample_period, "s");
      positive("push.maximum_speed", parameters->maximum_speed, "m/s");
      if (parameters->maximum_speed > limits.maximum_speed_m_s)
        add_invalid(detail::relation_error("push.maximum_speed <= 手法速度上限",
          parameters->maximum_speed, limits.maximum_speed_m_s, "m/s"));
      break;
    }
    case massage_motion::TechniquePathType::kPress:
    {
      const auto * parameters = std::get_if<massage_motion::PressPathRequest>(&segment.parameters);
      if (!parameters)
      {
        add_issue(result, TechniqueTaskValidationCode::kTechniqueParameterMismatch,
          segment.segment_id, "按法段必须携带 PressPathRequest");
        return;
      }
      range("press.hold_duration", parameters->hold_duration, 0, 5, "s");
      positive("press.stroke", parameters->stroke, "m");
      positive("press.cycle_duration", parameters->cycle_duration, "s");
      range("press.cycles", parameters->cycles, 1, kMaximumCycles);
      positive("press.sample_period", parameters->sample_period, "s");
      positive("press.maximum_speed", parameters->maximum_speed, "m/s");
      if (parameters->maximum_speed > limits.maximum_speed_m_s)
        add_invalid(detail::relation_error("press.maximum_speed <= 手法速度上限",
          parameters->maximum_speed, limits.maximum_speed_m_s, "m/s"));
      break;
    }
    case massage_motion::TechniquePathType::kKnead:
    {
      const auto * parameters = std::get_if<massage_motion::KneadPathRequest>(&segment.parameters);
      if (!parameters)
      {
        add_issue(result, TechniqueTaskValidationCode::kTechniqueParameterMismatch,
          segment.segment_id, "揉法段必须携带 KneadPathRequest");
        return;
      }
      if (!finite(parameters->initial_direction_x) || !finite(parameters->initial_direction_y) ||
        std::hypot(parameters->initial_direction_x, parameters->initial_direction_y) <= kMinimumNorm)
        add_invalid("knead.initial_direction 必须为有限向量且长度大于 1e-9");
      positive("knead.radius", parameters->radius, "m");
      try {
        if (massage_msgs::knead::check_profile_fields(parameters->profile_version,
            parameters->peak_speed_m_s, parameters->ramp_duration_s,
            parameters->cycle_duration, parameters->action_duration_s)) {
          const auto profile = massage_msgs::knead::make_profile(parameters->radius,
            parameters->peak_speed_m_s, parameters->ramp_duration_s,
            static_cast<std::uint32_t>(parameters->cycles),
            parameters->maximum_speed, limits.maximum_acceleration_m_s2);
          massage_msgs::knead::check_action_duration(profile, parameters->action_duration_s);
        }
      } catch (const std::exception & e) {add_invalid(e.what());}
      range("knead.cycles", parameters->cycles, 1, kMaximumCycles);
      positive("knead.sample_period", parameters->sample_period, "s");
      positive("knead.maximum_speed", parameters->maximum_speed, "m/s");
      if (parameters->maximum_speed > limits.maximum_speed_m_s)
        add_invalid(detail::relation_error("knead.maximum_speed <= 手法速度上限",
          parameters->maximum_speed, limits.maximum_speed_m_s, "m/s"));
      break;
    }
    default:
      add_issue(result, TechniqueTaskValidationCode::kTechniqueParameterMismatch,
        segment.segment_id, "不支持的手法类型");
      break;
  }
}

}  // 匿名命名空间

std::string TechniqueTaskValidationResult::message() const
{
  if (valid)
    return "任务输入有效";
  std::ostringstream stream;
  stream << "任务输入无效";
  for (const auto & issue : issues)
  {
    stream << "; ";
    if (!issue.segment_id.empty())
      stream << "segment=" << issue.segment_id << ": ";
    stream << issue.message;
  }
  return stream.str();
}

std::string work_point_time_error(const WorkPoint & point, rclcpp::Clock & clock)
{
  if (!std::isfinite(point.validity_seconds) || point.validity_seconds < 0.0)
    return "工作点有效期必须是非负有限值";
  if (point.stamp.sec < 0 || point.stamp.nanosec >= 1000000000U)
    return "工作点时间戳非法";
  if (point.validity_seconds == 0.0) return {};
  if (point.stamp.sec == 0 && point.stamp.nanosec == 0U)
    return "设置有效期时必须提供时间戳";
  const double age = (clock.now() - rclcpp::Time(point.stamp, clock.get_clock_type())).seconds();
  if (age < -0.25) return "工作点时间戳来自未来";
  if (age > point.validity_seconds) return "工作点已过期";
  return {};
}

TechniqueTaskValidationResult validate_technique_task(
  const TechniqueTaskRequest & request, rclcpp::Clock * clock,
  std::size_t first_time_checked_segment)
{
  rclcpp::Clock system_clock(RCL_SYSTEM_TIME);
  auto & time_source = clock ? *clock : system_clock;
  TechniqueTaskValidationResult result;
  if (request.task_id.empty())
  {
    add_issue(result, TechniqueTaskValidationCode::kEmptyTaskId, "", "任务 ID 不能为空");
  }
  if (request.segments.empty() && request.execution_mode == TechniqueTaskExecutionMode::kPlanOnly)
  {
    add_issue(result, TechniqueTaskValidationCode::kEmptySegments, "", "任务段列表不能为空");
  }
  if (request.segments.size() > kMaximumSegments)
  {
    add_issue(
      result, TechniqueTaskValidationCode::kTooManySegments, "",
      "任务段数量超过首版上限");
  }
  if (request.environment == TechniqueTaskEnvironment::kReal &&
    request.execution_mode != TechniqueTaskExecutionMode::kPlanOnly &&
    (!request.execute || !request.parameters_confirmed))
  {
    add_issue(
      result, TechniqueTaskValidationCode::kAuthorizationRequired, "",
      "真机执行必须同时确认 execute 和 parameters_confirmed");
  }
  if (request.execution_mode != TechniqueTaskExecutionMode::kPlanOnly &&
    !request.execute)
  {
    add_issue(
      result, TechniqueTaskValidationCode::kInvalidExecutionMode, "",
      "非只规划模式必须显式 execute=true");
  }

  std::unordered_set<std::string> segment_ids;
  std::size_t total_cycle_workload = 0U;
  bool uses_multiple_cycles = false;
  std::size_t time_checked_index = 0U;
  for (const auto & segment : request.segments)
  {
    if (segment.segment_id.empty())
    {
      add_issue(
        result, TechniqueTaskValidationCode::kInvalidSegmentId, "",
        "段 ID 不能为空");
    }
    else if (!segment_ids.insert(segment.segment_id).second)
    {
      add_issue(
        result, TechniqueTaskValidationCode::kDuplicateSegmentId,
        segment.segment_id, "段 ID 重复");
    }
    if (segment.work_point.target_id.empty() ||
      !finite_point(segment.work_point.position))
    {
      add_issue(
        result, TechniqueTaskValidationCode::kInvalidWorkPoint,
        segment.segment_id, "工作点必须有目标 ID 且坐标有限");
    }
    const auto time_error = time_checked_index++ >= first_time_checked_segment ?
      work_point_time_error(segment.work_point, time_source) : std::string{};
    if (!time_error.empty())
      add_issue(result, TechniqueTaskValidationCode::kInvalidWorkPoint, segment.segment_id, time_error);
    if (segment.work_point.frame_id != "world")
    {
      add_issue(
        result, TechniqueTaskValidationCode::kUnsupportedFrame,
        segment.segment_id, "首版工作点只接受 world 坐标系");
    }
    if (!finite_vector(segment.direction.surface_normal) ||
      !finite_vector(segment.direction.tangent_direction) ||
      norm(segment.direction.surface_normal) <= kMinimumNorm ||
      norm(segment.direction.tangent_direction) <= kMinimumNorm ||
      std::abs(dot(
        segment.direction.surface_normal, segment.direction.tangent_direction)) >
      kOrthogonalityTolerance)
    {
      add_issue(
        result, TechniqueTaskValidationCode::kInvalidDirection,
        segment.segment_id, "法向和切向必须是有限、非零且正交的向量");
    }
    if (!segment.current.enabled && (segment.direction.profile != "world_z_y" ||
      !approximately(segment.direction.surface_normal, 0.0, 0.0, 1.0) ||
      !approximately(segment.direction.tangent_direction, 0.0, 1.0, 0.0)))
    {
      add_issue(
        result, TechniqueTaskValidationCode::kUnsupportedDirectionProfile,
        segment.segment_id,
        "首版仅支持 world +Z 法向和 world +Y 切向配置");
    }
    if (segment.repetitions == 0U || segment.repetitions > kMaximumRepetitions)
    {
      add_issue(
        result, TechniqueTaskValidationCode::kInvalidRepetitionCount,
        segment.segment_id, "段重复次数超出首版范围");
    }
    std::size_t cycles = 1U;
    if (segment.current.enabled)
      cycles = massage_msgs::current_technique::cadence_requested(
          segment.current.frequency_per_min, segment.current.run_duration_s) ?
          massage_msgs::current_technique::schedule(segment.current.frequency_per_min,
              segment.current.run_duration_s).cycles : segment.current.cycles;
    else if (segment.technique == massage_motion::TechniquePathType::kPush)
      cycles = segment.push_cycles;
    else if (const auto * press = std::get_if<massage_motion::PressPathRequest>(
        &segment.parameters))
      cycles = press->cycles;
    else if (const auto * knead = std::get_if<massage_motion::KneadPathRequest>(
        &segment.parameters))
      cycles = knead->cycles;
    if (cycles > 1U)
    {
      uses_multiple_cycles = true;
      if (segment.repetitions != 1U)
        add_issue(result, TechniqueTaskValidationCode::kInvalidRepetitionCount,
          segment.segment_id, "段内多周期要求段重复次数为 1");
    }
    total_cycle_workload += segment.repetitions * cycles;
    if (request.execution_mode == TechniqueTaskExecutionMode::kCompliantContact &&
      segment.transition_policy == TechniqueTransitionPolicy::kDirectFreeSpace)
    {
      add_issue(
        result, TechniqueTaskValidationCode::kInvalidExecutionMode,
        segment.segment_id, "接触模式不允许直接自由空间转换");
    }
    const bool contact = request.execution_mode == TechniqueTaskExecutionMode::kCompliantContact;
    if (segment.current.enabled && !contact)
      add_issue(result, TechniqueTaskValidationCode::kInvalidExecutionMode, segment.segment_id,
        "当前位置手法仅允许显式接触模式，不使用旧位置轨迹或预规划缓存");
    if ((contact && !segment.press_force.enabled && !segment.current.enabled) ||
      (segment.press_force.enabled && (request.execution_mode == TechniqueTaskExecutionMode::kFreeSpace ||
      request.segments.size() != 1 || segment.repetitions != 1 ||
      segment.transition_policy == TechniqueTransitionPolicy::kDirectFreeSpace)))
      add_issue(result, TechniqueTaskValidationCode::kInvalidExecutionMode, segment.segment_id,
        "首版接触仅允许一个显式力控按法段，禁止混用自由空间转换");
    validate_parameters(segment, result);
  }
  if (uses_multiple_cycles && total_cycle_workload > kMaximumCycleWorkload)
    add_issue(result, TechniqueTaskValidationCode::kInvalidRepetitionCount,
      "", "段内周期任务总工作量超过 256");

  result.valid = result.issues.empty();
  return result;
}

}  // 命名空间 massage_task
