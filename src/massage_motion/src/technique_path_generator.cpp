#include "massage_motion/technique_path_generator.hpp"
#include "massage_motion/validation_checks.hpp"

#include <cmath>
#include <algorithm>
#include <cstddef>
#include <limits>
#include <sstream>
#include <utility>

namespace massage_motion
{
namespace
{

constexpr double kDirectionEpsilon = 1.0e-12;
constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kMaximumPathPoints = 100000U;
struct PositiveParameter {const char * name; double value; const char * unit;};

bool finite_pose(const geometry_msgs::msg::Pose & pose)
{
  return std::isfinite(pose.position.x) &&
         std::isfinite(pose.position.y) &&
         std::isfinite(pose.position.z) &&
         std::isfinite(pose.orientation.x) &&
         std::isfinite(pose.orientation.y) &&
         std::isfinite(pose.orientation.z) &&
         std::isfinite(pose.orientation.w);
}

bool unit_quaternion(const geometry_msgs::msg::Quaternion & orientation)
{
  return detail::check_quaternion(orientation, "orientation").empty();
}

TechniquePathResult invalid_result(
  TechniquePathError error, const std::string & message)
{
  TechniquePathResult result;
  result.error = error;
  result.message = message;
  return result;
}

bool valid_sampling_request(
  double duration, double sample_period, double maximum_speed,
  double nominal_speed, std::size_t & segment_count)
{
  if (!std::isfinite(duration) || duration <= 0.0 ||
    !std::isfinite(sample_period) || sample_period <= 0.0 ||
    !std::isfinite(maximum_speed) || maximum_speed <= 0.0 ||
    !std::isfinite(nominal_speed) || nominal_speed < 0.0 ||
    nominal_speed > maximum_speed)
  {
    return false;
  }
  const double raw_segment_count = std::ceil(duration / sample_period);
  if (!std::isfinite(raw_segment_count) || raw_segment_count < 1.0 ||
    raw_segment_count > static_cast<double>(kMaximumPathPoints - 1U))
  {
    return false;
  }
  segment_count = static_cast<std::size_t>(raw_segment_count);
  return true;
}

std::string sampling_diagnostic(
  const std::string & technique, double duration, double sample_period,
  double nominal_speed, double maximum_speed)
{
  const double raw_segments =
    sample_period > 0.0 ? std::ceil(duration / sample_period) :
    std::numeric_limits<double>::quiet_NaN();
  std::ostringstream message;
  message << technique << "采样校验失败: duration=" << duration
          << " s, sample_period=" << sample_period
          << " s, nominal_speed=" << nominal_speed
          << " m/s, maximum_speed=" << maximum_speed
          << " m/s, raw_segments=" << raw_segments
          << ", maximum_segments=" << (kMaximumPathPoints - 1U);
  return message.str();
}

}  // namespace

TechniquePathResult TechniquePathGenerator::generate_push(
  const PushPathRequest & request)
{
  if (request.start_pose.header.frame_id.empty())
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest, "推法起点必须包含参考坐标系");
  }
  if (!finite_pose(request.start_pose.pose) ||
    !unit_quaternion(request.start_pose.pose.orientation))
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest, "推法起点位姿必须有限且四元数为单位四元数");
  }
  if (!std::isfinite(request.direction_x) ||
    !std::isfinite(request.direction_y))
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest, "推法 XY 方向必须是有限数值");
  }

  const double direction_norm = std::hypot(
    request.direction_x, request.direction_y);
  if (!std::isfinite(direction_norm) || direction_norm <= kDirectionEpsilon)
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest, "推法 XY 方向不能为零向量");
  }
  for (const auto & parameter : {PositiveParameter{"length", request.length, "m"},
      {"speed", request.speed, "m/s"}, {"sample_period", request.sample_period, "s"}, {"maximum_speed", request.maximum_speed, "m/s"}}) {
    if (!std::isfinite(parameter.value) || parameter.value <= 0.0)
      return invalid_result(TechniquePathError::kInvalidRequest,
        "push." + std::string(parameter.name) + "=" + detail::number(parameter.value) + " " + parameter.unit + " required finite >0");
  }

  if (request.speed > request.maximum_speed)
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest, "推法名义速度超过速度上限");
  }

  const double duration = request.length / request.speed;
  const double raw_segment_count = std::ceil(duration / request.sample_period);
  if (!std::isfinite(duration) || duration <= 0.0 ||
    !std::isfinite(raw_segment_count) || raw_segment_count < 1.0)
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest, "推法持续时间或采样数量无效");
  }
  if (raw_segment_count > static_cast<double>(kMaximumPathPoints - 1U))
  {
    return invalid_result(
      TechniquePathError::kPathTooLarge, "推法采样点数量超过离线路径上限");
  }

  const auto segment_count = static_cast<std::size_t>(raw_segment_count);
  const double segment_duration = duration / static_cast<double>(segment_count);
  const double unit_x = request.direction_x / direction_norm;
  const double unit_y = request.direction_y / direction_norm;

  TechniquePathResult result;
  result.path.type = TechniquePathType::kPush;
  result.path.reference_frame = request.start_pose.header.frame_id;
  result.path.reference_stamp = request.start_pose.header.stamp;
  result.path.duration = duration;
  result.path.nominal_speed = request.speed;
  result.path.points.reserve(segment_count + 1U);

  for (std::size_t index = 0; index <= segment_count; ++index)
  {
    const double progress =
      static_cast<double>(index) / static_cast<double>(segment_count);
    TechniquePathPoint point;
    point.pose = request.start_pose.pose;
    point.pose.position.x += unit_x * request.length * progress;
    point.pose.position.y += unit_y * request.length * progress;
    point.time_from_start = segment_duration * static_cast<double>(index);
    if (!finite_pose(point.pose) || !std::isfinite(point.time_from_start))
      return invalid_result(TechniquePathError::kInvalidRequest,
        "technique=" + to_string(result.path.type) + " point=" + std::to_string(index) + " generated pose/time overflow");
    result.path.points.push_back(point);
  }

  result.success = true;
  result.error = TechniquePathError::kNone;
  result.message = "参考系 XY 直线推法路径生成成功";
  return result;
}

TechniquePathResult TechniquePathGenerator::generate_press(
  const PressPathRequest & request)
{
  if (request.contact_pose.header.frame_id.empty() ||
    !finite_pose(request.contact_pose.pose) ||
    !unit_quaternion(request.contact_pose.pose.orientation))
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest,
      "按法接触基准必须包含参考系、有限位姿和单位四元数");
  }
  const double normal_norm = std::sqrt(
    request.surface_normal_x * request.surface_normal_x +
    request.surface_normal_y * request.surface_normal_y +
    request.surface_normal_z * request.surface_normal_z);
  if (!std::isfinite(normal_norm) || normal_norm <= kDirectionEpsilon)
    return invalid_result(TechniquePathError::kInvalidRequest, "press.surface_normal norm=" + detail::number(normal_norm) + " required finite >0");
  if (!std::isfinite(request.hold_duration) || request.hold_duration < 0.0 || request.hold_duration > 5.0)
    return invalid_result(TechniquePathError::kInvalidRequest, "press.hold_duration=" + detail::number(request.hold_duration) + " s required [0,5]");
  for (const auto & parameter : {PositiveParameter{"stroke", request.stroke, "m"}, {"cycle_duration", request.cycle_duration, "s"}}) {
    if (!std::isfinite(parameter.value) || parameter.value <= 0.0)
      return invalid_result(TechniquePathError::kInvalidRequest, "press." + std::string(parameter.name) + "=" + detail::number(parameter.value) + " " + parameter.unit + " required finite >0");
  }
  if (request.cycles == 0U) return invalid_result(TechniquePathError::kInvalidRequest, "press.cycles=0 required >0");

  const double duration = request.cycle_duration *
    static_cast<double>(request.cycles);
  const double nominal_speed = kPi * request.stroke / request.cycle_duration;
  std::size_t segment_count = 0U;
  if (!valid_sampling_request(
      duration, request.sample_period, request.maximum_speed,
      nominal_speed, segment_count))
  {
    const double raw_points = request.sample_period > 0.0 ?
      std::ceil(duration / request.sample_period) :
      std::numeric_limits<double>::quiet_NaN();
    return invalid_result(
      std::isfinite(raw_points) &&
      raw_points > static_cast<double>(kMaximumPathPoints - 1U) ?
      TechniquePathError::kPathTooLarge : TechniquePathError::kInvalidRequest,
      sampling_diagnostic(
        "按法", duration, request.sample_period, nominal_speed,
        request.maximum_speed));
  }

  // 各周期独立对齐四分之一周期采样；按压最深点和返回点不能因非整除采样被跳过。
  // 到位保持单独插入重复位置及时间，不改变上下压的名义速度。
  const auto segments_per_cycle = static_cast<std::size_t>(
    std::ceil(request.cycle_duration / request.sample_period / 4.0)) * 4U;
  if (segments_per_cycle + (request.hold_duration > 0.0 ? 1U : 0U) > (kMaximumPathPoints - 1U) / request.cycles)
  {
    return invalid_result(
      TechniquePathError::kPathTooLarge, "周期对齐后的采样点数量超过路径上限");
  }
  segment_count = segments_per_cycle * request.cycles;

  const double nx = request.surface_normal_x / normal_norm;
  const double ny = request.surface_normal_y / normal_norm;
  const double nz = request.surface_normal_z / normal_norm;
  const double segment_duration = duration / static_cast<double>(segment_count);
  TechniquePathResult result;
  result.path.type = TechniquePathType::kPress;
  result.path.reference_frame = request.contact_pose.header.frame_id;
  result.path.reference_stamp = request.contact_pose.header.stamp;
  result.path.duration = duration + request.cycles * request.hold_duration;
  result.path.press_hold_duration = request.hold_duration;
  result.path.nominal_speed = nominal_speed;
  result.path.points.reserve(segment_count + 1U + request.cycles);
  double held = 0.0;
  for (std::size_t index = 0; index <= segment_count; ++index)
  {
    const double time = segment_duration * static_cast<double>(index);
    const double phase = 2.0 * kPi * time / request.cycle_duration;
    const double displacement = 0.5 * request.stroke * (1.0 - std::cos(phase));
    TechniquePathPoint point;
    point.pose = request.contact_pose.pose;
    point.pose.position.x -= nx * displacement;
    point.pose.position.y -= ny * displacement;
    point.pose.position.z -= nz * displacement;
    point.time_from_start = time + held;
    if (!finite_pose(point.pose) || !std::isfinite(point.time_from_start))
      return invalid_result(TechniquePathError::kInvalidRequest,
        "technique=" + to_string(result.path.type) + " point=" + std::to_string(index) + " generated pose/time overflow");
    result.path.points.push_back(point);
    if (request.hold_duration > 0.0 && index % segments_per_cycle == segments_per_cycle / 2U)
    {
      result.path.holds.push_back({result.path.points.size() - 1U, request.hold_duration});
      held += request.hold_duration;
      point.time_from_start += request.hold_duration;
      if (!finite_pose(point.pose) || !std::isfinite(point.time_from_start))
      return invalid_result(TechniquePathError::kInvalidRequest,
        "technique=" + to_string(result.path.type) + " point=" + std::to_string(index) + " generated pose/time overflow");
    result.path.points.push_back(point);
    }
  }
  result.success = true;
  result.message = "接触基准内半余弦周期按法路径生成成功";
  return result;
}

TechniquePathResult TechniquePathGenerator::generate_knead(
  const KneadPathRequest & request)
{
  if (request.center_pose.header.frame_id.empty() ||
    !finite_pose(request.center_pose.pose) ||
    !unit_quaternion(request.center_pose.pose.orientation))
  {
    return invalid_result(
      TechniquePathError::kInvalidRequest,
      "揉法圆心必须包含参考系、有限位姿和单位四元数");
  }
  const double direction_norm = std::hypot(
    request.initial_direction_x, request.initial_direction_y);
  if (!std::isfinite(direction_norm) || direction_norm <= kDirectionEpsilon)
    return invalid_result(TechniquePathError::kInvalidRequest, "knead.initial_direction norm=" + detail::number(direction_norm) + " required finite >0");
  bool whole_action_profile = false;
  try
  {
    whole_action_profile = massage_msgs::knead::check_profile_fields(
      request.profile_version, request.peak_speed_m_s, request.ramp_duration_s,
      request.cycle_duration, request.action_duration_s);
  }
  catch (const std::exception & error)
  {
    return invalid_result(TechniquePathError::kInvalidRequest, error.what());
  }
  if (request.cycles < 1U || request.cycles > 20U)
    return invalid_result(TechniquePathError::kInvalidRequest, "knead.cycles required in [1,20]");
  if (whole_action_profile)
  {
    massage_msgs::knead::Profile profile{};
    try
    {
      profile = massage_msgs::knead::make_profile(request.radius, request.peak_speed_m_s,
        request.ramp_duration_s, static_cast<std::uint32_t>(request.cycles), request.maximum_speed);
      massage_msgs::knead::check_action_duration(profile, request.action_duration_s);
    }
    catch (const std::exception & error)
    {
      return invalid_result(TechniquePathError::kInvalidRequest, error.what());
    }
    if (!std::isfinite(request.sample_period) || request.sample_period < 1e-6)
      return invalid_result(TechniquePathError::kInvalidRequest,
        "knead sample_period required finite >=1 us");
    const double count = std::ceil(profile.total_duration_s / request.sample_period);
    if (!std::isfinite(count) || count < 1.0)
      return invalid_result(TechniquePathError::kInvalidRequest, "knead sample count invalid");
    // Include the two ramp transitions and every geometric quarter before allocating.
    const std::size_t quarter_count = 4U * request.cycles;
    if (count + quarter_count + 4.0 > static_cast<double>(kMaximumPathPoints))
      return invalid_result(TechniquePathError::kPathTooLarge, "knead profile sample budget exceeded");
    const auto intervals = static_cast<std::size_t>(count);
    if (profile.total_duration_s > std::numeric_limits<std::int32_t>::max())
      return invalid_result(TechniquePathError::kInvalidRequest, "knead total duration exceeds ROS time range");
    std::vector<double> times;
    times.reserve(intervals + quarter_count + 4U);
    for (std::size_t i = 0; i <= intervals; ++i)
      times.push_back(profile.total_duration_s * static_cast<double>(i) / intervals);
    times.push_back(profile.ramp_duration_s);
    times.push_back(profile.total_duration_s - profile.ramp_duration_s);
    std::vector<double> geometric_times;
    geometric_times.reserve(quarter_count + 1U);
    for (std::size_t quarter = 0U; quarter <= quarter_count; ++quarter)
    {
      const double distance = quarter == quarter_count ? profile.total_distance_m :
        profile.circumference_m * static_cast<double>(quarter) / 4.0;
      const double time = profile.time_at_distance(distance);
      geometric_times.push_back(time);
      times.push_back(time);
    }
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end(),
      [](double a, double b) {return std::abs(a - b) < 1e-10;}), times.end());
    TechniquePathResult result;
    auto & path = result.path;
    path.type = TechniquePathType::kKnead;
    path.reference_frame = request.center_pose.header.frame_id;
    path.reference_stamp = request.center_pose.header.stamp;
    path.duration = profile.total_duration_s;
    path.nominal_speed = profile.peak_speed_m_s;  // execution peak, never average
    path.knead_profile = profile;
    const double ux = request.initial_direction_x / direction_norm;
    const double uy = request.initial_direction_y / direction_norm;
    path.points.reserve(times.size());
    for (const double time : times)
    {
      // Geometric circle boundaries are continuous passing points, never time resets.
      const double angle = profile.distance(time) / request.radius;
      TechniquePathPoint point;
      point.pose = request.center_pose.pose;
      point.pose.position.x += request.radius * (ux * std::cos(angle) - uy * std::sin(angle));
      point.pose.position.y += request.radius * (uy * std::cos(angle) + ux * std::sin(angle));
      point.time_from_start = time;
      point.tangential_speed_m_s = profile.speed(time);
      if (!finite_pose(point.pose) || (!path.points.empty() &&
        std::llround(time * 1e9) <= std::llround(path.points.back().time_from_start * 1e9)))
        return invalid_result(TechniquePathError::kInvalidRequest,
          "knead pose overflow or non-increasing ROS timestamps");
      path.points.push_back(point);
    }
    std::vector<std::size_t> geometric_indices;
    geometric_indices.reserve(geometric_times.size());
    for (const double time : geometric_times)
    {
      auto at = std::lower_bound(times.begin(), times.end(), time);
      if (at == times.end() || (at != times.begin() && std::abs(*(at - 1) - time) < std::abs(*at - time)))
        --at;
      if (std::abs(*at - time) >= 1e-9)
        return invalid_result(TechniquePathError::kInvalidRequest, "knead geometric boundary missing");
      geometric_indices.push_back(static_cast<std::size_t>(at - times.begin()));
    }
    for (std::size_t cycle = 0; cycle < request.cycles; ++cycle)
    {
      std::array<std::size_t, 5> geometry{};
      for (std::size_t quarter = 0U; quarter < geometry.size(); ++quarter)
      {
        geometry[quarter] = geometric_indices[4U * cycle + quarter];
        if (quarter > 0U && geometry[quarter] <= geometry[quarter - 1U])
          return invalid_result(TechniquePathError::kInvalidRequest, "knead geometric times not distinct");
      }
      path.knead_circle_points.push_back(geometry);
    }
    result.success = true;
    result.message = "整动作首尾时间线性梯形速度积分连续圆路径生成成功";
    return result;
  }
  for (const auto & parameter : {PositiveParameter{"radius", request.radius, "m"}, {"cycle_duration", request.cycle_duration, "s"}}) {
    if (!std::isfinite(parameter.value) || parameter.value <= 0.0)
      return invalid_result(TechniquePathError::kInvalidRequest, "knead." + std::string(parameter.name) + "=" + detail::number(parameter.value) + " " + parameter.unit + " required finite >0");
  }
  if (request.cycles == 0U) return invalid_result(TechniquePathError::kInvalidRequest, "knead.cycles=0 required >0");

  const double duration = request.cycle_duration *
    static_cast<double>(request.cycles);
  const double nominal_speed = 2.0 * kPi * request.radius /
    request.cycle_duration;
  std::size_t segment_count = 0U;
  if (!valid_sampling_request(
      duration, request.sample_period, request.maximum_speed,
      nominal_speed, segment_count))
  {
    const double raw_points = request.sample_period > 0.0 ?
      std::ceil(duration / request.sample_period) :
      std::numeric_limits<double>::quiet_NaN();
    return invalid_result(
      std::isfinite(raw_points) &&
      raw_points > static_cast<double>(kMaximumPathPoints - 1U) ?
      TechniquePathError::kPathTooLarge : TechniquePathError::kInvalidRequest,
      sampling_diagnostic(
        "揉法", duration, request.sample_period, nominal_speed,
        request.maximum_speed));
  }

  // 各周期独立对齐四分之一圆周及闭合点，避免非整除采样合并多圈，造成 CIRC 退化。
  const auto segments_per_cycle = static_cast<std::size_t>(
    std::ceil(request.cycle_duration / request.sample_period / 4.0)) * 4U;
  if (segments_per_cycle > (kMaximumPathPoints - 1U) / request.cycles)
  {
    return invalid_result(
      TechniquePathError::kPathTooLarge, "周期对齐后的采样点数量超过路径上限");
  }
  segment_count = segments_per_cycle * request.cycles;

  const double ux = request.initial_direction_x / direction_norm;
  const double uy = request.initial_direction_y / direction_norm;
  const double vx = -uy;
  const double vy = ux;
  const double segment_duration = duration / static_cast<double>(segment_count);
  TechniquePathResult result;
  result.path.type = TechniquePathType::kKnead;
  result.path.reference_frame = request.center_pose.header.frame_id;
  result.path.reference_stamp = request.center_pose.header.stamp;
  result.path.duration = duration;
  result.path.nominal_speed = nominal_speed;
  result.path.points.reserve(segment_count + 1U);
  for (std::size_t index = 0; index <= segment_count; ++index)
  {
    const double time = segment_duration * static_cast<double>(index);
    const double angle = 2.0 * kPi * time / request.cycle_duration;
    TechniquePathPoint point;
    point.pose = request.center_pose.pose;
    point.pose.position.x += request.radius *
      (ux * std::cos(angle) + vx * std::sin(angle));
    point.pose.position.y += request.radius *
      (uy * std::cos(angle) + vy * std::sin(angle));
    point.time_from_start = time;
    if (!finite_pose(point.pose) || !std::isfinite(point.time_from_start))
      return invalid_result(TechniquePathError::kInvalidRequest,
        "technique=" + to_string(result.path.type) + " point=" + std::to_string(index) + " generated pose/time overflow");
    result.path.points.push_back(point);
  }
  result.success = true;
  result.message = "参考系 XY 平面闭合圆揉法路径生成成功";
  return result;
}

std::string to_string(TechniquePathType type)
{
  switch (type)
  {
    case TechniquePathType::kPush:
      return "push";
    case TechniquePathType::kPress:
      return "press";
    case TechniquePathType::kKnead:
      return "knead";
    default:
      return "unknown";
  }
}

std::string to_string(TechniquePathError error)
{
  switch (error)
  {
    case TechniquePathError::kNone:
      return "none";
    case TechniquePathError::kInvalidRequest:
      return "invalid_request";
    case TechniquePathError::kPathTooLarge:
      return "path_too_large";
    default:
      return "unknown";
  }
}

}  // namespace massage_motion
