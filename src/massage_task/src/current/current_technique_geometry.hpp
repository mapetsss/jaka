#ifndef MASSAGE_TASK_SRC__CURRENT_TECHNIQUE_GEOMETRY_HPP_
#define MASSAGE_TASK_SRC__CURRENT_TECHNIQUE_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include "massage_task/current_technique.hpp"

namespace massage_task::current_detail
{
constexpr double kPi = 3.14159265358979323846;
inline bool cadence_requested(const CurrentTechniqueRequest &request)
{
  return request.frequency_per_min != 0.0 || request.run_duration_s != 0.0;
}
inline double requested_time(const CurrentTechniqueRequest &request)
{
  return cadence_requested(request) ? request.run_duration_s : request.cycles * request.duration_s;
}
inline double push_length(const CurrentTechniqueRequest &request, const CurrentTechniqueConfig &config)
{
  return cadence_requested(request) ? request.stroke_m : config.push_length_m;
}
inline bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}
inline geometry_msgs::msg::PoseStamped offset(const geometry_msgs::msg::PoseStamped &origin,
    const std::array<double, 3> &direction, double distance)
{
  auto pose = origin;
  pose.pose.position.x += direction[0] * distance;
  pose.pose.position.y += direction[1] * distance;
  pose.pose.position.z += direction[2] * distance;
  return pose;
}
inline std::array<double, 3> cross(const std::array<double, 3> &a,
                                  const std::array<double, 3> &b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

// 五次时间标度使阶段两端速度/加速度为零。解析上界同时约束采样点之间，
// 不把离散差分当成柜端加速度保证；后端还须确认整条路径的可执行性。
template<class PoseAt>
std::string timed_path(CurrentStagePlan &stage, const CurrentTechniqueConfig &config,
    double duration_s, double speed_limit, double first_derivative_bound,
    double second_derivative_bound, double minimum_intervals, PoseAt pose_at,
    bool adaptive = false)
{
  if (!positive(duration_s) || !positive(speed_limit))
    return "路径时长(s)和速度上限(m/s)必须为有限正数";
  const double velocity_bound = 1.875 * first_derivative_bound / duration_s;
  const double acceleration_bound =
      (3.515625 * second_derivative_bound + 5.774 * first_derivative_bound) /
      (duration_s * duration_s);
  if (velocity_bound > speed_limit || acceleration_bound > config.acceleration_m_s2)
    return "请求时长与速度/加速度上限冲突，五次时间曲线无法满足";
  // Adaptive LIN references are geometric breakpoints, not a servo sample
  // stream. Bound chord error by ||p''(s)||/(8*N^2); preserve angular resolution
  // separately for spirals. Dense time sampling would add an RPC and a
  // rest-to-rest move per sample and cannot be made faster by raising speed.
  const double chord_error = std::min(config.translation_tolerance_m,
                                      config.force_profile.position_tolerance);
  if (adaptive && !positive(chord_error)) return "adaptive path chord tolerance is unconfigured";
  const double geometry_intervals = adaptive ? std::ceil(std::sqrt(
      (3.515625 * second_derivative_bound + 5.774 * first_derivative_bound) /
      (8 * chord_error))) : 0;
  const double intervals = std::max({2.0, adaptive ? geometry_intervals :
      std::ceil(duration_s / config.sample_period_s), std::ceil(minimum_intervals)});
  const double rounded_intervals = adaptive ? 2 * std::ceil(intervals / 2) : intervals;
  if (!std::isfinite(rounded_intervals) || rounded_intervals + 1.0 > config.maximum_points)
    return "轨迹采样点超过 maximum_points 资源上限";
  stage.requested_duration_s = duration_s;
  stage.speed_limit_m_s = speed_limit;
  const auto count = static_cast<std::size_t>(rounded_intervals);
  stage.references.reserve(count + 1U);
  for (std::size_t index = 0U; index <= count; ++index)
  {
    const double s = static_cast<double>(index) / count;
    const double q = s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
    const double dq = 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration_s;
    stage.references.push_back({pose_at(q), s * duration_s, first_derivative_bound * dq});
  }
  return {};
}

inline std::string line(CurrentStagePlan &stage, const CurrentTechniqueConfig &config,
    const geometry_msgs::msg::PoseStamped &from, const geometry_msgs::msg::PoseStamped &to,
    double speed_limit)
{
  const auto &a = from.pose.position;
  const auto &b = to.pose.position;
  const double length = std::hypot(std::hypot(b.x - a.x, b.y - a.y), b.z - a.z);
  // 预留少量数值余量，生成阶段耗时独立于有效施术时长。
  const double duration = std::max(1.876 * length / speed_limit,
                                  std::sqrt(5.775 * length / config.acceleration_m_s2));
  return timed_path(stage, config, duration, speed_limit, length, 0.0, 2.0,
      [&](double q) {
        auto pose = from;
        pose.pose.position.x += q * (b.x - a.x);
        pose.pose.position.y += q * (b.y - a.y);
        pose.pose.position.z += q * (b.z - a.z);
        return pose;
      });
}

inline CurrentStagePlan load(const CurrentTechniqueRequest &request)
{
  CurrentStagePlan stage;
  stage.stage = CurrentTechniqueStage::kLoad;
  stage.speed_limit_m_s = request.speed_m_s;
  return stage;
}

inline std::string release_stage(const CurrentTechniqueRequest &request,
    const CurrentTechniqueConfig &config, const geometry_msgs::msg::PoseStamped &from,
    CurrentStagePlan &stage, bool final)
{
  stage.stage = final ? CurrentTechniqueStage::kFinalRelease : CurrentTechniqueStage::kReleaseLift;
  auto release_config = config;
  if (positive(config.force_profile.release_acceleration))
    release_config.acceleration_m_s2 = std::min(config.acceleration_m_s2,
                                               config.force_profile.release_acceleration);
  const double profile_speed = positive(config.force_profile.release_speed) ?
      config.force_profile.release_speed : config.return_speed_m_s;
  return line(stage, release_config, from, offset(from, *config.normal, config.lift_m),
              std::min({request.adaptive_motion ? request.adaptive_motion->speed_limit_m_s :
                  request.speed_m_s, config.return_speed_m_s, profile_speed}));
}
}  // namespace massage_task::current_detail
#endif  // MASSAGE_TASK_SRC__CURRENT_TECHNIQUE_GEOMETRY_HPP_
