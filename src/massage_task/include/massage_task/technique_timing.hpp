/**
 * @file technique_timing.hpp
 * @brief 调整手法运动时长并同步导数，保持显式保持区间的时长。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TIMING_HPP_
#define MASSAGE_TASK__TECHNIQUE_TIMING_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include "massage_motion/motion_types.hpp"

namespace massage_task
{
// 仅缩放运动时长，显式重复终点之间的保持区间维持原时长。
// 在副本上操作，避免无效元数据留下仅部分完成时序调整的规划结果。
// requested_motion 单位 s，不含保持；只放慢运动，速度/加速度分别除以 factor/factor²。
inline bool retime_technique_plan(massage_motion::PlanResult & plan, double requested_motion)
{
  auto trajectory = plan.trajectory;
  auto & points = trajectory.joint_trajectory.points;
  if (points.empty() || !std::isfinite(requested_motion) || requested_motion <= 0.0 ||
    !trajectory.multi_dof_joint_trajectory.points.empty() ||
    (!plan.trajectory_holds.empty() && plan.execution_segments.size() != 1U)) return false;
  const auto seconds = [](const auto & d) {return d.sec + d.nanosec * 1.0e-9;};
  const auto valid_path = [&](const trajectory_msgs::msg::JointTrajectory & path) {
    if (path.joint_names.empty() || path.points.empty()) return false;
    double previous_time = -1.0;
    const trajectory_msgs::msg::JointTrajectoryPoint * previous_point = nullptr;
    for (const auto & point : path.points) {
      const double time = seconds(point.time_from_start);
      if (time < 0.0 || time < previous_time || point.time_from_start.nanosec >= 1000000000U ||
        point.positions.size() != path.joint_names.size() ||
        (previous_point && time == previous_time && point.positions != previous_point->positions))
        return false;
      for (const auto * values : {&point.positions, &point.velocities, &point.accelerations}) {
        if (!values->empty() && values->size() != path.joint_names.size()) return false;
        for (double value : *values) if (!std::isfinite(value)) return false;
      }
      previous_time = time; previous_point = &point;
    }
    return true;
  };
  if (!valid_path(trajectory.joint_trajectory)) return false;
  double total_hold = 0.0;
  std::size_t previous = 0U;
  bool first = true;
  for (const auto & h : plan.trajectory_holds)
  {
    if (h.point_index + 1U >= points.size() || (!first && h.point_index <= previous) ||
      !std::isfinite(h.duration) || h.duration <= 0.0 || h.duration > 5.0 ||
      points[h.point_index].positions != points[h.point_index + 1U].positions ||
      std::abs(seconds(points[h.point_index + 1U].time_from_start) -
        seconds(points[h.point_index].time_from_start) - h.duration) > 2.0e-9) return false;
    total_hold += h.duration; previous = h.point_index; first = false;
  }
  const double motion = seconds(points.back().time_from_start) - total_hold;
  if (!std::isfinite(motion) || motion <= 0.0) return false;
  const double factor = std::max(1.0, requested_motion / motion);
  if (!std::isfinite(factor) || motion * factor + total_hold > 2147483647.0) return false;
  double held = 0.0;
  std::size_t hold = 0U;
  for (std::size_t i = 0; i < points.size(); ++i)
  {
    if (hold < plan.trajectory_holds.size() && i == plan.trajectory_holds[hold].point_index + 1U)
      held += plan.trajectory_holds[hold++].duration;
    auto & p = points[i];
    const auto ns = static_cast<std::int64_t>(std::llround(
      ((seconds(p.time_from_start) - held) * factor + held) * 1.0e9));
    p.time_from_start.sec = static_cast<std::int32_t>(ns / 1000000000LL);
    p.time_from_start.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
    for (auto & v : p.velocities) v /= factor;
    for (auto & a : p.accelerations) a /= factor * factor;
  }
  auto segments = plan.execution_segments;
  if (!plan.trajectory_holds.empty())
  {
    segments.front().trajectory = trajectory;
  }
  else
  {
    // 无保持时也同步各原生段的相对时序，装配层无需再实现第二套缩放逻辑。
    for (auto & segment : segments)
    {
      auto & path = segment.trajectory.joint_trajectory;
      if (!valid_path(path) || !segment.trajectory.multi_dof_joint_trajectory.points.empty())
        return false;
      double previous_time = -1.0;
      for (auto & point : path.points)
      {
        const double time = seconds(point.time_from_start);
        if (time < 0.0 || time < previous_time ||
          point.time_from_start.nanosec >= 1000000000U ||
          time * factor > std::numeric_limits<std::int32_t>::max()) return false;
        previous_time = time;
        const auto ns = static_cast<std::int64_t>(std::llround(time * factor * 1.0e9));
        point.time_from_start.sec = static_cast<std::int32_t>(ns / 1000000000LL);
        point.time_from_start.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
        for (auto & v : point.velocities) v /= factor;
        for (auto & a : point.accelerations) a /= factor * factor;
      }
    }
  }
  plan.trajectory = std::move(trajectory);
  plan.execution_segments = std::move(segments);
  return true;
}
}  // 命名空间 massage_task
#endif
