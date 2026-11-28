#ifndef MASSAGE_TASK__JOINT_TRAJECTORY_SAMPLING_HPP_
#define MASSAGE_TASK__JOINT_TRAJECTORY_SAMPLING_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace massage_task::detail
{
// 原有调用方可继续只读取 bool；需要排错的调用方提供诊断出口。
inline bool reject_sample(const std::string & message, std::string * error)
{
  if (error) *error = message;
  return false;
}
// 复检采用关节空间线性采样：间隔不超过 0.002 rad（移动关节为 m）或 20 ms。
// 这是有限分辨率检查，不宣称连续路径的数学碰撞证明；共享总预算防止异常输入拖住门禁。
constexpr std::size_t kTrajectorySampleBudget = 1000000U;

template<class Inspect>
bool inspect_joint_interval(
  const std::vector<double> & from, const std::vector<double> & to,
  double dt, Inspect inspect, std::size_t & budget, std::string * error = nullptr)
{
  if (from.empty() || from.size() != to.size())
    return reject_sample("区间关节位置数量不匹配: from=" + std::to_string(from.size()) +
      ", to=" + std::to_string(to.size()), error);
  if (!std::isfinite(dt) || dt < 0.0)
    return reject_sample("区间时间不是非负有限数: dt=" + std::to_string(dt) + " s", error);
  double length = 0.0;
  for (std::size_t j = 0; j < from.size(); ++j)
  {
    if (!std::isfinite(from[j]) || !std::isfinite(to[j]))
      return reject_sample("区间关节位置不是有限数: axis=" + std::to_string(j), error);
    length = std::max(length, std::abs(to[j] - from[j]));
  }
  // 允许拼接边界重复同一点，但拒绝同一时刻的位置跳变。
  if (dt == 0.0 && length != 0.0)
    return reject_sample("同一时刻发生关节位置跳变: maximum_delta=" + std::to_string(length), error);
  const double samples = std::max(1.0, std::ceil(std::max(dt / 0.02, length / 0.002)));
  if (!std::isfinite(samples) || samples > static_cast<double>(budget))
    return reject_sample("区间采样数量超过预算: samples=" + std::to_string(samples) +
      ", remaining=" + std::to_string(budget), error);
  const auto count = static_cast<std::size_t>(samples);
  budget -= count;
  auto q = from;
  for (std::size_t i = 1; i < count; ++i)
  {
    for (std::size_t j = 0; j < q.size(); ++j)
      q[j] = from[j] + (to[j] - from[j]) * static_cast<double>(i) / count;
    if (!inspect(q))
      return reject_sample("区间检查拒绝: sample=" + std::to_string(i) + "/" + std::to_string(count), error);
  }
  return true;
}

template<class Inspect>
bool inspect_joint_path(
  const trajectory_msgs::msg::JointTrajectory & path, Inspect inspect,
  std::size_t & budget, std::string * error = nullptr)
{
  if (path.joint_names.empty()) return reject_sample("轨迹 joint_names 为空", error);
  if (path.points.empty()) return reject_sample("轨迹 points 为空", error);
  const trajectory_msgs::msg::JointTrajectoryPoint * previous = nullptr;
  double previous_time = 0.0;
  for (std::size_t index = 0; index < path.points.size(); ++index)
  {
    const auto & point = path.points[index];
    const auto reject = [&](const std::string & reason) {
      return reject_sample("point=" + std::to_string(index) + ": " + reason, error);
    };
    const double time = point.time_from_start.sec + point.time_from_start.nanosec * 1.0e-9;
    if (point.positions.size() != path.joint_names.size())
      return reject("positions 数量与 joint_names 不一致");
    if (time < 0.0 || point.time_from_start.nanosec >= 1000000000U)
      return reject("time_from_start 无效: sec=" + std::to_string(point.time_from_start.sec) +
        ", nanosec=" + std::to_string(point.time_from_start.nanosec));
    for (std::size_t axis = 0; axis < point.positions.size(); ++axis) {
      if (!std::isfinite(point.positions[axis]))
        return reject("关节位置不是有限数: joint=" + path.joint_names[axis]);
    }
    if (previous && !inspect_joint_interval(
        previous->positions, point.positions, time - previous_time, inspect, budget, error)) {
      if (error) *error = "interval_end_point=" + std::to_string(index) + ": " + *error;
      return false;
    }
    if (budget == 0U) return reject("轨迹采样预算耗尽");
    --budget;
    if (!inspect(point.positions)) return reject("轨迹点检查拒绝");
    previous = &point;
    previous_time = time;
  }
  return true;
}
}  // 命名空间 massage_task::detail
#endif
