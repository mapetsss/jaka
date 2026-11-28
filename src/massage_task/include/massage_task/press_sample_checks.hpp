#ifndef MASSAGE_TASK__PRESS_SAMPLE_CHECKS_HPP_
#define MASSAGE_TASK__PRESS_SAMPLE_CHECKS_HPP_

#include "massage_motion/compliance_types.hpp"
#include "massage_task/press_force_profile.hpp"
#include "massage_task/task_error.hpp"
#include <array>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>

namespace massage_task::press_detail
{
using massage_motion::ComplianceFeedback;
using massage_motion::ComplianceStatus;
inline double norm(const std::array<double, 6> &w, std::size_t i)
{
  return std::hypot(std::hypot(w[i], w[i + 1]), w[i + 2]);
}
// 力、TCP 与模式反馈须分别满足时效要求，并具备可映射的关节反馈。
// 轮询读到同一力样本不代表传感器产生了新数据，累计保持时另检查样本时间戳。
// 成功路径只返回数值与静态字符串，不在 5 ms 轮询中拼接错误消息。
// 失败时再生成包含字段、实际值和限制的诊断。
struct SampleCheck
{
  const char *reason{nullptr};
  const char *field{nullptr};
  double actual{0.0};
  double limit{0.0};
  const char *unit{""};
  MassageTaskError error{MassageTaskError::kComplianceFailed};
  std::size_t axis{std::numeric_limits<std::size_t>::max()};

  explicit operator bool() const
  {
    return reason == nullptr;
  }
  std::string message() const
  {
    if (*this)
      return {};
    std::ostringstream stream;
    stream << reason << ": " << field << "=" << actual << ' ' << unit << ", limit=" << limit << ' '
           << unit;
    if (axis != std::numeric_limits<std::size_t>::max())
      stream << ", axis=" << axis;
    return stream.str();
  }
};

inline SampleCheck check_fresh(const ComplianceFeedback &f, const PressForceProfile &p)
{
  if (f.stale)
    return {"后端反馈已过期", "stale", 1, 0};
  if (!f.mode_valid)
    return {"模式反馈无效", "mode_valid", 0, 1};
  const std::pair<const char *, double> ages[] = {
      {"wrench_age", f.age}, {"tcp_age", f.tcp_age}, {"mode_age", f.mode_age}};
  for (const auto &age : ages)
  {
    if (!std::isfinite(age.second) || age.second < 0 || age.second > p.feedback_timeout)
      return {"反馈时效要求为有限数且在 [0, limit] 内", age.first, age.second, p.feedback_timeout,
              "s"};
  }
  if (f.wrench_stamp_nanoseconds <= 0)
    return {"力采样时间戳必须为正", "wrench_stamp_nanoseconds",
            static_cast<double>(f.wrench_stamp_nanoseconds), 0, "ns"};
  if (f.joint_names.empty())
    return {"关节反馈为空", "joint_names.size", 0, 1};
  if (f.joint_names.size() != f.joint_positions.size())
    return {"关节名称与位置数量不匹配", "joint_positions.size",
            static_cast<double>(f.joint_positions.size()),
            static_cast<double>(f.joint_names.size())};
  for (std::size_t axis = 0; axis < f.joint_positions.size(); ++axis)
  {
    if (!std::isfinite(f.joint_positions[axis]))
      return {"关节位置不是有限数",
              "joint_position",
              f.joint_positions[axis],
              0,
              "rad",
              MassageTaskError::kComplianceFailed,
              axis};
  }
  const char *tcp_axes[] = {"tcp.x", "tcp.y", "tcp.z"};
  for (std::size_t axis = 0; axis < f.tcp_position.size(); ++axis)
  {
    if (!std::isfinite(f.tcp_position[axis]))
      return {"TCP 位置不是有限数", tcp_axes[axis], f.tcp_position[axis], 0, "m"};
  }
  const char *wrench_axes[] = {"Fx", "Fy", "Fz", "Tx", "Ty", "Tz"};
  for (std::size_t axis = 0; axis < f.wrench.size(); ++axis)
  {
    if (!std::isfinite(f.wrench[axis]))
      return {"力/力矩不是有限数", wrench_axes[axis], f.wrench[axis], 0, axis < 3 ? "N" : "N*m"};
  }
  return {};
}
inline bool fresh(const ComplianceFeedback &f, const PressForceProfile &p)
{
  return static_cast<bool>(check_fresh(f, p));
}
inline SampleCheck check_protected_sample(const ComplianceFeedback &f, const PressForceProfile &p)
{
  const auto freshness = check_fresh(f, p);
  if (!freshness)
    return freshness;
  if (f.status == ComplianceStatus::kFault)
    return {"恒力后端处于故障状态", "status", static_cast<double>(f.status), 0};
  if (std::abs(f.wrench[2]) > p.maximum_normal_force)
    return {"法向力超过保护上限",   "abs(Fz)", std::abs(f.wrench[2]),
            p.maximum_normal_force, "N",       MassageTaskError::kForceLimitExceeded};
  const char *axes[] = {"abs(Fx)", "abs(Fy)", "abs(Fz)", "abs(Tx)", "abs(Ty)", "abs(Tz)"};
  for (std::size_t axis = 0; axis < f.wrench.size(); ++axis)
  {
    if (std::abs(f.wrench[axis]) > p.maximum_wrench[axis])
      return {"六轴力/力矩超过保护上限", axes[axis],
              std::abs(f.wrench[axis]),  p.maximum_wrench[axis],
              axis < 3 ? "N" : "N*m",    MassageTaskError::kForceLimitExceeded};
  }
  const double depth = p.surface[2] - f.tcp_position[2];
  if (depth > p.maximum_depth)
    return {"压入深度超过保护上限", "depth", depth, p.maximum_depth, "m"};
  const double lateral =
      std::hypot(f.tcp_position[0] - p.surface[0], f.tcp_position[1] - p.surface[1]);
  if (lateral > p.maximum_lateral)
    return {"横向偏移超过保护上限", "lateral", lateral, p.maximum_lateral, "m"};
  return {};
}
inline bool protected_sample(const ComplianceFeedback &f, const PressForceProfile &p)
{
  return static_cast<bool>(check_protected_sample(f, p));
}

inline SampleCheck check_no_contact(const ComplianceFeedback &feedback,
                                    const PressForceProfile &profile, double minimum_gap)
{
  const auto freshness = check_fresh(feedback, profile);
  if (!freshness)
    return freshness;
  if (feedback.force_enabled)
    return {"无接触门禁要求恒力关闭", "force_enabled", 1, 0};
  const double gap = feedback.tcp_position[2] - profile.surface[2];
  if (gap < minimum_gap)
    return {"无接触间隙不足", "gap", gap, minimum_gap, "m"};
  const double force = norm(feedback.wrench, 0);
  if (force > profile.release_threshold)
    return {"无接触合力超过释放阈值", "force_norm", force, profile.release_threshold, "N"};
  const double torque = norm(feedback.wrench, 3);
  if (torque > profile.release_torque_threshold)
    return {"无接触合力矩超过释放阈值", "torque_norm", torque, profile.release_torque_threshold,
            "N*m"};
  return {};
}
} // namespace massage_task::press_detail
#endif
