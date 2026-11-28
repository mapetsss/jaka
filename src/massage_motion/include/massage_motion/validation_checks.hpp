#ifndef MASSAGE_MOTION__VALIDATION_CHECKS_HPP_
#define MASSAGE_MOTION__VALIDATION_CHECKS_HPP_

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>
#include <utility>

namespace massage_motion::detail
{
// 失败时才构造诊断；保留足够精度以定位很小的倍率和边界误差。
inline std::string number(double value)
{
  std::ostringstream stream;
  stream << std::setprecision(17) << value;
  return stream.str();
}

inline std::string check_names(const std::vector<std::string> & names, const std::string & field)
{
  if (names.empty()) return field + " must not be empty";
  std::unordered_set<std::string> seen;
  for (std::size_t index = 0; index < names.size(); ++index) {
    const auto location = field + "[" + std::to_string(index) + "]";
    if (names[index].empty()) return location + " must not be empty";
    if (!seen.emplace(names[index]).second) return location + " duplicate=" + names[index];
  }
  return {};
}

inline std::string check_numbers(
  const std::vector<double> & values, std::size_t count, const std::string & field,
  bool optional = false)
{
  if (optional && values.empty()) return {};
  if (values.size() != count)
    return field + " size=" + std::to_string(values.size()) + " required=" + std::to_string(count);
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index]))
      return field + "[" + std::to_string(index) + "]=" + number(values[index]) + " must be finite";
  }
  return {};
}

// 所有规划和执行入口采用同一策略：拒绝非单位四元数，避免后端解释不一致。
// 1e-6 容差只吸收浮点舍入；不替调用者修正明显错误的姿态。
template<typename Quaternion>
std::string check_quaternion(const Quaternion & quaternion, const std::string & field)
{
  const std::vector<double> components{quaternion.x, quaternion.y, quaternion.z, quaternion.w};
  if (auto error = check_numbers(components, 4, field); !error.empty()) return error;
  const double norm = std::hypot(std::hypot(quaternion.x, quaternion.y),
    std::hypot(quaternion.z, quaternion.w));
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-6)
    return field + " norm=" + number(norm) + " required=1 (+/-1e-6)";
  return {};
}
}  // namespace massage_motion::detail

#endif  // MASSAGE_MOTION__VALIDATION_CHECKS_HPP_
