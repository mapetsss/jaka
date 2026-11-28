#ifndef MASSAGE_TASK__VALIDATION_SUPPORT_HPP_
#define MASSAGE_TASK__VALIDATION_SUPPORT_HPP_

#include <cmath>
#include <sstream>
#include <string>

namespace massage_task::detail
{
// 只负责生成字段诊断；是否首错返回或收集全部错误，由各调用方决定。
inline std::string invalid_value(
  const std::string & field, double value, const std::string & requirement,
  const char * unit = "")
{
  std::ostringstream stream;
  stream << field << " 无效: actual=" << value << ' ' << unit << ", 要求=" << requirement;
  return stream.str();
}

inline std::string positive_value_error(const char * field, double value, const char * unit = "")
{
  if (std::isfinite(value) && value > 0.0)
    return {};
  return invalid_value(field, value, "正有限数", unit);
}

inline std::string range_error(
  const char * field, double value, double minimum, double maximum, const char * unit = "")
{
  if (std::isfinite(value) && value >= minimum && value <= maximum)
    return {};
  std::ostringstream requirement;
  requirement << "有限数且位于 [" << minimum << ", " << maximum << "] " << unit;
  return invalid_value(field, value, requirement.str(), unit);
}

inline std::string relation_error(
  const char * relation, double left, double right, const char * unit = "")
{
  std::ostringstream stream;
  stream << "预算关系不满足: " << relation << ", left=" << left << ' ' << unit
         << ", right=" << right << ' ' << unit;
  return stream.str();
}
}  // 命名空间 massage_task::detail
#endif
