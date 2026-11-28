#ifndef MASSAGE_MOTION__WRENCH_SAMPLE_VALIDATION_HPP_
#define MASSAGE_MOTION__WRENCH_SAMPLE_VALIDATION_HPP_

#include <cmath>
#include <string>
#include "massage_motion/wrench_processor.hpp"
#include "massage_motion/validation_checks.hpp"

namespace massage_motion::detail
{
inline const char * wrench_axis_name(std::size_t axis)
{
    constexpr const char * names[] = {"Fx", "Fy", "Fz", "Tx", "Ty", "Tz"};
    return names[axis];
}
inline const char * wrench_axis_unit(std::size_t axis) {return axis < 3 ? " N" : " Nm";}

// 接入和算法共用六轴有限数诊断；不把原始量门限与工艺增量门限混为一项。
inline std::string check_wrench_values(const WrenchVector & values, const std::string & field)
{
    for (std::size_t axis = 0; axis < values.size(); ++axis)
        if (!std::isfinite(values[axis]))
            return field + " axis=" + wrench_axis_name(axis) + " value=" + number(values[axis]) +
                wrench_axis_unit(axis) + " required finite";
    return {};
}

// builtin_interfaces::Time 的纳秒部分必须小于 1 s；先校验再构造 rclcpp::Time。
template<typename Stamp>
std::string check_source_stamp(const Stamp & stamp)
{
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U)
        return "source_stamp sec=" + std::to_string(stamp.sec) + " nanosec=" +
            std::to_string(stamp.nanosec) + " required sec>=0 and nanosec<1000000000";
    return {};
}
}  // namespace massage_motion::detail
#endif  // MASSAGE_MOTION__WRENCH_SAMPLE_VALIDATION_HPP_
