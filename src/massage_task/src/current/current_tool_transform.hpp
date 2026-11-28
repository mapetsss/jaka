#ifndef MASSAGE_TASK__CURRENT_TOOL_TRANSFORM_HPP_
#define MASSAGE_TASK__CURRENT_TOOL_TRANSFORM_HPP_

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/time.hpp"

namespace massage_task::detail
{
// 使用同一 ROS 时钟比较动态工具 TF 的采样时间，避免混用 steady_clock 与仿真时间。
// 工具经过活动机械臂关节，完整链应带动态时间戳；链中的静态工具偏移不单独判过期。
inline bool fresh_tool_transform(
  const geometry_msgs::msg::TransformStamped & transform, const rclcpp::Time & now)
{
  constexpr double maximum_age = 0.15;
  const rclcpp::Time sampled(transform.header.stamp, now.get_clock_type());
  return sampled.nanoseconds() > 0 && now >= sampled &&
    (now - sampled).seconds() <= maximum_age;
}
}  // 命名空间 massage_task::detail
#endif
