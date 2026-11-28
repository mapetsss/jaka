#ifndef MASSAGE_MOTION__NAMED_JOINT_TARGETS_HPP_
#define MASSAGE_MOTION__NAMED_JOINT_TARGETS_HPP_

#include <array>

namespace massage_motion
{
// 用户截图“当前弧度”确认的业务初始位，按 joint_1 ... joint_6 排列，单位 rad。
// 保留截图显示的六位小数；非编码器零位，不使用右侧目标栏的数值。
inline constexpr std::array<double, 6> kMassageHomeJointPositions{
  -3.134116,
  1.571907,
  -1.574643,
  1.575459,
  1.600975,
  -0.003258};

// 用户确认的 work 工作位，单位 rad：[-180, 90, -90, 90, 90, -65] deg。
inline constexpr std::array<double, 6> kMassageWorkJointPositions{
  -3.141592653589793,
  1.5707963267948966,
  -1.5707963267948966,
  1.5707963267948966,
  1.5707963267948966,
  -1.1344640137963142};
}  // namespace massage_motion

#endif  // MASSAGE_MOTION__NAMED_JOINT_TARGETS_HPP_
