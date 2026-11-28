#ifndef MASSAGE_BRINGUP__DEFAULT_TARGETS_HPP_
#define MASSAGE_BRINGUP__DEFAULT_TARGETS_HPP_

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "massage_motion/motion_types.hpp"
#include "massage_motion/named_joint_targets.hpp"

namespace massage_bringup
{

inline constexpr std::array<const char *, 6> kJakaS5JointNames{
  "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};

// 与任务流程共用的业务初始位，不表示编码器标定零位。
inline constexpr auto kMassageHomeJointPositions =
  massage_motion::kMassageHomeJointPositions;

// 实机确认的工作位：[-180, 90, -90, 90, 90, -65] deg。
inline constexpr auto kMassageWorkJointPositions =
  massage_motion::kMassageWorkJointPositions;

// 实机确认的起始位：[90, 110, -132, 202, 95, -74] deg。
inline constexpr std::array<double, 6> kMassageStartJointPositions{
  1.5707963267948966,
  1.9198621771937625,
  -2.303834612632515,
  3.5255650890285457,
  1.6580627893946132,
  -1.2915436464758039};

inline double nearest_position(
  double current_position,
  double nominal_position,
  double equivalent_position)
{
  return std::abs(current_position - nominal_position) <=
         std::abs(current_position - equivalent_position) ?
         nominal_position : equivalent_position;
}

inline std::array<double, 6> nearest_massage_start_positions(
  double current_joint_1)
{
  auto positions = kMassageStartJointPositions;
  positions[0] = nearest_position(
    current_joint_1, positions[0], -4.71238898038469);
  return positions;
}

inline std::array<double, 6> nearest_massage_work_positions(
  double current_joint_1)
{
  auto positions = kMassageWorkJointPositions;
  positions[0] = nearest_position(
    current_joint_1, positions[0], 3.141592653589793);
  return positions;
}

inline massage_motion::JointTarget make_massage_home_target()
{
  return {
    std::vector<double>(
      kMassageHomeJointPositions.begin(), kMassageHomeJointPositions.end())};
}

inline massage_motion::JointTarget make_massage_work_target()
{
  return {
    std::vector<double>(
      kMassageWorkJointPositions.begin(), kMassageWorkJointPositions.end())};
}

}  // namespace massage_bringup

#endif  // MASSAGE_BRINGUP__DEFAULT_TARGETS_HPP_
