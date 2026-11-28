/**
 * @file technique_motion_limits.hpp
 * @brief 定义业务手法的速度和加速度上限，供请求校验和规划使用。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_MOTION_LIMITS_HPP_
#define MASSAGE_TASK__TECHNIQUE_MOTION_LIMITS_HPP_

#include "massage_motion/technique_path_generator.hpp"

namespace massage_task
{

// 与 massage_air_real 中各手法的限值保持一致，数值使用 SI 单位。
struct TechniqueMotionLimits
{
  double maximum_speed_m_s;
  double maximum_acceleration_m_s2;
};

// 返回业务手法的绝对限值；规划速度比例需由调用方另行换算。
constexpr TechniqueMotionLimits technique_motion_limits(
  massage_motion::TechniquePathType technique)
{
  switch (technique)
  {
    case massage_motion::TechniquePathType::kPush:
    case massage_motion::TechniquePathType::kKnead:
      return {0.5, 0.5};
    case massage_motion::TechniquePathType::kPress:
      return {0.05, 0.2};
  }
  return {0.0, 0.0};
}

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_MOTION_LIMITS_HPP_
