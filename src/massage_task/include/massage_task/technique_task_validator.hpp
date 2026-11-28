/**
 * @file technique_task_validator.hpp
 * @brief 校验组合任务的身份、手法参数、方向、周期及执行模式约束。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TASK_VALIDATOR_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_VALIDATOR_HPP_

#include "massage_task/technique_task_types.hpp"
#include "rclcpp/clock.hpp"

namespace massage_task
{

// 纯参数校验：汇总身份、坐标系、方向、手法参数、次数与执行确认方面的问题。
// 当前接触模式仅允许单个显式力控按压段；实时反馈和现场条件由执行流程核验。
TechniqueTaskValidationResult validate_technique_task(
  const TechniqueTaskRequest & request, rclcpp::Clock * clock = nullptr,
  std::size_t first_time_checked_segment = 0U);

// validity=0 is an explicit static/manual point. Positive validity uses the node clock.
std::string work_point_time_error(const WorkPoint & point, rclcpp::Clock & clock);

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_VALIDATOR_HPP_
