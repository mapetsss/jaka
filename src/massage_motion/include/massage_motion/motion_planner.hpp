/**
 * @file motion_planner.hpp
 * @brief 规划器接口
 *        plan只负责生成轨迹，不允许在规划器内部执行轨迹。
 */

#ifndef MASSAGE_MOTION__MOTION_PLANNER_HPP_
#define MASSAGE_MOTION__MOTION_PLANNER_HPP_

#include "massage_motion/motion_types.hpp"

namespace massage_motion
{

// 业务代码只依赖该接口，不直接依赖 MoveGroupInterface。
// 仿真实现可以使用 MoveIt，后续也可以接入其他规划后端。
class IMotionPlanner
{
public:
  virtual ~IMotionPlanner() = default;

  // 同步生成轨迹，不执行运动。正式后端串行保护同一实例的可变规划状态。
  // ROS 后端依赖调用者持续驱动节点回调；不要在同一互斥回调组内同步阻塞。
  // 请求在返回前保持有效；失败包含错误码和阶段原因，不返回可执行的部分轨迹。
  virtual PlanResult plan(const MotionRequest & request) = 0;
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__MOTION_PLANNER_HPP_
