#ifndef MASSAGE_TASK__TECHNIQUE_TASK_SIM_RUNTIME_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_SIM_RUNTIME_HPP_

#include <functional>
#include <memory>
#include "massage_motion/trajectory_executor.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "rclcpp/rclcpp.hpp"

namespace massage_task
{
// 装配边界允许调用方修饰执行器和缓存检查器，正式入口使用原始生产依赖。
// 生命周期由 run_technique_sim_node 管理，不能额外创建驱动或 SDK 会话。
struct TechniqueSimAssembly
{
  using CacheCheck = std::function<PlanReuseCheck(const moveit_msgs::msg::RobotTrajectory &)>;
  std::function<std::shared_ptr<massage_motion::ITrajectoryExecutor>(
    std::shared_ptr<massage_motion::ITrajectoryExecutor>, rclcpp::Logger)> decorate_executor;
  std::function<CacheCheck(CacheCheck, rclcpp::Logger)> decorate_cache_check;
  std::function<void(rclcpp::Logger)> on_shutdown;
};

int run_technique_sim_node(int argc, char ** argv, const TechniqueSimAssembly & assembly = {});
}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_SIM_RUNTIME_HPP_
