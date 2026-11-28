#ifndef MASSAGE_MOTION__TRAJECTORY_EXECUTION_CONTRACT_HPP_
#define MASSAGE_MOTION__TRAJECTORY_EXECUTION_CONTRACT_HPP_

#include <string>

namespace massage_motion
{

struct TrajectoryExecutionContractResult
{
  bool valid{false};
  std::string message;
};

// 控制器/任务关节终点容差为 rad，收敛余量与执行余量为 s。
// 前三项必须有限且 >0，execution_timeout_margin 可为 0；跨参数预算单独核对。
TrajectoryExecutionContractResult validate_trajectory_execution_contract(
  double controller_goal_tolerance,
  double controller_endpoint_margin,
  double endpoint_tolerance,
  double execution_timeout_margin);

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__TRAJECTORY_EXECUTION_CONTRACT_HPP_
