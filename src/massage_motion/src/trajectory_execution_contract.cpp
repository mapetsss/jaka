#include "massage_motion/trajectory_execution_contract.hpp"

#include <cmath>
#include <sstream>
#include <utility>

namespace massage_motion
{

TrajectoryExecutionContractResult validate_trajectory_execution_contract(
  double controller_goal_tolerance,
  double controller_endpoint_margin,
  double endpoint_tolerance,
  double execution_timeout_margin)
{
  struct Parameter {const char * name; double value; const char * unit;};
  for (const auto & parameter : {Parameter{"controller_goal_tolerance", controller_goal_tolerance, "rad"},
      {"controller_endpoint_margin", controller_endpoint_margin, "s"}, {"endpoint_tolerance", endpoint_tolerance, "rad"}}) {
    if (!std::isfinite(parameter.value) || parameter.value <= 0.0)
      return {false, std::string(parameter.name) + "=" + std::to_string(parameter.value) + " " +
        parameter.unit + " required finite >0"};
  }
  if (!std::isfinite(execution_timeout_margin) || execution_timeout_margin < 0.0)
    return {false, "execution_timeout_margin=" + std::to_string(execution_timeout_margin) + " s required finite >=0"};

  if (controller_goal_tolerance > endpoint_tolerance)
  {
    std::ostringstream message;
    message << "控制器终点容差 " << controller_goal_tolerance
            << " rad 大于任务终点容差 " << endpoint_tolerance << " rad";
    return {false, message.str()};
  }

  if (controller_endpoint_margin < execution_timeout_margin)
  {
    std::ostringstream message;
    message << "控制器终点收敛余量 " << controller_endpoint_margin
            << " s 小于任务执行余量 " << execution_timeout_margin << " s";
    return {false, message.str()};
  }

  return {true, "轨迹执行契约一致"};
}

}  // namespace massage_motion
