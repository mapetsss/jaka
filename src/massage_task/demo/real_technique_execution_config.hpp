#ifndef MASSAGE_TASK__REAL_TECHNIQUE_EXECUTION_CONFIG_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_EXECUTION_CONFIG_HPP_
#include <cmath>
#include <optional>
#include "massage_msgs/device_motion_capabilities.hpp"
#include <stdexcept>
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
namespace massage_task::realtech
{
inline massage_jaka::JakaNativeCartesianExecutorConfig technique_execution_config(
  std::optional<double> acceleration, const std::string &source)
{
  massage_jaka::JakaNativeCartesianExecutorConfig native;
  // This is the existing executor/driver programmed bound, not a measured
  // physical acceleration peak or a technique target. Task derivatives are
  // calculated independently from the path and its completion time.
  const double legacy_bound=native.programmed_linear_acceleration_limit_mm_s2;
  if(acceleration && (!std::isfinite(*acceleration) || *acceleration<=0 ||
    (*acceleration>legacy_bound && source.empty())))
    throw std::invalid_argument("invalid existing acceleration bound; raising it requires evidence source");
  native.programmed_linear_acceleration_limit_mm_s2=acceleration.value_or(legacy_bound);
  native.maximum_linear_acceleration_mm_s2=native.programmed_linear_acceleration_limit_mm_s2;
  native.maximum_linear_speed_mm_s=massage_msgs::device::s5_tcp_maximum_mm_s;
  native.programmed_linear_speed_limit_mm_s=native.maximum_linear_speed_mm_s;
  native.require_actual_approach_limit=true;
  return native;
}
}
#endif
