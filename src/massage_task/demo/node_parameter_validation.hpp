#ifndef MASSAGE_TASK__NODE_PARAMETER_VALIDATION_HPP_
#define MASSAGE_TASK__NODE_PARAMETER_VALIDATION_HPP_

#include <initializer_list>
#include <limits>
#include "../src/validation_support.hpp"

namespace massage_task::detail
{
struct NodeParameter
{
  const char * name;
  double value;
  const char * unit;
  double maximum{std::numeric_limits<double>::infinity()};
};

inline std::string validate_node_parameters(
  int planning_attempts, std::initializer_list<NodeParameter> parameters)
{
  auto error = range_error("planning_attempts", planning_attempts, 1, 10);
  if (!error.empty())
    return error;
  for (const auto & parameter : parameters)
  {
    error = positive_value_error(parameter.name, parameter.value, parameter.unit);
    if (!error.empty())
      return error;
    if (parameter.value > parameter.maximum)
      return relation_error(parameter.name, parameter.value, parameter.maximum, parameter.unit);
  }
  return {};
}
}  // 命名空间 massage_task::detail
#endif
