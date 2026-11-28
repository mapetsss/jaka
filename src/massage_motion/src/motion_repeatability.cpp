#include "massage_motion/motion_repeatability.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace massage_motion
{

namespace
{

bool direction_matches_command(const MotionRepeatabilityTrial & trial)
{
  return (trial.direction == RepeatabilityDirection::kPositive &&
          trial.commanded_delta > 0.0) ||
         (trial.direction == RepeatabilityDirection::kNegative &&
          trial.commanded_delta < 0.0);
}

DirectionRepeatabilityStatistics calculate_direction_statistics(
  const std::vector<MotionRepeatabilityTrial> & trials,
  RepeatabilityDirection direction)
{
  DirectionRepeatabilityStatistics statistics;
  double actual_sum = 0.0;
  double error_sum = 0.0;
  double completion_sum = 0.0;
  statistics.minimum_actual_position =
    std::numeric_limits<double>::infinity();
  statistics.maximum_actual_position =
    -std::numeric_limits<double>::infinity();
  statistics.minimum_completion_ratio =
    std::numeric_limits<double>::infinity();

  for (const auto & trial : trials)
  {
    if (trial.direction != direction)
    {
      continue;
    }
    ++statistics.samples;
    if (trial.passed)
    {
      ++statistics.passed;
    }
    actual_sum += trial.actual_position;
    error_sum += trial.endpoint_error;
    completion_sum += trial.completion_ratio;
    statistics.minimum_actual_position = std::min(
      statistics.minimum_actual_position, trial.actual_position);
    statistics.maximum_actual_position = std::max(
      statistics.maximum_actual_position, trial.actual_position);
    statistics.maximum_endpoint_error = std::max(
      statistics.maximum_endpoint_error, trial.endpoint_error);
    statistics.minimum_completion_ratio = std::min(
      statistics.minimum_completion_ratio, trial.completion_ratio);
  }

  if (statistics.samples == 0U)
  {
    statistics.minimum_actual_position = 0.0;
    statistics.maximum_actual_position = 0.0;
    statistics.minimum_completion_ratio = 0.0;
    return statistics;
  }

  const double count = static_cast<double>(statistics.samples);
  statistics.mean_actual_position = actual_sum / count;
  statistics.position_range =
    statistics.maximum_actual_position - statistics.minimum_actual_position;
  statistics.mean_endpoint_error = error_sum / count;
  statistics.mean_completion_ratio = completion_sum / count;
  return statistics;
}

}  // namespace

MotionRepeatabilitySummary analyze_motion_repeatability(
  const std::vector<MotionRepeatabilityTrial> & trials)
{
  MotionRepeatabilitySummary summary;
  if (trials.empty())
  {
    summary.message = "重复性样本不能为空";
    return summary;
  }
  for (std::size_t index = 0; index < trials.size(); ++index) {
    const auto & trial = trials[index];
    const std::string identity = "trial=" + std::to_string(index) + " cycle=" + std::to_string(trial.cycle);
    if (trial.cycle == 0U) {summary.message = identity + " cycle must be >0"; return summary;}
    for (const auto & parameter : {std::pair<const char *, double>{"initial_position", trial.initial_position},
        {"target_position", trial.target_position}, {"actual_position", trial.actual_position},
        {"commanded_delta", trial.commanded_delta}, {"achieved_delta", trial.achieved_delta},
        {"completion_ratio", trial.completion_ratio}, {"endpoint_error", trial.endpoint_error},
        {"maximum_endpoint_error", trial.maximum_endpoint_error}, {"planned_duration", trial.planned_duration},
        {"execution_duration", trial.execution_duration}}) {
      if (!std::isfinite(parameter.second)) {
        summary.message = identity + " " + parameter.first + "=" + std::to_string(parameter.second) + " must be finite";
        return summary;
      }
    }
    if (trial.commanded_delta == 0.0) {
      summary.message = identity + " commanded_delta=0 required nonzero";
      return summary;
    }
    for (const auto & parameter : {std::pair<const char *, double>{"endpoint_error", trial.endpoint_error},
        {"maximum_endpoint_error", trial.maximum_endpoint_error}, {"planned_duration", trial.planned_duration},
        {"execution_duration", trial.execution_duration}}) {
      if (parameter.second < 0.0) {
        summary.message = identity + " " + parameter.first + "=" + std::to_string(parameter.second) + " required >=0";
        return summary;
      }
    }
    if (!direction_matches_command(trial)) {summary.message = identity + " direction disagrees with commanded_delta=" + std::to_string(trial.commanded_delta); return summary;}
  }

  summary.samples = trials.size();
  summary.passed = static_cast<std::size_t>(std::count_if(
    trials.begin(), trials.end(),
    [](const auto & trial) {return trial.passed;}));
  summary.positive = calculate_direction_statistics(
    trials, RepeatabilityDirection::kPositive);
  summary.negative = calculate_direction_statistics(
    trials, RepeatabilityDirection::kNegative);
  if (summary.positive.samples == 0U || summary.negative.samples == 0U)
  {
    summary.message = "重复性样本必须同时包含正向和反向运动";
    return summary;
  }

  for (const auto & statistics : {summary.positive, summary.negative}) {
    if (!std::isfinite(statistics.mean_actual_position) || !std::isfinite(statistics.position_range) ||
      !std::isfinite(statistics.mean_endpoint_error) || !std::isfinite(statistics.mean_completion_ratio)) {
      summary.message = "重复性统计计算产生非有限结果";
      return summary;
    }
  }
  summary.valid = true;
  summary.all_passed = summary.passed == summary.samples;
  summary.message = summary.all_passed ?
    "全部重复性样本通过" : "存在未通过的重复性样本";
  return summary;
}

const char * to_string(RepeatabilityDirection direction)
{
  return direction == RepeatabilityDirection::kPositive ?
    "positive" : "negative";
}

}  // namespace massage_motion
