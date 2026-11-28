#ifndef MASSAGE_TASK_CLIENT__PRESS_HOLD_BUDGET_HPP_
#define MASSAGE_TASK_CLIENT__PRESS_HOLD_BUDGET_HPP_

#include <cmath>
#include <stdexcept>
#include <vector>
#include "massage_msgs/msg/technique_segment.hpp"
#include "massage_msgs/current_technique_schedule.hpp"

namespace massage_task_client
{
// 完整任务校验后，将旧保持/current施术或往返预算加到结果等待预算；更新时累加替换后缀。
inline double press_hold_budget(const std::vector<massage_msgs::msg::TechniqueSegment> & segments)
{
  using Segment = massage_msgs::msg::TechniqueSegment;
  if (segments.size() > 64U)
    throw std::invalid_argument("保持预算段数超过 64");
  double total = 0.0;
  for (const auto & segment : segments)
  {
    const auto invalid = [&](const char * field, double value, const char * requirement) {
      throw std::invalid_argument(segment.segment_id + ": " + field + "=" +
              std::to_string(value) + "，" + requirement);
    };
    if (!std::isfinite(segment.press_hold_duration) || segment.press_hold_duration < 0 ||
      segment.press_hold_duration > 5)
      invalid("press_hold_duration", segment.press_hold_duration, "要求有限且在 0..5 s");
    if (segment.repetitions != 1)
      invalid("repetitions", segment.repetitions, "客户端只支持段内周期，要求为 1");
    if (segment.current.enabled)
    {
      const auto &current = segment.current;
      if (massage_msgs::current_technique::cadence_requested(
          current.frequency_per_min, current.run_duration_s))
      {
        const auto error = massage_msgs::current_technique::validate_cadence_parameters(
            current, segment.technique);
        if (!error.empty()) throw std::invalid_argument(segment.segment_id + ": " + error);
        // Motion limits can lengthen execution while preserving every cycle.
        // The site-specific server deadline is not part of the wire request;
        // cover its permitted ceiling instead of timing out at the old window.
        total += massage_msgs::current_technique::kMaximumOperationDurationSeconds;
        continue;
      }
      const double duration = current.duration_s * current.cycles;
      if (current.cycles == 0U || current.cycles > 256U ||
          !std::isfinite(duration) || duration <= 0.0)
        invalid("current.duration_s*cycles", duration, "要求有限正时长预算及1..256次");
      total += duration;
      continue;
    }
    if (segment.technique != Segment::TECHNIQUE_PRESS)
    {
      if (segment.press_hold_duration != 0)
        invalid("press_hold_duration", segment.press_hold_duration, "非按法必须为 0 s");
      continue;
    }
    if (segment.press_cycles == 0 || segment.press_cycles > 20)
      invalid("press_cycles", segment.press_cycles, "要求在 1..20");
    total += segment.press_cycles * segment.press_hold_duration;
  }
  return total;
}
}  // namespace massage_task_client
#endif  // MASSAGE_TASK_CLIENT__PRESS_HOLD_BUDGET_HPP_
