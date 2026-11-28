#ifndef MASSAGE_BRINGUP__PLANNING_REPORT_HPP_
#define MASSAGE_BRINGUP__PLANNING_REPORT_HPP_

#include "massage_motion/competitive_motion_planner.hpp"
#include "rclcpp/rclcpp.hpp"

namespace massage_bringup
{

inline void log_competition(
  const rclcpp::Logger &logger, const massage_motion::PlanCompetitionReport &report)
{
  for (std::size_t index = 0; index < report.candidates.size(); ++index)
  {
    const auto &candidate = report.candidates[index];
    RCLCPP_INFO(
      logger,
      "规划候选[%zu]: source=%s attempt=%zu accepted=%s score=%.6f "
      "path=%.6f rad duration=%.3f s max_joint=%.6f rad message=%s",
      index, candidate.source_name.c_str(), candidate.attempt,
      candidate.accepted ? "true" : "false", candidate.score,
      candidate.metrics.joint_path_length, candidate.metrics.duration,
      candidate.metrics.maximum_joint_travel, candidate.message.c_str());
  }
}

}  // namespace massage_bringup

#endif  // MASSAGE_BRINGUP__PLANNING_REPORT_HPP_
