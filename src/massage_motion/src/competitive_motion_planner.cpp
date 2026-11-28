#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/planning_budget.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <unordered_set>
#include <utility>

namespace massage_motion
{

namespace
{

double duration_seconds(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) +
         static_cast<double>(duration.nanosec) * 1e-9;
}

TrajectoryMetrics invalid_metrics(const std::string & message)
{
  TrajectoryMetrics metrics;
  metrics.message = message;
  return metrics;
}

}  // namespace

std::string validate_plan_competition_config(const PlanCompetitionConfig & config)
{
  if (!std::isfinite(config.joint_path_length_weight) || config.joint_path_length_weight < 0.0)
    return "joint_path_length_weight=" + std::to_string(config.joint_path_length_weight) + " required finite >=0";
  if (!std::isfinite(config.trajectory_duration_weight) || config.trajectory_duration_weight < 0.0)
    return "trajectory_duration_weight=" + std::to_string(config.trajectory_duration_weight) + " required finite >=0";
  if (config.joint_path_length_weight == 0.0 && config.trajectory_duration_weight == 0.0)
    return "competition weights require at least one positive weight";
  if (std::isnan(config.maximum_joint_travel) || config.maximum_joint_travel <= 0.0)
    return "maximum_joint_travel=" + std::to_string(config.maximum_joint_travel) + " rad required >0 (+inf disables gate)";
  return {};
}

PlanCandidateReport evaluate_plan_candidate(const PlanResult & result,
  const PlanCompetitionConfig & config, const std::string & source, std::size_t attempt)
{
  PlanCandidateReport candidate;
  candidate.source_name = source;
  candidate.attempt = attempt;
  candidate.planning_success = result.success;
  candidate.error = result.error;
  candidate.moveit_error_code = result.moveit_error_code;
  candidate.message = result.message;
  if (!result.success) return candidate;
  candidate.metrics = calculate_trajectory_metrics(result.trajectory);
  candidate.error = MotionError::kPlanningFailed;
  if (!candidate.metrics.valid) {candidate.message = candidate.metrics.message; return candidate;}
  if (candidate.metrics.maximum_joint_travel > config.maximum_joint_travel) {
    std::ostringstream message;
    message << "joint=" << candidate.metrics.maximum_joint_travel_name << " travel="
            << candidate.metrics.maximum_joint_travel << " rad limit=" << config.maximum_joint_travel << " rad";
    candidate.message = message.str();
    return candidate;
  }
  candidate.score = config.joint_path_length_weight * candidate.metrics.joint_path_length +
    config.trajectory_duration_weight * candidate.metrics.duration;
  if (!std::isfinite(candidate.score)) {candidate.message = "competition score overflow"; return candidate;}
  candidate.accepted = true;
  candidate.error = MotionError::kNone;
  return candidate;
}

std::string describe_candidate_failures(const std::vector<PlanCandidateReport> & candidates)
{
  std::ostringstream message;
  for (const auto & candidate : candidates) {
    if (candidate.accepted) continue;
    message << " [source=" << candidate.source_name << " attempt=" << candidate.attempt
            << " error=" << to_string(candidate.error) << " moveit=" << candidate.moveit_error_code
            << " reason=" << candidate.message << "]";
  }
  return message.str();
}

TrajectoryMetrics calculate_trajectory_metrics(
  const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  const auto & joint_trajectory = trajectory.joint_trajectory;
  if (joint_trajectory.joint_names.empty() || joint_trajectory.points.empty())
  {
    return invalid_metrics("轨迹缺少关节名称或轨迹点");
  }

  const std::size_t joint_count = joint_trajectory.joint_names.size();
  std::unordered_set<std::string> unique_joint_names;
  unique_joint_names.reserve(joint_count);
  for (const auto & joint_name : joint_trajectory.joint_names)
  {
    if (joint_name.empty() || !unique_joint_names.emplace(joint_name).second)
    {
      return invalid_metrics("轨迹包含空关节名或重复关节名");
    }
  }
  double path_length = 0.0;
  double previous_time = -1.0;

  for (std::size_t point_index = 0;
    point_index < joint_trajectory.points.size(); ++point_index)
  {
    const auto & point = joint_trajectory.points[point_index];
    if (point.positions.size() != joint_count)
    {
      return invalid_metrics("轨迹点位置数量与关节数量不匹配");
    }

    if (point.time_from_start.sec < 0 || point.time_from_start.nanosec >= 1000000000U)
      return invalid_metrics("point=" + std::to_string(point_index) + " invalid time_from_start");
    const double current_time = duration_seconds(point.time_from_start);
    if (!std::isfinite(current_time) || current_time < 0.0 ||
      current_time < previous_time)
    {
      return invalid_metrics("轨迹时间不是有限单调序列");
    }

    for (const double position : point.positions)
    {
      if (!std::isfinite(position))
      {
        return invalid_metrics("轨迹包含非有限关节位置");
      }
    }

    if (point_index > 0)
    {
      const auto & previous = joint_trajectory.points[point_index - 1];
      double squared_segment_length = 0.0;
      for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index)
      {
        const double delta = point.positions[joint_index] -
          previous.positions[joint_index];
        squared_segment_length += delta * delta;
      }
      path_length += std::sqrt(squared_segment_length);
      if (!std::isfinite(path_length)) return invalid_metrics("point=" +
        std::to_string(point_index) + " joint path length overflow");
    }
    previous_time = current_time;
  }

  const auto & start = joint_trajectory.points.front().positions;
  const auto & goal = joint_trajectory.points.back().positions;
  double maximum_joint_travel = 0.0;
  std::string maximum_joint_travel_name;
  std::vector<JointTravelMetric> joint_travels;
  joint_travels.reserve(joint_count);
  for (std::size_t joint_index = 0; joint_index < joint_count; ++joint_index)
  {
    JointTravelMetric joint_travel;
    joint_travel.joint_name = joint_trajectory.joint_names[joint_index];
    joint_travel.start_position = start[joint_index];
    joint_travel.goal_position = goal[joint_index];
    joint_travel.signed_travel = goal[joint_index] - start[joint_index];
    joint_travel.absolute_travel = std::abs(joint_travel.signed_travel);
    if (!std::isfinite(joint_travel.absolute_travel)) return invalid_metrics(
      "joint=" + joint_travel.joint_name + " travel overflow");
    if (joint_index == 0U ||
      joint_travel.absolute_travel > maximum_joint_travel)
    {
      maximum_joint_travel = joint_travel.absolute_travel;
      maximum_joint_travel_name = joint_travel.joint_name;
    }
    joint_travels.push_back(std::move(joint_travel));
  }

  TrajectoryMetrics metrics;
  metrics.valid = true;
  metrics.message = "轨迹指标计算成功";
  metrics.joint_path_length = path_length;
  metrics.duration = duration_seconds(
    joint_trajectory.points.back().time_from_start);
  metrics.maximum_joint_travel = maximum_joint_travel;
  metrics.maximum_joint_travel_name = maximum_joint_travel_name;
  metrics.joint_travels = std::move(joint_travels);
  return metrics;
}

CompetitiveMotionPlanner::CompetitiveMotionPlanner(
  std::vector<PlanningSource> sources,
  PlanCompetitionConfig config)
: sources_(std::move(sources)), config_(config)
{
}

PlanResult CompetitiveMotionPlanner::plan(const MotionRequest & request)
{
  PlanningBudget budget(request.planning_timeout);
  std::lock_guard<std::mutex> plan_lock(plan_mutex_);
  PlanningDeadlineScope deadline(budget.remaining());
  PlanCompetitionReport report;
  const auto config_error = validate_plan_competition_config(config_);

  if (sources_.empty() || !config_error.empty() ||
    !std::isfinite(request.planning_timeout) || request.planning_timeout <= 0.0)
  {
    PlanResult invalid_result;
    invalid_result.success = false;
    invalid_result.error = MotionError::kInvalidRequest;
    invalid_result.message = "request=" + request.request_id + " competition validation: " +
      (sources_.empty() ? "no planning sources" : !config_error.empty() ? config_error : "planning_timeout must be finite >0 s");
    {std::lock_guard<std::mutex> report_lock(report_mutex_); last_report_ = report;}
    invalid_result.planner_id = "competition";
    return invalid_result;
  }

  PlanResult best_result;
  double best_score = std::numeric_limits<double>::infinity();

  for (const auto & source : sources_)
  {
    if (!source.planner || source.name.empty() || source.attempts == 0)
    {
      PlanCandidateReport candidate;
      candidate.source_name = source.name;
      candidate.error = MotionError::kInvalidRequest;
      candidate.message = "规划源名称、实例或尝试次数无效";
      report.candidates.push_back(std::move(candidate));
      continue;
    }

    const bool single_cartesian_attempt = source.deterministic_cartesian &&
      (request.motion_type == MotionType::kLin || request.motion_type == MotionType::kCirc);
    const bool single_ptp_attempt = source.deterministic_ptp &&
      request.motion_type == MotionType::kPtp &&
      (std::holds_alternative<JointTarget>(request.target) ||
      std::holds_alternative<NamedJointTarget>(request.target));
    const std::size_t attempts =
      single_cartesian_attempt || single_ptp_attempt ? 1U : source.attempts;
    for (std::size_t attempt = 0; attempt < attempts; ++attempt)
    {
      if (budget.stopped()) break;
      MotionRequest candidate_request = request;
      candidate_request.planning_timeout = budget.remaining();
      candidate_request.request_id = request.request_id + "_" + source.name +
        "_" + std::to_string(attempt + 1);
      PlanResult candidate_result;
      try {candidate_result = source.planner->plan(candidate_request);}
      catch (const std::exception & error) {
        candidate_result.error = MotionError::kPlanningFailed;
        candidate_result.message = std::string("planning source exception: ") + error.what();
      }
      auto candidate = evaluate_plan_candidate(candidate_result, config_, source.name, attempt + 1);
      if (candidate.accepted && candidate.score < best_score) {
        best_score = candidate.score;
        best_result = candidate_result;
        report.selected_candidate = report.candidates.size();
      }
      report.candidates.push_back(std::move(candidate));
    }
  }

  if (budget.stopped()) {
    best_result = PlanResult();
    best_result.error = PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout;
    best_result.message = "request=" + request.request_id + " stage=competition " +
      to_string(best_result.error) + describe_candidate_failures(report.candidates);
    best_result.planner_id = "competition";
    report.selected_candidate = std::numeric_limits<std::size_t>::max();
    {std::lock_guard<std::mutex> report_lock(report_mutex_); last_report_ = report;}
    return best_result;
  }
  report.success = report.selected_candidate !=
    std::numeric_limits<std::size_t>::max();
  if (report.success)
  {
    const auto & selected = report.candidates[report.selected_candidate];
    std::ostringstream message;
    message << "竞争规划选择 " << selected.source_name << " 第 "
            << selected.attempt << " 次候选，score=" << selected.score;
    best_result.message = message.str();
  }
  else
  {
    best_result.success = false;
    best_result.error = MotionError::kPlanningFailed;
    best_result.message = "request=" + request.request_id + " 所有竞争规划候选均失败或未通过约束" +
      describe_candidate_failures(report.candidates);
    if (!report.candidates.empty()) {
      best_result.error = report.candidates.front().error == MotionError::kNone ?
        MotionError::kPlanningFailed : report.candidates.front().error;
      best_result.moveit_error_code = report.candidates.front().moveit_error_code;
    }
    best_result.planner_id = "competition";
  }

  {
    std::lock_guard<std::mutex> report_lock(report_mutex_);
    last_report_ = report;
  }
  std::string metrics = "attempts=" + std::to_string(report.candidates.size()) +
    " success=" + std::to_string(report.success);
  if (report.success)
  {
    const auto & selected = report.candidates[report.selected_candidate];
    metrics += " selected_source=" + selected.source_name +
      " selected_attempt=" + std::to_string(selected.attempt) +
      " path_rad=" + std::to_string(selected.metrics.joint_path_length) +
      " duration_s=" + std::to_string(selected.metrics.duration) +
      " max_joint_rad=" + std::to_string(selected.metrics.maximum_joint_travel);
  }
  PlanningTimer::event(rclcpp::get_logger("massage_planning_timing"),
    request.request_id + "/competition", "candidates", metrics);
  return best_result;
}

PlanCompetitionReport CompetitiveMotionPlanner::last_report() const
{
  std::lock_guard<std::mutex> lock(report_mutex_);
  return last_report_;
}

}  // namespace massage_motion
