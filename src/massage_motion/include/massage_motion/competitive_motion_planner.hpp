#ifndef MASSAGE_MOTION__COMPETITIVE_MOTION_PLANNER_HPP_
#define MASSAGE_MOTION__COMPETITIVE_MOTION_PLANNER_HPP_

#include <cstddef>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "massage_motion/motion_planner.hpp"

namespace massage_motion
{

struct PlanningSource
{
  std::string name;
  std::shared_ptr<IMotionPlanner> planner;
  std::size_t attempts{1};
  // 固定起点和目标的 Pilz LIN/CIRC 可声明为确定性规划源。
  bool deterministic_cartesian{false};
  // 原生关节 PTP 显式声明此能力，不能按名称推测；单次调用仍执行完整路径检查。
  bool deterministic_ptp{false};
};

// 路径指标为关节空间弧长 rad，时长为 s；权重决定评分，+inf 行程表示不启用筛选。
struct PlanCompetitionConfig
{
  double joint_path_length_weight{1.0};
  double trajectory_duration_weight{0.05};
  double maximum_joint_travel{std::numeric_limits<double>::infinity()};
};

// 行程指起终点的关节位移，不是累计行程或中间最大偏移。
struct JointTravelMetric
{
  std::string joint_name;
  double start_position{0.0};
  double goal_position{0.0};
  double signed_travel{0.0};
  double absolute_travel{0.0};
};

struct TrajectoryMetrics
{
  bool valid{false};
  std::string message;
  double joint_path_length{0.0};
  double duration{0.0};
  double maximum_joint_travel{0.0};
  std::string maximum_joint_travel_name;
  std::vector<JointTravelMetric> joint_travels;
};

struct PlanCandidateReport
{
  std::string source_name;
  std::size_t attempt{0};
  bool planning_success{false};
  bool accepted{false};
  double score{std::numeric_limits<double>::infinity()};
  TrajectoryMetrics metrics;
  std::string message;
  MotionError error{MotionError::kNone};
  std::int32_t moveit_error_code{0};
};

// 校验评分权重和行程上界；正无穷行程明确表示不启用该筛选规则。
std::string validate_plan_competition_config(const PlanCompetitionConfig & config);
// 一次候选的规划、轨迹指标、行程和评分检查，保留下层主故障。
PlanCandidateReport evaluate_plan_candidate(const PlanResult & result,
  const PlanCompetitionConfig & config, const std::string & source, std::size_t attempt);
std::string describe_candidate_failures(const std::vector<PlanCandidateReport> & candidates);

struct PlanCompetitionReport
{
  bool success{false};
  std::size_t selected_candidate{std::numeric_limits<std::size_t>::max()};
  std::vector<PlanCandidateReport> candidates;
};

// 计算离散关节轨迹指标；无效维度、时间或数值均返回 valid=false。
TrajectoryMetrics calculate_trajectory_metrics(
  const moveit_msgs::msg::RobotTrajectory & trajectory);

// 同步串行竞争，plan_mutex_ 保护调用顺序，report_mutex_ 保护最近一次报告。
class CompetitiveMotionPlanner final : public IMotionPlanner
{
public:
  CompetitiveMotionPlanner(
    std::vector<PlanningSource> sources,
    PlanCompetitionConfig config = {});

  PlanResult plan(const MotionRequest & request) override;
  PlanCompetitionReport last_report() const;

private:
  std::vector<PlanningSource> sources_;
  PlanCompetitionConfig config_;
  mutable std::mutex report_mutex_;
  std::mutex plan_mutex_;
  PlanCompetitionReport last_report_;
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__COMPETITIVE_MOTION_PLANNER_HPP_
