#include "massage_motion/pose_ik_competitive_planner.hpp"

#include <cmath>
#include <algorithm>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "massage_motion/motion_types.hpp"
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/planning_reuse_scope.hpp"
#include "massage_motion/planning_budget.hpp"

namespace massage_motion
{
namespace
{

bool finite_positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

moveit_msgs::msg::RobotState robot_state_from_joint_state(
  const sensor_msgs::msg::JointState & joint_state)
{
  moveit_msgs::msg::RobotState result;
  result.joint_state = joint_state;
  result.is_diff = true;
  return result;
}

bool same_pose_target(const geometry_msgs::msg::PoseStamped & left,
  const geometry_msgs::msg::PoseStamped & right)
{
  if (left.header.frame_id != right.header.frame_id) return false;
  const auto & a = left.pose;
  const auto & b = right.pose;
  const double differences[] = {a.position.x - b.position.x, a.position.y - b.position.y,
    a.position.z - b.position.z, a.orientation.x - b.orientation.x,
    a.orientation.y - b.orientation.y, a.orientation.z - b.orientation.z, a.orientation.w - b.orientation.w};
  return std::all_of(std::begin(differences), std::end(differences),
    [](double difference) {return std::isfinite(difference) && std::abs(difference) <= 1e-10;});
}

bool same_joint_seed(const std::vector<double> & left, const std::vector<double> & right)
{
  if (left.size() != right.size()) return false;
  for (std::size_t index = 0; index < left.size(); ++index)
    if (!std::isfinite(left[index] - right[index]) || std::abs(left[index] - right[index]) > 1e-6) return false;
  return true;
}

PlanResult failed_result(MotionError error, const std::string & message)
{
  PlanResult result;
  result.error = error;
  result.message = message;
  result.planner_id = "pose_ik_competition";
  return result;
}

// 规划源异常转为结果，保留请求身份；异常候选仍交给竞争报告记录。
PlanResult call_backend(IMotionPlanner & planner, const MotionRequest & request)
{
  try {return planner.plan(request);}
  catch (const std::exception & error) {
    return failed_result(MotionError::kPlanningFailed,
      "request=" + request.request_id + " stage=backend exception: " + error.what());
  }
}

PoseIkCandidateReport generate_candidates(
  const PoseIkGeneratorFunction & generator, const sensor_msgs::msg::JointState & seed,
  const geometry_msgs::msg::PoseStamped & target)
{
  try {return generator(seed, target);}
  catch (const std::exception & error) {
    PoseIkCandidateReport report;
    report.error = MotionError::kPlanningFailed;
    report.message = std::string("stage=ik_generator exception: ") + error.what();
    return report;
  }
}

}  // namespace

PoseIkCompetitivePlanner::PoseIkCompetitivePlanner(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<IMotionPlanner> planner,
  moveit::core::RobotModelConstPtr robot_model,
  PoseIkCompetitivePlannerConfig config)
: node_(std::move(node)),
  logger_(node_ ? node_->get_logger() : rclcpp::get_logger("pose_ik_competition")),
  planner_(std::move(planner)),
  config_(std::move(config)),
  generator_()
{
  if (const auto error = validate_plan_competition_config(config_.competition); !error.empty())
    throw std::invalid_argument("pose IK competition: " + error);
  if (const auto error = validate_pose_ik_generator_config(config_.ik); !error.empty())
    throw std::invalid_argument(error);
  if (!node_ || !planner_ || !robot_model || config_.planning_group.empty() ||
    config_.tip_link.empty() || config_.joint_state_topic.empty() ||
    !finite_positive(config_.joint_state_timeout))
  {
    throw std::invalid_argument("位姿 IK 竞争规划器依赖或配置无效");
  }
  auto generator = std::make_shared<PoseIkCandidateGenerator>(
    std::move(robot_model), config_.planning_group, config_.tip_link, config_.ik);
  generator_ = [generator](
    const sensor_msgs::msg::JointState & state,
    const geometry_msgs::msg::PoseStamped & pose)
    {
      return generator->generate(state, pose);
    };
  revalidate_ = [generator](auto & report, const auto & seed, const auto & target) {
      return generator->revalidate(report, seed, target);
    };
  if (!node_->has_parameter("reuse_task_ik_candidates"))
    node_->declare_parameter("reuse_task_ik_candidates", true);
  subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    config_.joint_state_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr message)
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex_);
      latest_joint_state_ = *message;
      latest_joint_state_received_ = std::chrono::steady_clock::now();
    });
}

PoseIkCompetitivePlanner::PoseIkCompetitivePlanner(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<IMotionPlanner> planner,
  PoseIkGeneratorFunction generator,
  PoseIkCompetitivePlannerConfig config, PoseIkRevalidationFunction revalidate)
: node_(std::move(node)),
  logger_(node_ ? node_->get_logger() : rclcpp::get_logger("pose_ik_competition")),
  planner_(std::move(planner)),
  config_(std::move(config)),
  generator_(std::move(generator)), revalidate_(std::move(revalidate))
{
  if (const auto error = validate_plan_competition_config(config_.competition); !error.empty())
    throw std::invalid_argument("pose IK competition: " + error);
  if (const auto error = validate_pose_ik_generator_config(config_.ik); !error.empty())
    throw std::invalid_argument(error);
  if (!node_ || !planner_ || !generator_ || config_.planning_group.empty() ||
    config_.tip_link.empty() || config_.joint_state_topic.empty() ||
    !finite_positive(config_.joint_state_timeout))
  {
    throw std::invalid_argument("位姿 IK 竞争规划器依赖或配置无效");
  }
  if (!node_->has_parameter("reuse_task_ik_candidates"))
    node_->declare_parameter("reuse_task_ik_candidates", true);
  subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    config_.joint_state_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr message)
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex_);
      latest_joint_state_ = *message;
      latest_joint_state_received_ = std::chrono::steady_clock::now();
    });
}

sensor_msgs::msg::JointState PoseIkCompetitivePlanner::fixed_start_joint_state(
  const MotionRequest & request, std::string * error) const
{
  sensor_msgs::msg::JointState state;
  if (request.start_state.has_value())
  {
    state = request.start_state->joint_state;
  }
  else
  {
    std::lock_guard<std::mutex> lock(joint_state_mutex_);
    state = latest_joint_state_;
    if (latest_joint_state_received_ == std::chrono::steady_clock::time_point{} ||
      std::chrono::duration<double>(
        std::chrono::steady_clock::now() - latest_joint_state_received_).count() >
      config_.joint_state_timeout)
    {
      if (error) *error = "没有收到新鲜的 /joint_states";
      return sensor_msgs::msg::JointState();
    }
  }
  if (state.name.empty() || state.name.size() != state.position.size())
  {
    if (error) *error = "起始关节状态为空或名称/位置数量不一致";
    return sensor_msgs::msg::JointState();
  }
  return state;
}

PlanResult PoseIkCompetitivePlanner::plan(const MotionRequest & request)
{
  PlanningBudget budget(request.planning_timeout);
  std::lock_guard<std::mutex> lock(plan_mutex_);
  if (!std::isfinite(request.planning_timeout) || request.planning_timeout <= 0.0)
    return failed_result(MotionError::kInvalidRequest, "request=" + request.request_id + " planning_timeout must be finite >0 s");
  PlanningDeadlineScope deadline(budget.remaining());
  const auto * pose_target = std::get_if<PoseTarget>(&request.target);
  if (request.motion_type != MotionType::kPtp || !pose_target)
  {
    if (budget.stopped()) return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
      "request=" + request.request_id + " stage=forward planning stopped");
    auto forwarded = request;
    forwarded.planning_timeout = budget.remaining();
    auto result = call_backend(*planner_, forwarded);
    if (budget.stopped()) return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
      "request=" + request.request_id + " stage=forward planning stopped after backend");
    return result;
  }

  PlanningTimer timing(logger_, request.request_id + "/pose_ik");
  std::string state_error;
  const auto start_joint_state = fixed_start_joint_state(request, &state_error);
  if (!state_error.empty())
  {
    return failed_result(
      MotionError::kPlanningFailed,
      "request=" + request.request_id + " stage=start_state PTP 位姿动态 IK 无法固定起始状态: " + state_error);
  }
  timing.mark("fresh_start_state");
  bool enabled = true;
  node_->get_parameter_or("reuse_task_ik_candidates", enabled, true);
  const auto generation = PlanningReuseScope::generation();
  if (generation != cache_generation_ || !enabled || !generation)
  {
    candidate_cache_.clear();
    cache_generation_ = generation;
  }
  const bool reusable = enabled && generation && revalidate_ && request.start_state;
  PoseIkCandidateReport ik_report;
  bool cache_hit = false;
  if (reusable)
  {
    for (const auto & entry : candidate_cache_)
    {
      if (!same_pose_target(entry.target, pose_target->pose)) continue;
      const auto ordered = order_joint_state_positions(entry.report.variable_names, start_joint_state);
      if (!ordered.valid || !same_joint_seed(ordered.positions, entry.seed)) continue;
      ik_report = entry.report;
      try {
        if (revalidate_(ik_report, start_joint_state, pose_target->pose)) {
          cache_hit = true;
          break;
        }
      } catch (const std::exception & error) {
        return failed_result(MotionError::kPlanningFailed,
          "request=" + request.request_id + " stage=ik_revalidation exception: " + error.what());
      }
    }
  }
  if (budget.stopped())
    return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
      "request=" + request.request_id + " stage=ik_generation planning stopped");
  if (!cache_hit) ik_report = generate_candidates(generator_, start_joint_state, pose_target->pose);
  if (budget.stopped()) return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
    "request=" + request.request_id + " stage=ik_generation planning stopped after generator");
  timing.mark("ik_generation");
  PlanningTimer::event(logger_, request.request_id + "/pose_ik", "ik_reuse",
    std::string("enabled=") + (reusable ? "true" : "false") + " hit=" + (cache_hit ? "true" : "false") +
    " generated_attempts=" + std::to_string(cache_hit ? 0U : ik_report.attempts.size()));
  PlanningTimer::event(logger_, request.request_id + "/pose_ik", "ik_candidates",
    "attempts=" + std::to_string(ik_report.attempts.size()) +
    " unique=" + std::to_string(ik_report.candidates.size()) +
    " success=" + std::to_string(ik_report.success));
  RCLCPP_INFO(
    logger_,
    "PTP 动态 IK: success=%s, attempts=%zu, unique=%zu, "
    "translation=%.6f m, rotation=%.6f rad, tip=%s, solver_tip=%s",
    ik_report.success ? "true" : "false", ik_report.attempts.size(),
    ik_report.candidates.size(), ik_report.target_distance.translation,
    ik_report.target_distance.rotation, ik_report.requested_tip_link.c_str(),
    ik_report.solver_tip_link.c_str());
  if (!ik_report.success)
  {
    return failed_result(
      ik_report.error == MotionError::kNone ? MotionError::kPlanningFailed : ik_report.error,
      "request=" + request.request_id + " PTP 位姿动态 IK 失败: " + ik_report.message);
  }

  auto result = plan_candidates(request, start_joint_state, ik_report);
  if (cache_hit && !result.success && result.error == MotionError::kPlanningFailed && !budget.stopped())
  {
    candidate_cache_.clear();
    cache_hit = false;
    ik_report = generate_candidates(generator_, start_joint_state, pose_target->pose);
    timing.mark("ik_regeneration");
    PlanningTimer::event(logger_, request.request_id + "/pose_ik", "ik_reuse_fallback",
      "generated_attempts=" + std::to_string(ik_report.attempts.size()));
    if (budget.stopped()) return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
      "request=" + request.request_id + " stage=ik_regeneration planning stopped");
    if (ik_report.success) result = plan_candidates(request, start_joint_state, ik_report);
    else result = failed_result(ik_report.error == MotionError::kNone ? MotionError::kPlanningFailed : ik_report.error,
      result.message + "; full IK regeneration failed: " + ik_report.message);
  }
  if (reusable && result.success && !cache_hit)
  {
    const auto ordered = order_joint_state_positions(ik_report.variable_names, start_joint_state);
    if (ordered.valid)
    {
      if (candidate_cache_.size() >= 64U) candidate_cache_.erase(candidate_cache_.begin());
      candidate_cache_.push_back({pose_target->pose, ordered.positions, ik_report});
    }
  }
  return result;
}

PlanResult PoseIkCompetitivePlanner::plan_candidates(const MotionRequest & request,
  const sensor_msgs::msg::JointState & start_joint_state, const PoseIkCandidateReport & ik_report)
{
  PlanResult best;
  double best_score = std::numeric_limits<double>::infinity();
  std::size_t accepted = 0U;
  std::size_t selected = std::numeric_limits<std::size_t>::max();
  const auto fixed_start = robot_state_from_joint_state(start_joint_state);
  std::vector<PlanCandidateReport> reports;
  for (std::size_t index = 0U; index < ik_report.candidates.size(); ++index)
  {
    if (PlanningReuseScope::stopped() || PlanningDeadlineScope::expired())
      return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
        "request=" + request.request_id + " stage=ik_candidates planning stopped");
    MotionRequest candidate_request = request;
    candidate_request.request_id = request.request_id + "_ik_" +
      std::to_string(index + 1U);
    candidate_request.planning_timeout = std::min({request.planning_timeout,
      PlanningDeadlineScope::remaining(), PlanningReuseScope::remaining()});
    candidate_request.target = JointTarget{ik_report.candidates[index].positions};
    candidate_request.start_state = fixed_start;
    const auto candidate = call_backend(*planner_, candidate_request);
    if (PlanningReuseScope::stopped() || PlanningDeadlineScope::expired())
      return failed_result(PlanningReuseScope::canceled() ? MotionError::kCanceled : MotionError::kTimeout,
        "request=" + request.request_id + " stage=ik_candidates backend stopped: " + candidate.message);
    auto report = evaluate_plan_candidate(candidate, config_.competition, "ik", index + 1);
    const auto & metrics = report.metrics;
    const bool within_limit = report.accepted;
    const double score = report.score;
    const auto & candidate_message = report.message;
    RCLCPP_INFO(
      logger_,
      "PTP IK 单候选[%zu]: source_attempt=%zu, planned=%s, accepted=%s, "
      "score=%.6f, path=%.6f rad, duration=%.3f s, max_joint=%.6f rad, message=%s",
      index, ik_report.candidates[index].source_attempt,
      candidate.success ? "true" : "false", within_limit ? "true" : "false",
      score, metrics.joint_path_length, metrics.duration,
      metrics.maximum_joint_travel, candidate_message.c_str());
    reports.push_back(report);
    if (within_limit)
    {
      ++accepted;
      if (score < best_score)
      {
        best = candidate;
        best_score = score;
        selected = index;
      }
    }
  }
  if (selected == std::numeric_limits<std::size_t>::max())
  {
    RCLCPP_ERROR(
      logger_,
      "PTP IK 竞争汇总: FAIL: accepted=0/%zu；本次 PTP 不得执行",
      ik_report.candidates.size());
    auto failure = failed_result(
      !reports.empty() && reports.front().error != MotionError::kNone ? reports.front().error : MotionError::kPlanningFailed,
      "request=" + request.request_id + " PTP 位姿 IK 候选均未生成可接受轨迹" + describe_candidate_failures(reports));
    if (!reports.empty()) failure.moveit_error_code = reports.front().moveit_error_code;
    return failure;
  }
  std::ostringstream message;
  message << "PTP 位姿 IK 竞争规划成功: selected=" << selected
          << ", accepted=" << accepted << "/" << ik_report.candidates.size()
          << ", score=" << best_score;
  best.message = message.str();
  best.planner_id = "pose_ik_competition";
  RCLCPP_INFO(
    logger_,
    "PTP IK 竞争汇总: PASS: selected=%zu, accepted=%zu/%zu, "
    "score=%.6f；只有此汇总为 PASS 才允许执行",
    selected, accepted, ik_report.candidates.size(), best_score);
  return best;
}

}  // namespace massage_motion
