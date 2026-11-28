/**
 * @file position_task_execution.cpp
 * @brief 实现位置手法与 PlanOnly 路线，管理规划复用、段内周期、停止和安全返回。
 */

#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/trajectory_check_policy.hpp"
#include "task_request_validation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include "massage_motion/planning_timer.hpp"
#include "massage_task/technique_motion_limits.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"

namespace massage_task
{
namespace
{

moveit_msgs::msg::RobotState terminal_state(const moveit_msgs::msg::RobotTrajectory &trajectory)
{
  moveit_msgs::msg::RobotState state;
  if (trajectory.joint_trajectory.points.empty())
  {
    return state;
  }
  state.joint_state.name = trajectory.joint_trajectory.joint_names;
  state.joint_state.position = trajectory.joint_trajectory.points.back().positions;
  state.is_diff = true;
  return state;
}

massage_motion::TechniquePathResult generate_path(const MassageTaskRequest &request)
{
  switch (request.technique)
  {
  case massage_motion::TechniquePathType::kPush:
  {
    auto path_request = request.push;
    path_request.start_pose = request.contact_pose;
    return massage_motion::TechniquePathGenerator::generate_push(path_request);
  }
  case massage_motion::TechniquePathType::kPress:
  {
    auto path_request = request.press;
    path_request.contact_pose = request.contact_pose;
    path_request.surface_normal_x = request.surface_normal.x;
    path_request.surface_normal_y = request.surface_normal.y;
    path_request.surface_normal_z = request.surface_normal.z;
    return massage_motion::TechniquePathGenerator::generate_press(path_request);
  }
  case massage_motion::TechniquePathType::kKnead:
  {
    auto path_request = request.knead;
    path_request.center_pose = request.contact_pose;
    return massage_motion::TechniquePathGenerator::generate_knead(path_request);
  }
  default:
  {
    massage_motion::TechniquePathResult result;
    result.message = "不支持的手法类型";
    return result;
  }
  }
}

massage_motion::MotionRequest
technique_start_motion(const MassageTaskRequest &request,
                       const geometry_msgs::msg::PoseStamped &first_contact_pose,
                       std::size_t repetition)
{
  massage_motion::MotionRequest motion;
  motion.request_id = request.task_id + "_technique_start_" + std::to_string(repetition + 1U);
  motion.motion_type = request.direct_joint_transfer ? massage_motion::MotionType::kPtp
                                                     : massage_motion::MotionType::kLin;
  motion.target = massage_motion::PoseTarget{first_contact_pose};
  motion.velocity_scale = request.free_space_velocity_scale;
  motion.acceleration_scale = request.direct_joint_transfer &&
                                      (request.skip_initial_standby || repetition > 0U) &&
                                      request.inter_segment_acceleration_scale > 0.0
                                  ? request.inter_segment_acceleration_scale
                                  : request.free_space_acceleration_scale;
  motion.planning_timeout = request.planning_timeout;
  motion.avoid_collisions = true;
  return motion;
}

bool is_start_state_mismatch(const massage_motion::ExecutionResult &execution)
{
  // Refresh is permitted only for a rejected, stopped request. A failure after
  // submission cannot authorize replay of a circle whose progress is unknown.
  return execution.responsibility == massage_motion::ExecutionResponsibility::None &&
         execution.error == massage_motion::ExecutionError::kRejected &&
         (execution.stop_confirmed() ||
          (execution.evidence.submission == massage_motion::MotionSubmission::NotSubmitted &&
           execution.evidence.stop == massage_motion::StopEvidence::Unobserved)) &&
         execution.backend_error_code == moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
}

} // namespace

// 一次同步 run 的私有上下文，明确阶段共享状态；不新增执行通道或工作线程。
class MassageTaskStateMachine::PositionTaskRun
{
public:
  PositionTaskRun(MassageTaskStateMachine &machine, const MassageTaskRequest &input)
      : owner(machine), request(input), timing_logger(rclcpp::get_logger("massage_task_timing")),
        pipeline_timing(timing_logger, "position_task_pipeline"),
        real(request.execution_environment == "real"),
        plan_only(request.execution_mode == MassageExecutionMode::kPlanOnly),
        free_space(request.execution_mode == MassageExecutionMode::kFreeSpace),
        direct_transfer(request.direct_joint_transfer && (free_space || plan_only)),
        planned_terminal_state(plan_only ? request.initial_planning_start : std::nullopt),
        cache(request.plan_cache)
  {
  }
  MassageTaskResult run()
  {
    if (!prepare_request())
      return result;
    if (!request.flow_managed)
      approach();
    execute_technique_cycles();
    return finish();
  }

private:
  enum class StartMismatchPolicy
  {
    kFail,
    kAllowRefresh
  };
  enum class SegmentPurpose
  {
    kTransfer,
    kTechnique
  };
  enum class PlanningPolicy
  {
    kUseValidatedCache,
    kRefreshStart
  };
  struct DispatchSettings
  {
    StartMismatchPolicy start_mismatch;
    SegmentPurpose purpose;
    double nominal_duration;
  };
  MassageTaskStateMachine &owner;
  const MassageTaskRequest &request;
  rclcpp::Logger timing_logger;
  massage_motion::PlanningTimer pipeline_timing;
  const bool real, plan_only, free_space, direct_transfer;
  MassageTaskResult result;
  MassageTaskRequest effective_request;
  bool motion_stop_confirmed{true};
  bool robot_moved{false}, route_progressed{false}, precontact_reached{false};
  geometry_msgs::msg::PoseStamped first_contact_pose, last_contact_pose;
  geometry_msgs::msg::PoseStamped precontact_pose, work_ready_pose, recovery_surface_pose;
  double nx{0}, ny{0}, nz{0};
  double tx{0}, ty{0}, tz{0};
  double protected_tangent_min{std::numeric_limits<double>::infinity()};
  double protected_tangent_max{-std::numeric_limits<double>::infinity()};
  double protected_lateral_half_width{0};
  std::optional<moveit_msgs::msg::RobotState> planned_terminal_state;
  massage_motion::ToolAlignmentGateConfig alignment_config;
  std::shared_ptr<TaskPlanCache> cache;
  std::size_t planning_operation{0}, active_technique_repetition{0};
  std::map<std::string, std::size_t> motion_occurrences;
  massage_motion::MotionRequest standby;

  bool prepare_request()
  {
    const double normal_norm = std::sqrt(request.surface_normal.x * request.surface_normal.x +
                                         request.surface_normal.y * request.surface_normal.y +
                                         request.surface_normal.z * request.surface_normal.z);
    massage_motion::ToolOrientationRequest orientation_request;
    orientation_request.surface_normal_world = {request.surface_normal.x, request.surface_normal.y,
                                                request.surface_normal.z};
    orientation_request.tangent_direction_world = {
        request.surface_tangent.x, request.surface_tangent.y, request.surface_tangent.z};
    const auto tool_orientation =
        massage_motion::make_surface_aligned_tool_orientation(orientation_request);
    if (request.flow_managed && (!free_space && !plan_only))
    {
      fail(MassageTaskError::kInvalidRequest, "局部流程仅允许已确认无接触的位置手法");
      result.error = result.primary_error;
      result.message = result.primary_message;
      return false;
    }
    if (request.execution_mode == MassageExecutionMode::kCompliantContact)
    {

      result.error = result.primary_error = MassageTaskError::kUnsupportedComplianceMode;
      result.message = result.primary_message =
          "旧通用接触流程已退役；接触任务必须使用显式 press_force profile";
      result.recovery_succeeded = true;
      result.final_state = MassageTaskState::kFault;
      owner.state_ = result.final_state;
      return false;
    }
    // 环境、授权、执行依赖和公共速度参数已由 run() 校验，此处只检查位置手法约束。
    const auto position_error =
        detail::validate_position_request(request, normal_norm, tool_orientation);
    if (!position_error.empty())
    {
      fail(MassageTaskError::kInvalidRequest, position_error);
    }

    if (result.primary_error != MassageTaskError::kNone)
    {
      transition(MassageTaskState::kFault);
      result.final_state = owner.state_.load();
      result.error = result.primary_error;
      result.message = result.primary_message;
      return false;
    }

    effective_request = request;
    pipeline_timing.mark("request_validation");
    effective_request.contact_pose.pose.orientation = tool_orientation.orientation;
    result.path_result = generate_path(effective_request);
    pipeline_timing.mark("path_generation");
    if (!result.path_result.success || result.path_result.path.points.empty())
    {
      fail(MassageTaskError::kInvalidRequest, "手法路径生成失败: " + result.path_result.message);
      transition(MassageTaskState::kFault);
      result.final_state = owner.state_.load();
      result.error = result.primary_error;
      result.message = result.primary_message;
      return false;
    }

    nx = request.surface_normal.x / normal_norm;
    ny = request.surface_normal.y / normal_norm;
    nz = request.surface_normal.z / normal_norm;
    first_contact_pose = effective_request.contact_pose;
    first_contact_pose.pose = result.path_result.path.points.front().pose;
    precontact_pose = first_contact_pose;
    precontact_pose.pose.position.x += nx * request.precontact_distance;
    precontact_pose.pose.position.y += ny * request.precontact_distance;
    precontact_pose.pose.position.z += nz * request.precontact_distance;
    work_ready_pose = precontact_pose;
    work_ready_pose.pose.position.x += nx * request.work_ready_clearance;
    work_ready_pose.pose.position.y += ny * request.work_ready_clearance;
    work_ready_pose.pose.position.z += nz * request.work_ready_clearance;
    last_contact_pose = effective_request.contact_pose;
    last_contact_pose.pose = result.path_result.path.points.back().pose;

    const double tangent_normal_projection = request.surface_tangent.x * nx +
                                             request.surface_tangent.y * ny +
                                             request.surface_tangent.z * nz;
    tx = request.surface_tangent.x - tangent_normal_projection * nx;
    ty = request.surface_tangent.y - tangent_normal_projection * ny;
    tz = request.surface_tangent.z - tangent_normal_projection * nz;
    const double tangent_norm = std::sqrt(tx * tx + ty * ty + tz * tz);
    tx /= tangent_norm;
    ty /= tangent_norm;
    tz /= tangent_norm;
    const double lx = ny * tz - nz * ty;
    const double ly = nz * tx - nx * tz;
    const double lz = nx * ty - ny * tx;
    for (const auto &point : result.path_result.path.points)
    {
      const double dx = point.pose.position.x - effective_request.contact_pose.pose.position.x;
      const double dy = point.pose.position.y - effective_request.contact_pose.pose.position.y;
      const double dz = point.pose.position.z - effective_request.contact_pose.pose.position.z;
      const double tangent_coordinate = dx * tx + dy * ty + dz * tz;
      const double lateral_coordinate = dx * lx + dy * ly + dz * lz;
      protected_tangent_min = std::min(protected_tangent_min, tangent_coordinate);
      protected_tangent_max = std::max(protected_tangent_max, tangent_coordinate);
      protected_lateral_half_width =
          std::max(protected_lateral_half_width, std::abs(lateral_coordinate));
    }
    protected_tangent_min -= request.safe_return_patient_margin;
    protected_tangent_max += request.safe_return_patient_margin;
    protected_lateral_half_width += request.safe_return_patient_margin;

    alignment_config.desired_tool_z_world = {-nx, -ny, -nz};
    alignment_config.expected_orientation = tool_orientation.orientation;
    alignment_config.maximum_axis_error = request.maximum_tool_axis_error;

    return true;
  }

  bool is_canceled()
  {
    // A backend cancellation is terminal even if the upper Action did not latch
    // its own cancel flag. It must also block automatic retreat/standby motion.
    return result.primary_error == MassageTaskError::kCanceled ||
           owner.cancel_requested_.load() ||
           (request.planning_canceled && request.planning_canceled());
  }

  void transition(MassageTaskState next)
  {
    owner.state_.store(next);
    result.state_trace.push_back(next);
    massage_motion::PlanningTimer::event(timing_logger, "task_state", "transition",
                                         "state=" + to_string(next));
  }

  void fail(MassageTaskError error, const std::string &message)
  {
    if (result.primary_error == MassageTaskError::kNone)
    {
      result.primary_error = error;
      result.primary_message = message;
    }
  }

  massage_motion::MotionRequest motion_request(const std::string &suffix,
                                               massage_motion::MotionType type,
                                               const massage_motion::MotionTarget &target,
                                               double velocity_scale,
                                               double acceleration_scale = 0.0)
  {
    massage_motion::MotionRequest motion;
    motion.request_id = request.task_id + "_" + suffix;
    motion.motion_type = type;
    motion.target = target;
    motion.velocity_scale = velocity_scale;
    motion.acceleration_scale = acceleration_scale > 0.0 ? acceleration_scale : velocity_scale;
    motion.planning_timeout = request.planning_timeout;
    motion.avoid_collisions = true;
    return motion;
  }

  // 缓存失效时从已确认完成的完整操作边界重建；当前与后续段由编排器统一连接。
  PlanReuseCheck rebuild_suffix()
  {
    if (is_canceled())
      return {ReuseDecision::kReject, "完整后缀重规划前已取消"};
    cache->invalidated.store(true);
    auto rebuilt = cache->rebuild_suffix(cache->completed_operations);
    if (is_canceled())
      return {ReuseDecision::kReject, "完整后缀重规划期间已取消"};
    return rebuilt;
  }

  void cache_log(const std::string &text)
  {
    if (cache && cache->log)
      cache->log(text);
  }

  // 请求相同仍不足以直接执行：缓存还需核对实际起点和当前场景。
  PlanReuseCheck check_cached(const massage_motion::PlanResult &plan)
  {
    massage_motion::PlanningTimer timing(timing_logger, "cache_validation");
    if (!cache || !cache->check)
      return PlanReuseCheck{ReuseDecision::kReplan, "未启用缓存验证"};
    return cache->check(plan.trajectory);
  }

  std::optional<massage_motion::ExecutionRequest> make_execution_request(
      const moveit_msgs::msg::RobotTrajectory &trajectory, const std::string &request_id,
      const massage_motion::MotionRequest *semantic_motion, const std::string &planner_id,
      double desired_cartesian_speed_m_s, const DispatchSettings &settings)
  {
    const auto timing =
        massage_motion::calculate_execution_timing(trajectory, request.execution_timing);
    if (!timing.valid)
    {
      fail(MassageTaskError::kInvalidRequest, "轨迹执行时限无效: " + timing.message);
      return std::nullopt;
    }
    massage_motion::ExecutionRequest execution;
    execution.cancellation = owner.cancellation_;
    execution.request_id = request_id;
    execution.robot_trajectory = trajectory;
    execution.timeout = timing.timeout;
    // 原生 LIN/CIRC 使用手法请求的笛卡尔速度；MoveIt 关节轨迹的时长
    // 可能远短于实际行程所需时间，例如 80 mm 在 5 mm/s 下需要 16 s。
    // 在保留原有受限时间余量的同时，允许该名义运动时长完整经过。
    if (real && settings.nominal_duration > 0.0)
    {
      const double cartesian_timeout = settings.nominal_duration + request.execution_timing.margin;
      if (!std::isfinite(cartesian_timeout))
      {
        fail(MassageTaskError::kInvalidRequest, "手法笛卡尔执行时限无效");
        return std::nullopt;
      }
      execution.timeout = std::max(execution.timeout, cartesian_timeout);
    }
    if (semantic_motion)
    {
      execution.has_motion_semantics = true;
      execution.motion_type = semantic_motion->motion_type;
      execution.velocity_scale = semantic_motion->velocity_scale;
      execution.acceleration_scale = semantic_motion->acceleration_scale;
      execution.planner_id = planner_id;
      execution.motion_target = semantic_motion->target;
      execution.desired_cartesian_speed_m_s = desired_cartesian_speed_m_s;
      if (settings.purpose == SegmentPurpose::kTechnique && result.path_result.path.knead_profile) {
        execution.desired_cartesian_acceleration_m_s2 = result.path_result.path.knead_profile->acceleration_m_s2;
        execution.knead_profile_version = massage_msgs::knead::kWholeAction;
      }
      if (settings.purpose == SegmentPurpose::kTechnique)
      {
        const auto limits = technique_motion_limits(request.technique);
        execution.maximum_cartesian_speed_m_s = limits.maximum_speed_m_s;
        execution.maximum_cartesian_acceleration_m_s2 = limits.maximum_acceleration_m_s2;
      }
    }
    return execution;
  }

  bool dispatch(const moveit_msgs::msg::RobotTrajectory &trajectory, const std::string &request_id,
                const massage_motion::MotionRequest *semantic_motion, const std::string &planner_id,
                double desired_cartesian_speed_m_s, const DispatchSettings &settings)
  {
    massage_motion::PlanningTimer dispatch_timing(timing_logger,
                                                  request_id + "/execution_dispatch");
    const auto execution = make_execution_request(
        trajectory, request_id, semantic_motion, planner_id,
        desired_cartesian_speed_m_s, settings);
    if (!execution)
      return false;
    result.last_execution_result = owner.executor_->execute(*execution);
    dispatch_timing.mark("executor_return");
    massage_motion::PlanningTimer::event(
        timing_logger, request_id, "motion_terminal",
        "success=" + std::to_string(result.last_execution_result.success) +
            " stop_confirmed=" + std::to_string(result.last_execution_result.stop_confirmed()));
    const bool known_clean_no_motion = motion_stop_confirmed &&
        result.last_execution_result.responsibility == massage_motion::ExecutionResponsibility::None &&
        result.last_execution_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted &&
        result.last_execution_result.evidence.stop == massage_motion::StopEvidence::Unobserved;
    if (!known_clean_no_motion)
      motion_stop_confirmed = motion_stop_confirmed && result.last_execution_result.stop_confirmed() &&
        result.last_execution_result.responsibility == massage_motion::ExecutionResponsibility::None;
    if (is_canceled())
    {
      fail(MassageTaskError::kCanceled, "运动执行期间任务被取消");
      return false;
    }
    if (!result.last_execution_result.success)
    {
      const bool retryable_start_mismatch =
          settings.start_mismatch == StartMismatchPolicy::kAllowRefresh && semantic_motion &&
          is_start_state_mismatch(result.last_execution_result);
      if (!retryable_start_mismatch)
      {
        fail(result.last_execution_result.status == massage_motion::ExecutionStatus::kCanceled
                 ? MassageTaskError::kCanceled
                 : MassageTaskError::kExecutionFailed,
             result.last_execution_result.message);
      }
      return false;
    }
    if (result.last_execution_result.responsibility == massage_motion::ExecutionResponsibility::Pending ||
      (!result.last_execution_result.stop_confirmed() && !known_clean_no_motion)) {
      fail(MassageTaskError::kExecutionFailed, "运动返回成功但停止未确认，拒绝后续运动");
      return false;
    }
    robot_moved = robot_moved ||
        result.last_execution_result.evidence.submission != massage_motion::MotionSubmission::NotSubmitted;
    return true;
  }

  massage_motion::PlanResult replan_segment(const massage_motion::PlanResult &plan,
                                            massage_motion::MotionRequest &semantic_motion)
  {
    if (cache && cache->rebuild_suffix)
    {
      massage_motion::PlanResult rebuilt;
      if (plan.execution_segments.size() != 1U)
      {
        rebuilt.message = "无法确认多子Goal手法的剩余周期，拒绝重发";
        return rebuilt;
      }
      const auto checked = rebuild_suffix();
      if (checked.decision != ReuseDecision::kReuse)
      {
        rebuilt.message = checked.message;
        return rebuilt;
      }
      const auto found = cache->techniques.find(active_technique_repetition);
      if (found == cache->techniques.end() || found->second.plan.execution_segments.size() != 1U)
      {
        rebuilt.message = "重建后缀缺少当前完整手法Goal";
        return rebuilt;
      }
      const auto &fresh_segment = found->second.plan.execution_segments.front();
      semantic_motion.target = fresh_segment.target;
      semantic_motion.velocity_scale = fresh_segment.velocity_scale;
      semantic_motion.acceleration_scale = fresh_segment.acceleration_scale;
      return found->second.plan;
    }
    const auto *circle = std::get_if<massage_motion::CircularTarget>(&semantic_motion.target);
    const auto *press = std::get_if<massage_motion::PoseTarget>(&semantic_motion.target);
    const bool cyclic =
        (circle && circle->circle_count > 0U) || (press && press->linear_cycle_count > 0U);
    const bool simulation_push =
        !real && result.path_result.path.type == massage_motion::TechniquePathType::kPush &&
        plan.execution_segments.size() == 1U;
    if (!cyclic && !simulation_push)
    {
      if (cache)
        ++cache->motion_plan_calls;
      return owner.motion_planner_->plan(semantic_motion);
    }
    // 起点变化后须重新检查完整手法路径。
    // 仿真中还需保留推法时序调整；若只重新规划原始 LIN，
    // 就会在没有提示的情况下丢失该调整。
    moveit_msgs::msg::RobotState live_start;
    live_start.is_diff = true;
    if (cache)
      ++cache->technique_plan_calls;
    auto replanned = owner.technique_planner_->plan(result.path_result.path, live_start, true);
    if (replanned.success && replanned.execution_segments.size() == 1U) {
      semantic_motion.target = replanned.execution_segments.front().target;
      semantic_motion.velocity_scale = replanned.execution_segments.front().velocity_scale;
      semantic_motion.acceleration_scale = replanned.execution_segments.front().acceleration_scale;
    }
    else
      replanned.success = false;
    return replanned;
  }

  bool execute_plan(const massage_motion::PlanResult &plan, const std::string &id,
                    const massage_motion::MotionRequest *motion = nullptr,
                    StartMismatchPolicy start_mismatch = StartMismatchPolicy::kFail,
                    double nominal_technique_duration = 0.0)
  {
    if (is_canceled())
    {
      fail(MassageTaskError::kCanceled, "任务已取消，拒绝下发后续运动");
      return false;
    }
    if (plan_only)
    {
      return true;
    }
    if (!plan.success || plan.trajectory.joint_trajectory.points.empty())
    {
      fail(MassageTaskError::kPlanningFailed,
           id + " 执行门禁拒绝：规划未成功或轨迹为空；未发送运动 Goal");
      return false;
    }

    const bool whole_knead = nominal_technique_duration > 0.0 &&
      result.path_result.path.knead_profile.has_value();
    const auto valid_whole_knead = [&](const massage_motion::PlanResult & candidate) {
      if (!whole_knead) return true;
      if (candidate.execution_segments.size() != 1U) return false;
      const auto & segment = candidate.execution_segments.front();
      const auto * circle = std::get_if<massage_motion::CircularTarget>(&segment.target);
      return segment.motion_type == massage_motion::MotionType::kCirc && circle &&
             circle->circle_count == result.path_result.path.knead_profile->cycles;
    };
    if (!valid_whole_knead(plan)) {
      fail(MassageTaskError::kPlanningFailed, "整动作揉法必须包含一个覆盖全部圈数的 CIRC 执行段");
      return false;
    }
    if (!plan.execution_segments.empty())
    {
      auto execution_segments = plan.execution_segments;
      const auto adopt_remaining = [&](const massage_motion::PlanResult & refreshed, std::size_t index) {
        if (whole_knead) {
          // Refresh only the complete action before its single Goal is sent.
          // There is no confirmed intermediate circle from which to resume.
          if (index != 0U || !valid_whole_knead(refreshed)) return false;
          execution_segments = refreshed.execution_segments;
        }
        return true;
      };
      for (std::size_t index = 0U; index < execution_segments.size(); ++index)
      {
        if (is_canceled())
        {
          fail(MassageTaskError::kCanceled, "任务在笛卡尔段执行前被取消");
          return false;
        }
        auto segment = execution_segments[index];
        massage_motion::MotionRequest semantic_motion;
        semantic_motion.request_id = segment.request_id;
        semantic_motion.motion_type = segment.motion_type;
        semantic_motion.target = segment.target;
        semantic_motion.velocity_scale = segment.velocity_scale;
        semantic_motion.acceleration_scale = segment.acceleration_scale;
        semantic_motion.planning_timeout = request.planning_timeout;
        semantic_motion.avoid_collisions = true;

        massage_motion::PlanResult refreshed;
        refreshed.success = true;
        refreshed.trajectory = segment.trajectory;
        refreshed.planner_id = segment.planner_id;
        auto check = check_cached(refreshed);
        if (check.decision == ReuseDecision::kReject)
        {
          fail(MassageTaskError::kExecutionFailed, check.message);
          return false;
        }
        if (check.decision == ReuseDecision::kReplan)
        {
          if (cache && !cache->task_id.empty())
            cache->invalidated.store(true);
          cache_log("PLAN CACHE REPLAN: " + segment.request_id + ": " + check.message);
          refreshed = replan_segment(plan, semantic_motion);
          if (!adopt_remaining(refreshed, index)) {
            refreshed.success = false; refreshed.message = "refreshed whole-action metadata mismatch";
          }
          segment = execution_segments[index];
        }
        else
        {
          cache_log("PLAN CACHE REUSE: " + segment.request_id + ": " + check.message);
        }
        if (!refreshed.success || refreshed.trajectory.joint_trajectory.points.empty())
        {
          fail(is_canceled() ? MassageTaskError::kCanceled : MassageTaskError::kPlanningFailed,
               "笛卡尔分段实时起点重规划失败: " + refreshed.message);
          return false;
        }
        if (cache && cache->rebuild_suffix && check.decision == ReuseDecision::kReplan)
        {
          const auto gate = check_cached(refreshed);
          if (gate.decision != ReuseDecision::kReuse)
          {
            cache->invalidated.store(true);
            fail(MassageTaskError::kPlanningFailed,
                 "后缀重建后手法起点/场景仍无效: " + gate.message);
            return false;
          }
        }
        auto refreshed_alignment_config = alignment_config;
        refreshed_alignment_config.inspect_all_samples = true;
        const auto refreshed_alignment = owner.alignment_validator_->validate_trajectory(
            refreshed.trajectory, refreshed_alignment_config);
        result.alignment_results.push_back(refreshed_alignment);
        if (!refreshed_alignment.valid || !refreshed_alignment.accepted)
        {
          fail(MassageTaskError::kToolAlignmentFailed,
               "笛卡尔分段实时起点工具姿态门禁失败: " + refreshed_alignment.message);
          return false;
        }
        if (!dispatch(refreshed.trajectory,
                      request.task_id + "_" + id + "_segment_" + std::to_string(index + 1U),
                      &semantic_motion, refreshed.planner_id, segment.desired_cartesian_speed_m_s,
                      {StartMismatchPolicy::kAllowRefresh, SegmentPurpose::kTechnique,
                       nominal_technique_duration}))
        {
          if (result.primary_error != MassageTaskError::kNone)
            return false;
          // 执行器在缓存校验之后、发送 Goal 之前检测到起点变化。
          if (cache && !cache->task_id.empty())
            cache->invalidated.store(true);
          cache_log("PLAN CACHE REPLAN: executor start gate rejected " + segment.request_id);
          refreshed = replan_segment(plan, semantic_motion);
          if (!adopt_remaining(refreshed, index)) {
            refreshed.success = false; refreshed.message = "refreshed whole-action metadata mismatch";
          }
          segment = execution_segments[index];
          if (!refreshed.success || refreshed.trajectory.joint_trajectory.points.empty())
          {
            fail(MassageTaskError::kPlanningFailed, "起点变化后重规划失败: " + refreshed.message);
            return false;
          }
          const auto metrics = owner.alignment_validator_->validate_trajectory(
              refreshed.trajectory, refreshed_alignment_config);
          result.alignment_results.push_back(metrics);
          if (!metrics.valid || !metrics.accepted)
          {
            fail(MassageTaskError::kToolAlignmentFailed, metrics.message);
            return false;
          }
          if (!dispatch(refreshed.trajectory,
                        request.task_id + "_" + id + "_segment_" + std::to_string(index + 1U) +
                            "_start_refresh",
                        &semantic_motion, refreshed.planner_id, segment.desired_cartesian_speed_m_s,
                        {start_mismatch, SegmentPurpose::kTechnique, nominal_technique_duration}))
            return false;
        }
      }
      return true;
    }

    return dispatch(plan.trajectory, request.task_id + "_" + id + "_execution", motion,
                    plan.planner_id, 0.0,
                    {start_mismatch, SegmentPurpose::kTransfer, nominal_technique_duration});
  }

  bool validate_alignment(const massage_motion::PlanResult &plan, AlignmentCheck alignment,
                          const std::string &scope)
  {
    auto config = alignment_config;
    config.inspect_all_samples = alignment == AlignmentCheck::kEverySample;
    auto metrics = owner.alignment_validator_->validate_trajectory(plan.trajectory, config);
    result.alignment_results.push_back(metrics);
    if (!metrics.valid || !metrics.accepted)
    {
      fail(MassageTaskError::kToolAlignmentFailed, scope + " 工具姿态门禁失败: " + metrics.message);
      return false;
    }
    return true;
  }

  massage_motion::PlanResult rebuilt_motion(const massage_motion::MotionRequest &motion,
                                            const std::string &key)
  {
    massage_motion::PlanResult rejected;
    const auto checked = rebuild_suffix();
    if (checked.decision != ReuseDecision::kReuse)
    {
      rejected.message = checked.message;
      return rejected;
    }
    const auto fresh = cache->motions.find(key);
    if (fresh == cache->motions.end() || !same_motion_geometry(motion, fresh->second.request))
    {
      rejected.message = "重建后缀的当前运动身份不匹配";
      return rejected;
    }
    const auto gate = check_cached(fresh->second.plan);
    if (gate.decision != ReuseDecision::kReuse)
    {
      cache->invalidated.store(true);
      rejected.message = "后缀重建后起点/场景仍无效: " + gate.message;
      return rejected;
    }
    return fresh->second.plan;
  }

  massage_motion::PlanResult plan_motion(massage_motion::MotionRequest motion,
                                         PlanningPolicy policy = PlanningPolicy::kUseValidatedCache)
  {
    const bool force_replan = policy == PlanningPolicy::kRefreshStart;
    if (plan_only && request.planning_deadline)
    {
      const auto remaining = std::chrono::duration<double>(*request.planning_deadline -
                                                           std::chrono::steady_clock::now())
                                 .count();
      if (remaining <= 0.0)
      {
        massage_motion::PlanResult expired;
        expired.message = "整任务预规划超过总期限";
        return expired;
      }
      motion.planning_timeout = std::min(motion.planning_timeout, remaining);
    }
    if (plan_only && planned_terminal_state.has_value())
    {
      motion.start_state = planned_terminal_state;
    }
    const auto base_key = motion.request_id.substr(request.task_id.size());
    const auto key = base_key + "#" +
                     std::to_string(force_replan ? motion_occurrences[base_key]
                                                 : ++motion_occurrences[base_key]);
    if (cache && plan_only)
    {
      cache->operation_order.push_back({key, 0U, false});
      if (planning_operation++ < request.resume_after_operations)
      {
        const auto found = cache->motions.find(key);
        if (found != cache->motions.end() && same_motion_geometry(motion, found->second.request))
          return found->second.plan;
        massage_motion::PlanResult rejected;
        rejected.message = "已完成运动的确认边界或几何身份缺失";
        return rejected;
      }
    }

    if (cache && !plan_only && cache->rebuild_suffix &&
        result.primary_error == MassageTaskError::kNone &&
        (force_replan || cache->invalidated.load()))
      return rebuilt_motion(motion, key);
    if (cache && !plan_only && !force_replan && !cache->invalidated.load())
    {
      const auto found = cache->motions.find(key);
      if (found != cache->motions.end() && same_motion_geometry(motion, found->second.request))
      {
        const auto check = check_cached(found->second.plan);
        if (check.decision == ReuseDecision::kReuse)
        {
          cache_log("PLAN CACHE REUSE: " + key + ": " + check.message);
          return found->second.plan;
        }
        if (check.decision == ReuseDecision::kReject)
        {
          massage_motion::PlanResult rejected;
          rejected.message = check.message;
          return rejected;
        }
        if (!cache->task_id.empty())
          cache->invalidated.store(true);
        cache_log("PLAN CACHE REPLAN: " + key + ": " + check.message);
        if (cache->rebuild_suffix && result.primary_error == MassageTaskError::kNone)
          return rebuilt_motion(motion, key);
      }
      else
      {
        if (!cache->task_id.empty())
          cache->invalidated.store(true);
        cache_log("PLAN CACHE REPLAN: " + key + ": missing or changed motion");
        if (cache->rebuild_suffix && result.primary_error == MassageTaskError::kNone)
          return rebuilt_motion(motion, key);
      }
    }
    if (cache)
      ++cache->motion_plan_calls;
    massage_motion::PlanningTimer motion_timing(timing_logger, "motion_entry");
    auto plan = owner.motion_planner_->plan(motion);
    if (plan_only && request.planning_deadline &&
        std::chrono::steady_clock::now() >= *request.planning_deadline)
    {
      plan.success = false;
      plan.message = "整任务预规划超过总期限";
    }
    if (cache && plan_only && plan.success && !plan.trajectory.joint_trajectory.points.empty())
      cache->motions[key] = {motion, plan};
    if (plan.success && !plan.trajectory.joint_trajectory.points.empty() && plan_only)
    {
      planned_terminal_state = terminal_state(plan.trajectory);
    }
    return plan;
  }

  bool plan_and_execute(massage_motion::MotionRequest motion, MassageTaskState next,
                        AlignmentCheck alignment = AlignmentCheck::kNone)
  {
    if (is_canceled())
    {
      fail(MassageTaskError::kCanceled, "任务在运动前被取消");
      return false;
    }
    transition(next);
    result.last_plan_result = plan_motion(motion);
    if (!result.last_plan_result.success)
    {
      fail(is_canceled() ? MassageTaskError::kCanceled : MassageTaskError::kPlanningFailed,
           result.last_plan_result.message);
      return false;
    }
    if (alignment != AlignmentCheck::kNone &&
        !validate_alignment(result.last_plan_result, alignment, to_string(next)))
    {
      return false;
    }
    if (!execute_plan(result.last_plan_result, to_string(next), &motion,
                      StartMismatchPolicy::kAllowRefresh))
    {
      const bool retryable_start_mismatch = result.primary_error == MassageTaskError::kNone &&
                                            is_start_state_mismatch(result.last_execution_result);
      if (!retryable_start_mismatch)
      {
        return false;
      }

      // 机械臂尚未运动：刷新实际规划起点，
      // 仅重新进行一次本段规划及安全校验。
      if (cache && !cache->task_id.empty())
        cache->invalidated.store(true);
      result.last_plan_result = plan_motion(motion, PlanningPolicy::kRefreshStart);
      if (!result.last_plan_result.success)
      {
        fail(MassageTaskError::kPlanningFailed,
             "PTP 起点刷新后的重规划失败: " + result.last_plan_result.message);
        return false;
      }
      if (alignment != AlignmentCheck::kNone &&
          !validate_alignment(result.last_plan_result, alignment,
                              to_string(next) + "_start_refresh"))
      {
        return false;
      }
      if (!execute_plan(result.last_plan_result, to_string(next) + "_start_refresh", &motion))
      {
        return false;
      }
    }
    if (cache && !plan_only)
      ++cache->completed_operations;
    route_progressed = true;
    return true;
  }

  void approach()
  {
    owner.recovery_required_ = true;
    transition(MassageTaskState::kReady);
    standby =
        motion_request("standby", massage_motion::MotionType::kPtp, request.standby_target,
                       request.free_space_velocity_scale, request.free_space_acceleration_scale);
    const auto work_ready = motion_request(
        "work_ready", massage_motion::MotionType::kPtp, massage_motion::PoseTarget{work_ready_pose},
        request.free_space_velocity_scale, request.free_space_acceleration_scale);
    const auto precontact = motion_request(
        "precontact", massage_motion::MotionType::kLin, massage_motion::PoseTarget{precontact_pose},
        request.free_space_velocity_scale, request.free_space_acceleration_scale);
    if (result.primary_error == MassageTaskError::kNone && !request.skip_initial_standby)
    {
      plan_and_execute(standby, MassageTaskState::kMoveStandby);
    }
    if (result.primary_error == MassageTaskError::kNone && !direct_transfer)
    {
      plan_and_execute(work_ready, MassageTaskState::kMoveWorkReady, AlignmentCheck::kEndpoint);
    }
    if (result.primary_error == MassageTaskError::kNone && !plan_only && !direct_transfer)
    {
      transition(MassageTaskState::kVerifyToolAlignment);
      auto current_metrics = owner.alignment_validator_->validate_current(
          effective_request.contact_pose.header.frame_id, alignment_config);
      result.alignment_results.push_back(current_metrics);
      if (!current_metrics.valid || !current_metrics.accepted)
      {
        fail(MassageTaskError::kToolAlignmentFailed,
             "work-ready 当前工具姿态门禁失败: " + current_metrics.message);
      }
    }
    if (result.primary_error == MassageTaskError::kNone && !direct_transfer)
    {
      precontact_reached = plan_and_execute(precontact, MassageTaskState::kMovePreContact,
                                            AlignmentCheck::kEverySample);
    }
  }

  // 在已确认的操作边界选用缓存或串行重建，规划失败原因写入同一个任务结果。
  bool prepare_technique_plan(std::size_t repetition, massage_motion::PlanResult &technique_plan,
                              bool &skip_technique)
  {
    moveit_msgs::msg::RobotState technique_start_state =
        terminal_state(result.last_plan_result.trajectory);
    if (request.flow_managed && !plan_only && repetition == 0U && request.initial_planning_start)
      technique_start_state = *request.initial_planning_start;
    active_technique_repetition = repetition;
    bool reuse_technique = false;
    skip_technique = plan_only && planning_operation++ < request.resume_after_operations;
    if (cache && plan_only)
    {
      cache->operation_order.push_back({{}, repetition, true});
      if (skip_technique)
      {
        const auto found = cache->techniques.find(repetition);
        if (found == cache->techniques.end() ||
            !same_technique_path(found->second.path, result.path_result.path))
        {
          fail(MassageTaskError::kInvalidRequest, "已完成手法的确认边界缺失");
          return false;
        }
        technique_plan = found->second.plan;
        reuse_technique = true;
      }
      technique_start_state = planned_terminal_state.value_or(moveit_msgs::msg::RobotState{});
      technique_start_state.is_diff = true;
    }
    if (cache && !plan_only && !cache->invalidated.load())
    {
      const auto found = cache->techniques.find(repetition);
      if (found != cache->techniques.end() &&
          same_technique_path(found->second.path, result.path_result.path))
      {
        const auto check = check_cached(found->second.plan);
        if (check.decision == ReuseDecision::kReject)
        {
          fail(MassageTaskError::kExecutionFailed, check.message);
          return false;
        }
        reuse_technique = check.decision == ReuseDecision::kReuse;
        if (!reuse_technique && !cache->task_id.empty())
          cache->invalidated.store(true);
        cache_log(std::string("PLAN CACHE ") + (reuse_technique ? "REUSE" : "REPLAN") +
                  ": technique session " + std::to_string(repetition + 1U) + ": " + check.message);
        if (reuse_technique)
          technique_plan = found->second.plan;
      }
      else
      {
        if (!cache->task_id.empty())
          cache->invalidated.store(true);
        cache_log("PLAN CACHE REPLAN: technique session missing or changed");
      }
    }
    if (!reuse_technique && cache && !plan_only && cache->rebuild_suffix)
    {
      const auto checked = rebuild_suffix();
      const auto found = cache->techniques.find(repetition);
      if (checked.decision != ReuseDecision::kReuse || found == cache->techniques.end())
      {
        fail(is_canceled() ? MassageTaskError::kCanceled : MassageTaskError::kPlanningFailed,
             checked.message.empty() ? "完整后缀缺少当前手法" : checked.message);
        return false;
      }
      const auto gate = check_cached(found->second.plan);
      if (gate.decision != ReuseDecision::kReuse)
      {
        cache->invalidated.store(true);
        fail(MassageTaskError::kPlanningFailed, "后缀重建后手法起点/场景仍无效: " + gate.message);
        return false;
      }
      technique_plan = found->second.plan;
      reuse_technique = true;
    }
    if (!reuse_technique)
    {
      if (plan_only && request.planning_deadline &&
          std::chrono::steady_clock::now() >= *request.planning_deadline)
        technique_plan.message = "整任务预规划超过总期限";
      else
      {
        if (cache)
          ++cache->technique_plan_calls;
        technique_plan = owner.technique_planner_->plan(
            result.path_result.path, technique_start_state,
            !plan_only || (request.resume_after_operations > 0U && !planned_terminal_state));
        if (plan_only && request.planning_deadline &&
            std::chrono::steady_clock::now() >= *request.planning_deadline)
        {
          technique_plan.success = false;
          technique_plan.message = "整任务预规划超过总期限";
        }
      }
    }
    if (cache && plan_only && technique_plan.success)
      cache->techniques[repetition] = {result.path_result.path, technique_plan};
    result.last_plan_result = technique_plan;
    if (!technique_plan.success || technique_plan.trajectory.joint_trajectory.points.empty())
    {
      fail(MassageTaskError::kPlanningFailed,
           "第 " + std::to_string(repetition + 1U) +
               " 次自由空间手法轨迹规划失败: " + technique_plan.message);
      return false;
    }
    return true;
  }

  void execute_technique_cycles()
  {
    recovery_surface_pose = first_contact_pose;
    const std::size_t repetition_count =
        request.technique == massage_motion::TechniquePathType::kPush ? request.push_repetitions
                                                                      : 1U;

    if (free_space || plan_only)
    {
      for (std::size_t repetition = 0U;
           repetition < repetition_count && result.primary_error == MassageTaskError::kNone;
           ++repetition)
      {
        const auto technique_start =
            technique_start_motion(request, first_contact_pose, repetition);
        // 首次入口由MotionFlow完成；后续推行之间仍保留局部回起点。
        if ((!request.flow_managed || repetition > 0U) &&
            !plan_and_execute(technique_start, MassageTaskState::kMoveTechniqueStart,
                              direct_transfer ? AlignmentCheck::kEndpoint
                                              : AlignmentCheck::kEverySample))
        {
          break;
        }

        massage_motion::PlanResult technique_plan;
        bool skip_technique = false;
        if (!prepare_technique_plan(repetition, technique_plan, skip_technique))
          break;
        if (!validate_alignment(technique_plan, AlignmentCheck::kEverySample,
                                "execute_technique_" + std::to_string(repetition + 1U)))
        {
          break;
        }
        if (plan_only && !skip_technique)
        {
          planned_terminal_state = terminal_state(technique_plan.trajectory);
        }
        transition(MassageTaskState::kExecuteTechnique);
        if (!execute_plan(technique_plan, "execute_technique_" + std::to_string(repetition + 1U),
                          nullptr, StartMismatchPolicy::kFail, result.path_result.path.duration))
        {
          break;
        }
        if (cache && !plan_only)
          ++cache->completed_operations;
        route_progressed = true;
        if (!(plan_only && result.path_result.path.knead_profile))
          ++result.completed_repetitions;
        switch (request.technique)
        {
        case massage_motion::TechniquePathType::kPush:
          ++result.completed_technique_cycles;
          break;
        case massage_motion::TechniquePathType::kPress:
          result.completed_technique_cycles += request.press.cycles;
          break;
        case massage_motion::TechniquePathType::kKnead:
          if (plan_only && result.path_result.path.knead_profile)
            result.planned_technique_cycles += request.knead.cycles;
          else
            result.completed_technique_cycles += request.knead.cycles;
          break;
        }
        if (!plan_only && request.on_cycle_completed)
          request.on_cycle_completed(result.completed_technique_cycles);
        recovery_surface_pose = last_contact_pose;

        // 直接转场通过下一次循环中已校验的 PTP 返回同一起点；分步转场在此回退。
        if (repetition + 1U < repetition_count && !direct_transfer)
        {
          auto end_precontact_pose = last_contact_pose;
          end_precontact_pose.pose.position.x += nx * request.precontact_distance;
          end_precontact_pose.pose.position.y += ny * request.precontact_distance;
          end_precontact_pose.pose.position.z += nz * request.precontact_distance;
          const auto inter_cycle_retreat = motion_request(
              "inter_cycle_retreat_" + std::to_string(repetition + 1U),
              massage_motion::MotionType::kLin, massage_motion::PoseTarget{end_precontact_pose},
              request.free_space_velocity_scale, request.free_space_acceleration_scale);
          if (!plan_and_execute(inter_cycle_retreat, MassageTaskState::kInterCycleRetreat,
                                AlignmentCheck::kEverySample))
          {
            break;
          }

          const auto inter_cycle_return = motion_request(
              "inter_cycle_return_" + std::to_string(repetition + 1U),
              massage_motion::MotionType::kLin, massage_motion::PoseTarget{precontact_pose},
              request.free_space_velocity_scale, request.free_space_acceleration_scale);
          if (!plan_and_execute(inter_cycle_return, MassageTaskState::kInterCycleReturn,
                                AlignmentCheck::kEverySample))
          {
            break;
          }
          recovery_surface_pose = first_contact_pose;
        }
      }
    }
  }

  // 返回运动仍受停止、取消、姿态与高度门禁约束；执行失败不覆盖最初故障。
  bool return_safely()
  {
    result.recovery_attempted = route_progressed || robot_moved;
    if (is_canceled())
      fail(MassageTaskError::kCanceled, "任务已取消");
    bool recovery_ok = motion_stop_confirmed;
    if (!request.flow_managed && precontact_reached && !direct_transfer && recovery_ok && !is_canceled())
    {
      auto recovery_raise_pose = recovery_surface_pose;
      const double recovery_clearance = request.precontact_distance + request.work_ready_clearance;
      recovery_raise_pose.pose.position.x += nx * recovery_clearance;
      recovery_raise_pose.pose.position.y += ny * recovery_clearance;
      recovery_raise_pose.pose.position.z += nz * recovery_clearance;
      const auto recovery_raise =
          motion_request("recovery_raise", massage_motion::MotionType::kLin,
                         massage_motion::PoseTarget{recovery_raise_pose},
                         request.free_space_velocity_scale, request.free_space_acceleration_scale);
      transition(MassageTaskState::kRetreat);
      const auto retreat_plan = plan_motion(recovery_raise);
      recovery_ok = retreat_plan.success &&
                    validate_alignment(retreat_plan, AlignmentCheck::kEverySample, "retreat") &&
                    execute_plan(retreat_plan, "retreat", &recovery_raise) && recovery_ok;

      const double overhead_distance =
          std::hypot(recovery_raise_pose.pose.position.x - work_ready_pose.pose.position.x,
                     recovery_raise_pose.pose.position.y - work_ready_pose.pose.position.y);
      if (recovery_ok && overhead_distance > 1.0e-6)
      {
        const auto overhead_return = motion_request(
            "return_overhead", massage_motion::MotionType::kLin,
            massage_motion::PoseTarget{work_ready_pose}, request.free_space_velocity_scale,
            request.free_space_acceleration_scale);
        transition(MassageTaskState::kReturnOverhead);
        const auto overhead_plan = plan_motion(overhead_return);
        recovery_ok =
            overhead_plan.success &&
            validate_alignment(overhead_plan, AlignmentCheck::kEverySample, "return_overhead") &&
            execute_plan(overhead_plan, "return_overhead", &overhead_return) && recovery_ok;
      }
      if (recovery_ok)
      {
        auto safe_exit_pose = effective_request.contact_pose;
        const double exit_tangent = protected_tangent_min - request.safe_return_exit_margin;
        safe_exit_pose.pose.position.x += tx * exit_tangent + nx * recovery_clearance;
        safe_exit_pose.pose.position.y += ty * exit_tangent + ny * recovery_clearance;
        safe_exit_pose.pose.position.z += tz * exit_tangent + nz * recovery_clearance;
        const auto safe_exit = motion_request("safe_return_exit", massage_motion::MotionType::kLin,
                                              massage_motion::PoseTarget{safe_exit_pose},
                                              request.free_space_velocity_scale,
                                              request.free_space_acceleration_scale);
        transition(MassageTaskState::kMoveSafeReturnExit);
        const auto safe_exit_plan = plan_motion(safe_exit);
        recovery_ok =
            safe_exit_plan.success &&
            validate_alignment(safe_exit_plan, AlignmentCheck::kEverySample, "safe_return_exit") &&
            execute_plan(safe_exit_plan, "safe_return_exit", &safe_exit) && recovery_ok;
      }
    }
    bool return_to_standby = request.return_to_standby;
    if (route_progressed && recovery_ok && free_space && !is_canceled() &&
        result.primary_error == MassageTaskError::kNone && request.decide_return_to_standby)
    {
      return_to_standby = request.decide_return_to_standby();
    }
    if (!request.flow_managed && route_progressed && recovery_ok && return_to_standby && !is_canceled() &&
        (!plan_only || result.primary_error == MassageTaskError::kNone))
    {
      const auto standby_plan = plan_motion(standby);
      if (standby_plan.success)
      {
        ReturnTrajectorySafetyConfig safety_config;
        safety_config.tool_link = request.tool_link;
        safety_config.minimum_tool_z = 0.0;
        safety_config.minimum_diagnostic_link_z = request.safe_return_minimum_diagnostic_link_z;
        safety_config.surface_origin = {{effective_request.contact_pose.pose.position.x,
                                         effective_request.contact_pose.pose.position.y,
                                         effective_request.contact_pose.pose.position.z}};
        safety_config.surface_normal = {{nx, ny, nz}};
        safety_config.surface_tangent = {{tx, ty, tz}};
        safety_config.protected_tangent_min = protected_tangent_min;
        safety_config.protected_tangent_max = protected_tangent_max;
        safety_config.protected_lateral_half_width = protected_lateral_half_width;
        safety_config.enforce_surface_clearance = !direct_transfer;
        safety_config.minimum_surface_clearance = request.safe_return_minimum_tool_clearance;
        auto safety_result =
            owner.return_safety_validator_->validate(standby_plan.trajectory, safety_config);
        result.return_safety_results.push_back(safety_result);
        if (!safety_result.valid || !safety_result.accepted)
        {
          fail(MassageTaskError::kExecutionFailed,
               "回待机轨迹高度门禁失败: " + safety_result.message);
        }
        recovery_ok = safety_result.valid && safety_result.accepted &&
                      execute_plan(standby_plan, "return_standby", &standby) && recovery_ok;
      }
      else
      {
        fail(MassageTaskError::kPlanningFailed, "上方回撤后的回待机规划失败");
        recovery_ok = false;
      }
    }
    return recovery_ok;
  }

  MassageTaskResult finish()
  {
    const bool recovery_ok = return_safely();
    std::lock_guard<std::mutex> final_lock(owner.cancel_mutex_);
    if (is_canceled())
    {
      fail(MassageTaskError::kCanceled, "任务已取消");
    }
    result.recovery_succeeded = recovery_ok;
    owner.recovery_required_ = !recovery_ok;

    if (result.primary_error == MassageTaskError::kNone && recovery_ok)
    {
      transition(MassageTaskState::kComplete);
      result.success = true;
      if (plan_only)
        result.planned_terminal_state = planned_terminal_state;
      result.final_state = owner.state_.load();
      result.message =
          plan_only ? "推拿任务完整流程只规划成功" : "推拿任务自由空间完整流程执行成功";
      return result;
    }
    // 恢复失败优先表现为恢复错误，同时保留 primary_error/primary_message 供追溯。
    if (!recovery_ok)
    {
      result.error = MassageTaskError::kRecoveryFailed;
      result.message = result.primary_message + "；停止或安全返回尚未确认";
      transition(MassageTaskState::kFault);
    }
    else if (result.primary_error == MassageTaskError::kCanceled)
    {
      result.error = result.primary_error;
      result.message = result.primary_message;
      transition(MassageTaskState::kCanceled);
    }
    else
    {
      result.error = result.primary_error;
      result.message = result.primary_message;
      transition(MassageTaskState::kFault);
    }
    result.final_state = owner.state_.load();
    return result;
  }
};

MassageTaskResult MassageTaskStateMachine::run_position_task(const MassageTaskRequest &request)
{
  return PositionTaskRun(*this, request).run();
}

} // namespace massage_task
