/**
 * @file moveit_technique_trajectory_planner.cpp
 * @brief 将推、位置按压及揉法路径转换为 LIN/CIRC 规划，并保留保持与周期语义。
 */

#include "massage_task/moveit_technique_trajectory_planner.hpp"

#include <algorithm>
#include <cmath>
#include <array>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tf2/exceptions.h"
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/planning_reuse_scope.hpp"
#include "massage_task/cycle_template_reuse.hpp"
#include "massage_task/technique_motion_limits.hpp"
#include <future>
#include "current/current_tool_transform.hpp"

namespace massage_task
{
namespace
{

double seconds(const builtin_interfaces::msg::Duration & duration)
{
  return static_cast<double>(duration.sec) +
         static_cast<double>(duration.nanosec) * 1.0e-9;
}

builtin_interfaces::msg::Duration duration_message(double value)
{
  builtin_interfaces::msg::Duration result;
  result.sec = static_cast<std::int32_t>(std::floor(value));
  result.nanosec = static_cast<std::uint32_t>(
    std::round((value - static_cast<double>(result.sec)) * 1.0e9));
  if (result.nanosec >= 1000000000U)
  {
    ++result.sec;
    result.nanosec -= 1000000000U;
  }
  return result;
}

geometry_msgs::msg::PoseStamped stamped(
  const geometry_msgs::msg::Pose & pose, const std::string & frame)
{
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = frame;
  result.pose = pose;
  return result;
}

moveit_msgs::msg::RobotState terminal_state(
  const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  moveit_msgs::msg::RobotState state;
  state.joint_state.name = trajectory.joint_trajectory.joint_names;
  state.joint_state.position = trajectory.joint_trajectory.points.back().positions;
  state.is_diff = true;
  return state;
}

double translation_distance(
  const geometry_msgs::msg::Pose & left,
  const geometry_msgs::msg::Pose & right)
{
  return std::sqrt(
    std::pow(left.position.x - right.position.x, 2) +
    std::pow(left.position.y - right.position.y, 2) +
    std::pow(left.position.z - right.position.z, 2));
}

massage_motion::PlanResult failed(const std::string & message)
{
  massage_motion::PlanResult result;
  result.error = massage_motion::MotionError::kPlanningFailed;
  result.message = message;
  return result;
}

}  // 匿名命名空间

MoveItTechniqueTrajectoryPlanner::MoveItTechniqueTrajectoryPlanner(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<massage_motion::IMotionPlanner> planner,
  double velocity_scale, double acceleration_scale, double timeout,
  std::string tool_frame, moveit::core::RobotModelConstPtr model)
: node_(node), model_(std::move(model)), logger_(node ? node->get_logger() : rclcpp::get_logger("technique_planner")),
  tf_buffer_(node ? std::make_unique<tf2_ros::Buffer>(node->get_clock()) : nullptr),
  tf_listener_(node ? std::make_unique<tf2_ros::TransformListener>(
      *tf_buffer_, node, false) : nullptr),
  planner_(std::move(planner)), velocity_scale_(velocity_scale),
  acceleration_scale_(acceleration_scale), timeout_(timeout),
  tool_frame_(std::move(tool_frame))
{
  if (!node || !planner_ || !std::isfinite(velocity_scale_) ||
    velocity_scale_ <= 0.0 || velocity_scale_ > 1.0 ||
    !std::isfinite(acceleration_scale_) || acceleration_scale_ <= 0.0 ||
    acceleration_scale_ > 1.0 || !std::isfinite(timeout_) || timeout_ <= 0.0 ||
    tool_frame_.empty())
  {
    throw std::invalid_argument("MoveIt 手法轨迹规划器依赖或配置无效");
  }
  if (!node_->has_parameter("reuse_technique_cycle_templates"))
    node_->declare_parameter("reuse_technique_cycle_templates", true);
  if (model_)
    scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
}

massage_motion::PlanResult MoveItTechniqueTrajectoryPlanner::plan(
  const massage_motion::TechniquePath & path,
  const moveit_msgs::msg::RobotState & start_state,
  bool align_to_current_tcp)
{
  massage_motion::PlanningTimer timing(logger_, "technique");
  if (path.points.size() < 2U || path.reference_frame.empty())
  {
    return failed("手法路径为空或缺少参考系");
  }

  if (!std::isfinite(path.press_hold_duration) || path.press_hold_duration < 0.0 ||
    path.press_hold_duration > 5.0 ||
    (path.type != massage_motion::TechniquePathType::kPress && path.press_hold_duration != 0.0))
    return failed("手法保持参数无效");
  auto aligned_path = path;
  if (align_to_current_tcp)
  {
    try
    {
      const auto current = tf_buffer_->lookupTransform(
        path.reference_frame, tool_frame_, tf2::TimePointZero);
      if (!detail::fresh_tool_transform(current, node_->get_clock()->now()))
        return failed("实际 TCP 的动态 TF 缺少有效时间戳、已过期或来自未来");
      const auto & nominal_start = path.points.front().pose.position;
      const double dx = current.transform.translation.x - nominal_start.x;
      const double dy = current.transform.translation.y - nominal_start.y;
      const double dz = current.transform.translation.z - nominal_start.z;
      for (auto & point : aligned_path.points)
      {
        point.pose.position.x += dx;
        point.pose.position.y += dy;
        point.pose.position.z += dz;
      }
      RCLCPP_INFO(
        logger_, "手法路径对齐实际接触 TCP: offset=[%.6f %.6f %.6f] m",
        dx, dy, dz);
    }
    catch (const tf2::TransformException & exception)
    {
      return failed(std::string("读取实际接触 TCP 失败: ") + exception.what());
    }
  }

  const auto & first = aligned_path.points.front().pose;
  std::vector<std::size_t> boundaries{0U};
  for (std::size_t index = 1U; index < aligned_path.points.size(); ++index)
  {
    if (translation_distance(first, aligned_path.points[index].pose) < 1.0e-7 &&
      translation_distance(first, aligned_path.points[index - 1U].pose) >= 1.0e-7)
    {
      boundaries.push_back(index);
    }
  }
  if (boundaries.back() != aligned_path.points.size() - 1U)
  {
    boundaries.push_back(aligned_path.points.size() - 1U);
  }

  if (aligned_path.knead_profile) {
    const auto & profile = *aligned_path.knead_profile;
    if (aligned_path.type != massage_motion::TechniquePathType::kKnead ||
      profile.cycles < 1U || profile.cycles > 20U ||
      aligned_path.knead_circle_points.size() != profile.cycles ||
      !std::isfinite(profile.total_duration_s) || profile.total_duration_s <= 0.0 ||
      !std::isfinite(aligned_path.duration) ||
      std::abs(aligned_path.duration - profile.total_duration_s) > 1.0e-9 ||
      aligned_path.points.front().time_from_start != 0.0 ||
      !std::isfinite(aligned_path.points.back().time_from_start) ||
      std::abs(aligned_path.points.back().time_from_start - profile.total_duration_s) > 1.0e-9)
      return failed("整动作揉法 profile 的圈数或总时长不一致");
    boundaries = {0U};
    for (const auto & circle : aligned_path.knead_circle_points) {
      if (circle.front() != boundaries.back() || circle.back() >= aligned_path.points.size() ||
        std::adjacent_find(circle.begin(), circle.end(), std::greater_equal<std::size_t>()) != circle.end())
        return failed("整动作揉法 profile 的几何边界无效");
      boundaries.push_back(circle.back());
    }
    if (boundaries.back() != aligned_path.points.size()-1U) return failed("profile closure missing");
  }
  if (aligned_path.press_hold_duration > 0.0)
  {
    if (aligned_path.holds.size() + 1U != boundaries.size())
      return failed("按法保持区间数与周期数不一致");
    for (const auto & h : aligned_path.holds)
    {
      if (h.duration != aligned_path.press_hold_duration || h.point_index + 1U >= aligned_path.points.size() ||
        aligned_path.points[h.point_index].pose != aligned_path.points[h.point_index+1U].pose ||
        std::abs(aligned_path.points[h.point_index+1U].time_from_start -
          aligned_path.points[h.point_index].time_from_start - h.duration) > 1e-8)
        return failed("按法保持区间元数据无效");
    }
  }
  else if (!aligned_path.holds.empty()) return failed("0秒路径不得携带保持区间");

  struct SegmentTarget
  {
    massage_motion::MotionType type;
    massage_motion::MotionTarget target;
  };
  std::vector<SegmentTarget> targets;
  if (aligned_path.type == massage_motion::TechniquePathType::kPush)
  {
    targets.push_back({
      massage_motion::MotionType::kLin,
      massage_motion::PoseTarget{
        stamped(aligned_path.points.back().pose, aligned_path.reference_frame)}});
  }
  else if (aligned_path.type == massage_motion::TechniquePathType::kPress)
  {
    for (std::size_t cycle = 1U; cycle < boundaries.size(); ++cycle)
    {
      const std::size_t begin = boundaries[cycle - 1U];
      const std::size_t end = boundaries[cycle];
      std::size_t deepest = begin;
      double largest_distance = -1.0;
      for (std::size_t index = begin; index <= end; ++index)
      {
        const double distance = translation_distance(
          first, aligned_path.points[index].pose);
        if (distance > largest_distance)
        {
          largest_distance = distance;
          deepest = index;
        }
      }
      targets.push_back({
        massage_motion::MotionType::kLin,
        massage_motion::PoseTarget{
          stamped(aligned_path.points[deepest].pose, aligned_path.reference_frame)}});
      targets.push_back({
        massage_motion::MotionType::kLin,
        massage_motion::PoseTarget{
          stamped(aligned_path.points[end].pose, aligned_path.reference_frame)}});
    }
  }
  else
  {
    for (std::size_t cycle = 1U; cycle < boundaries.size(); ++cycle)
    {
      const std::size_t begin = boundaries[cycle - 1U];
      const std::size_t end = boundaries[cycle];
      const std::size_t span = end - begin;
      const auto geometry = aligned_path.knead_profile ? aligned_path.knead_circle_points[cycle-1U] :
        std::array<std::size_t, 5>{begin, begin+span/4U, begin+span/2U, begin+3U*span/4U, end};
      const auto quarter = geometry[1], half = geometry[2], three_quarter = geometry[3];
      targets.push_back({
        massage_motion::MotionType::kCirc,
        massage_motion::CircularTarget{
          stamped(aligned_path.points[quarter].pose, aligned_path.reference_frame),
          stamped(aligned_path.points[half].pose, aligned_path.reference_frame)}});
      targets.push_back({
        massage_motion::MotionType::kCirc,
        massage_motion::CircularTarget{
          stamped(
            aligned_path.points[three_quarter].pose,
            aligned_path.reference_frame),
          stamped(aligned_path.points[end].pose, aligned_path.reference_frame)}});
    }
  }
  if (aligned_path.type == massage_motion::TechniquePathType::kPress && !targets.empty())
  {
    // 按控制器实际接收的重复终点进行规划，确保各周期终点一致。
    // 否则，对正弦曲线采样可能使各周期选取的下压深度略有不同。
    for (std::size_t index = 0; index < targets.size(); ++index)
      targets[index].target = index % 2U == 0U ? targets.front().target :
        massage_motion::MotionTarget{massage_motion::PoseTarget{
          stamped(first, aligned_path.reference_frame)}};
  }
  if (targets.empty())
  {
    return failed("无法从手法路径提取连续规划段");
  }

  bool reuse_enabled = true;
  node_->get_parameter_or("reuse_technique_cycle_templates", reuse_enabled, true);
  reuse_enabled = reuse_enabled && model_ && !align_to_current_tcp &&
    aligned_path.type != massage_motion::TechniquePathType::kPush &&
    massage_motion::PlanningReuseScope::generation();
  struct Template
  {
    massage_motion::MotionRequest request;
    massage_motion::PlanResult plan;
    moveit_msgs::msg::PlanningScene geometry;
  };
  std::vector<Template> templates;
  massage_motion::PtpSceneCache validation_scene;
  const auto validate = [&](const massage_motion::MotionRequest & request,
      const massage_motion::PlanResult & plan,
      const moveit_msgs::msg::PlanningScene * expected,
      moveit_msgs::msg::PlanningScene * snapshot) {
      if (!reuse_enabled || !request.start_state ||
        massage_motion::PlanningReuseScope::stopped()) return false;
      const auto service_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (!scene_client_->wait_for_service(std::chrono::milliseconds(20)))
        if (massage_motion::PlanningReuseScope::stopped() ||
          std::chrono::steady_clock::now() >= service_deadline) return false;
      if (massage_motion::PlanningReuseScope::stopped()) return false;
      auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
      query->components.components = 1023;
      auto future = scene_client_->async_send_request(query);
      const auto reply_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready)
      {
        if (massage_motion::PlanningReuseScope::stopped() ||
          std::chrono::steady_clock::now() >= reply_deadline)
        {
          scene_client_->remove_pending_request(future);
          return false;
        }
      }
      // Humble 返回 std::future<SharedResponse>；在场景特征比较和路径校验期间，
      // 必须保持响应对象存活。
      const auto response = future.get();
      if (!response) return false;
      const auto & message = response->scene;
      if (!fixed_cycle_scene(message, model_->getModelFrame())) return false;
      auto geometry = cycle_scene_geometry(message);
      if (expected && *expected != geometry) return false;
      try
      {
        auto & scene = validation_scene.update(model_, message, true);
        if (!validate_cycle_template(scene, request, plan.trajectory,
            "jaka_s5", tool_frame_)) return false;
      }
      catch (const std::exception &) {return false;}
      if (snapshot) *snapshot = std::move(geometry);
      return true;
    };
  massage_motion::PlanResult combined;
  moveit_msgs::msg::RobotState next_start = start_state;
  double time_offset = 0.0;
  for (std::size_t index = 0U; index < targets.size(); ++index)
  {
    if (massage_motion::PlanningReuseScope::stopped())
      return failed("整任务规划已取消或超过期限");
    massage_motion::PlanningTimer segment_timing(logger_, "segment_" + std::to_string(index + 1U));
    massage_motion::MotionRequest request;
    request.request_id = "technique_segment_" + std::to_string(index + 1U);
    request.motion_type = targets[index].type;
    request.target = targets[index].target;
    request.velocity_scale = velocity_scale_;
    request.acceleration_scale = acceleration_scale_;
    if (aligned_path.knead_profile) {
      const auto limits = technique_motion_limits(aligned_path.type);
      request.velocity_scale = aligned_path.knead_profile->peak_speed_m_s / limits.maximum_speed_m_s;
      request.acceleration_scale = aligned_path.knead_profile->acceleration_m_s2 / limits.maximum_acceleration_m_s2;
    }
    const double effective_velocity_scale = request.velocity_scale;
    const double effective_acceleration_scale = request.acceleration_scale;
    request.planning_timeout = timeout_;
    if (!next_start.joint_state.name.empty()) request.start_state = next_start;
    massage_motion::PlanResult segment;
    constexpr std::array<double, 3> circ_backoff{{1.0, 0.5, 0.25}};
    const std::size_t attempt_count =
      request.motion_type == massage_motion::MotionType::kCirc && !aligned_path.knead_profile ?
      circ_backoff.size() : 1U;
    for (std::size_t attempt = 0U; attempt < attempt_count; ++attempt)
    {
      const double factor = circ_backoff[attempt];
      request.velocity_scale = effective_velocity_scale * factor;
      request.acceleration_scale = effective_acceleration_scale * factor;
      bool hit = false;
      const auto reuse_started = std::chrono::steady_clock::now();
      if (reuse_enabled)
      {
        for (const auto & entry : templates)
        {
          if (same_cycle_template_request(entry.request, request) &&
            validate(request, entry.plan, &entry.geometry, nullptr))
          {
            segment = entry.plan;
            segment.planning_time = std::chrono::duration<double>(
              std::chrono::steady_clock::now()-reuse_started).count();
            hit = true;
            break;
          }
        }
      }
      if (!hit)
      {
        if (massage_motion::PlanningReuseScope::stopped())
          return failed("整任务规划已取消或超过期限");
        segment = planner_->plan(request);
        if (segment.success && reuse_enabled)
        {
          moveit_msgs::msg::PlanningScene geometry;
          if (validate(request, segment, nullptr, &geometry))
          {
            if (templates.size() >= 6U) templates.erase(templates.begin());
            templates.push_back({request, segment, std::move(geometry)});
          }
        }
      }
      massage_motion::PlanningTimer::event(logger_, request.request_id, "cycle_template",
        std::string("enabled=") + (reuse_enabled ? "true" : "false") +
        " hit=" + (hit ? "true" : "false"));
      if (massage_motion::PlanningReuseScope::stopped())
        return failed("整任务规划已取消或超过期限");
      if (segment.success) break;
      RCLCPP_WARN(
        logger_,
        "CIRC 规划比例退让: segment=%zu attempt=%zu/%zu velocity_scale=%.6f acceleration_scale=%.6f result=%s",
        index + 1U, attempt + 1U, attempt_count,
        request.velocity_scale, request.acceleration_scale,
        segment.message.c_str());
    }
    segment_timing.mark("plan_and_metrics");
    if (!segment.success || segment.trajectory.joint_trajectory.points.empty())
    {
      return failed(request.request_id + " 失败: " + segment.message);
    }
    if (combined.trajectory.joint_trajectory.joint_names.empty())
    {
      combined.trajectory.joint_trajectory.joint_names =
        segment.trajectory.joint_trajectory.joint_names;
    }
    else if (combined.trajectory.joint_trajectory.joint_names !=
      segment.trajectory.joint_trajectory.joint_names)
    {
      return failed("手法分段轨迹关节顺序不一致");
    }
    combined.execution_segments.push_back({
      request.request_id,
      request.motion_type,
      request.target,
      segment.trajectory,
      request.velocity_scale,
      request.acceleration_scale,
      segment.planner_id,
      aligned_path.nominal_speed});
    for (auto point : segment.trajectory.joint_trajectory.points)
    {
      if (aligned_path.press_hold_duration > 0.0 && !combined.trajectory.joint_trajectory.points.empty() &&
        seconds(point.time_from_start) == 0.0) continue;
      point.time_from_start = duration_message(
        time_offset + seconds(point.time_from_start));
      combined.trajectory.joint_trajectory.points.push_back(std::move(point));
    }
    time_offset = seconds(
      combined.trajectory.joint_trajectory.points.back().time_from_start);
    // 下压段终点复制为零速度保持区间，保持结束后才拼接回退段。
    // 元数据同步保留给原生执行后端，避免只延长总时间却提前下发回退。
    if (aligned_path.press_hold_duration > 0.0 && index % 2U == 0U)
    {
      auto & arrival = combined.trajectory.joint_trajectory.points.back();
      arrival.velocities.assign(arrival.positions.size(), 0.0);
      arrival.accelerations.assign(arrival.positions.size(), 0.0);
      combined.trajectory_holds.push_back({
        combined.trajectory.joint_trajectory.points.size() - 1U, aligned_path.press_hold_duration});
      auto end = arrival;
      time_offset += aligned_path.press_hold_duration;
      end.time_from_start = duration_message(time_offset);
      combined.trajectory.joint_trajectory.points.push_back(std::move(end));
    }
    combined.planning_time += segment.planning_time;
    next_start = terminal_state(segment.trajectory);
  }
  combined.success = true;
  combined.error = massage_motion::MotionError::kNone;
  combined.message = "手法分段轨迹规划并拼接成功";
  combined.planner_id = "semantic_cartesian_segments";
  if (aligned_path.type == massage_motion::TechniquePathType::kKnead)
  {
    // 上述所有半圆弧均保留在已校验轨迹中；使用一条原生命令执行完整闭合路径，
    // 避免在圈间边界等待 ROS 请求。
    if (translation_distance(first, aligned_path.points.back().pose) >= 1.0e-7 ||
      boundaries.size() < 2U || boundaries.size() > 21U)
      return failed("原生揉法要求1至20个完整闭合圆");
    auto whole_circle = combined.execution_segments.front();
    auto & target = std::get<massage_motion::CircularTarget>(whole_circle.target);
    target.circle_count = static_cast<unsigned int>(boundaries.size() - 1U);
    whole_circle.request_id = "technique_circle";
    if (aligned_path.knead_profile)
    {
      whole_circle.desired_cartesian_acceleration_m_s2 =
        aligned_path.knead_profile->acceleration_m_s2;
      // Pilz 半圆的局部首尾停点只用于几何检查。正式 real/sim 共用的稠密
      // profile 层会以绝对时间重新求完整 N 圈 IK/速度，替换这一检查轨迹。
      // 所有圈共用一个执行段，圈界不成为执行器的停稳或重规划边界。
    }
    else
    {
      // 旧匀速请求沿用最保守的已通过比例；profile 请求不做比例退让。
      for (const auto & segment : combined.execution_segments)
      {
        whole_circle.velocity_scale = std::min(whole_circle.velocity_scale, segment.velocity_scale);
        whole_circle.acceleration_scale = std::min(
          whole_circle.acceleration_scale, segment.acceleration_scale);
      }
    }
    whole_circle.trajectory = combined.trajectory;
    combined.execution_segments = {std::move(whole_circle)};
  }
  if (aligned_path.type == massage_motion::TechniquePathType::kPress)
  {
    if (translation_distance(first, aligned_path.points.back().pose) >= 1.0e-7 ||
      boundaries.size() < 2U || boundaries.size() > 21U)
      return failed("原生按法要求1至20个完整往返");
    auto whole_press = combined.execution_segments.front();
    auto & target = std::get<massage_motion::PoseTarget>(whole_press.target);
    target.linear_cycle_count = static_cast<unsigned int>(boundaries.size() - 1U);
    target.linear_hold_duration = aligned_path.press_hold_duration;
    whole_press.request_id = "technique_press_cycles";
    whole_press.trajectory = combined.trajectory;
    combined.execution_segments = {std::move(whole_press)};
  }
  return combined;
}

}  // 命名空间 massage_task
