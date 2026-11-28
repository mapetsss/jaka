/**
 * @file press_force_planning.cpp
 * @brief 只负责正式按压路线规划及轨迹门禁，不清零、不启动力控、不执行运动。
 */
#include "press_force_support.hpp"

namespace massage_task::press_detail
{
void validate_force_plan(const PlanResult &plan, const MassageTaskRequest &r,
                         IToolAlignmentValidator &validator, AlignmentCheck alignment_check)
{
  const auto &path = plan.trajectory.joint_trajectory;
  if (!plan.success || path.joint_names.empty() || path.points.empty())
    throw ForcePressFailure(MassageTaskError::kPlanningFailed,
                            "按压路线规划失败或为空: " + plan.message);
  for (const auto &point : path.points)
  {
    if (point.positions.size() != path.joint_names.size())
      throw ForcePressFailure(MassageTaskError::kPlanningFailed, "按压轨迹关节维数不一致");
    for (double value : point.positions)
      if (!std::isfinite(value))
        throw ForcePressFailure(MassageTaskError::kPlanningFailed, "按压轨迹包含非有限关节值");
  }
  massage_motion::ToolAlignmentGateConfig gate;
  gate.expected_orientation = r.contact_pose.pose.orientation;
  gate.desired_tool_z_world = {0, 0, -1};
  gate.maximum_axis_error = r.maximum_tool_axis_error;
  gate.inspect_all_samples = alignment_check == AlignmentCheck::kEverySample;
  const auto metrics = validator.validate_trajectory(plan.trajectory, gate);
  if (!metrics.valid || !metrics.accepted)
    throw ForcePressFailure(MassageTaskError::kToolAlignmentFailed,
                            "按压轨迹工具姿态门禁失败: " + metrics.message);
}

void validate_force_return(const PlanResult &plan, const MassageTaskRequest &r,
                           IReturnTrajectorySafetyValidator &validator)
{
  if (!plan.success || plan.trajectory.joint_trajectory.points.empty())
    throw ForcePressFailure(MassageTaskError::kPlanningFailed,
                            "回待机规划失败或为空: " + plan.message);
  const auto &p = r.press_force_profile;
  const double length = std::hypot(r.surface_tangent.x, r.surface_tangent.y);
  const double tx = r.surface_tangent.x / length, ty = r.surface_tangent.y / length;
  ReturnTrajectorySafetyConfig gate;
  gate.tool_link = r.tool_link;
  gate.surface_origin = p.surface;
  gate.surface_normal = {0, 0, 1};
  gate.surface_tangent = {tx, ty, 0};
  gate.minimum_diagnostic_link_z = r.safe_return_minimum_diagnostic_link_z;
  const double center =
      (p.fixture_center[0] - p.surface[0]) * tx + (p.fixture_center[1] - p.surface[1]) * ty;
  const double extent =
      (std::abs(tx) * p.fixture_size[0] + std::abs(ty) * p.fixture_size[1]) / 2 + p.margin;
  gate.protected_tangent_min = center - extent;
  gate.protected_tangent_max = center + extent;
  gate.protected_lateral_half_width =
      std::abs(-(p.fixture_center[0] - p.surface[0]) * ty +
               (p.fixture_center[1] - p.surface[1]) * tx) +
      (std::abs(ty) * p.fixture_size[0] + std::abs(tx) * p.fixture_size[1]) / 2 + p.margin;
  gate.minimum_surface_clearance = p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty;
  const auto checked = validator.validate(plan.trajectory, gate);
  if (!checked.valid || !checked.accepted)
    throw ForcePressFailure(MassageTaskError::kExecutionFailed,
                            "按压回待机净空门禁失败: " + checked.message);
}

namespace
{
PlanResult plan_preflight_motion(const MassageTaskRequest &r, MotionRequest motion, IMotionPlanner &planner)
{
  if (r.planning_canceled && r.planning_canceled())
    throw ForcePressFailure(MassageTaskError::kCanceled, "按压预检已取消");
  if (r.planning_deadline)
  {
    const double remaining = std::chrono::duration<double>(*r.planning_deadline - Clock::now()).count();
    if (remaining <= 0)
      throw ForcePressFailure(MassageTaskError::kPlanningFailed, "按压预检超过总期限");
    motion.planning_timeout = std::min(motion.planning_timeout, remaining);
  }
  auto result = planner.plan(motion);
  if (r.planning_deadline && Clock::now() >= *r.planning_deadline)
    throw ForcePressFailure(MassageTaskError::kPlanningFailed, "按压预检超过总期限");
  if (r.planning_canceled && r.planning_canceled())
    throw ForcePressFailure(MassageTaskError::kCanceled, "按压预检已取消");
  return result;
}
moveit_msgs::msg::RobotState terminal_state(const PlanResult &plan)
{
  moveit_msgs::msg::RobotState state;
  state.is_diff = true;
  state.joint_state.name = plan.trajectory.joint_trajectory.joint_names;
  state.joint_state.position = plan.trajectory.joint_trajectory.points.back().positions;
  return state;
}
}

ForcePressRoute plan_force_approach(const MassageTaskRequest &r, const ComplianceFeedback &initial,
                                  IMotionPlanner &planner, IToolAlignmentValidator &alignment)
{
  const auto &p = r.press_force_profile;
  ForcePressRoute route;
  route.precontact = r.contact_pose;
  route.precontact.pose.position.z = p.surface[2] + p.clearance;
  route.search = r.contact_pose;
  route.search.pose.position.z = p.surface[2] - p.maximum_depth;
  route.approach = lin_request(r, route.precontact, "/precontact", PressMotionPurpose::kLoading,
                               joints(initial));
  route.approach.motion_type = MotionType::kPtp;
  route.approach.velocity_scale = std::min(r.free_space_velocity_scale, 0.1);
  route.approach.acceleration_scale = std::min(r.free_space_acceleration_scale, 0.08);
  route.approach_plan = plan_preflight_motion(r, route.approach, planner);
  validate_force_plan(route.approach_plan, r, alignment, AlignmentCheck::kEndpoint);
  route.alignment.expected_orientation = r.contact_pose.pose.orientation;
  route.alignment.desired_tool_z_world = {0, 0, -1};
  route.alignment.maximum_axis_error = r.maximum_tool_axis_error;
  return route;
}

PlanResult plan_force_contact_route(const MassageTaskRequest &r, const ForcePressRoute &route,
                                   IMotionPlanner &planner, IToolAlignmentValidator &alignment)
{
  const auto search = plan_preflight_motion(r, lin_request(r, route.search, "/search-preflight",
      PressMotionPurpose::kLoading, terminal_state(route.approach_plan)), planner);
  validate_force_plan(search, r, alignment);
  auto exit = plan_preflight_motion(r, lin_request(r, route.precontact, "/release-preflight",
      PressMotionPurpose::kOutwardRelease, terminal_state(search)), planner);
  validate_force_plan(exit, r, alignment);
  return exit;
}

void plan_force_return_route(const MassageTaskRequest &r, const ForcePressRoute &route,
                             const PlanResult &exit, IMotionPlanner &planner,
                             IReturnTrajectorySafetyValidator &safety)
{
  auto back = route.approach;
  back.request_id = r.task_id + "/return-preflight";
  back.target = r.standby_target;
  back.start_state = terminal_state(exit);
  validate_force_return(plan_preflight_motion(r, back, planner), r, safety);
}
} // namespace massage_task::press_detail
