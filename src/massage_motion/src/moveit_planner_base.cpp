#include "massage_motion/moveit_planner_base.hpp"
#include "massage_motion/complete_planning_start.hpp"
#include "massage_motion/planning_budget.hpp"
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/validation_checks.hpp"
#include <stdexcept>
#include <utility>

namespace massage_motion
{
MoveItPlannerBase::MoveItPlannerBase(const rclcpp::Node::SharedPtr & node, PlannerConfig config)
: planner_config_(std::move(config)), logger_(rclcpp::get_logger("massage_planner"))
{
  if (!node) throw std::invalid_argument("Pilz planner node must not be null");
  if (planner_config_.planning_group.empty()) throw std::invalid_argument("planning_group must not be empty");
  if (planner_config_.end_effector_link.empty()) throw std::invalid_argument("end_effector_link must not be empty");
  if (planner_config_.reference_frame.empty()) throw std::invalid_argument("reference_frame must not be empty");
  if (planner_config_.planning_pipeline.empty()) throw std::invalid_argument("planning_pipeline must not be empty");
  logger_ = node->get_logger();
  move_group_ = std::make_shared<MoveGroupInterface>(node, planner_config_.planning_group);
  plan_client_ = node->create_client<moveit_msgs::srv::GetMotionPlan>("/plan_kinematic_path");
  state_scene_client_ = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
}

PlanResult MoveItPlannerBase::plan(const MotionRequest & request)
{
  PlanningBudget budget(request.planning_timeout);
  std::lock_guard<std::mutex> lock(plan_mutex_);
  PlanningTimer timing(logger_, request.request_id + "/" + planner_id());
  std::string stage = "validation";
  const auto fail = [&](MotionError error, const std::string & message, std::int32_t backend_code = 0) {
    PlanResult result;
    result.error = error;
    result.moveit_error_code = backend_code;
    result.planner_id = planner_id();
    result.planning_time = budget.elapsed();
    result.message = "request=" + request.request_id + " planner=" + result.planner_id + " stage=" + stage + " " + message;
    return result;
  };
  const auto stopped = [&]() {
    return fail(budget.remaining() <= 0.0 || PlanningReuseScope::expired() ? MotionError::kTimeout : MotionError::kCanceled,
      "planning budget exhausted or enclosing planning scope stopped; budget=" + detail::number(request.planning_timeout) + " s");
  };
  const auto validation = validate_motion_request(request);
  if (!validation.valid) return fail(validation.error, validation.message);
  if (request.motion_type != supported_motion_type())
    return fail(MotionError::kUnsupportedMotion, "required=" + to_string(supported_motion_type()) + " actual=" + to_string(request.motion_type));
  if (budget.stopped()) return stopped();
  try {
    stage = "configure";
    move_group_->clearPoseTargets();
    move_group_->clearPathConstraints();
    if (request.start_state) move_group_->setStartState(*request.start_state);
    else move_group_->setStartStateToCurrentState();
    move_group_->setPlanningPipelineId(planner_config_.planning_pipeline);
    move_group_->setPlannerId(planner_id());
    move_group_->setEndEffectorLink(planner_config_.end_effector_link);
    move_group_->setPoseReferenceFrame(planner_config_.reference_frame);
    move_group_->setMaxVelocityScalingFactor(request.velocity_scale);
    move_group_->setMaxAccelerationScalingFactor(request.acceleration_scale);
    const auto target = configure_target(request);
    if (!target.valid) return fail(target.error, target.message);
    timing.mark("configure");
    if (budget.stopped()) return stopped();

    MoveGroupInterface::Plan moveit_plan;
    moveit_plan.planning_time_ = 0.0;
    moveit::core::MoveItErrorCode error_code;
    if (request.start_state) {
      // 假想段终点不等待新的物理反馈；通过场景补全非规划组关节和 attached bodies。
      stage = "scene_service_discovery";
      if (!budget.wait_for_service(state_scene_client_)) return stopped();
      stage = "plan_service_discovery";
      if (!budget.wait_for_service(plan_client_)) return stopped();
      stage = "complete_start_scene";
      auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
      using Components = moveit_msgs::msg::PlanningSceneComponents;
      query->components.components = Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS;
      auto scene_future = state_scene_client_->async_send_request(query);
      if (!budget.wait_for_response(state_scene_client_, scene_future)) return stopped();
      const auto scene_response = scene_future.get();
      if (!scene_response) return fail(MotionError::kBackendUnavailable, "null planning scene response");
      auto query_plan = std::make_shared<moveit_msgs::srv::GetMotionPlan::Request>();
      move_group_->constructMotionPlanRequest(query_plan->motion_plan_request);
      try {
        query_plan->motion_plan_request.start_state = complete_planning_start(
          move_group_->getRobotModel(), planner_config_.planning_group,
          scene_response->scene.robot_state, *request.start_state);
      } catch (const std::invalid_argument & error) {
        return fail(MotionError::kInvalidRequest, error.what());
      }
      timing.mark("complete_start_scene");
      if (budget.stopped()) return stopped();
      stage = "plan_service_response";
      query_plan->motion_plan_request.allowed_planning_time = budget.remaining();
      auto future = plan_client_->async_send_request(query_plan);
      if (!budget.wait_for_response(plan_client_, future)) return stopped();
      const auto reply = future.get();
      if (!reply) return fail(MotionError::kBackendUnavailable, "null planning response");
      const auto & response = reply->motion_plan_response;
      error_code = moveit::core::MoveItErrorCode(response.error_code);
      moveit_plan.trajectory_ = response.trajectory;
      moveit_plan.start_state_ = response.trajectory_start;
      moveit_plan.planning_time_ = response.planning_time;
    } else {
      stage = "move_group_action";
      // MoveGroupInterface::plan 为同步 API，不能用本地 deadline 立即中断。
      // 将剩余预算交给求解器，并在返回后拒绝已超时的轨迹，不创建遗留规划线程。
      move_group_->setPlanningTime(budget.remaining());
      error_code = move_group_->plan(moveit_plan);
    }
    timing.mark("request_roundtrip");
    RCLCPP_INFO(logger_, "PLANNING SOLVER: request=%s reported_ms=%.3f",
      request.request_id.c_str(), moveit_plan.planning_time_ * 1000.0);
    if (error_code.val != moveit::core::MoveItErrorCode::SUCCESS) {
      MotionError error = MotionError::kPlanningFailed;
      if (error_code.val == moveit_msgs::msg::MoveItErrorCodes::TIMED_OUT) error = MotionError::kTimeout;
      if (error_code.val == moveit_msgs::msg::MoveItErrorCodes::PREEMPTED) error = MotionError::kCanceled;
      return fail(error, moveit::core::error_code_to_string(error_code), error_code.val);
    }
    if (budget.stopped()) return stopped();
    stage = "result";
    if (moveit_plan.trajectory_.joint_trajectory.points.empty() &&
        moveit_plan.trajectory_.multi_dof_joint_trajectory.points.empty())
      return fail(MotionError::kEmptyTrajectory, "planning response contains empty trajectory", error_code.val);
    PlanResult result;
    result.success = true;
    result.moveit_error_code = error_code.val;
    result.message = moveit::core::error_code_to_string(error_code);
    result.trajectory = std::move(moveit_plan.trajectory_);
    result.planning_time = moveit_plan.planning_time_;
    result.planner_id = planner_id();
    return result;
  } catch (const std::exception & error) {
    return fail(MotionError::kPlanningFailed, std::string("backend exception: ") + error.what());
  }
}
}  // namespace massage_motion
