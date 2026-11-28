#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "moveit/robot_model_loader/robot_model_loader.h"

#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/pose_ik_competitive_planner.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/moveit_technique_trajectory_planner.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"

namespace
{

geometry_msgs::msg::PoseStamped work_pose()
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.position.x = -0.471238630147741;
  pose.pose.position.y = 0.156275068796867;
  pose.pose.position.z = 0.281381721182422;
  // 状态机根据表面法向和切向计算实际使用的姿态；
  // 此单位四元数仅作为有限的输入占位值。
  pose.pose.orientation.w = 1.0;
  return pose;
}

massage_motion::TechniquePathType technique_type(const std::string & value)
{
  if (value == "push") return massage_motion::TechniquePathType::kPush;
  if (value == "press") return massage_motion::TechniquePathType::kPress;
  if (value == "knead") return massage_motion::TechniquePathType::kKnead;
  throw std::invalid_argument("technique 必须是 push、press 或 knead");
}

}  // 匿名命名空间

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "massage_task_sim_demo",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor ros_executor;
  ros_executor.add_node(node);
  std::thread spin_thread([&]() {ros_executor.spin();});

  int exit_code = 1;
  try
  {
    std::string technique_name = "push";
    std::string execution_mode_name = "plan_only";
    int planning_attempts = 5;
    double work_ready_clearance = 0.05;
    double maximum_tool_axis_error_degrees = 3.0;
    double push_length = 0.08;
    int push_repetitions = 3;
    double press_hold_duration = 0.0;
    int press_cycles = 3;
    int knead_cycles = 3;
    node->get_parameter_or("technique", technique_name, technique_name);
    node->get_parameter_or(
      "execution_mode", execution_mode_name, execution_mode_name);
    massage_task::MassageExecutionMode execution_mode;
    if (!massage_task::parse_execution_mode(execution_mode_name, &execution_mode))
    {
      throw std::invalid_argument(
              "execution_mode 必须是 plan_only、free_space 或 compliant_contact");
    }
    if (execution_mode_name == "compliant_contact")
    {
      throw std::invalid_argument(
              "旧控制器接触演示已淘汰；请使用独立 MuJoCo 接触任务或原生力控测试夹具。"
              "此入口仅支持 plan_only/free_space，不提供合成力接触验收。");
    }
    node->get_parameter_or("planning_attempts", planning_attempts, planning_attempts);
    node->get_parameter_or(
      "work_ready_clearance", work_ready_clearance, work_ready_clearance);
    node->get_parameter_or(
      "maximum_tool_axis_error_degrees", maximum_tool_axis_error_degrees,
      maximum_tool_axis_error_degrees);
    node->get_parameter_or("push_length", push_length, push_length);
    node->get_parameter_or(
      "push_repetitions", push_repetitions, push_repetitions);
    node->get_parameter_or("press_hold_duration", press_hold_duration, press_hold_duration);
    node->get_parameter_or("press_cycles", press_cycles, press_cycles);
    node->get_parameter_or("knead_cycles", knead_cycles, knead_cycles);
    if (planning_attempts < 1 || planning_attempts > 10 ||
      !std::isfinite(work_ready_clearance) || work_ready_clearance <= 0.0 ||
      !std::isfinite(maximum_tool_axis_error_degrees) ||
      maximum_tool_axis_error_degrees <= 0.0 ||
      maximum_tool_axis_error_degrees > 30.0 ||
      !std::isfinite(push_length) || push_length <= 0.0 ||
      push_repetitions < 1 || push_repetitions > 20 ||
      press_cycles < 1 || press_cycles > 20 ||
      knead_cycles < 1 || knead_cycles > 20)
    {
      throw std::invalid_argument(
              "自由空间规划、方向或周期参数无效");
    }

    massage_motion::PlannerConfig planner_config;
    planner_config.planning_group = "jaka_s5";
    planner_config.end_effector_link = "massage_tool_tip";
    planner_config.reference_frame = "world";
    planner_config.planning_pipeline = "pilz_industrial_motion_planner";
    auto sdk = std::make_shared<massage_motion::MotionPlanningSdk>(
      node, planner_config);
    auto competitive_planner =
      std::make_shared<massage_motion::CompetitiveMotionPlanner>(
      std::vector<massage_motion::PlanningSource>{
        {"motion_sdk", sdk, static_cast<std::size_t>(planning_attempts)}});
    robot_model_loader::RobotModelLoader robot_model_loader(
      node, "robot_description", true);
    const auto robot_model = robot_model_loader.getModel();
    if (!robot_model)
    {
      throw std::runtime_error("无法加载带运动学插件的 RobotModel");
    }
    massage_motion::PoseIkCompetitivePlannerConfig pose_ik_config;
    pose_ik_config.planning_group = planner_config.planning_group;
    pose_ik_config.tip_link = planner_config.end_effector_link;
    pose_ik_config.ik.maximum_attempts = 32U;
    pose_ik_config.ik.maximum_unique_candidates = 8U;
    auto planner = std::make_shared<massage_motion::PoseIkCompetitivePlanner>(
      node, competitive_planner, robot_model, pose_ik_config);
    auto technique_planner =
      std::make_shared<massage_task::MoveItTechniqueTrajectoryPlanner>(
      node, planner, 0.08, 0.05, 8.0);
    auto alignment_validator =
      std::make_shared<massage_task::MoveItToolAlignmentValidator>(
      node, robot_model, planner_config.end_effector_link);
    auto executor = std::make_shared<massage_motion::MoveItTrajectoryExecutor>(node);
    massage_task::MassageTaskStateMachine machine(
      planner, technique_planner, alignment_validator, alignment_validator,
      executor, nullptr, nullptr, nullptr);

    massage_task::MassageTaskRequest request;
    request.task_id = "mujoco_" + technique_name;
    request.execution_mode = execution_mode;
    request.technique = technique_type(technique_name);
    request.standby_target = massage_motion::JointTarget{{
      -3.160921066038505,
      1.6080484013290657,
      -2.6790895150928824,
      2.6720179543589007,
      0.027910401738015497,
      -2.4753825550678896}};
    request.contact_pose = work_pose();
    request.surface_normal.z = 1.0;
    request.surface_tangent.y = 1.0;
    request.precontact_distance = 0.020;
    request.work_ready_clearance = work_ready_clearance;
    request.maximum_tool_axis_error =
      maximum_tool_axis_error_degrees * M_PI / 180.0;

    request.free_space_velocity_scale = 0.15;
    request.execution_environment = "simulation";
    request.execute =
      execution_mode != massage_task::MassageExecutionMode::kPlanOnly;
    request.return_to_standby = true;
    request.push_repetitions = static_cast<std::size_t>(push_repetitions);
    request.execution_timing.margin = 8.0;
    request.push.direction_y = 1.0;
    request.push.length = push_length;
    request.push.speed = 0.01;
    request.push.sample_period = 0.02;
    request.push.maximum_speed = 0.02;
    request.press.stroke = 0.004;
    request.press.cycle_duration = 2.0;
    request.press.hold_duration = press_hold_duration;
    request.press.cycles = static_cast<std::size_t>(press_cycles);
    request.press.sample_period = 0.02;
    request.press.maximum_speed = 0.02;
    request.knead.radius = 0.010;
    request.knead.cycle_duration = 4.0;
    request.knead.cycles = static_cast<std::size_t>(knead_cycles);
    request.knead.sample_period = 0.02;
    request.knead.maximum_speed = 0.02;

    RCLCPP_INFO(
      node->get_logger(),
      "MASSAGE TASK SIM: mode=%s technique=%s push_repetitions=%d press_cycles=%d knead_cycles=%d",
      execution_mode_name.c_str(), technique_name.c_str(),
      push_repetitions, press_cycles, knead_cycles);
    const auto result = machine.run(request);

    std::string trace;
    for (const auto state : result.state_trace)
    {
      if (!trace.empty()) trace += " -> ";
      trace += massage_task::to_string(state);
    }
    RCLCPP_INFO(node->get_logger(), "MASSAGE TASK STATE TRACE: %s", trace.c_str());
    if (!result.success)
    {
      RCLCPP_ERROR(
        node->get_logger(),
        "MASSAGE TASK RESULT: success=false, stop_confirmed=%s, recovery=%s, primary_error=%d",
        result.last_execution_result.stop_confirmed() ? "true" : "false",
        result.recovery_succeeded ? "true" : "false",
        static_cast<int>(result.primary_error));
      throw std::runtime_error(result.message);
    }
    RCLCPP_INFO(
      node->get_logger(),
      "MASSAGE TASK SIM: PASS: mode=%s, technique=%s, completed_sessions=%zu, "
      "completed_technique_cycles=%zu, recovery=%s",
      execution_mode_name.c_str(), technique_name.c_str(),
      result.completed_repetitions,
      result.completed_technique_cycles,
      result.recovery_succeeded ? "true" : "false");
    exit_code = 0;
  }
  catch (const std::exception & exception)
  {
    RCLCPP_ERROR(node->get_logger(), "MASSAGE TASK SIM: FAIL: %s", exception.what());
    exit_code = 6;
  }

  ros_executor.cancel();
  rclcpp::shutdown();
  if (spin_thread.joinable()) spin_thread.join();
  return exit_code;
}
