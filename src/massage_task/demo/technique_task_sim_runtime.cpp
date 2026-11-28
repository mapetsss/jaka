/**
 * @file technique_task_sim_runtime.cpp
 * @brief 正式仿真组合任务节点装配，共用业务编排并使用 MoveIt 轨迹执行。
 * 此入口未注入力控、FT 和接触场景依赖，主要运行 PlanOnly 与自由空间任务。
 */

#include "technique_task_sim_runtime.hpp"
#include "node_parameter_validation.hpp"
#include "massage_task/simulation_technique_profile_planner.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_motion/pose_ik_competitive_planner.hpp"
#include "massage_motion/trajectory_executor.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/live_plan_reuse_validator.hpp"
#include "massage_task/moveit_technique_trajectory_planner.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"
#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_task/technique_task_orchestrator.hpp"
#include "massage_task/technique_task_ros_interface.hpp"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

massage_motion::JointTarget standby_target()
{
  return massage_motion::JointTarget{{
    -3.160921066038505,
    1.6080484013290657,
    -2.6790895150928824,
    2.6720179543589007,
    0.027910401738015497,
    -2.4753825550678896}};
}

}  // 匿名命名空间

int massage_task::run_technique_sim_node(
  int argc, char ** argv, const TechniqueSimAssembly & assembly)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "technique_task_sim_node",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  int planning_attempts = 5;
  bool deduplicate_deterministic_ptp = true;
  double free_space_velocity_scale = 1.0;
  double free_space_acceleration_scale = 0.60;
  double inter_segment_acceleration_scale = 0.40;
  bool enable_whole_task_preplanning = false;
  double whole_task_planning_timeout = 120.0;
  double native_ptp_max_speed = 1.0;
  double native_ptp_max_acceleration = 0.60;
  double work_ready_clearance = 0.05;
  double planning_timeout = 8.0;
  double execution_margin = 8.0;
  node->get_parameter_or("planning_attempts", planning_attempts, planning_attempts);
  node->get_parameter_or("deduplicate_deterministic_ptp",
    deduplicate_deterministic_ptp, deduplicate_deterministic_ptp);
  node->get_parameter_or(
    "free_space_velocity_scale", free_space_velocity_scale,
    free_space_velocity_scale);
  node->get_parameter_or(
    "free_space_acceleration_scale", free_space_acceleration_scale,
    free_space_acceleration_scale);
  node->get_parameter_or(
    "inter_segment_acceleration_scale", inter_segment_acceleration_scale,
    inter_segment_acceleration_scale);
  node->get_parameter_or("enable_whole_task_preplanning",
    enable_whole_task_preplanning, enable_whole_task_preplanning);
  node->get_parameter_or("whole_task_planning_timeout",
    whole_task_planning_timeout, whole_task_planning_timeout);
  node->get_parameter_or(
    "native_ptp_max_speed", native_ptp_max_speed, native_ptp_max_speed);
  node->get_parameter_or(
    "native_ptp_max_acceleration", native_ptp_max_acceleration,
    native_ptp_max_acceleration);
  node->get_parameter_or(
    "work_ready_clearance", work_ready_clearance, work_ready_clearance);
  node->get_parameter_or("planning_timeout", planning_timeout, planning_timeout);
  node->get_parameter_or("execution_margin", execution_margin, execution_margin);
  const auto parameter_error = massage_task::detail::validate_node_parameters(planning_attempts, {
    {"free_space_velocity_scale", free_space_velocity_scale, "倍率", 1.0},
    {"free_space_acceleration_scale", free_space_acceleration_scale, "倍率", 1.0},
    {"inter_segment_acceleration_scale", inter_segment_acceleration_scale, "倍率", 1.0},
    {"native_ptp_max_speed", native_ptp_max_speed, "rad/s", 1.0},
    {"native_ptp_max_acceleration", native_ptp_max_acceleration, "rad/s^2", 5.0},
    {"work_ready_clearance", work_ready_clearance, "m"},
    {"planning_timeout", planning_timeout, "s"},
    {"execution_margin", execution_margin, "s"}});
  if (!parameter_error.empty()) {
    RCLCPP_FATAL(node->get_logger(), "仿真编排节点参数无效: %s", parameter_error.c_str());
    rclcpp::shutdown();
    return 2;
  }

  try
  {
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
        {"motion_sdk", sdk, static_cast<std::size_t>(planning_attempts), false,
          deduplicate_deterministic_ptp}});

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
    auto technique_planner = massage_task::make_simulation_technique_profile_planner(
      node, planner, robot_model, planning_timeout);
    auto alignment_validator =
      std::make_shared<massage_task::MoveItToolAlignmentValidator>(
      node, robot_model, planner_config.end_effector_link);
    auto moveit_executor =
      std::make_shared<massage_motion::MoveItTrajectoryExecutor>(node);
    std::shared_ptr<massage_motion::ITrajectoryExecutor> executor_backend = moveit_executor;
    if (assembly.decorate_executor)
      executor_backend = assembly.decorate_executor(moveit_executor, node->get_logger());

    // 装配依赖后交给正式单段及组合任务核心。
    auto state_machine = std::make_shared<massage_task::MassageTaskStateMachine>(
      planner, technique_planner, alignment_validator, alignment_validator,
      executor_backend, nullptr, nullptr, nullptr);

    massage_task::TechniqueTaskDispatcherConfig dispatcher_config;
    dispatcher_config.clock = node->get_clock();
    dispatcher_config.base_request.execution_mode =
      massage_task::MassageExecutionMode::kFreeSpace;
    dispatcher_config.base_request.execution_environment = "simulation";
    dispatcher_config.base_request.execute = true;
    dispatcher_config.base_request.standby_target = standby_target();
    dispatcher_config.base_request.precontact_distance = 0.020;
    dispatcher_config.base_request.work_ready_clearance = work_ready_clearance;
    dispatcher_config.base_request.maximum_tool_axis_error = 3.0 * M_PI / 180.0;

    dispatcher_config.base_request.free_space_velocity_scale =
      free_space_velocity_scale;
    dispatcher_config.base_request.free_space_acceleration_scale =
      free_space_acceleration_scale;
    dispatcher_config.base_request.inter_segment_acceleration_scale =
      inter_segment_acceleration_scale;
    if (enable_whole_task_preplanning)
    {
      auto checker = std::make_shared<massage_task::LivePlanReuseValidator>(
        node, robot_model, 1.0);
      dispatcher_config.base_request.plan_cache =
        std::make_shared<massage_task::TaskPlanCache>();
      dispatcher_config.base_request.plan_cache->check =
        [checker](const moveit_msgs::msg::RobotTrajectory & trajectory) {
          return checker->check(trajectory);
        };
      if (assembly.decorate_cache_check)
        dispatcher_config.base_request.plan_cache->check = assembly.decorate_cache_check(
          dispatcher_config.base_request.plan_cache->check, node->get_logger());
      dispatcher_config.base_request.plan_cache->check_suffix =
        [checker](const std::vector<moveit_msgs::msg::RobotTrajectory> & trajectories) {
          return checker->check_suffix(trajectories);
        };
      dispatcher_config.base_request.plan_cache->log = [node](const std::string & message) {
        RCLCPP_INFO(node->get_logger(), "%s", message.c_str());
      };
    }

    dispatcher_config.base_request.planning_timeout = planning_timeout;
    dispatcher_config.whole_task_planning_timeout = whole_task_planning_timeout;
    dispatcher_config.base_request.execution_timing.margin = execution_margin;
    dispatcher_config.base_request.safe_return_patient_margin = 0.030;
    dispatcher_config.base_request.safe_return_exit_margin = 0.020;
    dispatcher_config.base_request.safe_return_minimum_tool_clearance = 0.005;
    dispatcher_config.base_request.safe_return_minimum_diagnostic_link_z = 0.0;
    dispatcher_config.base_request.return_to_standby = true;

    auto dispatcher = std::make_shared<massage_task::TechniqueTaskDispatcher>(
      state_machine, dispatcher_config);
    auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(
      dispatcher, enable_whole_task_preplanning, node->get_clock());
    massage_task::TechniqueTaskRosInterfaceNames names;
    names.expected_environment = massage_task::TechniqueTaskEnvironment::kSimulation;
    auto ros_interface = std::make_unique<massage_task::TechniqueTaskRosInterface>(
      node, orchestrator, names);

    RCLCPP_INFO(
      node->get_logger(),
      "TECHNIQUE_TASK_SIM_READY action=/massage_task/execute_technique_task "
      "update=/massage_task/update_technique_task state=/massage_task/get_technique_task_state "
      "ptp_max_speed=%.3f ptp_max_acceleration=%.3f velocity_scale=%.3f "
      "acceleration_scale=%.3f inter_segment_acceleration_scale=%.3f whole_task_preplanning=%s",
      native_ptp_max_speed, native_ptp_max_acceleration,
      free_space_velocity_scale, free_space_acceleration_scale,
      inter_segment_acceleration_scale,
      enable_whole_task_preplanning ? "true" : "false");
    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    if (assembly.on_shutdown) assembly.on_shutdown(node->get_logger());
    RCLCPP_INFO(node->get_logger(), "TECHNIQUE_TASK_SIM_STOP");
  }
  catch (const std::exception & exception)
  {
    RCLCPP_FATAL(node->get_logger(), "TECHNIQUE_TASK_SIM_FAIL: %s", exception.what());
    rclcpp::shutdown();
    return 3;
  }

  rclcpp::shutdown();
  return 0;
}
