#include "massage_task/simulation_technique_profile_planner.hpp"
/**
 * @file technique_task_real_node.cpp
 * @brief 正式真机组合任务节点装配，连接 ROS 任务接口、编排器与原生执行适配器。
 * 任务核心位于 src/，此入口负责依赖和参数接线；底层 SDK 会话由驱动管理。
 */

#include "node_parameter_validation.hpp"
#include "real_press_recording_config.hpp"
#include "massage_task/press_wrench_recording.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_jaka/guarded_position_controller.hpp"
#include "massage_jaka/force_control_session.hpp"
#include "massage_jaka/jaka_native_joint_executor.hpp"
#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/guarded_trajectory_executor.hpp"
#include "massage_motion/hybrid_trajectory_executor.hpp"
#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_motion/named_joint_targets.hpp"
#include "massage_motion/pose_ik_competitive_planner.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_task/live_plan_reuse_validator.hpp"
#include "massage_task/current_technique_dispatcher.hpp"
#include "massage_task/current_technique_ros.hpp"
#include "massage_task/current_native_backend.hpp"
#include "massage_task/guarded_press_cycle.hpp"
#include "massage_task/current_native_recovery_ros.hpp"
#include "massage_task/force_approach_ros.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/moveit_technique_trajectory_planner.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"
#include "massage_task/native_contact_motion_executor.hpp"
#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_task/technique_task_orchestrator.hpp"
#include "massage_task/technique_task_ros_interface.hpp"
#include "moveit/collision_detection/collision_matrix.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "real_contact_adapters.hpp"
#include "real_readiness_gate.hpp"
#include "real_motion_flow.hpp"
#include "real_current_flow_contract.hpp"
#include "real_task_node_config.hpp"

namespace
{

class RealReadinessGate final
{
public:
  RealReadinessGate(rclcpp::Node::SharedPtr node, double timeout, double maximum_feedback_age)
      : state_(timeout, maximum_feedback_age), logger_(node->get_logger())
  {
    callbacks_=std::make_unique<massage_motion::ExecutionCallbackExecutor>(node);
    rclcpp::SubscriptionOptions options;options.callback_group=callbacks_->group();
    subscription_ = node->create_subscription<massage_msgs::msg::RobotMsg>(
        "/jaka_driver/robot_states", rclcpp::QoS(10),
        [this](const massage_msgs::msg::RobotMsg::SharedPtr message) { state_.update(*message); },options);
  }

  ~RealReadinessGate(){callbacks_.reset();}
  massage_motion::ExecutionValidationResult check(
      const massage_motion::ExecutionRequest &request)
  {
    const auto result = state_.check(request.cancellation);
    if (result.validation.valid)
    {
      RCLCPP_INFO(logger_, "REAL READINESS: PASS waited=%.3f s, %s", result.waited_seconds,
                  result.snapshot.c_str());
    }
    else
    {
      RCLCPP_ERROR(logger_, "REAL READINESS: REJECT waited=%.3f s, %s", result.waited_seconds,
                   result.validation.message.c_str());
    }
    return result.validation;
  }

private:
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> callbacks_;
  RealReadinessGateState state_;
  rclcpp::Logger logger_;
  rclcpp::Subscription<massage_msgs::msg::RobotMsg>::SharedPtr subscription_;
};

// 使用三种现有空载测试规划配置，复用已校验的规划器。
// 原生笛卡尔执行器采用各路径请求的速度；这些比例用于在组合任务中
// 保留各手法对应的加速度限值。
class RealTechniqueProfilePlanner final : public massage_task::ITechniqueTrajectoryPlanner
{
public:
  RealTechniqueProfilePlanner(rclcpp::Node::SharedPtr node,
                              std::shared_ptr<massage_motion::IMotionPlanner> planner,
                              double planning_timeout, double cartesian_acceleration_limit,
                              const std::string &tool_link, moveit::core::RobotModelConstPtr model)
  {
    const auto make_planner = [&](double acceleration_mm_s2)
    {
      const double scale = std::min(1.0, acceleration_mm_s2 / cartesian_acceleration_limit);
      return std::make_shared<massage_task::MoveItTechniqueTrajectoryPlanner>(
          node, planner, 0.15, scale, planning_timeout, tool_link, model);
    };
    push_ = make_planner(500.0);
    press_ = make_planner(60.0);
    knead_ = make_planner(500.0);
    checked_profile_ = massage_task::make_checked_technique_profile_planner(node, planner, model, planning_timeout, tool_link);
  }

  massage_motion::PlanResult plan(const massage_motion::TechniquePath &path,
                                  const moveit_msgs::msg::RobotState &start_state,
                                  bool align_to_current_tcp) override
  {
    switch (path.type)
    {
    case massage_motion::TechniquePathType::kPush:
      return push_->plan(path, start_state, align_to_current_tcp);
    case massage_motion::TechniquePathType::kPress:
      return press_->plan(path, start_state, align_to_current_tcp);
    case massage_motion::TechniquePathType::kKnead:
      return path.knead_profile ? checked_profile_->plan(path, start_state, align_to_current_tcp) :
        knead_->plan(path, start_state, align_to_current_tcp);
    }
    massage_motion::PlanResult invalid;
    invalid.message = "unsupported real technique profile";
    return invalid;
  }

private:
  std::shared_ptr<massage_task::ITechniqueTrajectoryPlanner> checked_profile_;
  std::shared_ptr<massage_task::MoveItTechniqueTrajectoryPlanner> push_;
  std::shared_ptr<massage_task::MoveItTechniqueTrajectoryPlanner> press_;
  std::shared_ptr<massage_task::MoveItTechniqueTrajectoryPlanner> knead_;
};

} // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "technique_task_real_node",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  try
  {
    const auto press_profile = massage_task::load_press_force_profile(node);
    const auto config = massage_task::real::load_real_task_node_config(*node);

    const std::string tool_link = config.use_massage_head ? "massage_tool_tip" : "Link_06";
    const auto parameter_error = config.validate();
    if (!parameter_error.empty())
    {
      RCLCPP_FATAL(node->get_logger(), "real technique node parameter error: %s",
                   parameter_error.c_str());
      rclcpp::shutdown();
      return 2;
    }

    massage_motion::PlannerConfig planner_config;
    planner_config.planning_group = "jaka_s5";
    planner_config.end_effector_link = tool_link;
    planner_config.reference_frame = "world";
    planner_config.planning_pipeline = "pilz_industrial_motion_planner";
    auto sdk = std::make_shared<massage_motion::MotionPlanningSdk>(node, planner_config);
    auto competition = std::make_shared<massage_motion::CompetitiveMotionPlanner>(
        std::vector<massage_motion::PlanningSource>{
            {"motion_sdk", sdk, static_cast<std::size_t>(config.planning_attempts), true,
             config.deduplicate_deterministic_ptp}});
    robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
    const auto robot_model = loader.getModel();
    if (!robot_model)
      throw std::runtime_error("real RobotModel unavailable");

    massage_motion::PoseIkCompetitivePlannerConfig ik_config;
    ik_config.planning_group = planner_config.planning_group;
    ik_config.tip_link = planner_config.end_effector_link;
    auto planner = std::make_shared<massage_motion::PoseIkCompetitivePlanner>(
        node, competition, robot_model, ik_config);
    auto technique_planner = std::make_shared<RealTechniqueProfilePlanner>(
        node, planner, config.planning_timeout, config.native_cartesian_max_acceleration, tool_link,
        robot_model);
    auto alignment =
        std::make_shared<massage_task::MoveItToolAlignmentValidator>(node, robot_model, tool_link);

    auto moveit_fallback = std::make_shared<massage_motion::MoveItTrajectoryExecutor>(node);
    massage_jaka::JakaNativeJointExecutorConfig joint_config;
    joint_config.joint_state_timeout = press_profile.feedback_timeout>0 ? press_profile.feedback_timeout : config.robot_state_timeout;
    joint_config.ptp.maximum_speed = config.native_ptp_max_speed;
    joint_config.ptp.maximum_acceleration = config.native_ptp_max_acceleration;
    joint_config.ptp.maximum_start_error = 0.002;
    joint_config.ptp.maximum_path_deviation = 0.002;
    joint_config.ptp.endpoint_tolerance = 0.002;
    joint_config.ptp.timeout_margin = config.execution_timeout_margin;
    auto native_joint = std::make_shared<massage_jaka::JakaNativeJointExecutor>(node, joint_config);
    massage_jaka::JakaNativeCartesianExecutorConfig cartesian_config;
    cartesian_config.joint_state_timeout = joint_config.joint_state_timeout;
    cartesian_config.maximum_linear_speed_mm_s = config.native_cartesian_max_speed;
    cartesian_config.maximum_linear_acceleration_mm_s2 = config.native_cartesian_max_acceleration;
    cartesian_config.orientation_speed_rad_s = config.native_cartesian_orientation_speed;
    cartesian_config.orientation_acceleration_rad_s2 =
        config.native_cartesian_orientation_acceleration;
    cartesian_config.translation_tolerance_mm = config.native_cartesian_translation_tolerance;
    cartesian_config.rotation_tolerance_rad = config.native_cartesian_rotation_tolerance;
    // 自由空间 LIN/CIRC 命令不附带力控租约。
    // 下方的接触执行器使用独立适配器，并要求有效的力控会话。
    auto native_cartesian =
        std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node, cartesian_config);
    auto hybrid = std::make_shared<massage_motion::HybridTrajectoryExecutor>(
        native_joint, native_cartesian, moveit_fallback);
    auto readiness = std::make_shared<RealReadinessGate>(node, config.readiness_timeout,
                                                         joint_config.joint_state_timeout);
    auto guarded = std::make_shared<massage_motion::GuardedTrajectoryExecutor>(
        hybrid, [readiness](const massage_motion::ExecutionRequest &request) {
          return readiness->check(request);
        });

    std::shared_ptr<massage_motion::IComplianceController> compliance;
    std::shared_ptr<massage_task::IForceTorqueManager> ft_manager;
    std::shared_ptr<massage_task::IContactSceneManager> scene;
    std::shared_ptr<massage_task::IContactMotionExecutor> contact_executor;
    std::shared_ptr<massage_jaka::ForceControlSession> preparation;
    bool compliant_contact = false;
    node->get_parameter_or("enable_native_force_backend", compliant_contact, false);
    bool guarded_press_enabled = false;
    node->get_parameter_or("enable_guarded_press_backend", guarded_press_enabled, false);
    if (compliant_contact)
    {
      auto sources=std::make_shared<massage_jaka::FeedbackSourceRegistry>(node);
      massage_jaka::JakaNativeForceConfig force_config;
      // STATE给出同一SDK读批次的位姿/力/健康证据；旧预备会话仍使用独立sources，
      // 不以邻近topic样本补齐当前手法或Z监测的缺失字段。
      force_config.sources = nullptr;
      node->get_parameter_or("contact_wrench_topic", force_config.wrench_topic,
                             std::string{"/jaka_driver/wrench_world_tcp"});
      node->get_parameter_or("contact_wrench_frame", force_config.wrench_frame,
                             std::string{"massage_tool_tip_world_aligned"});
      force_config.damping[2] = press_profile.damping;
      force_config.rebound[2] = press_profile.rebound;
      force_config.compliance_speed_mm_s = press_profile.compliance_speed * 1000;
      force_config.approach_speed_mm_s = press_profile.load_speed * 1000;
      force_config.angular_speed_rad_s = press_profile.angular_speed;
      if (press_profile.feedback_timeout > 0)
        force_config.feedback_timeout = press_profile.feedback_timeout;
      auto native_force =
          std::make_shared<massage_jaka::JakaNativeForceController>(node, force_config);
      compliance = native_force;
      preparation=std::make_shared<massage_jaka::ForceControlSession>(node,sources,
        [native_force](const massage_motion::ComplianceRequest &r)
          -> massage_motion::ComplianceOperationResult {return native_force->configure(r);});
      massage_task::real::RealFtConfig ft_config;
      ft_config.wrench_topic = force_config.wrench_topic;
      ft_config.expected_frame = force_config.wrench_frame;
      ft_config.maximum_force_bias = press_profile.release_threshold;
      ft_config.required_samples = 10U;
      ft_config.timeout_seconds = 5.0;
      ft_config.zero_service = "/jaka_driver/zero_ft_sensor";
      ft_config.maximum_torque_bias = press_profile.release_torque_threshold;
      ft_manager = std::make_shared<massage_task::real::RealFtManager>(node, ft_config);
      // TCP 是没有碰撞几何的虚拟坐标系；仅向实体按摩头授予接触权限，
      // 规划目标仍使用 TCP。
      const std::string contact_link = config.use_massage_head ? "massage_head_link" : "Link_06";
      const auto *contact_model = robot_model->getLinkModel(contact_link);
      if (!contact_model || contact_model->getShapes().empty())
        throw std::invalid_argument("按压接触链接缺少实体碰撞几何");
      scene = std::make_shared<massage_task::real::RealContactSceneManager>(node, press_profile,
                                                                            contact_link);
      auto contact_config = cartesian_config;
      contact_config.force_session_id = [native_force]() { return native_force->session_id(); };
      auto native_contact_cartesian =
          std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node, contact_config);
      contact_executor = std::make_shared<massage_task::NativeContactMotionExecutor>(
          native_contact_cartesian, planner, compliance);
    }

    // Position-contact press needs the same physical scene contract, independently
    // of whether native FT control for push/knead has been enabled.
    if (guarded_press_enabled && !scene)
    {
      const std::string contact_link = config.use_massage_head ? "massage_head_link" : "Link_06";
      const auto *contact_model = robot_model->getLinkModel(contact_link);
      if (!contact_model || contact_model->getShapes().empty())
        throw std::invalid_argument("按法接触链接缺少实体碰撞几何");
      scene = std::make_shared<massage_task::real::RealContactSceneManager>(
          node, press_profile, contact_link);
    }

    // 从底层依赖向上装配：单段状态机 → 分派器 → 编排器 → ROS 接口。
    // 恒力按压依赖只在相应配置分支注入，业务 Goal 仍须通过模式与参数确认检查。
    auto state_machine = std::make_shared<massage_task::MassageTaskStateMachine>(
        planner, technique_planner, alignment, alignment, guarded, compliance, ft_manager, scene,
        contact_executor,preparation);
    massage_task::TechniqueTaskDispatcherConfig dispatcher_config;
    dispatcher_config.clock = node->get_clock();
    dispatcher_config.base_request.press_force_profile = press_profile;
    dispatcher_config.recording = massage_task::real::load_real_press_recording_config(*node);
    dispatcher_config.base_request.native_cartesian_max_speed =
        config.native_cartesian_max_speed * 0.001;
    dispatcher_config.base_request.native_cartesian_max_acceleration =
        config.native_cartesian_max_acceleration * 0.001;
    dispatcher_config.base_request.execution_environment = "real";
    dispatcher_config.base_request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    dispatcher_config.base_request.execute = false;
    dispatcher_config.base_request.standby_target = massage_motion::JointTarget{
        std::vector<double>(massage_motion::kMassageWorkJointPositions.begin(),
                            massage_motion::kMassageWorkJointPositions.end())};
    dispatcher_config.base_request.direct_joint_transfer = config.direct_joint_transfer;
    dispatcher_config.base_request.return_to_standby = config.return_to_standby;
    if (!config.direct_joint_transfer || !config.return_to_standby)
    {
      RCLCPP_WARN(node->get_logger(),
                  "Composite tasks override direct_joint_transfer/return_to_standby: "
                  "use task execution_mode and segment transition_policy; "
                  "contact return follows the force profile");
    }
    dispatcher_config.base_request.tool_link = tool_link;
    dispatcher_config.base_request.work_ready_clearance = config.work_ready_clearance;
    dispatcher_config.base_request.maximum_tool_axis_error = 3.0 * M_PI / 180.0;
    dispatcher_config.base_request.free_space_velocity_scale = config.free_space_velocity_scale;
    dispatcher_config.base_request.free_space_acceleration_scale =
        config.free_space_acceleration_scale;
    dispatcher_config.base_request.inter_segment_acceleration_scale =
        config.inter_segment_acceleration_scale;
    if (config.enable_whole_task_preplanning)
    {
      auto checker = std::make_shared<massage_task::LivePlanReuseValidator>(
          node, robot_model, config.robot_state_timeout);
      dispatcher_config.base_request.plan_cache = std::make_shared<massage_task::TaskPlanCache>();
      dispatcher_config.base_request.plan_cache->check =
          [checker](const moveit_msgs::msg::RobotTrajectory &trajectory)
      { return checker->check(trajectory); };
      dispatcher_config.base_request.plan_cache->check_suffix =
          [checker](const std::vector<moveit_msgs::msg::RobotTrajectory> &trajectories)
      { return checker->check_suffix(trajectories); };
      dispatcher_config.base_request.plan_cache->log = [node](const std::string &message)
      { RCLCPP_INFO(node->get_logger(), "%s", message.c_str()); };
    }
    dispatcher_config.base_request.planning_timeout = config.planning_timeout;
    dispatcher_config.whole_task_planning_timeout = config.whole_task_planning_timeout;
    dispatcher_config.base_request.execution_timing.margin = config.execution_timeout_margin;
    dispatcher_config.base_request.safe_return_patient_margin = 0.030;
    dispatcher_config.base_request.safe_return_exit_margin = 0.020;
    dispatcher_config.base_request.safe_return_minimum_tool_clearance = 0.005;
    auto dispatcher =
        std::make_shared<massage_task::TechniqueTaskDispatcher>(state_machine, dispatcher_config);
    auto recording_taps=massage_task::attach_press_wrench_recording(node,dispatcher,dispatcher_config.recording);
    auto motion_flow = massage_task::real::make_real_motion_flow(
        node, planner, guarded, config.planning_timeout);
    auto current_backend = std::make_shared<massage_task::NativeCurrentTechniqueBackend>(
        compliance, planner, contact_executor, guarded, scene,
        [feedback = motion_flow.feedback] { return feedback->observe(); });
    if (guarded_press_enabled)
    {
      auto position_guard = std::make_shared<massage_jaka::JakaGuardedPositionController>(node);
      auto press_cartesian = std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(
          node, cartesian_config);
      press_cartesian->set_guarded_identity_provider(
          [position_guard] { return position_guard->motion_identity(); });
      auto press_motion = std::make_shared<massage_task::NativeContactMotionExecutor>(
          press_cartesian, planner, nullptr);
      current_backend->set_guarded_press(massage_task::make_guarded_press_cycle(
          position_guard, planner, press_motion, scene));
    }
    auto current_recovery = std::make_unique<massage_task::CurrentNativeRecoveryRos>(
        node, current_backend, motion_flow.flow, config.planning_timeout);
    auto current_runner = std::make_shared<massage_task::CurrentTechniqueRunner>(motion_flow.flow,
        massage_task::load_current_technique_config(node, press_profile), current_backend);
    const massage_motion::MotionTarget initial = massage_motion::JointTarget{
        std::vector<double>(massage_motion::kMassageHomeJointPositions.begin(),
                            massage_motion::kMassageHomeJointPositions.end())};
    const auto current_contracts = massage_task::real::make_current_flow_contracts(initial,
        config.free_space_velocity_scale, config.free_space_acceleration_scale, config.planning_timeout);
    dispatcher->set_flow_adapter(motion_flow.flow, initial, current_contracts);
    auto flow_dispatcher = std::make_shared<massage_task::CurrentTechniqueDispatcher>(
        dispatcher, current_runner, motion_flow.flow, current_contracts);

    auto approach_feedback = std::make_shared<massage_task::ForceApproachStateReader>(
        node, "/jaka_driver/native_force_control", joint_config.joint_state_timeout);
    auto monitored_position = std::make_shared<massage_task::NativeContactMotionExecutor>(
        native_cartesian, planner, nullptr);
    auto approach_runner = std::make_shared<massage_task::ForceApproachRunner>(
        massage_task::load_force_approach_config(node, press_profile), motion_flow.flow,
        planner, monitored_position, [approach_feedback] { return approach_feedback->feedback(); });
    auto approach_interface = std::make_unique<massage_task::ForceApproachActionServer>(
        node, approach_runner);
    auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(
        flow_dispatcher, config.enable_whole_task_preplanning, node->get_clock(), motion_flow.flow);
    auto current_interface = std::make_unique<massage_task::CurrentTechniqueRosInterface>(
        node, current_runner, [orchestrator] {
          return orchestrator->active() || orchestrator->contact_blocked();
        });
    massage_task::real::attach_motion_flow_services(node, motion_flow, orchestrator);
    massage_task::TechniqueTaskRosInterfaceNames names;
    names.expected_environment = massage_task::TechniqueTaskEnvironment::kReal;
    auto ros_interface =
        std::make_unique<massage_task::TechniqueTaskRosInterface>(node, orchestrator, names);

    RCLCPP_INFO(
        node->get_logger(),
        "TECHNIQUE_TASK_REAL_READY action=/massage_task/execute_technique_task "
        "update=/massage_task/update_technique_task state=/massage_task/get_technique_task_state "
        "tool=%s transfer_policy=task_mode return_policy=segment_transition "
        "inter_segment_acceleration_scale=%.3f "
        "whole_task_preplanning=%s",
        tool_link.c_str(),
        config.inter_segment_acceleration_scale,
        config.enable_whole_task_preplanning ? "true" : "false");
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  }
  catch (const std::exception &exception)
  {
    RCLCPP_FATAL(node->get_logger(), "TECHNIQUE_TASK_REAL_FAIL: %s", exception.what());
    rclcpp::shutdown();
    return 3;
  }

  rclcpp::shutdown();
  return 0;
}
