#ifndef MASSAGE_TASK_DEMO__REAL_MOTION_FLOW_HPP_
#define MASSAGE_TASK_DEMO__REAL_MOTION_FLOW_HPP_

#include <thread>

#include "massage_motion/execution_callback_executor.hpp"
#include "massage_task/real_flow_feedback.hpp"
#include "massage_motion/named_joint_targets.hpp"
#include "massage_msgs/robot_state_evidence.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_task/motion_flow.hpp"
#include "massage_task/technique_task_orchestrator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace massage_task::real
{
struct RealMotionFlow
{
  std::shared_ptr<MotionFlow> flow;
  std::shared_ptr<RealFlowFeedback> feedback;
  bool free_space_confirmed{false};
  rclcpp::CallbackGroup::SharedPtr services_group;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr prepare_service;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_service;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ready_service;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service;
};

inline RealMotionFlow make_real_motion_flow(
    const rclcpp::Node::SharedPtr &node, std::shared_ptr<massage_motion::IMotionPlanner> planner,
    std::shared_ptr<massage_motion::ITrajectoryExecutor> executor, double planning_timeout_s)
{
  RealMotionFlow runtime;
  MotionFlowConfig config;
  config.initial_target = massage_motion::JointTarget{std::vector<double>(
      massage_motion::kMassageHomeJointPositions.begin(), massage_motion::kMassageHomeJointPositions.end())};
  std::vector<double> ready;
  if (!node->has_parameter("flow_ready_joint_positions"))
    node->declare_parameter<std::vector<double>>("flow_ready_joint_positions", ready);
  const auto ready_parameter = node->get_parameter("flow_ready_joint_positions");
  // ROS YAML 的 [] 可能被推导为 BYTE_ARRAY；仅空数组表示缺项，不作数值转换。
  if (ready_parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
    ready = ready_parameter.as_double_array();
  else if (ready_parameter.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET &&
           !(ready_parameter.get_type() == rclcpp::ParameterType::PARAMETER_BYTE_ARRAY &&
             ready_parameter.as_byte_array().empty()))
    throw std::invalid_argument("flow_ready_joint_positions 必须为6个 rad 浮点数或空数组");
  if (!ready.empty())
    config.ready_target = massage_motion::JointTarget{ready};
  if (!node->has_parameter("flow_free_space_confirmed"))
    node->declare_parameter<bool>("flow_free_space_confirmed", false);
  node->get_parameter("flow_free_space_confirmed", runtime.free_space_confirmed);
  for (std::size_t joint = 1U; joint <= 6U; ++joint)
    config.joint_names.push_back("joint_" + std::to_string(joint));
  config.planning_timeout_s = planning_timeout_s;
  runtime.feedback = std::make_shared<RealFlowFeedback>(
      node, config.maximum_feedback_age_s, runtime.free_space_confirmed);
  runtime.flow = std::make_shared<MotionFlow>(config, std::move(planner), std::move(executor),
      [feedback = runtime.feedback] { return feedback->observe(); });
  return runtime;
}

inline void attach_motion_flow_services(
    const rclcpp::Node::SharedPtr &node, RealMotionFlow &runtime,
    const std::shared_ptr<TechniqueTaskOrchestrator> &orchestrator)
{
  runtime.services_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  const auto command = [flow = runtime.flow, confirmed = runtime.free_space_confirmed,
                        orchestrator](int destination, auto response) {
    if (!confirmed)
    {
      response->message = "缺少 flow_free_space_confirmed：须确认当前位置到目标的无接触进场条件";
      return;
    }
    if (orchestrator->active() || orchestrator->contact_blocked())
    {
      response->message = "任务正在执行或接触恢复未完成";
      return;
    }
    auto owner = flow->acquire();
    if (!owner)
    {
      response->message = "运动通道忙或停止/恢复未确认";
      return;
    }
    try
    {
      const auto result = destination == 2 ? flow->current_to_ready(*owner) :
          destination == 1 ? flow->initial_to_ready(*owner) : flow->current_to_initial(*owner);
      response->success = result.success;
      response->message = result.message;
    }
    catch (const std::exception &error)
    {
      flow->block();
      response->message = error.what();
    }
  };
  using Trigger = std_srvs::srv::Trigger;
  runtime.prepare_service = node->create_service<Trigger>(
      "/massage_task/initial_to_ready",
      [command](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        command(1, response);
      },
      rmw_qos_profile_services_default, runtime.services_group);
  runtime.return_service = node->create_service<Trigger>(
      "/massage_task/return_to_initial",
      [command](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        command(0, response);
      },
      rmw_qos_profile_services_default, runtime.services_group);
  runtime.ready_service = node->create_service<Trigger>(
      "/massage_task/return_to_ready",
      [command](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        command(2, response);
      }, rmw_qos_profile_services_default, runtime.services_group);
  runtime.cancel_service = node->create_service<Trigger>(
      "/massage_task/cancel_motion_flow",
      [flow = runtime.flow](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        flow->cancel();
        response->success = true;
        response->message = "取消意图已锁存；停稳、卸力、脱离及恢复仍须独立确认";
      }, rmw_qos_profile_services_default, runtime.services_group);
}
}  // namespace massage_task::real
#endif  // MASSAGE_TASK_DEMO__REAL_MOTION_FLOW_HPP_
