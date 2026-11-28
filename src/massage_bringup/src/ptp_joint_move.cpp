#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "massage_msgs/srv/set_rapid_rate.hpp"
#include "massage_bringup/default_targets.hpp"
#include "massage_jaka/jaka_native_joint_executor.hpp"
#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_motion/trajectory_endpoint_error.hpp"
#include "massage_task/minimal_task_state_machine.hpp"

namespace
{

bool finite_values(const std::vector<double> & values)
{
  return std::all_of(
    values.begin(), values.end(),
    [](double value) {return std::isfinite(value);});
}

double joint_position(
  const sensor_msgs::msg::JointState & state,
  const std::string & joint_name)
{
  const auto iterator = std::find(
    state.name.begin(), state.name.end(), joint_name);
  if (iterator == state.name.end()) {
    throw std::runtime_error("/joint_states 缺少关节: " + joint_name);
  }
  const auto index = static_cast<std::size_t>(
    std::distance(state.name.begin(), iterator));
  if (index >= state.position.size() || !std::isfinite(state.position[index])) {
    throw std::runtime_error("/joint_states 关节位置无效: " + joint_name);
  }
  return state.position[index];
}

void log_plan(
  const rclcpp::Logger & logger,
  const massage_motion::PlanCompetitionReport & report)
{
  for (std::size_t index = 0; index < report.candidates.size(); ++index) {
    const auto & candidate = report.candidates[index];
    RCLCPP_INFO(
      logger,
      "PTP候选[%zu]: attempt=%zu accepted=%s duration=%.3f s "
      "path=%.6f rad max_joint=%.6f rad message=%s",
      index, candidate.attempt, candidate.accepted ? "true" : "false",
      candidate.metrics.duration, candidate.metrics.joint_path_length,
      candidate.metrics.maximum_joint_travel, candidate.message.c_str());
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "ptp_joint_move",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  bool execute = false;
  int planning_attempts = 3;
  double velocity_scale = 0.1;
  double acceleration_scale = 0.1;
  double planning_timeout = 5.0;
  double execution_timeout_margin = 5.0;
  double joint_state_timeout = 3.0;
  double maximum_joint_travel = 2.1;
  double endpoint_tolerance = 0.002;
  double native_ptp_max_speed = 0.20;
  double native_ptp_max_acceleration = 0.50;
  double rapid_rate = 1.0;
  std::string backend = "mujoco";
  std::string target_name;
  std::vector<double> target_joint_positions;

  node->get_parameter_or("execute", execute, false);
  node->get_parameter_or("planning_attempts", planning_attempts, 3);
  node->get_parameter_or("velocity_scale", velocity_scale, 0.1);
  node->get_parameter_or("acceleration_scale", acceleration_scale, 0.1);
  node->get_parameter_or("planning_timeout", planning_timeout, 5.0);
  node->get_parameter_or(
    "execution_timeout_margin", execution_timeout_margin, 5.0);
  node->get_parameter_or("joint_state_timeout", joint_state_timeout, 3.0);
  node->get_parameter_or("maximum_joint_travel", maximum_joint_travel, 2.1);
  node->get_parameter_or("endpoint_tolerance", endpoint_tolerance, 0.002);
  node->get_parameter_or("backend", backend, std::string{"mujoco"});
  node->get_parameter_or(
    "native_ptp_max_speed", native_ptp_max_speed, 0.20);
  node->get_parameter_or(
    "native_ptp_max_acceleration", native_ptp_max_acceleration, 0.50);
  node->get_parameter_or("rapid_rate", rapid_rate, 1.0);
  node->get_parameter_or("target_name", target_name, std::string{});
  node->get_parameter_or(
    "target_joint_positions", target_joint_positions, std::vector<double>{});

  if (!target_name.empty()) {
    if (!target_joint_positions.empty()) {
      RCLCPP_ERROR(
        node->get_logger(),
        "target_name 与 target_joint_positions 不能同时设置");
      rclcpp::shutdown();
      return 2;
    }
    if (target_name != "start" && target_name != "work" &&
      target_name != "start_via_work")
    {
      RCLCPP_ERROR(node->get_logger(), "未知目标名称: %s", target_name.c_str());
      rclcpp::shutdown();
      return 2;
    }
    if (target_name == "start_via_work" && !execute) {
      RCLCPP_ERROR(
        node->get_logger(), "start_via_work 是分段执行入口，要求 execute=true");
      rclcpp::shutdown();
      return 2;
    }
  }

  if (target_name.empty() &&
    (target_joint_positions.size() != 6U ||
    !finite_values(target_joint_positions)))
  {
    RCLCPP_ERROR(
      node->get_logger(),
      "target_joint_positions 必须包含六个有限关节角，单位为 rad");
    rclcpp::shutdown();
    return 2;
  }
  if ((backend != "mujoco" && backend != "real") ||
    planning_attempts <= 0 ||
    !std::isfinite(execution_timeout_margin) || execution_timeout_margin < 0.0 ||
    !std::isfinite(joint_state_timeout) || joint_state_timeout <= 0.0 ||
    !std::isfinite(maximum_joint_travel) || maximum_joint_travel <= 0.0 ||
    !std::isfinite(endpoint_tolerance) || endpoint_tolerance <= 0.0 ||
    !std::isfinite(native_ptp_max_speed) || native_ptp_max_speed <= 0.0 ||
    native_ptp_max_speed > 1.0 ||
    !std::isfinite(native_ptp_max_acceleration) ||
    native_ptp_max_acceleration <= 0.0 ||
    native_ptp_max_acceleration > 5.0 ||
    !std::isfinite(rapid_rate) || rapid_rate <= 0.0 || rapid_rate > 1.0)
  {
    RCLCPP_ERROR(node->get_logger(), "PTP点到点参数无效");
    rclcpp::shutdown();
    return 2;
  }

  std::mutex state_mutex;
  std::condition_variable state_condition;
  sensor_msgs::msg::JointState latest_state;
  std::uint64_t state_sequence = 0U;
  auto subscription = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::JointState::SharedPtr message)
    {
      {
        std::lock_guard<std::mutex> lock(state_mutex);
        latest_state = *message;
        ++state_sequence;
      }
      state_condition.notify_all();
    });

  rclcpp::executors::SingleThreadedExecutor ros_executor;
  ros_executor.add_node(node);
  std::thread spin_thread([&ros_executor]() {ros_executor.spin();});

  int exit_code = 1;
  try {
    sensor_msgs::msg::JointState initial_state;
    {
      std::unique_lock<std::mutex> lock(state_mutex);
      if (!state_condition.wait_for(
          lock, std::chrono::duration<double>(joint_state_timeout),
          [&]() {return state_sequence > 0U;}))
      {
        throw std::runtime_error("等待 /joint_states 超时");
      }
      initial_state = latest_state;
    }

    massage_motion::PlannerConfig planner_config;
    planner_config.planning_group = "jaka_s5";
    bool use_massage_head = backend == "mujoco";
    node->get_parameter_or("use_massage_head", use_massage_head, use_massage_head);
    planner_config.end_effector_link = use_massage_head ? "massage_tool_tip" : "Link_06";
    RCLCPP_INFO(node->get_logger(), "PTP TOOL MODEL: use_massage_head=%s, tip=%s",
      use_massage_head ? "true" : "false", planner_config.end_effector_link.c_str());
    planner_config.reference_frame = "world";
    planner_config.planning_pipeline = "pilz_industrial_motion_planner";
    auto sdk = std::make_shared<massage_motion::MotionPlanningSdk>(
      node, planner_config);

    massage_motion::PlanCompetitionConfig competition_config;
    competition_config.maximum_joint_travel = maximum_joint_travel;
    auto planner = std::make_shared<massage_motion::CompetitiveMotionPlanner>(
      std::vector<massage_motion::PlanningSource>{
      {"pilz_ptp", sdk, static_cast<std::size_t>(planning_attempts)}},
      competition_config);

    std::shared_ptr<massage_motion::ITrajectoryExecutor> trajectory_executor;
    if (execute) {
      if (backend == "real") {
        auto rapid_client =
          node->create_client<massage_msgs::srv::SetRapidRate>(
          "/jaka_driver/set_rapid_rate");
        if (!rapid_client->wait_for_service(
            std::chrono::duration<double>(joint_state_timeout)))
        {
          throw std::runtime_error(
                  "等待 /jaka_driver/set_rapid_rate 服务超时");
        }
        auto rapid_request =
          std::make_shared<massage_msgs::srv::SetRapidRate::Request>();
        rapid_request->rapid_rate = rapid_rate;
        auto rapid_future = rapid_client->async_send_request(rapid_request);
        if (rapid_future.wait_for(std::chrono::duration<double>(
            joint_state_timeout)) != std::future_status::ready)
        {
          throw std::runtime_error("设置 JAKA 全局速度倍率超时");
        }
        const auto rapid_response = rapid_future.get();
        if (!rapid_response || !rapid_response->success ||
          std::abs(rapid_response->actual_rapid_rate - rapid_rate) > 1e-6)
        {
          throw std::runtime_error(
                  rapid_response ? rapid_response->message :
                  "JAKA 全局速度倍率响应为空");
        }
        RCLCPP_INFO(
          node->get_logger(),
          "JAKA全局速度倍率设置并读回通过: requested=%.3f actual=%.3f",
          rapid_rate, rapid_response->actual_rapid_rate);

        massage_jaka::JakaNativeJointExecutorConfig native_config;
        native_config.joint_state_timeout = joint_state_timeout;
        native_config.ptp.maximum_start_error = endpoint_tolerance;
        native_config.ptp.maximum_path_deviation = 0.002;
        native_config.ptp.maximum_speed = native_ptp_max_speed;
        native_config.ptp.maximum_acceleration = native_ptp_max_acceleration;
        native_config.ptp.endpoint_tolerance = endpoint_tolerance;
        native_config.ptp.timeout_margin = execution_timeout_margin;
        trajectory_executor =
          std::make_shared<massage_jaka::JakaNativeJointExecutor>(
          node, native_config);
      } else {
        trajectory_executor =
          std::make_shared<massage_motion::MoveItTrajectoryExecutor>(node);
      }
    }

    std::vector<std::string> segment_names;
    if (target_name == "start_via_work") {
      segment_names = {"work", "start"};
    } else {
      segment_names = {target_name};
    }

    massage_task::MinimalTaskStateMachine task(planner, trajectory_executor);
    for (std::size_t segment = 0; segment < segment_names.size(); ++segment) {
      const auto & segment_name = segment_names[segment];
      auto segment_target = target_joint_positions;
      if (!segment_name.empty()) {
        sensor_msgs::msg::JointState segment_state;
        {
          std::lock_guard<std::mutex> lock(state_mutex);
          segment_state = segment == 0U ? initial_state : latest_state;
        }
        const auto current_joint_1 = joint_position(segment_state, "joint_1");
        const auto named_positions = segment_name == "start" ?
          massage_bringup::nearest_massage_start_positions(current_joint_1) :
          massage_bringup::nearest_massage_work_positions(current_joint_1);
        segment_target.assign(named_positions.begin(), named_positions.end());
        RCLCPP_INFO(
          node->get_logger(),
          "命名目标分支已选择: segment=%zu/%zu target=%s "
          "current_joint_1=%.6f rad target_joint_1=%.6f rad",
          segment + 1U, segment_names.size(), segment_name.c_str(),
          current_joint_1, segment_target[0]);
      }

      massage_task::TaskRequest request;
      request.task_id = "ptp_joint_move_" + std::to_string(segment + 1U);
      request.execute = execute;
      request.execution_timing.margin = execution_timeout_margin;
      request.motion_request.request_id = request.task_id;
      request.motion_request.motion_type = massage_motion::MotionType::kPtp;
      request.motion_request.target = massage_motion::JointTarget{segment_target};
      request.motion_request.velocity_scale = velocity_scale;
      request.motion_request.acceleration_scale = acceleration_scale;
      request.motion_request.planning_timeout = planning_timeout;

      RCLCPP_INFO(
        node->get_logger(),
        "开始PTP点到点%s: segment=%zu/%zu backend=%s target=%s "
        "velocity_scale=%.3f acceleration_scale=%.3f "
        "native_max_speed=%.3f rad/s native_max_acceleration=%.3f rad/s^2 "
        "rapid_rate=%.3f",
        execute ? "规划与执行" : "只规划", segment + 1U,
        segment_names.size(), backend.c_str(),
        segment_name.empty() ? "joint_positions" : segment_name.c_str(),
        velocity_scale, acceleration_scale,
        native_ptp_max_speed, native_ptp_max_acceleration, rapid_rate);

      const auto result = task.run(request);
      log_plan(node->get_logger(), planner->last_report());
      if (!result.success) {
        throw std::runtime_error(
                "PTP第" + std::to_string(segment + 1U) + "段失败: " +
                result.message);
      }

      const auto metrics = massage_motion::calculate_trajectory_metrics(
        result.plan_result.trajectory);
      if (!metrics.valid) {
        throw std::runtime_error("PTP轨迹指标无效: " + metrics.message);
      }
      RCLCPP_INFO(
        node->get_logger(),
        "PTP第%zu段轨迹已生成: points=%zu duration=%.3f s "
        "path=%.6f rad max_joint=%s max_travel=%.6f rad",
        segment + 1U,
        result.plan_result.trajectory.joint_trajectory.points.size(),
        metrics.duration, metrics.joint_path_length,
        metrics.maximum_joint_travel_name.c_str(), metrics.maximum_joint_travel);

      if (!execute) {
        RCLCPP_INFO(node->get_logger(), "PTP只规划完成，未发送运动命令");
        exit_code = 0;
        continue;
      }

      double final_endpoint_error = std::numeric_limits<double>::infinity();
      {
        std::unique_lock<std::mutex> lock(state_mutex);
        auto observed_sequence = state_sequence;
        const auto deadline = std::chrono::steady_clock::now() +
          std::chrono::duration<double>(joint_state_timeout);
        while (final_endpoint_error > endpoint_tolerance) {
          if (!state_condition.wait_until(
              lock, deadline,
              [&]() {return state_sequence > observed_sequence;}))
          {
            throw std::runtime_error(
                    "等待PTP终点收敛超时: " +
                    std::to_string(final_endpoint_error) + " rad > " +
                    std::to_string(endpoint_tolerance) + " rad");
          }
          observed_sequence = state_sequence;
          const auto final_state = latest_state;
          lock.unlock();
          const auto endpoint =
            massage_motion::calculate_trajectory_endpoint_error(
            result.plan_result.trajectory, final_state);
          lock.lock();
          if (!endpoint.valid) {
            throw std::runtime_error(
                    "无法计算PTP终点误差: " + endpoint.message);
          }
          final_endpoint_error = endpoint.max_absolute_error;
        }
      }
      RCLCPP_INFO(
        node->get_logger(),
        "PTP第%zu段执行完成: target=%s 最大终点误差 %.9f rad",
        segment + 1U,
        segment_name.empty() ? "joint_positions" : segment_name.c_str(),
        final_endpoint_error);
      exit_code = 0;

      if (segment + 1U < segment_names.size() && !task.reset()) {
        throw std::runtime_error("PTP状态机无法复位到下一段");
      }
    }
  } catch (const std::exception & exception) {
    RCLCPP_ERROR(node->get_logger(), "%s", exception.what());
    exit_code = 3;
  }

  (void)subscription;
  ros_executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return exit_code;
}
