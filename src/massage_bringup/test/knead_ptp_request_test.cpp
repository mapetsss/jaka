#include <gtest/gtest.h>
#include <thread>
#include "massage_bringup/knead_ptp_request.hpp"
#include "massage_jaka/jaka_native_joint_executor.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"

using namespace std::chrono_literals;

TEST(KneadPtpRequest, BothLegsPassNativeSemanticsAndRetainRejectionChecks)
{
  rclcpp::InitOptions options;
  options.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0, nullptr, options);
  auto node = std::make_shared<rclcpp::Node>("knead_ptp_contract_test");
  massage_jaka::JakaNativeJointExecutorConfig config;
  // Test-only endpoints: never connect to the physical driver's services/actions.
  config.action_name = "/knead_contract_test/absent_action";
  config.joint_state_topic = "/knead_contract_test/joints";
  config.rapid_rate_service = "/knead_contract_test/rate";
  config.action_server_timeout = 0.1;
  massage_jaka::JakaNativeJointExecutor native(node, config);
  auto pub = node->create_publisher<sensor_msgs::msg::JointState>(config.joint_state_topic, 10);
  auto service = node->create_service<massage_msgs::srv::GetRapidRate>(
    config.rapid_rate_service, [](std::shared_ptr<massage_msgs::srv::GetRapidRate::Request>, std::shared_ptr<massage_msgs::srv::GetRapidRate::Response> response) {
      response->success = true; response->rapid_rate = 0.5;
    });
  sensor_msgs::msg::JointState current;
  current.name = config.ptp.joint_names;
  current.position = std::vector<double>(6, 0.0);
  auto timer = node->create_wall_timer(200ms, [&]() {
    current.header.stamp = node->now();
    pub->publish(current);
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin([&]() { executor.spin(); });
  EXPECT_FALSE(native.wait_for_joint_state(0.02));
  EXPECT_TRUE(native.wait_for_joint_state(2.0));
  moveit_msgs::msg::RobotTrajectory plan;
  plan.joint_trajectory.joint_names = current.name;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = current.position;
  plan.joint_trajectory.points.push_back(point);
  for (const std::string name : {"work_to_circle", "circle_to_work"}) {
    auto request = massage_bringup::make_knead_ptp_request(plan, current.position, name);
    auto result = native.execute(request);
    EXPECT_TRUE(result.success) << result.message; // Already at target: no Action needed.
    request.has_motion_semantics = false;
    result = native.execute(request);
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kInvalidRequest);
    request.has_motion_semantics = true;
    request.motion_type = massage_motion::MotionType::kLin;
    EXPECT_EQ(native.execute(request).error, massage_motion::ExecutionError::kInvalidRequest);
    request = massage_bringup::make_knead_ptp_request(plan, current.position, name);
    auto target = point;
    target.positions[0] = 0.05;
    target.accelerations = std::vector<double>(6, 0.0);
    target.accelerations[0] = 0.1;
    target.time_from_start.sec = 1;
    request.robot_trajectory.joint_trajectory.points.push_back(target);
    result = native.execute(request);
    // Nonzero valid PTP reaches Action discovery, not the semantics/geometry rejection.
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kBackendUnavailable) << result.message;
  }
  timer->cancel();
  std::this_thread::sleep_for(1100ms);
  EXPECT_FALSE(native.wait_for_joint_state(0.05));
  auto stale_request = massage_bringup::make_knead_ptp_request(plan, current.position, "stale");
  EXPECT_EQ(native.execute(stale_request).error, massage_motion::ExecutionError::kRejected);
  executor.cancel(); spin.join(); rclcpp::shutdown();
}
