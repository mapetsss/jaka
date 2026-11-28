#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"

#include "massage_jaka/jaka_lifecycle_client.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("real_driver_login");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});

  massage_jaka::JakaLifecycleClient lifecycle(node);
  const auto result = lifecycle.login();

  if (result.success) {
    RCLCPP_INFO(
      node->get_logger(), "JAKA SDK LOGIN: PASS: %s", result.message.c_str());
  } else {
    RCLCPP_ERROR(
      node->get_logger(), "JAKA SDK LOGIN: FAIL: %s", result.message.c_str());
  }

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return result.success ? 0 : 1;
}
