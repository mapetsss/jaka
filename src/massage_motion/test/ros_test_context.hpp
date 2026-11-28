#ifndef MASSAGE_MOTION_TEST__ROS_TEST_CONTEXT_HPP_
#define MASSAGE_MOTION_TEST__ROS_TEST_CONTEXT_HPP_

#include <cstdlib>
#include <stdexcept>
#include <string>
#include "rclcpp/rclcpp.hpp"

// 测试入口自身核对隔离；调用者还须在启动前检查实际运行域。
inline void init_isolated_ros_test()
{
    const char * raw = std::getenv("JAKA_TEST_DOMAIN_ID");
    const char * local = std::getenv("ROS_LOCALHOST_ONLY");
    if (!raw || !local || std::string(local) != "1")
        throw std::runtime_error("isolated ROS test requires JAKA_TEST_DOMAIN_ID and ROS_LOCALHOST_ONLY=1");
    std::size_t used = 0;
    const int domain = std::stoi(raw, &used);
    if (used != std::string(raw).size() || domain < 1 || domain > 101 || domain == 66)
        throw std::runtime_error("unsafe ROS test domain");
    if (rclcpp::ok()) throw std::runtime_error("ROS context already initialized outside test isolation gate");
    rclcpp::InitOptions options;
    options.set_domain_id(domain);
    rclcpp::init(0, nullptr, options);
}
#endif  // MASSAGE_MOTION_TEST__ROS_TEST_CONTEXT_HPP_
