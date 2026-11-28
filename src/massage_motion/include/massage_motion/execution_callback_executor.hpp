#ifndef MASSAGE_MOTION__EXECUTION_CALLBACK_EXECUTOR_HPP_
#define MASSAGE_MOTION__EXECUTION_CALLBACK_EXECUTOR_HPP_

#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>

#include "rclcpp/rclcpp.hpp"

namespace massage_motion
{
// Humble Action 回复会持有服务端锁，父执行器调度也会访问该锁。
// 独立回调线程处理执行确认，避免慢任务回复阻断停止/结果反馈；不创建第二驱动会话。
class ExecutionCallbackExecutor final
{
public:
  explicit ExecutionCallbackExecutor(const rclcpp::Node::SharedPtr & node)
  : logger_(node ? node->get_logger() : rclcpp::get_logger("execution_callbacks")),
    context_(node ? node->get_node_base_interface()->get_context() : nullptr),
    executor_(options(node))
  {
    group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node->get_node_base_interface());
    try {
      worker_ = std::thread([this]() {
          try {
            // 有界 spin_once 兼容工作线程启动前析构，避免 cancel 与无界 spin 启动竞争。
            while (!stopping_.load() && rclcpp::ok(context_)) {
              executor_.spin_once(std::chrono::milliseconds(50));
            }
          } catch (const std::exception & error) {
            RCLCPP_ERROR(logger_, "execution callback executor failed: %s", error.what());
          }
        });
    } catch (...) {
      executor_.remove_callback_group(group_);
      throw;
    }
  }

  ~ExecutionCallbackExecutor()
  {
    stopping_.store(true);
    executor_.cancel();
    if (worker_.joinable()) worker_.join();
    executor_.remove_callback_group(group_);
  }

  ExecutionCallbackExecutor(const ExecutionCallbackExecutor &) = delete;
  ExecutionCallbackExecutor & operator=(const ExecutionCallbackExecutor &) = delete;

  rclcpp::CallbackGroup::SharedPtr group() const {return group_;}

private:
  static rclcpp::ExecutorOptions options(const rclcpp::Node::SharedPtr & node)
  {
    if (!node) throw std::invalid_argument("execution callbacks require a node");
    rclcpp::ExecutorOptions result;
    result.context = node->get_node_base_interface()->get_context();
    return result;
  }

  rclcpp::Logger logger_;
  rclcpp::Context::SharedPtr context_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::atomic_bool stopping_{false};
  std::thread worker_;
};
}  // namespace massage_motion

#endif  // MASSAGE_MOTION__EXECUTION_CALLBACK_EXECUTOR_HPP_
