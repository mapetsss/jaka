#ifndef MASSAGE_MOTION__MOVEIT_TRAJECTORY_EXECUTOR_HPP_
#define MASSAGE_MOTION__MOVEIT_TRAJECTORY_EXECUTOR_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "std_msgs/msg/string.hpp"
#include "massage_motion/execution_validation.hpp"
#include "massage_motion/trajectory_executor.hpp"
#include "massage_motion/action_execution_lifecycle.hpp"
#include "massage_motion/execution_callback_executor.hpp"

namespace massage_motion
{
// 一个实例只运行一条轨迹；同步等待与专用反馈线程分离。
// timeout 为发现/起点预检/Action 的总预算 s，停止另有 2 s 宽限；未知停止持续阻断。
class MoveItTrajectoryExecutor final : public ITrajectoryExecutor
{
public:
  using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;
  using Action = ExecuteTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ExecuteTrajectory>;
  explicit MoveItTrajectoryExecutor(const rclcpp::Node::SharedPtr & node,
    const std::string & action_name = "/execute_trajectory");
  ExecutionResult execute(const ExecutionRequest & request) override;
  bool cancel() override;
  CancelRequestResult request_cancel() override;
  ExecutionResponsibility execution_responsibility() const override
  {return lifecycle_.execution_responsibility();}
  ExecutionStatus status() const override;
private:
  using Lifecycle = ActionExecutionLifecycle<ExecuteTrajectory>;
  ExecutionResult finish(const ExecutionRequest & request, ExecutionResult result);
  ExecutionResult check_start_state(const ExecutionRequest & request,
    const Lifecycle::OperationPtr & operation, std::chrono::steady_clock::time_point deadline);
  static ExecutionResult decode_result(const Lifecycle::OperationPtr & operation,
    const GoalHandle::WrappedResult & wrapped);

  rclcpp_action::Client<ExecuteTrajectory>::SharedPtr action_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr start_state_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr execution_event_publisher_;
  rclcpp::Logger logger_;
  std::mutex execution_mutex_;  // 保护 execute 主流程；取消通过独立生命周期栅栏传播。
  Lifecycle lifecycle_;
  std::atomic<ExecutionStatus> status_{ExecutionStatus::kIdle};
  // 最后声明以便先停止/join 回调线程，再析构客户端和生命周期。
  ExecutionCallbackExecutor execution_callbacks_;
};
}  // namespace massage_motion
#endif
