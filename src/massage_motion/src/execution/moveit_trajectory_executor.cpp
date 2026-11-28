#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_motion/planning_timer.hpp"
#include "massage_motion/trajectory_endpoint_error.hpp"
#include "massage_motion/steady_deadline.hpp"

#include <algorithm>
#include <chrono>
#include <future>
#include <thread>

#include "moveit_msgs/msg/move_it_error_codes.hpp"

namespace massage_motion
{
namespace
{
using Clock = std::chrono::steady_clock;
double remaining_seconds(Clock::time_point deadline)
{
  return std::max(0.0, std::chrono::duration<double>(deadline - Clock::now()).count());
}
}  // namespace

MoveItTrajectoryExecutor::MoveItTrajectoryExecutor(
  const rclcpp::Node::SharedPtr & node, const std::string & action_name)
: logger_(node ? node->get_logger() : rclcpp::get_logger("moveit_execution")),
  execution_callbacks_(node)
{
  action_client_ = rclcpp_action::create_client<ExecuteTrajectory>(
    node, action_name, execution_callbacks_.group());
  start_state_client_ = node->create_client<moveit_msgs::srv::GetPlanningScene>(
    "/get_planning_scene", rmw_qos_profile_services_default, execution_callbacks_.group());
  execution_event_publisher_ = node->create_publisher<std_msgs::msg::String>(
    "/trajectory_execution_event", rclcpp::QoS(1));
}

ExecutionStatus MoveItTrajectoryExecutor::status() const {return status_.load();}

ExecutionResult MoveItTrajectoryExecutor::finish(
  const ExecutionRequest & request, ExecutionResult result)
{
  status_.store(result.status);
  if (!result.success) result.message = "request=" + request.request_id + " " + result.message;
  return result;
}

ExecutionResult MoveItTrajectoryExecutor::check_start_state(
  const ExecutionRequest & request, const Lifecycle::OperationPtr & operation,
  Clock::time_point execution_deadline)
{
  const auto & trajectory = request.robot_trajectory.joint_trajectory;
  // 保留可选的 MoveIt 场景预检：服务未装配或只有 multi-DOF 时，由后端执行其自身门禁。
  if (!start_state_client_->service_is_ready() || trajectory.points.empty())
    return {true, ExecutionError::kNone, 0, "start gate not applicable", ExecutionStatus::kIdle};

  constexpr double maximum_start_error = 0.01;  // rad；保持原 MoveIt 起点检查容差。
  const auto state_deadline = std::min(execution_deadline, Clock::now() + std::chrono::seconds(1));
  std::string last_error = "planning scene response unavailable";
  while (rclcpp::ok() && !operation->cancellation->canceled() && Clock::now() < state_deadline) {
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    query->components.components = moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE;
    auto future = start_state_client_->async_send_request(query);
    bool received = false;
    try {
      while (!operation->cancellation->canceled() && Clock::now() < state_deadline && rclcpp::ok()) {
        const auto wait = std::chrono::duration<double>(std::min(0.01, remaining_seconds(state_deadline)));
        if (future.wait_for(wait) == std::future_status::ready) {received = true; break;}
      }
      if (received) {
        const auto response = future.get();
        if (response) {
          const auto error = calculate_joint_target_error(
            trajectory.joint_names, trajectory.points.front().positions,
            response->scene.robot_state.joint_state);
          // 完整、有限反馈与容差必须同时成立；小误差不能替代完整性证据。
          if (joint_target_reached(error, maximum_start_error))
            return {true, ExecutionError::kNone, 0, "start state confirmed", ExecutionStatus::kIdle};
          last_error = error.valid ? "max_error=" + std::to_string(error.max_absolute_error) +
            " rad required<=0.01 rad" : error.message;
        } else last_error = "null planning scene response";
      } else {
        start_state_client_->remove_pending_request(future);
        last_error = "planning scene response deadline exceeded";
      }
    } catch (...) {
      start_state_client_->remove_pending_request(future);
      throw;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (operation->cancellation->canceled()) return Lifecycle::canceled_result();
  if (!rclcpp::ok() || remaining_seconds(execution_deadline) <= 0.0)
    return {false, ExecutionError::kTimeout, 0,
      "stage=start_state execution budget exhausted; " + last_error, ExecutionStatus::kTimedOut};
  return {false, ExecutionError::kRejected,
    moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE,
    "stage=start_state MoveIt start state not synchronized; " + last_error + "; Goal not sent",
    ExecutionStatus::kFailed};
}

ExecutionResult MoveItTrajectoryExecutor::decode_result(
  const Lifecycle::OperationPtr & operation, const GoalHandle::WrappedResult & wrapped)
{
  ExecutionResult result{false, ExecutionError::kExecutionFailed,
      wrapped.result ? wrapped.result->error_code.val : 0,
      "MoveIt trajectory failed or stop unconfirmed", ExecutionStatus::kFailed, {MotionSubmission::Submitted, StopEvidence::Unconfirmed}, ExecutionResponsibility::Pending};
  // Only the successful/canceled backend contracts confirm a completed stop.
  // ABORTED may mean a controller could not stop: retain UNKNOWN responsibility.
  const bool confirmed = wrapped.result &&
    ((wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
      wrapped.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) ||
     (wrapped.code == rclcpp_action::ResultCode::CANCELED &&
      wrapped.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::PREEMPTED));
  result.evidence.stop = confirmed ? StopEvidence::Confirmed : StopEvidence::Unconfirmed;
  result.responsibility = confirmed ? ExecutionResponsibility::None : ExecutionResponsibility::Pending;
  const auto code = wrapped.result ? wrapped.result->error_code.val : 0;
  // MoveIt 在定向取消后可能返回 ABORTED；只有终态确认停止后，
  // 才按本会话的取消意图报告 CANCELED。
  bool cancellation_requested = false;
  {
      std::lock_guard<std::mutex> lock(operation->mutex);
      cancellation_requested = operation->cancellation->canceled();
  }
  const bool backend_cancelled =
      wrapped.code == rclcpp_action::ResultCode::CANCELED ||
      wrapped.code == rclcpp_action::ResultCode::ABORTED;
  if (cancellation_requested && result.stop_confirmed() && backend_cancelled) {
      result = {false, ExecutionError::kCanceled, code,
          "MoveIt trajectory canceled", ExecutionStatus::kCanceled,
          {MotionSubmission::Submitted, StopEvidence::Confirmed}};
      return result;
  }
  if (!wrapped.result) return result;
  result.message = "MoveIt trajectory failed; error_code=" +
      std::to_string(code);
  if (code == moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE)
  {
      result.error = ExecutionError::kRejected;
      result.message =
          "MoveIt rejected trajectory: INVALID_ROBOT_STATE; "
          "planned start differs from current robot state";
      result.status = ExecutionStatus::kFailed;
      return result;
  }
  if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
      code == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
      result = {true, ExecutionError::kNone, code,
          "MoveIt trajectory completed", ExecutionStatus::kSucceeded,
          {MotionSubmission::Submitted, StopEvidence::Confirmed}};
  } else if ((wrapped.code == rclcpp_action::ResultCode::CANCELED ||
      wrapped.code == rclcpp_action::ResultCode::ABORTED) &&
      code == moveit_msgs::msg::MoveItErrorCodes::PREEMPTED)
  {
      result = {false, ExecutionError::kCanceled, code,
          "MoveIt trajectory canceled", ExecutionStatus::kCanceled, result.evidence, result.responsibility};
  } else if (code == moveit_msgs::msg::MoveItErrorCodes::TIMED_OUT)
  {
      result = {false, ExecutionError::kTimeout, code,
          "MoveIt trajectory timed out", ExecutionStatus::kTimedOut,
          result.evidence, result.responsibility};
  }
  return result;
}

ExecutionResult MoveItTrajectoryExecutor::execute(const ExecutionRequest & request)
{
  const auto entered_at = Clock::now();
  PlanningTimer timing(logger_, request.request_id + "/moveit_execution");
  std::unique_lock<std::mutex> execution_lock(execution_mutex_, std::try_to_lock);
  // 并发拒绝不覆盖正在执行请求的状态。
  if (!execution_lock.owns_lock()) return {false, ExecutionError::kRejected, 0,
    "当前执行器正在执行其他轨迹", status_.load(), {MotionSubmission::NotSubmitted, StopEvidence::Unobserved}, ExecutionResponsibility::Pending};
  auto operation = lifecycle_.begin(request.cancellation);
  if (!operation) return finish(request, {false, ExecutionError::kRejected, 0,
    "上一条轨迹尚未确认停止", ExecutionStatus::kFailed,
      {MotionSubmission::NotSubmitted, StopEvidence::Unobserved}, ExecutionResponsibility::Pending});
  Lifecycle::PreparationGuard preparation{operation};
  if (operation->cancellation->canceled()) return finish(request, Lifecycle::canceled_result());
  const auto validation = validate_execution_request(request);
  if (!validation.valid) return finish(request,
    {false, validation.error, 0, "stage=validation " + validation.message, ExecutionStatus::kFailed});
  const auto deadline = detail::steady_deadline(request.timeout, entered_at);
  try {
    if (!Lifecycle::wait_ready(operation, remaining_seconds(deadline),
        [this] {return action_client_->action_server_is_ready();})) {
      if (operation->cancellation->canceled()) return finish(request, Lifecycle::canceled_result());
      return finish(request, {false, ExecutionError::kBackendUnavailable, 0,
        "stage=discovery 执行期限内未发现 ExecuteTrajectory", ExecutionStatus::kFailed});
    }
    const auto start = check_start_state(request, operation, deadline);
    if (!start.success) return finish(request, start);
    timing.mark("start_state_gate");
    const double remaining = remaining_seconds(deadline);
    if (remaining <= 0.0) return finish(request, {false, ExecutionError::kTimeout, 0,
      "stage=submission execution budget exhausted; Goal not sent", ExecutionStatus::kTimedOut});
    ExecuteTrajectory::Goal goal;
    goal.trajectory = request.robot_trajectory;
    status_.store(ExecutionStatus::kExecuting);
    return finish(request, Lifecycle::run(operation, action_client_, goal, remaining, 2.0, remaining,
      // GoalHandle 持有结果回调；弱引用避免 Operation→Handle→回调→Operation 的所有权环。
      [weak_operation = std::weak_ptr<Lifecycle::Operation>(operation)](const GoalHandle::WrappedResult & wrapped) {
        const auto state = weak_operation.lock();
        if (!state) return ExecutionResult{false, ExecutionError::kExecutionFailed, 0,
          "execution session unavailable in result decoder", ExecutionStatus::kFailed, {MotionSubmission::Submitted, StopEvidence::Unconfirmed}, ExecutionResponsibility::Pending};
        return decode_result(state, wrapped);
      },
      [publisher = execution_event_publisher_]() {
        std_msgs::msg::String event;
        event.data = "stop";
        publisher->publish(event);
      }));
  } catch (const std::exception & error) {
    ExecutionEvidence evidence;
    ExecutionResponsibility responsibility;
    {std::lock_guard<std::mutex> lock(operation->mutex);
      evidence = {operation->motion_submission, operation->motion_submission == MotionSubmission::NotSubmitted ?
        StopEvidence::Unobserved : StopEvidence::Unconfirmed};
      responsibility = operation->submission_phase == SubmissionPhase::Preparing ||
        operation->completion_gate == CompletionGate::Closed ? ExecutionResponsibility::None : ExecutionResponsibility::Pending;}
    return finish(request, {false, ExecutionError::kExecutionFailed, 0,
      std::string("MoveIt execution exception: ") + error.what(), ExecutionStatus::kFailed, evidence, responsibility});
  }
}

CancelRequestResult MoveItTrajectoryExecutor::request_cancel() {return lifecycle_.request_cancel();}
bool MoveItTrajectoryExecutor::cancel() {return request_cancel().propagation == CancelPropagation::Requested;}
}  // namespace massage_motion
