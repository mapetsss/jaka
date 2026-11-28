#ifndef MASSAGE_TASK__MOTION_FLOW_HPP_
#define MASSAGE_TASK__MOTION_FLOW_HPP_

#include <atomic>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "massage_motion/motion_planner.hpp"
#include "massage_msgs/msg/press_contact_state.hpp"
#include "massage_motion/trajectory_executor.hpp"

namespace massage_task
{

// 每次观测必须是新鲜实测值；序号/时刻属于反馈源，不能在消费时重新标记。
struct FlowObservation
{
  bool valid{false};
  bool powered{false};
  bool enabled{false};
  bool motion_allowed{false};
  bool idle{false};
  bool mode_valid{false};
  bool force_disabled{false};
  bool recovery_required{true};
  std::string source;
  std::uint64_t sequence{0U};
  std::chrono::steady_clock::time_point sampled_at{};
  moveit_msgs::msg::RobotState state;
  std::optional<geometry_msgs::msg::PoseStamped> tcp;
  bool tool_valid{false};
  int tool_id{-1};
  int user_frame_id{-1};
  int force_frame{-1},torque_reference{-1};
  std::array<double, 6> tool_tcp_mm_rad{};
  // Read-only rejection details; never substitute for validity or stop evidence.
  std::string diagnostic;
};

struct FlowExitRoute
{
  // false 仅适用于适配器已确认无需局部退出的自由空间出口。
  bool local_exit_required{true};
  std::optional<geometry_msgs::msg::Vector3Stamped> direction;
  std::optional<double> clearance_m;
  // 显式路径，空/缺省均拒绝；最后一段必须到业务目标。
  std::optional<std::vector<massage_motion::MotionRequest>> path;
};

struct TechniqueFlowContract
{
  bool supported{false};
  std::string message{"不支持：旧手法尚未提供实际出口、释放及控制权交接能力"};
  std::optional<massage_motion::MotionTarget> entry_target;
  std::optional<std::vector<massage_motion::MotionRequest>> entry_path;
  FlowExitRoute exit_route;
};

struct TechniqueHandoff
{
  std::string task_id;
  std::uint64_t revision{0U};
  std::string segment_id;
  std::size_t repetition{0U};
  bool success{false};
  bool motion_ended{false};
  bool stop_confirmed{false};
  bool control_released{false};
  bool release_required{true};
  bool unloaded{false};
  bool separated{false};
  bool configuration_restored{false};
  bool recovery_required{true};
  FlowObservation actual_exit;
};

enum class FlowError
{
  kNone = 0,
  kBusy,
  kNotConfigured,
  kPrecondition,
  kFeedbackInvalid,
  kPlanningFailed,
  kExecutionFailed,
  kTimeout,
  kCanceled,
  kUnsupported,
};

struct FlowResult
{
  bool success{false};
  FlowError error{FlowError::kNone};
  std::string message;
  std::optional<FlowObservation> actual;
  massage_motion::ExecutionResult execution;
};

struct MotionFlowConfig
{
  std::optional<massage_motion::MotionTarget> initial_target;
  std::optional<massage_motion::MotionTarget> ready_target;
  std::vector<std::string> joint_names;
  double joint_tolerance_rad{0.002};
  double translation_tolerance_m{0.001};
  double rotation_tolerance_rad{0.01};
  double maximum_feedback_age_s{0.2};
  double operation_timeout_s{120.0};
  double velocity_scale{0.1};
  double acceleration_scale{0.1};
  double planning_timeout_s{30.0};
};

// 一个任务持有 Session，串行覆盖手法、衔接、回位和手动入口。
// 复用注入的规划器、执行器及反馈，不管理登录/上电/使能或 SDK 会话。
class MotionFlow
{
public:
  using Observe = std::function<FlowObservation()>;
  class Session
  {
  public:
    ~Session();
    Session(const Session &) = delete;
    Session &operator=(const Session &) = delete;
    std::shared_ptr<massage_motion::ExecutionCancellation> cancellation;
  private:
    friend class MotionFlow;
    Session(MotionFlow &owner, std::unique_lock<std::mutex> lock,
            std::shared_ptr<massage_motion::ExecutionCancellation> token);
    MotionFlow &owner_;
    std::unique_lock<std::mutex> lock_;
    std::string source_;
    std::uint64_t sequence_{0U};
    std::chrono::steady_clock::time_point sampled_at_{};
    std::optional<FlowObservation> tool_reference_;
  };

  MotionFlow(MotionFlowConfig config, std::shared_ptr<massage_motion::IMotionPlanner> planner,
             std::shared_ptr<massage_motion::ITrajectoryExecutor> executor, Observe observe);
  std::unique_ptr<Session> acquire(bool recovery = false,
      std::shared_ptr<massage_motion::ExecutionCancellation> token = {});
  void cancel();
  // Permanently close ordinary admission for this node lifetime, then cancel its owner.
  void close();
  bool closing() const;
  bool blocked() const;
  void block();

  FlowResult current_to_initial(Session &session);
  FlowResult initial_to_ready(Session &session);
  // 无接触门禁下从任意当前位置经初始位抵达独立预备位。
  FlowResult current_to_ready(Session &session);
  // 预备位只负责到位；首动作入口路径由手法适配器提供，此处统一执行。
  FlowResult first_entry(Session &session, const TechniqueFlowContract &next);
  FlowResult transition(Session &session, const TechniqueHandoff &previous,
                        const FlowExitRoute &exit, const TechniqueFlowContract &next);
  FlowResult finish_return(Session &session, const TechniqueHandoff &previous,
                           const FlowExitRoute &exit);
  FlowResult confirm_initial(Session &session);
  FlowResult confirm_target(Session &, const massage_motion::MotionTarget &);
  // 匹配会话的既有恢复成功后，只复核证据并解除流程阻断，不产生运动。
  FlowResult confirm_recovery(Session &session, const massage_msgs::msg::PressContactState &evidence);
  // 名义自由空间路线提前规划；计划不构成实际接触出口或到位证据。
  FlowResult preflight_routes(Session &, const std::vector<TechniqueFlowContract> &,
      bool include_initial = true);
  FlowResult validate_start(bool require_ready) const;
  FlowResult validate_contract(const TechniqueFlowContract &contract) const;
  FlowResult validate_sequence(const std::vector<TechniqueFlowContract> &) const;
  // 接触前/后在同一个所有权内取样；接触中的证据由手法后端读取。
  FlowResult observe_entry(Session &session, FlowObservation &actual);

private:
  FlowResult inspect(Session &session, FlowObservation &actual, bool recovering = false);
  bool reached(const massage_motion::MotionTarget &target, const FlowObservation &actual) const;
  FlowResult move(Session &session, const massage_motion::MotionTarget &target,
                  const std::vector<massage_motion::MotionRequest> &path, bool verify_only = false,
                  bool allow_target_shortcut = true);
  FlowResult exit_and_move(Session &session, const TechniqueHandoff &previous,
                           const FlowExitRoute &exit, const massage_motion::MotionTarget &target);
  FlowResult validate_path(const std::optional<std::vector<massage_motion::MotionRequest>> &path,
                           const massage_motion::MotionTarget &target) const;
  bool target_valid(const massage_motion::MotionTarget &target) const;
  MotionFlowConfig config_;
  std::shared_ptr<massage_motion::IMotionPlanner> planner_;
  std::shared_ptr<massage_motion::ITrajectoryExecutor> executor_;
  Observe observe_;
  std::mutex owner_mutex_;
  std::mutex cancellation_mutex_;
  std::shared_ptr<massage_motion::ExecutionCancellation> active_cancellation_;
  std::atomic_bool executing_{false};
  std::atomic_bool blocked_{false};
  std::atomic_bool closing_{false};
};

}  // namespace massage_task
#endif  // MASSAGE_TASK__MOTION_FLOW_HPP_
