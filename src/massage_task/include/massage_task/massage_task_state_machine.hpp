/**
 * @file massage_task_state_machine.hpp
 * @brief 实现正式单段按摩流程，连接进场、姿态校验、手法执行、停止和返回。
 */

#ifndef MASSAGE_TASK__MASSAGE_TASK_STATE_MACHINE_HPP_
#define MASSAGE_TASK__MASSAGE_TASK_STATE_MACHINE_HPP_

#include <atomic>
#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include "massage_task/task_error.hpp"

#include "geometry_msgs/msg/vector3.hpp"

#include "massage_motion/compliance_controller.hpp"
#include "massage_motion/force_control_preparation.hpp"
#include "massage_motion/execution_timing.hpp"
#include "massage_motion/motion_planner.hpp"
#include "massage_motion/technique_path_generator.hpp"
#include "massage_motion/tool_orientation.hpp"
#include "massage_motion/trajectory_executor.hpp"
#include "massage_task/contact_scene_manager.hpp"
#include "massage_task/plan_reuse.hpp"
#include "massage_task/contact_motion_executor.hpp"
#include "massage_task/press_force_profile.hpp"
#include "massage_msgs/msg/press_contact_state.hpp"

namespace massage_task
{
class PressTrialRecorder;

enum class MassageTaskState : std::int32_t
{
  kIdle = 0,
  kReady,
  kMoveStandby,
  kMoveWorkReady,
  kVerifyToolAlignment,
  kMovePreContact,
  kMoveTechniqueStart,
  kZeroAndValidateFt,
  kGuardedContactEntry,
  kContactConfirmed,
  kRampNormalForce,
  kExecuteTechnique,
  kReleaseNormalForce,
  kInterCycleRetreat,
  kInterCycleReturn,
  kRetreat,
  kReturnOverhead,
  kMoveSafeReturnExit,
  kComplete,
  kCanceled,
  kFault,
  kPrepareForceControl,
  kForceReady,
};

enum class MassageExecutionMode : std::int32_t
{
  kPlanOnly = 0,
  kFreeSpace,
  kCompliantContact,
};


struct ForceTorqueResult
{
  bool success{false};
  std::string message;
  double maximum_absolute_bias{0.0};
};

// 封装 FT 清零及零偏校验；调用前的无接触确认由任务流程负责。
class IForceTorqueManager
{
public:
  virtual ~IForceTorqueManager() = default;
  virtual ForceTorqueResult zero_and_validate() = 0;
};

// 将手法几何路径转为可执行规划；start_state 用于连接上一操作的预测终点。
class ITechniqueTrajectoryPlanner
{
public:
  virtual ~ITechniqueTrajectoryPlanner() = default;
  virtual massage_motion::PlanResult plan(
    const massage_motion::TechniquePath & path,
    const moveit_msgs::msg::RobotState & start_state,
    bool align_to_current_tcp = true) = 0;
};

class IToolAlignmentValidator
{
public:
  virtual ~IToolAlignmentValidator() = default;
  virtual massage_motion::ToolAlignmentMetrics validate_trajectory(
    const moveit_msgs::msg::RobotTrajectory & trajectory,
    const massage_motion::ToolAlignmentGateConfig & config) = 0;
  virtual massage_motion::ToolAlignmentMetrics validate_current(
    const std::string & reference_frame,
    const massage_motion::ToolAlignmentGateConfig & config) = 0;
};

// 返回路径的高度与表面净空约束；位置、宽度和间隙统一使用 m。
struct ReturnTrajectorySafetyConfig
{
  std::string tool_link{"massage_tool_tip"};
  std::string diagnostic_link{"Link_03"};
  double minimum_tool_z{0.0};
  double minimum_diagnostic_link_z{0.0};
  std::array<double, 3> surface_origin{};
  std::array<double, 3> surface_normal{{0.0, 0.0, 1.0}};
  std::array<double, 3> surface_tangent{{0.0, 1.0, 0.0}};
  double protected_tangent_min{0.0};
  double protected_tangent_max{0.0};
  double protected_lateral_half_width{0.0};
  double minimum_surface_clearance{0.0};
  bool enforce_surface_clearance{true};
};

struct ReturnTrajectorySafetyResult
{
  bool valid{false};
  bool accepted{false};
  std::string message;
  double minimum_tool_z{0.0};
  double minimum_diagnostic_link_z{0.0};
  double minimum_surface_clearance{0.0};
  std::size_t protected_sample_count{0U};
};

class IReturnTrajectorySafetyValidator
{
public:
  virtual ~IReturnTrajectorySafetyValidator() = default;
  virtual ReturnTrajectorySafetyResult validate(
    const moveit_msgs::msg::RobotTrajectory & trajectory,
    const ReturnTrajectorySafetyConfig & config) = 0;
};

// 单段任务的完整配置，由分派器合并节点基础配置与业务段参数生成。
// 距离使用 m，角误差使用 rad，超时使用 s，力使用 N；速度比例为无量纲值。
struct MassageTaskRequest
{
  PressForceRequest press_force;
  PressForceProfile press_force_profile;
  std::uint64_t task_revision{0};
  std::string root_task_id;
  // 原生 LIN 的速度/加速度基准，单位 m/s、m/s²，用于换算 profile 中的绝对值。
  double native_cartesian_max_speed{0.5}, native_cartesian_max_acceleration{0.5};
  std::function<void(const massage_msgs::msg::PressContactState &)> on_contact_feedback;
  std::shared_ptr<PressTrialRecorder> press_recorder;
  std::shared_ptr<TaskPlanCache> plan_cache;
  std::optional<moveit_msgs::msg::RobotState> initial_planning_start;
  std::optional<std::chrono::steady_clock::time_point> planning_deadline;
  std::function<void(std::size_t)> on_cycle_completed;
  std::size_t resume_after_operations{0U};  // 仅用于 PlanOnly；只跳过已确认完成的完整 Goal。
  std::function<bool()> planning_canceled;
  // 多段编排可直接从上一段已核验的终点状态开始，
  // 通过 jointmove 转场到当前工作点。
  // 组合流程已验证入口并持有所有权：只运行局部自由空间手法。
  bool flow_managed{false};
  bool skip_initial_standby{false};
  bool direct_joint_transfer{false};
  std::string task_id;
  std::string tool_link{"massage_tool_tip"};
  MassageExecutionMode execution_mode{MassageExecutionMode::kFreeSpace};
  massage_motion::TechniquePathType technique{
    massage_motion::TechniquePathType::kPush};
  massage_motion::MotionTarget standby_target;
  geometry_msgs::msg::PoseStamped contact_pose;
  geometry_msgs::msg::Vector3 surface_normal;
  geometry_msgs::msg::Vector3 surface_tangent;
  double precontact_distance{0.020};
  double work_ready_clearance{0.050};
  double maximum_tool_axis_error{0.0523598775598299};
  double free_space_velocity_scale{0.10};
  double free_space_acceleration_scale{0.08};
  // 取 0 时，独立任务继续使用原有的自由空间加速度比例。
  double inter_segment_acceleration_scale{0.0};
  double planning_timeout{8.0};
  massage_motion::ExecutionTimingPolicy execution_timing;
  std::size_t push_repetitions{1U};
  double safe_return_patient_margin{0.030};
  double safe_return_exit_margin{0.020};
  double safe_return_minimum_tool_clearance{0.005};
  double safe_return_minimum_diagnostic_link_z{0.0};
  bool return_to_standby{true};
  // 组合任务仅在成功自由空间收尾时查询最新后续段；回调同时锁定本次转场决策。
  std::function<bool()> decide_return_to_standby;
  // 真机执行必须同时显式选择 real、execute 和 parameters_confirmed。
  std::string execution_environment{"simulation"};
  bool execute{false};
  bool parameters_confirmed{false};
  massage_motion::PushPathRequest push;
  massage_motion::PressPathRequest press;
  massage_motion::KneadPathRequest knead;
};

// 保留原始失败与恢复结果：恢复失败时仍可通过 primary_error 追溯最初原因。
struct MassageTaskResult
{
  massage_msgs::msg::PressContactState contact;
  bool success{false};
  MassageTaskState final_state{MassageTaskState::kIdle};
  bool recording_complete{false};
  std::string recording_directory;
  std::string recording_error;
  MassageTaskError error{MassageTaskError::kNone};
  MassageTaskError primary_error{MassageTaskError::kNone};
  std::string message;
  std::string primary_message;
  std::optional<moveit_msgs::msg::RobotState> planned_terminal_state;
  // New execution denominator begins at the first submitted precontact motion.
  // This does not claim physical contact; recovery-only requests remain false.
  bool trial_started{false};
  bool force_start_attempted{false};
  int failure_contact_stage{-1};
  bool contact_detected{false};
  bool target_force_reached{false};
  double peak_normal_force{0.0};
  bool recovery_attempted{false};
  bool recovery_succeeded{false};
  // 已完成的接触或柔顺会话数；推法每次重复分别创建一个会话。
  std::size_t completed_repetitions{0U};
  // 已完成的业务动作数：推行次数、按压周期数或揉法圈数。
  std::size_t completed_technique_cycles{0U};
  // 整动作揉法只规划得到的圈数；不表示发生过真实运动。
  std::size_t planned_technique_cycles{0U};
  std::vector<MassageTaskState> state_trace;
  massage_motion::TechniquePathResult path_result;
  massage_motion::PlanResult last_plan_result;
  massage_motion::ExecutionResult last_execution_result;
  massage_motion::ComplianceResult compliance_result;
  ForceTorqueResult ft_result;
  std::vector<massage_motion::ToolAlignmentMetrics> alignment_results;
  std::vector<ReturnTrajectorySafetyResult> return_safety_results;
};

// 正式单段执行核心，串联进场、姿态校验、手法执行及返回。
// press_force.enabled 请求走专用恒力按压分支；规划、执行及 FT 由注入的依赖提供。
class MassageTaskStateMachine
{
public:
  MassageTaskStateMachine(
    std::shared_ptr<massage_motion::IMotionPlanner> motion_planner,
    std::shared_ptr<ITechniqueTrajectoryPlanner> technique_planner,
    std::shared_ptr<IToolAlignmentValidator> alignment_validator,
    std::shared_ptr<IReturnTrajectorySafetyValidator> return_safety_validator,
    std::shared_ptr<massage_motion::ITrajectoryExecutor> executor,
    std::shared_ptr<massage_motion::IComplianceController> compliance,
    std::shared_ptr<IForceTorqueManager> ft_manager,
    std::shared_ptr<IContactSceneManager> scene_manager,
    std::shared_ptr<IContactMotionExecutor> contact_executor = nullptr,
    std::shared_ptr<massage_motion::IForceControlPreparation> force_preparation = nullptr);

  // 同步阻塞至流程收口；仅空闲实例可运行，通过 run_mutex_ 拒绝并发重入。
  // 终态后调用 reset() 再接新段；未确认恢复时禁止复位。
  MassageTaskResult run(const MassageTaskRequest & request);
  // 仅允许匹配原 task_id/revision/session_id 的请求重试释放，不重放按压周期。
  MassageTaskResult recover_press_contact(const std::string & task_id, std::uint64_t revision,
    const std::string & session_id,
    const std::function<void(const massage_msgs::msg::PressContactState &)> & feedback,
    std::shared_ptr<PressTrialRecorder> recorder = {});
  bool press_recovery_matches(const std::string & task_id, std::uint64_t revision,
    const std::string & session_id) const;
  bool press_recovery_required() const;
  // Recording consumes the journal's frozen request; it cannot alter recovery.
  std::optional<MassageTaskRequest> press_recovery_recording_request(const std::string &id,
    std::uint64_t revision,const std::string &session) const;
  massage_msgs::msg::PressContactState contact_feedback() const;
  // 创建状态独立、依赖共享的 PlanOnly 实例；由上层在已确认边界串行规划。
  std::shared_ptr<MassageTaskStateMachine> planning_instance() const;
  // 传播取消信号；返回值不代表物理停止、卸力或恢复已经确认。
  bool cancel();
  // 仅终态/空闲且没有恢复阻断时允许复位。
  bool reset();
  MassageTaskState state() const;

private:
  class PositionTaskRun;
  MassageTaskResult run_position_task(const MassageTaskRequest & request);
  MassageTaskResult run_force_press(const MassageTaskRequest & request);
  bool release_force_press(const MassageTaskRequest & request, MassageTaskResult & result);
  mutable std::mutex contact_mutex_;
  // One journal owns recovery facts. Contact feedback is a projection of live
  // observations; a confirmed checkpoint does not authorize new motion.
  enum class RecoveryStep { kNotRequired, kPending, kConfirmed };
  enum class ForceStartEvidence { kNotAttempted, kUnknown, kConfirmed };
  enum class PressRecoveryEvent
  {
    kSceneAttempted, kSceneRestored, kMotionSubmitted, kMotionNotSubmitted, kStopConfirmed, kStopUnconfirmed,
    kPreparationLeaseUnconfirmed, kForceStartSubmitted, kForceStartIdentityObserved, kForceStartConfirmed, kReleaseConfirmed, kBackendReset
  };
  struct PressRecoveryProgress
  {
    RecoveryStep release{RecoveryStep::kNotRequired};
    RecoveryStep scene{RecoveryStep::kNotRequired};
    ForceStartEvidence force_start{ForceStartEvidence::kNotAttempted};
    bool backend_reset{true};
    bool stop_confirmed{true};
    bool complete() const
    {
      return release != RecoveryStep::kPending && scene != RecoveryStep::kPending &&
             backend_reset && stop_confirmed;
    }
  };
  struct PressRecoveryContext
  {
    MassageTaskRequest request;
    std::string identity;
    PressRecoveryProgress progress;
    // Provenance only; live gates below remain the responsibility authority.
    massage_motion::ExecutionEvidence execution_evidence;
  };
  std::optional<PressRecoveryContext> blocked_press_;
  void begin_press_recovery(const MassageTaskRequest &request);
  // Returns prior progress from the same existing event lock. A synchronous
  // no-submission result may preserve only that attempt's prior motion clarity.
  PressRecoveryProgress record_press_recovery(PressRecoveryEvent event,
    const std::string &identity = {}, bool prior_motion_clear = false);
  PressRecoveryProgress press_recovery_progress() const;
  bool stop_force_press(MassageTaskResult & result, const PressForceProfile & profile,
    const MassageTaskRequest &request);
  bool restore_force_scene(MassageTaskResult & result);
  massage_msgs::msg::PressContactState contact_state_;
  std::shared_ptr<massage_motion::IMotionPlanner> motion_planner_;
  std::shared_ptr<ITechniqueTrajectoryPlanner> technique_planner_;
  std::shared_ptr<IToolAlignmentValidator> alignment_validator_;
  std::shared_ptr<IReturnTrajectorySafetyValidator> return_safety_validator_;
  std::shared_ptr<massage_motion::ITrajectoryExecutor> executor_;
  std::shared_ptr<massage_motion::IComplianceController> compliance_;
  std::shared_ptr<IForceTorqueManager> ft_manager_;
  std::shared_ptr<IContactSceneManager> scene_manager_;
  std::shared_ptr<IContactMotionExecutor> contact_executor_;
  std::shared_ptr<massage_motion::IForceControlPreparation> force_preparation_;
  std::mutex run_mutex_;
  std::mutex cancel_mutex_;
  bool run_active_{false};
  bool recovery_required_{false};  // 由 run_mutex_ 保护；reset() 不清除结果未确认的状态。
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_{
    std::make_shared<massage_motion::ExecutionCancellation>()};
  std::atomic<MassageTaskState> state_{MassageTaskState::kIdle};
  std::atomic_bool cancel_requested_{false};
};

massage_motion::ComplianceRequest make_press_force_request(const MassageTaskRequest &, std::size_t cycle);

std::string to_string(MassageTaskState state);
std::string to_string(MassageExecutionMode mode);
bool parse_execution_mode(
  const std::string & value, MassageExecutionMode * mode);

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__MASSAGE_TASK_STATE_MACHINE_HPP_
