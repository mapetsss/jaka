#ifndef MASSAGE_TASK__CURRENT_TECHNIQUE_HPP_
#define MASSAGE_TASK__CURRENT_TECHNIQUE_HPP_

#include <array>
#include <functional>
#include <optional>

#include "massage_motion/compliance_controller.hpp"
#include "massage_motion/technique_path_generator.hpp"
#include "massage_msgs/msg/current_technique_parameters.hpp"
#include "massage_task/motion_flow.hpp"
#include "massage_task/press_force_profile.hpp"

namespace massage_task
{
struct CurrentAdaptiveTiming
{
  double requested_period_s{0.0};
  double period_s{0.0};
  double active_s{0.0};
  double planned_duration_s{0.0};
  double speed_limit_m_s{0.0};
  double acceleration_limit_m_s2{0.0};
  double speed_m_s{0.0};
  double acceleration_m_s2{0.0};
  double press_down_s{0.0};
  double press_return_s{0.0};
  bool limited{false};
  std::string reason;
};
// 公共命令边界为 N/s/mm/s/mm；内部几何和后端请求统一 SI。
struct CurrentTechniqueRequest
{
  std::string task_id;
  std::uint64_t revision{0U};
  massage_motion::TechniquePathType technique{massage_motion::TechniquePathType::kPress};
  std::size_t cycles{0U};
  double force_n{0.0};
  double duration_s{0.0};
  double speed_m_s{0.0};
  double radius_m{0.0};
  // 0 is an old hold request and is rejected for PRESS; 1 is the approved force round trip.
  std::uint8_t press_mode{0U};
  double frequency_per_min{0.0};
  double run_duration_s{0.0};
  double stroke_m{0.0};
  // Wire-format conflicts are kept as diagnostics; never silently prefer one mode.
  std::string parameter_error{};
  std::optional<CurrentAdaptiveTiming> adaptive_motion;
};

CurrentTechniqueRequest current_request(const std::string &task_id, std::uint64_t revision,
    massage_motion::TechniquePathType technique,
    const massage_msgs::msg::CurrentTechniqueParameters &parameters);
// 协议准入允许配置默认力及待解析的节拍速度；runner解析后严格检查实际数值。
std::string validate_current_request(const CurrentTechniqueRequest &request,
                                     bool allow_default_force = false);

// Editable engineering caps mapped from the supplied MBS workbook. Zero means
// missing configuration, never an unlimited allowance. Site profiles still apply.
struct CurrentTechniqueLimits
{
  double press_maximum_force_n{0.0};
  double knead_maximum_force_n{0.0};
  double push_maximum_length_m{0.0};
  double knead_maximum_radius_m{0.0};
  double push_maximum_requested_duration_s{0.0};
  double knead_maximum_requested_duration_s{0.0};
};

struct CurrentTechniqueConfig
{
  // 无默认实机几何；n 向外，u 为推行方向/螺旋首径，v=n×u。
  std::string frame_id;
  std::optional<std::array<double, 3>> normal;
  std::optional<std::array<double, 3>> tangent;
  double push_length_m{0.0};
  double spiral_turns{0.0};
  bool spiral_clockwise{true};
  // 仅 force_n=0（请求未提供）时使用；实际默认值在contact_defaults.yaml。
  double default_force_n{0.0};
  double press_maximum_travel_m{0.0};
  double press_contact_threshold_n{0.0};
  bool press_zero_bias_confirmed{false};
  bool press_compensation_confirmed{false};
  double lift_m{0.0};
  double return_speed_m_s{0.0};
  double acceleration_m_s2{0.0};
  double sample_period_s{0.0};
  std::size_t maximum_points{10000U};
  double operation_timeout_s{120.0};
  double maximum_feedback_age_s{0.2};
  double translation_tolerance_m{0.001};
  double rotation_tolerance_rad{0.01};
  double joint_tolerance_rad{0.002};
  CurrentTechniqueLimits limits;
  PressForceProfile force_profile;
};

enum class CurrentTechniqueStage
{
  kLoad,
  kHold,
  kPush,
  kSpiral,
  kReleaseLift,
  kReturnAbove,
  kReturnOrigin,
  kFinalRelease,
  kPressRoundTrip,
  kCadenceWait,
};

struct CurrentReference
{
  geometry_msgs::msg::PoseStamped pose;
  double time_s{0.0};
  double speed_m_s{0.0};
};

struct CurrentStagePlan
{
  CurrentTechniqueStage stage{CurrentTechniqueStage::kLoad};
  std::vector<CurrentReference> references;
  double requested_duration_s{0.0};
  double speed_limit_m_s{0.0};
  std::optional<std::chrono::steady_clock::time_point> cadence_until;
};

struct CurrentTechniquePlan
{
  FlowObservation origin;
  std::vector<CurrentStagePlan> cycle;
  CurrentStagePlan final_release;
  std::optional<CurrentStagePlan> load_once;
};

// 单次 primitive 固定入口姿态；不包含次数展开或加载/最终释放生命周期。
// PRESS 的实际转折由采样决定，推/揉提供纯几何参考。
std::string prepare_press(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                         CurrentTechniquePlan &);
std::string prepare_push(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                        CurrentTechniquePlan &);
std::string prepare_spiral(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                          CurrentTechniquePlan &);
std::string prepare_current(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                           const FlowObservation &, CurrentTechniquePlan &);
const char *current_stage_name(CurrentTechniqueStage stage);

struct CurrentStageReceipt
{
  bool success{false};
  std::string message;
  // 接触反馈由后端按已有力基准/坐标变换合同判断，不从运动完成推导。
  bool feedback_valid{false};
  // Current force target reached; positive excess is not a tracking-accuracy guarantee.
  bool force_target_confirmed{false};
  bool motion_ended{false};
  bool stop_confirmed{false};
  bool control_released{false};
  bool mode_exited{false};
  bool configuration_restored{false};
  bool unloaded{false};
  bool separated{false};
  bool recovery_required{true};
  // world TCP wrench 绑定 canonical STATE 批次；位置守护保持原生力控关闭。
  std::optional<massage_motion::ComplianceFeedback> force_feedback;
  // 后端本阶段的实际耗时；接近/释放/回程不计入 effective_duration_s。
  double actual_duration_s{0.0};
  double effective_duration_s{0.0};
  FlowObservation actual;
  std::string position_guard_id;
  std::optional<massage_motion::ComplianceFeedback> force_trigger_feedback;
  std::optional<massage_motion::ComplianceFeedback> press_lower_feedback;
  double maximum_force_n{0.0};
  double maximum_travel_m{0.0};
  bool press_positions_learned{false};
  geometry_msgs::msg::PoseStamped press_upper_pose;
  geometry_msgs::msg::PoseStamped press_lower_pose;
};

// execute 必须消费目标力、速度上限和完整带时标路径，监测力/取消/期限，
// 返回新采样的阶段证据。abort 仅走后端既有停止/恢复合同，不发普通回位。
class ICurrentTechniqueBackend
{
public:
  virtual ~ICurrentTechniqueBackend() = default;
  virtual std::string preflight(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                                const CurrentTechniquePlan &) const = 0;
  virtual CurrentStageReceipt execute(const CurrentTechniqueRequest &,
      const CurrentTechniqueConfig &, const CurrentTechniquePlan &, const CurrentStagePlan &,
      const std::shared_ptr<massage_motion::ExecutionCancellation> &,
      std::chrono::steady_clock::time_point deadline) = 0;
  virtual CurrentStageReceipt abort() = 0;
};

// 复核已装配的原生能力。旧按压会重定位/改姿态，LIN/CIRC 无本入口的连续
// 定时螺旋合同，因此不调用旧算法冒充 current-position 原生力控。
class ExistingNativeTechniqueBackend final : public ICurrentTechniqueBackend
{
public:
  explicit ExistingNativeTechniqueBackend(std::shared_ptr<massage_motion::IComplianceController>);
  std::string preflight(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                       const CurrentTechniquePlan &) const override;
  CurrentStageReceipt execute(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
      const CurrentTechniquePlan &, const CurrentStagePlan &,
      const std::shared_ptr<massage_motion::ExecutionCancellation> &,
      std::chrono::steady_clock::time_point) override;
  CurrentStageReceipt abort() override;
private:
  std::shared_ptr<massage_motion::IComplianceController> compliance_;
};

struct CurrentTechniqueResult
{
  bool success{false};
  bool motion_submitted{false};
  bool recovery_required{false};
  FlowError error{FlowError::kNone};
  std::string message;
  std::size_t completed_cycles{0U};
  double requested_duration_s{0.0};
  double actual_duration_s{0.0};
  double effective_duration_s{0.0};
  CurrentStageReceipt evidence;
  double actual_run_duration_s{0.0};
  std::optional<TechniqueHandoff> handoff;
  std::string position_guard_id;
  std::optional<massage_motion::ComplianceFeedback> force_trigger_feedback;
  std::optional<massage_motion::ComplianceFeedback> press_lower_feedback;
  double maximum_force_n{0.0};
  double maximum_travel_m{0.0};
  bool press_positions_learned{false};
  geometry_msgs::msg::PoseStamped press_upper_pose;
  geometry_msgs::msg::PoseStamped press_lower_pose;
  double trigger_force_n{0.0};
  bool force_trigger_valid{false};
};

class CurrentTechniqueRunner
{
public:
  using Progress = std::function<void(std::size_t, CurrentTechniqueStage)>;
  CurrentTechniqueRunner(std::shared_ptr<MotionFlow>, CurrentTechniqueConfig,
                         std::shared_ptr<ICurrentTechniqueBackend>);
  CurrentTechniqueResult run(const CurrentTechniqueRequest &,
      std::shared_ptr<massage_motion::ExecutionCancellation> token = {}, Progress progress = {});
  CurrentTechniqueResult run_owned(const CurrentTechniqueRequest &, MotionFlow::Session &,
      const std::string &segment_id, std::size_t repetition, Progress progress = {});
  CurrentTechniqueRequest resolve_request(CurrentTechniqueRequest request) const;
  std::string preflight(const CurrentTechniqueRequest &) const;
  // 名义入口仅用于几何/时间预算；不产生或声明实测反馈证据。
  std::string preflight_at(const CurrentTechniqueRequest &, const FlowObservation &) const;
  bool direction_matches(const geometry_msgs::msg::Vector3 &normal,
                         const geometry_msgs::msg::Vector3 &tangent) const;
private:
  std::shared_ptr<MotionFlow> flow_;
  CurrentTechniqueConfig config_;
  std::shared_ptr<ICurrentTechniqueBackend> backend_;
};
}  // namespace massage_task
#endif  // MASSAGE_TASK__CURRENT_TECHNIQUE_HPP_
