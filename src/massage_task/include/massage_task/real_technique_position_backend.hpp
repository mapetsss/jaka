#ifndef MASSAGE_TASK__REAL_TECHNIQUE_POSITION_BACKEND_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_POSITION_BACKEND_HPP_
#include <mutex>
#include "massage_msgs/action/execute_point_table.hpp"
#include "massage_task/real_technique_coordinator.hpp"
#include "massage_task/motion_flow.hpp"
#include "massage_task/contact_motion_executor.hpp"

namespace massage_task::realtech
{
struct PreparedPositionContext
{
  DepthEvidence depth;
  std::string observation_source;
  int tool_id{-1},user_frame_id{-1};
  std::array<double,6> tool_tcp_mm_rad{};
  std::string control_identity;
  // Supplied by the external owning module, verified against actual observations.
  std::function<bool(const FlowObservation &)> ownership_valid;
};
struct PositionBackendConfig
{
  Limits device_limits{0,0,"",""};
  bool base_frame_confirmed{false};
  std::function<std::string(const FlowObservation &)> model_context_check;
  // Existing MotionFlow/trajectory control and resource settings, not technique inputs.
  double maximum_feedback_age_s{MotionFlowConfig{}.maximum_feedback_age_s};
  double translation_tolerance_m{MotionFlowConfig{}.translation_tolerance_m};
  double rotation_tolerance_rad{MotionFlowConfig{}.rotation_tolerance_rad};
  double planning_timeout_s{MotionFlowConfig{}.planning_timeout_s};
  double execution_margin_s{15.0};  // existing real task execution_timeout_margin
  std::size_t maximum_points{20000}; // existing contact_geometry resource budget
};
class PositionBackend final : public IModuleBackend
{
public:
  using Observe=std::function<FlowObservation()>;
  PositionBackend(std::shared_ptr<massage_motion::IMotionPlanner>,
    std::shared_ptr<IContactMotionExecutor>,Observe,PositionBackendConfig);
  using TableAction = massage_msgs::action::ExecutePointTable;
  using TableExecutor = std::function<Result(const TableAction::Goal &, Cancel, Progress)>;
  using ForwardKinematics = std::function<std::array<double, 6>(
      const std::vector<std::string> &, const std::vector<double> &)>;
  void set_table_executor(TableExecutor, ForwardKinematics, std::function<Limits()> limits = {});
  void set_goal_identity(const std::string &id) override { goal_identity_ = id; }
  std::optional<Result> execute_precomputed(const Plan &, std::uint64_t, double,
                                           Cancel, Progress) override;
  // Composition API only. No CLI, YAML force/depth defaults or arbitrary ROS setter.
  void adopt_preparation(PreparedPositionContext);
  // Outer composition only: clear depth ownership without discarding a checked
  // technique path or an installed external push return.
  void clear_preparation();
  // Fresh read only: does not reset/adopt preparation, plan or submit motion.
  FlowResult readiness() const;
  // Caller already owns MotionFlow. This planned LIN is outside technique count.
  Receipt move_outer(const Vec3 &target_m,double nominal_period_s,Cancel);
  void set_push_reset(std::function<Receipt(const Plan &,Cancel)>);
  Context context() override;
  Limits limits() const override {return table_limits_ ? table_limits_() : config_.device_limits;}
  std::string preflight(Plan &,const Context &,Cancel) override;
  Receipt execute_once(const Plan &,Cancel,StageProgress) override;
  bool has_push_reset() const override;
  Receipt reset_push(const Plan &,Cancel) override;
  Receipt wait(double,Cancel) override;
  double now_s() const override;
  Receipt confirm() override;
  FlowObservation last_observation() const {return actual_;}
private:
  struct CompiledMotion
  {
    StageKind stage;
    massage_motion::PlanResult checked;
    Vec3 endpoint_m;
    double minimum_duration_s{0.0};
    double nominal_duration_s{0.0};
    std::vector<double> raw_checkpoints_s{};
  };
  FlowObservation read(bool require_idle);
  void validate_observation(const FlowObservation &, bool require_idle, bool check_task_context) const;
  void validate_binding(const FlowObservation &) const;
  Receipt receipt(bool success,const std::string &,bool stop) const;
  std::shared_ptr<massage_motion::IMotionPlanner> planner_;
  std::shared_ptr<IContactMotionExecutor> motion_;
  Observe observe_;
  PositionBackendConfig config_;
  mutable std::mutex preparation_mutex_;
  std::optional<PreparedPositionContext> prepared_,active_preparation_;
  std::function<Receipt(const Plan &,Cancel)> push_reset_;
  FlowObservation origin_,actual_;
  std::uint64_t last_sequence_{0};
  bool depth_active_{false};
  std::vector<CompiledMotion> compiled_;
  double press_return_overhead_s_{0.0};
  std::function<Limits()> table_limits_;
  TableExecutor table_executor_;
  ForwardKinematics forward_kinematics_;
  std::string goal_identity_;
};
}
#endif
