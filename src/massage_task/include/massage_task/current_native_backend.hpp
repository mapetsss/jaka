#ifndef MASSAGE_TASK__CURRENT_NATIVE_BACKEND_HPP_
#define MASSAGE_TASK__CURRENT_NATIVE_BACKEND_HPP_

#include "massage_motion/trajectory_executor.hpp"
#include "massage_task/contact_motion_executor.hpp"
#include "massage_task/contact_scene_manager.hpp"
#include "massage_task/current_technique.hpp"
#include <mutex>
#include <atomic>

namespace massage_task
{
class IGuardedPressCycle;
// 一个实例属于同一 MotionFlow；推/揉使用原生恒力租约，PRESS 委托独立位置守护。
// 两种控制身份互斥，停止、模式和物理脱离分别取证；本层不访问厂商 SDK。
class NativeCurrentTechniqueBackend final : public ICurrentTechniqueBackend
{
public:
  using Observe = std::function<FlowObservation()>;
  struct PendingIdentity
  {
    bool pending{false};
    std::string task_id;
    std::uint64_t revision{0};
    std::string force_session_id;
    std::uint8_t control_kind{0U};
    std::string position_guard_id;
  };
  // Local immutable responsibility identity; no controller query or transport.
  PendingIdentity pending_identity() const;
  // A failed final Flow verification keeps the same local recovery identity.
  void retain_recovery_identity();
  void set_guarded_press(std::shared_ptr<IGuardedPressCycle>);
  NativeCurrentTechniqueBackend(std::shared_ptr<massage_motion::IComplianceController>,
                                std::shared_ptr<massage_motion::IMotionPlanner>,
                                std::shared_ptr<IContactMotionExecutor>,
                                std::shared_ptr<massage_motion::ITrajectoryExecutor>,
                                std::shared_ptr<IContactSceneManager>, Observe);
  std::string preflight(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                        const CurrentTechniquePlan &) const override;
  CurrentStageReceipt execute(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
                              const CurrentTechniquePlan &, const CurrentStagePlan &,
                              const std::shared_ptr<massage_motion::ExecutionCancellation> &,
                              std::chrono::steady_clock::time_point) override;
  CurrentStageReceipt abort() override;
  // 只重试原会话的受保护释放，绝不重放手法；调用者保留原task/revision身份。
  CurrentStageReceipt recover(const std::string &task_id, std::uint64_t revision,
                              const std::shared_ptr<massage_motion::ExecutionCancellation> &,
                              std::chrono::steady_clock::time_point);

private:
  massage_motion::ComplianceFeedback sample() const;
  massage_motion::ComplianceFeedback fresh_after(const massage_motion::ComplianceFeedback &,
                                                 int64_t not_before_ns) const;
  std::string sample_error(const massage_motion::ComplianceFeedback &, bool require_force,
                           bool require_release) const;
  FlowObservation observation(const massage_motion::ComplianceFeedback &) const;
  bool configuration_restoration_confirmed(const massage_motion::ComplianceFeedback &) const;
  CurrentStageReceipt receipt(const massage_motion::ComplianceFeedback &, bool success,
                              const std::string &, double elapsed, double effective = 0.0) const;
  massage_motion::PlanResult plan_line(const geometry_msgs::msg::PoseStamped &,
                                       const massage_motion::ComplianceFeedback &, double speed,
                                       double acceleration, const std::string &suffix) const;
  CurrentStageReceipt load();
  CurrentStageReceipt effective(const CurrentStagePlan &);
  CurrentStageReceipt cadence_wait(const CurrentStagePlan &);
  CurrentStageReceipt release(const CurrentStagePlan &);
  CurrentStageReceipt free_move(const CurrentStagePlan &);
  CurrentStageReceipt recover_scene_only();
  CurrentStageReceipt finish_completion();
  CurrentStageReceipt restore_scene_and_reset(const massage_motion::ComplianceFeedback &,
                                              std::chrono::steady_clock::time_point);
  enum class RecoveryPhase
  {
    kNone,
    kSceneOnly,
    kContact,
    kReleaseMotionComplete,
    kAwaitingCompletionState,
    kHandoffVerification
  };
  RecoveryPhase recovery_phase_{RecoveryPhase::kNone};
  bool scene_cleanup_measured_no_contact_{false};
  bool episode_started_{false};
  int64_t completion_read_after_ns_{0};
  massage_motion::ComplianceFeedback completion_before_;
  std::string completion_operation_detail_;
  bool interrupted() const;
  void publish_identity();
  std::shared_ptr<massage_motion::IComplianceController> compliance_;
  std::shared_ptr<massage_motion::IMotionPlanner> planner_;
  std::shared_ptr<IContactMotionExecutor> contact_;
  std::shared_ptr<massage_motion::ITrajectoryExecutor> free_executor_;
  std::shared_ptr<IContactSceneManager> scene_;
  Observe observe_;
  CurrentTechniqueRequest request_;
  CurrentTechniqueConfig config_;
  CurrentTechniquePlan plan_;
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
  std::chrono::steady_clock::time_point deadline_{};
  bool scene_owned_{false}, restored_{false};
  bool contact_possible_{false}, physical_release_confirmed_{false}, motion_stop_confirmed_{false};
  CurrentStagePlan release_plan_;
  std::uint64_t load_count_{0};
  std::string force_session_;
  mutable std::mutex identity_mutex_;
  PendingIdentity pending_identity_;
  std::shared_ptr<IGuardedPressCycle> guarded_press_;
  std::atomic<bool> position_press_active_{false};
  mutable double maximum_force_n_{0.0};
};
} // namespace massage_task
#endif
