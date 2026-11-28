#ifndef MASSAGE_TASK__GUARDED_PRESS_CYCLE_HPP_
#define MASSAGE_TASK__GUARDED_PRESS_CYCLE_HPP_

#include "massage_task/current_technique.hpp"
#include "massage_motion/guarded_position_controller.hpp"
#include "massage_task/contact_motion_executor.hpp"
#include "massage_task/contact_scene_manager.hpp"

namespace massage_task
{
struct GuardedPressIdentity
{
  bool pending{false};
  std::string task_id;
  std::uint64_t revision{0};
  std::string position_guard_id;
};
// execute_cycle owns exactly one down/return; outer runner owns repeats and finish.
class IGuardedPressCycle
{
public:
  virtual ~IGuardedPressCycle() = default;
  virtual std::string preflight(const CurrentTechniqueRequest &,
    const CurrentTechniqueConfig &, const CurrentTechniquePlan &) const = 0;
  virtual CurrentStageReceipt execute_cycle(const CurrentTechniqueRequest &,
    const CurrentTechniqueConfig &, const CurrentTechniquePlan &,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &,
    std::chrono::steady_clock::time_point) = 0;
  virtual CurrentStageReceipt wait_until(std::chrono::steady_clock::time_point boundary,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &,
    std::chrono::steady_clock::time_point deadline) = 0;
  virtual CurrentStageReceipt finish(std::chrono::steady_clock::time_point deadline =
    std::chrono::steady_clock::time_point::max()) = 0;
  virtual CurrentStageReceipt abort() = 0;
  virtual CurrentStageReceipt recover(const std::string &, std::uint64_t,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &,
    std::chrono::steady_clock::time_point) = 0;
  virtual GuardedPressIdentity pending_identity() const = 0;
  virtual void retain_recovery_identity() = 0;
};
// Implementation is private to this module; avoids exposing live controller/scene state.
std::shared_ptr<IGuardedPressCycle> make_guarded_press_cycle(
  std::shared_ptr<massage_motion::IGuardedPositionController>,
  std::shared_ptr<massage_motion::IMotionPlanner>,
  std::shared_ptr<IContactMotionExecutor>, std::shared_ptr<IContactSceneManager>);
}  // namespace massage_task
#endif
