#ifndef MASSAGE_TASK__CURRENT_TECHNIQUE_DISPATCHER_HPP_
#define MASSAGE_TASK__CURRENT_TECHNIQUE_DISPATCHER_HPP_

#include "massage_task/technique_task_dispatcher.hpp"

namespace massage_task
{
// 组合入口姿态/入口路径及去向相关出口路径由现场适配器提供，不能从旧 work 猜造。
class CurrentTechniqueDispatcher final : public ITechniqueSegmentDispatcher
{
public:
  using Contracts = std::function<TechniqueFlowContract(
      const TechniqueTaskRequest &, std::size_t, std::size_t)>;
  CurrentTechniqueDispatcher(std::shared_ptr<ITechniqueSegmentDispatcher> legacy,
      std::shared_ptr<CurrentTechniqueRunner> runner, std::shared_ptr<MotionFlow> flow,
      Contracts contracts = {});
  TechniqueFlowContract flow_contract(const TechniqueTaskRequest &, std::size_t,
                                      std::size_t) const override;
  TechniqueSegmentDispatchResult execute(const TechniqueTaskRequest &, const TechniqueSegment &,
      std::size_t repetition = 0U, TechniqueSegmentExecutionOptions options = {}) override;
  PreparedTechniqueTask plan_remaining(const TechniqueTaskRequest &, std::size_t, std::size_t,
      const std::function<bool()> &) override;
  TechniqueSegmentDispatchResult preflight(const TechniqueTaskRequest &, std::size_t,
      const std::function<bool()> &) override;
  PreparedTechniqueTask plan_flow_remaining(const TechniqueTaskRequest &, std::size_t,
      std::size_t, const std::function<bool()> &) override;
  PreparedTechniqueTask replan_remaining(const TechniqueTaskRequest &task, std::size_t index,
      std::size_t repetition, std::size_t operations, const std::shared_ptr<TaskPlanCache> &cache,
      const std::function<bool()> &canceled) override
  {
    return legacy_->replan_remaining(task, index, repetition, operations, cache, canceled);
  }
  bool cancel() override;
  bool reset_after_segment() override;
  bool contact_blocked() const override;
  bool recovery_matches(const std::string &, std::uint64_t, const std::string &) const override;
  MassageTaskResult recover_contact(const std::string &, std::uint64_t, const std::string &,
      const std::function<void(const massage_msgs::msg::PressContactState &)> &) override;
private:
  std::shared_ptr<ITechniqueSegmentDispatcher> legacy_;
  std::shared_ptr<CurrentTechniqueRunner> runner_;
  std::shared_ptr<MotionFlow> flow_;
  Contracts contracts_;
  bool current_segment_{false};
};
}  // namespace massage_task
#endif  // MASSAGE_TASK__CURRENT_TECHNIQUE_DISPATCHER_HPP_
