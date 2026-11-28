/**
 * @file technique_task_dispatcher.hpp
 * @brief 将组合任务的业务段转换为单段请求，串行预规划并分派给状态机。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TASK_DISPATCHER_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_DISPATCHER_HPP_

#include <functional>
#include <memory>
#include <map>
#include <string>
#include <utility>
#include <mutex>
#include "rclcpp/clock.hpp"

#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/technique_task_types.hpp"
#include "massage_task/motion_flow.hpp"
#include "massage_task/current_technique.hpp"
#include "massage_task/press_trial_recorder.hpp"

namespace massage_task
{

struct TechniqueTaskDispatcherConfig
{
  MassageTaskRequest base_request;
  double whole_task_planning_timeout{300.0};
  PressRecordingConfig recording;
  rclcpp::Clock::SharedPtr clock{std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)};
};

struct TechniqueSegmentDispatchResult
{
  bool accepted{false};
  std::string message;
  MassageTaskResult raw_result;
  MassageTaskRequest request;
  std::optional<TechniqueHandoff> handoff;
  std::optional<CurrentTechniqueResult> current_result;
};

// 某个任务版本的预规划结果；segments 的键为（段索引，整段重复索引），均从 0 开始。
struct PreparedTechniqueTask
{
  bool accepted{false};
  std::string message;
  MassageTaskResult raw_result;
  std::uint64_t revision{0U};
  std::map<std::pair<std::size_t, std::size_t>, std::shared_ptr<TaskPlanCache>> segments;

  // 复核完整剩余路径，再原位替换当前缓存，保留执行状态机持有的指针及已完成边界。
  PlanReuseCheck check_suffix(std::size_t segment_index, std::size_t repetition_index,
    std::size_t completed_operations, const std::shared_ptr<TaskPlanCache> & current) const;
  bool adopt_suffix(PreparedTechniqueTask rebuilt, std::size_t segment_index,
    std::size_t repetition_index, const std::shared_ptr<TaskPlanCache> & current);
};

// 单段执行的运行依赖，避免缓存、周期及接触反馈各自形成一层转发接口。
struct TechniqueSegmentExecutionOptions
{
  // 适配器负责只运行手法及必要释放，不能附带旧全局进场/返回。
  bool flow_managed{false};
  MotionFlow::Session *motion_owner{nullptr};
  std::shared_ptr<TaskPlanCache> cache;
  std::function<void(std::size_t)> on_cycle_completed;
  std::function<void(const massage_msgs::msg::PressContactState &)> on_contact_feedback;
  std::function<bool()> canceled;
  std::function<bool()> decide_return_to_standby;
  std::function<void(const std::string &)> on_performance_feedback;
};

class ITechniqueSegmentDispatcher
{
public:
  virtual ~ITechniqueSegmentDispatcher() = default;
  // 路径按任务版本及下一目的地构造；默认不支持，禁止从旧 success 推造出口。
  virtual TechniqueFlowContract flow_contract(
    const TechniqueTaskRequest &, std::size_t, std::size_t) const
  {
    return {};
  }
  virtual TechniqueSegmentDispatchResult preflight(
    const TechniqueTaskRequest &, std::size_t, const std::function<bool()> &)
  {
    TechniqueSegmentDispatchResult result;
    result.accepted = true;
    return result;
  }
  virtual PreparedTechniqueTask plan_remaining(
    const TechniqueTaskRequest &, std::size_t, std::size_t,
    const std::function<bool()> &)
  {
    PreparedTechniqueTask result;
    return result;
  }
  virtual TechniqueSegmentDispatchResult execute(
    const TechniqueTaskRequest & task,
    const TechniqueSegment & segment,
    std::size_t repetition_index = 0U,
    TechniqueSegmentExecutionOptions options = {}) = 0;
  virtual PreparedTechniqueTask replan_remaining(
    const TechniqueTaskRequest &, std::size_t, std::size_t, std::size_t,
    const std::shared_ptr<TaskPlanCache> &, const std::function<bool()> &)
  {
    PreparedTechniqueTask result;
    result.message = "分派器不支持完整失效后缀重规划";
    result.raw_result.error = MassageTaskError::kPlanningFailed;
    return result;
  }
  // 组合路径的预规划不夹带旧全局进出场；实际接触出口仍在运行时确认。
  virtual PreparedTechniqueTask plan_flow_remaining(const TechniqueTaskRequest &task,
      std::size_t index, std::size_t repetition, const std::function<bool()> &canceled)
  { return plan_remaining(task, index, repetition, canceled); }
  virtual bool contact_blocked() const {return false;}
  virtual bool recovery_matches(const std::string &, std::uint64_t, const std::string &) const {return false;}
  virtual MassageTaskResult recover_contact(const std::string &, std::uint64_t, const std::string &,
    const std::function<void(const massage_msgs::msg::PressContactState &)> &) {MassageTaskResult r;return r;}
  virtual bool cancel() = 0;
  virtual bool reset_after_segment() = 0;
};

// 将业务段转为单段请求，并串行连接各段预测终点；实际运行交给单段状态机。
class TechniqueTaskDispatcher final : public ITechniqueSegmentDispatcher
{
public:
  using Contracts = std::function<TechniqueFlowContract(
      const TechniqueTaskRequest &, std::size_t, std::size_t)>;
  void set_flow_adapter(std::shared_ptr<MotionFlow> flow,
      massage_motion::MotionTarget initial_target, Contracts current_contracts = {});
  TechniqueFlowContract flow_contract(const TechniqueTaskRequest &, std::size_t,
      std::size_t) const override;
  PreparedTechniqueTask plan_flow_remaining(const TechniqueTaskRequest &, std::size_t,
      std::size_t, const std::function<bool()> &) override;
  TechniqueTaskDispatcher(
    std::shared_ptr<MassageTaskStateMachine> state_machine,
    TechniqueTaskDispatcherConfig config);

  TechniqueSegmentDispatchResult execute(
    const TechniqueTaskRequest & task,
    const TechniqueSegment & segment,
    std::size_t repetition_index = 0U,
    TechniqueSegmentExecutionOptions options = {}) override;

  TechniqueSegmentDispatchResult preflight(
    const TechniqueTaskRequest & task, std::size_t first_segment_index,
    const std::function<bool()> & canceled) override;
  // 从指定段/重复开始预规划，以前一个规划的终点作为下一个规划的起点。
  PreparedTechniqueTask plan_remaining(
    const TechniqueTaskRequest & task, std::size_t first_segment_index,
    std::size_t first_repetition_index,
    const std::function<bool()> & canceled) override;

  bool contact_blocked() const override {return state_machine_->press_recovery_required();}
  bool recovery_matches(const std::string & id, std::uint64_t revision, const std::string & session) const override
  {return state_machine_->press_recovery_matches(id,revision,session);}
  MassageTaskResult recover_contact(const std::string & id, std::uint64_t revision, const std::string & session,
    const std::function<void(const massage_msgs::msg::PressContactState &)> & feedback) override;
  bool cancel() override;
  PreparedTechniqueTask replan_remaining(
    const TechniqueTaskRequest &, std::size_t, std::size_t, std::size_t,
    const std::shared_ptr<TaskPlanCache> &, const std::function<bool()> &) override;
  bool reset_after_segment() override;
  void observe_wrench(const std::string &source, const std::string &processing,
    const std::string &parent_source, const geometry_msgs::msg::WrenchStamped &message,
    int64_t receive_monotonic_ns, int64_t receive_unix_ns);

  // 基础配置提供运行依赖参数，段参数覆盖工作点、手法及执行意图。
  static MassageTaskRequest make_request(
    const TechniqueTaskRequest & task,
    const TechniqueSegment & segment,
    const TechniqueTaskDispatcherConfig & config,
    std::size_t repetition_index = 0U);

private:
  PreparedTechniqueTask plan_remaining_impl(
    const TechniqueTaskRequest &, std::size_t, std::size_t,
    const std::function<bool()> &, std::shared_ptr<MassageTaskStateMachine>,
    const std::shared_ptr<TaskPlanCache> &, std::size_t, bool flow_managed = false);
  std::shared_ptr<MotionFlow> motion_flow_;
  std::optional<massage_motion::MotionTarget> flow_initial_target_;
  Contracts current_contracts_;
  std::shared_ptr<MassageTaskStateMachine> state_machine_;
  TechniqueTaskDispatcherConfig config_;
  std::atomic<bool> recording_failed_{false};
  std::string previous_trial_directory_;
  std::mutex recording_mutex_;
  std::shared_ptr<PressTrialRecorder> active_recorder_;
};

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_DISPATCHER_HPP_
