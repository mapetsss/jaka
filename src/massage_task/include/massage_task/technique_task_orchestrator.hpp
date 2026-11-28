/**
 * @file technique_task_orchestrator.hpp
 * @brief 管理组合任务工作线程、段顺序、版本更新、进度反馈和取消恢复。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TASK_ORCHESTRATOR_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_ORCHESTRATOR_HPP_

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_task/technique_task_validator.hpp"

namespace massage_task
{

struct TechniqueTaskStartResult
{
  bool accepted{false};
  TechniqueTaskValidationResult validation;
  std::string message;
};

// 同一锁下取得活动标志与反馈，避免查询拼接两个不同时刻的状态。
struct TechniqueTaskSnapshot
{
  bool active{false};
  TechniqueTaskFeedback feedback;
};

// 组合任务编排层：在一个工作线程中串行执行各段并维护任务版本和进度。
// 反馈/结果回调由工作线程调用；回调应及时返回，避免阻塞后续流程。
class TechniqueTaskOrchestrator
{
public:
  using FeedbackCallback = std::function<void(const TechniqueTaskFeedback &)>;
  using ResultCallback = std::function<void(const TechniqueTaskResult &)>;

  explicit TechniqueTaskOrchestrator(
    std::shared_ptr<ITechniqueSegmentDispatcher> dispatcher,
    bool enable_whole_task_preplanning = false,
    rclcpp::Clock::SharedPtr clock = {},
    std::shared_ptr<MotionFlow> motion_flow = {});
  ~TechniqueTaskOrchestrator();

  // 同步校验并接收请求，随后异步运行；accepted 只表示接收，不表示执行成功。
  // initially_canceled 由接口传入接收期间已锁存的取消，必须在创建线程前生效。
  TechniqueTaskStartResult start(
    const TechniqueTaskRequest & request,
    FeedbackCallback feedback_callback = {},
    ResultCallback result_callback = {},
    bool initially_canceled = false);

  bool contact_blocked() const {return dispatcher_->contact_blocked();}
  bool recovery_matches(const std::string & id,std::uint64_t revision,const std::string & session) const
  {return dispatcher_->recovery_matches(id,revision,session);}
  // 创建恢复工作线程；身份必须匹配锁存的接触会话，恢复仅执行释放流程。
  bool recover_contact(const std::string & id,std::uint64_t revision,const std::string & session,
    FeedbackCallback feedback_callback, ResultCallback result_callback,
    bool initially_canceled = false);
  // 请求停止并禁止后续段下发，实际停止/恢复结果由反馈及终态给出。
  bool cancel();
  // 仅替换尚未执行的后续段；当前段、预规划期间及接触按压任务拒绝更新。
  bool update(const TechniqueTaskUpdateRequest & request, std::string * message,
    std::uint64_t * applied_revision = nullptr);
  TechniqueTaskSnapshot snapshot() const;
  TechniqueTaskFeedback feedback() const;
  bool active() const;

  // 等待并回收 start() 创建的工作线程，不产生控制副作用。
  void wait();

private:
  TechniqueTaskResult run_flow_task(
    const TechniqueTaskRequest &request, const FeedbackCallback &callback);
  TechniqueTaskResult run_task(
    TechniqueTaskRequest request,
    FeedbackCallback feedback_callback);
  // 两种工作流程共用异常与终态收口；异常停止请求不冒充停止确认。
  void run_worker(const std::function<TechniqueTaskResult()> & operation,
    const ResultCallback & callback);
  void publish_feedback(
    TechniqueTaskFeedback value,
    const FeedbackCallback & callback);

  std::shared_ptr<ITechniqueSegmentDispatcher> dispatcher_;
  std::shared_ptr<MotionFlow> motion_flow_;
  bool enable_whole_task_preplanning_{false};
  rclcpp::Clock::SharedPtr clock_;
  // start_mutex_ 串行化任务启动；mutex_ 保护活动请求、线程句柄和进度快照。
  std::mutex start_mutex_;
  mutable std::mutex mutex_;
  std::thread worker_;
  std::atomic_bool cancel_requested_{false};
  bool active_{false};
  bool recovery_active_{false};
  // 未捕获的执行/回调异常缺少恢复证据，须由匹配会话的成功恢复或节点重启解除。
  bool worker_faulted_{false};
  bool preflight_active_{false};
  bool transition_locked_{false};
  TechniqueTaskRequest active_request_;
  std::size_t current_segment_index_{0U};
  TechniqueTaskFeedback feedback_;
};

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_ORCHESTRATOR_HPP_
