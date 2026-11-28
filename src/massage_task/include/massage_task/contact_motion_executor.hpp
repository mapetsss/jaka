/**
 * @file contact_motion_executor.hpp
 * @brief 定义接触运动监测、停止确认与受保护释放接口。
 */

#ifndef MASSAGE_TASK__CONTACT_MOTION_EXECUTOR_HPP_
#define MASSAGE_TASK__CONTACT_MOTION_EXECUTOR_HPP_

#include <functional>
#include <memory>
#include <string>
#include "massage_motion/motion_types.hpp"
#include "massage_motion/execution_types.hpp"

namespace massage_task
{

enum class ContactMotionDecision {kContinue, kStop, kFault};

// 续接信息由生成它的后端管理；任务层不解释关节索引、
// 原生队列位置或控制器时序。
struct ContactMotionContinuation
{
  virtual ~ContactMotionContinuation() = default;
};

struct ContactMotionResult
{
  bool success{false};
  std::string message;
  std::shared_ptr<ContactMotionContinuation> continuation;
  bool stop_confirmed{true};
  // Provenance of this delegated call; independent boundary stop fact above is
  // retained, never used to invent whether a trajectory Goal was submitted.
  massage_motion::ExecutionEvidence execution_evidence{};
  massage_motion::ExecutionResponsibility execution_responsibility{massage_motion::ExecutionResponsibility::None};
  std::vector<std::string> limiting_reasons{};
};

class IContactMotionExecutor
{
public:
  virtual ~IContactMotionExecutor() = default;
  // 阻塞调用：确认停止后返回；若受限等待结束仍无法确认，
  // 须显式返回 stop_confirmed=false。执行期间轮询任务反馈门禁。
  // kStop 表示成功提前停止，kFault 要求中止。
  // 保留完整规划结果，包括原生运动段。
  virtual ContactMotionResult execute(
    const massage_motion::PlanResult & plan,
    const std::function<ContactMotionDecision()> & monitor,
    std::shared_ptr<ContactMotionContinuation> continuation = nullptr) = 0;
  // Local read-only backend gate; no transport, cancellation, or polling.
  virtual massage_motion::ExecutionResponsibility execution_responsibility() const = 0;
  // 发出取消信号；execute() 负责在返回前完成清理。
  virtual void cancel() = 0;
  // 严格接触会话的物理释放入口，须保留原会话保护；未实现的后端默认拒绝。
  virtual ContactMotionResult execute_release(const massage_motion::PlanResult &,
    const std::function<ContactMotionDecision()> &)
  {
    ContactMotionResult result;
    result.message = "backend does not support guarded physical release";
    result.stop_confirmed = false;
    return result;
  }
};

}  // 命名空间 massage_task
#endif
