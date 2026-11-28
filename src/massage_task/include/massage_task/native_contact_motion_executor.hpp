/**
 * @file native_contact_motion_executor.hpp
 * @brief 通过注入的执行后端运行原生 LIN/CIRC，同时监测接触反馈并确认停止。
 */

#ifndef MASSAGE_TASK__NATIVE_CONTACT_MOTION_EXECUTOR_HPP_
#define MASSAGE_TASK__NATIVE_CONTACT_MOTION_EXECUTOR_HPP_
#include <atomic>
#include <mutex>
#include "massage_motion/compliance_controller.hpp"
#include "massage_task/contact_motion_executor.hpp"
#include "massage_motion/motion_planner.hpp"
#include "massage_motion/trajectory_executor.hpp"

namespace massage_task
{
// 通过传入的后端执行完整原生运动段，并使用任务反馈门禁和协作式取消。
// 本核心不依赖 JAKA 或 SDK。
class NativeContactMotionExecutor final : public IContactMotionExecutor
{
public:
  NativeContactMotionExecutor(std::shared_ptr<massage_motion::ITrajectoryExecutor> executor,
    std::shared_ptr<massage_motion::IMotionPlanner> planner,
    std::shared_ptr<massage_motion::IComplianceController> compliance);
  ContactMotionResult execute(const massage_motion::PlanResult & plan,
    const std::function<ContactMotionDecision()> & monitor,
    std::shared_ptr<ContactMotionContinuation> continuation = nullptr) override;
  void cancel() override;
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return executor_->execution_responsibility();}
  // 将释放标志传递给底层执行器，以使用原接触租约下的受保护释放权限。
  ContactMotionResult execute_release(const massage_motion::PlanResult & plan,
    const std::function<ContactMotionDecision()> & monitor) override;
private:
  ContactMotionResult execute_impl(const massage_motion::PlanResult & plan,
    const std::function<ContactMotionDecision()> & monitor,
    std::shared_ptr<ContactMotionContinuation> continuation, bool release);
  std::shared_ptr<massage_motion::ITrajectoryExecutor> executor_;
  std::shared_ptr<massage_motion::IMotionPlanner> planner_;
  std::shared_ptr<massage_motion::IComplianceController> compliance_;
  std::atomic<bool> canceled_{false};
  std::mutex execution_mutex_;
  std::mutex cancellation_mutex_;
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
};
}
#endif
