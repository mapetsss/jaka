#ifndef MASSAGE_MOTION__EXECUTION_CANCELLATION_HPP_
#define MASSAGE_MOTION__EXECUTION_CANCELLATION_HPP_

#include <atomic>
#include <mutex>
#include <utility>

namespace massage_motion
{
// 每个执行会话独立持有取消标志；进行中的请求不允许清除取消。
// mutex 将取消和短时命令提交串行化，不能在提交闭包中等待反馈或执行结束。
class ExecutionCancellation
{
public:
  void cancel()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    canceled_.store(true);
  }
  bool canceled() const {return canceled_.load();}

  template<typename Submit>
  bool submit(Submit && submit)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (canceled_.load()) return false;
    std::forward<Submit>(submit)();
    return true;
  }

private:
  std::mutex mutex_;
  std::atomic_bool canceled_{false};
};
}  // namespace massage_motion
#endif
