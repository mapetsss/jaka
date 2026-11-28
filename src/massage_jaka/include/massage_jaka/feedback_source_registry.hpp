#ifndef MASSAGE_JAKA__FEEDBACK_SOURCE_REGISTRY_HPP_
#define MASSAGE_JAKA__FEEDBACK_SOURCE_REGISTRY_HPP_
#include "massage_motion/execution_callback_executor.hpp"
#include <array>
#include <map>
#include <mutex>
namespace massage_jaka {
// Cached local graph + per-delivery GID association, not independent device authentication.
class FeedbackSourceRegistry final {
public:
  static const std::array<std::string,6> topics;
  struct Status {bool confirmed{false};bool fault{false};std::string reason;int64_t confirmed_ns{0};};
  explicit FeedbackSourceRegistry(rclcpp::Node::SharedPtr node,std::string expected="jaka_driver");
  ~FeedbackSourceRegistry();
  Status status() const;
  std::chrono::steady_clock::time_point discovery_deadline() const {
    return started_+std::chrono::seconds(5);
  }
  bool accepts(const std::string &topic,const rclcpp::MessageInfo &info) const;
private:
  void refresh();
  rclcpp::Node::SharedPtr node_;
  std::string expected_;
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> management_;
  rclcpp::TimerBase::SharedPtr timer_;
  mutable std::mutex mutex_;
  Status status_;
  std::map<std::string,std::array<uint8_t,RMW_GID_STORAGE_SIZE>> bindings_;
  std::chrono::steady_clock::time_point started_;
};
}
#endif
