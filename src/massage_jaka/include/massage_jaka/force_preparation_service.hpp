#ifndef MASSAGE_JAKA__FORCE_PREPARATION_SERVICE_HPP_
#define MASSAGE_JAKA__FORCE_PREPARATION_SERVICE_HPP_
#include "massage_jaka/force_control_session.hpp"
namespace massage_jaka {
// Deferred official preparation endpoint; shares the task's one preparation owner.
class ForcePreparationService final {
public:
  ForcePreparationService(rclcpp::Node::SharedPtr,std::shared_ptr<ForceControlSession>,
    std::function<massage_motion::ComplianceRequest()>);
  ~ForcePreparationService();
private:
  std::shared_ptr<ForceControlSession> session_;
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> callbacks_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr prepare_,cancel_,state_;
  std::mutex mutex_;
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation_;
  bool busy_{false},closing_{false};
  std::thread worker_;
};
}
#endif
