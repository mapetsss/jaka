#ifndef JAKA_DRIVER__LIFECYCLE_PREPARATION_SERVER_HPP_
#define JAKA_DRIVER__LIFECYCLE_PREPARATION_SERVER_HPP_
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/control_ownership.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <optional>
namespace jaka_driver {
// Deferred Trigger preserves completed-state semantics without sleeping in a callback.
// No SDK session is created. STOP/disable invalidates the pending transition.
class LifecyclePreparationServer final {
public:
  using Trigger=std_srvs::srv::Trigger;
  LifecyclePreparationServer(const rclcpp::Node::SharedPtr &,JAKAZuRobot &,
    std::atomic_bool &,std::atomic<ControlOwner> &,std::mutex &);
  ~LifecyclePreparationServer();
  void cancel(const std::string &reason);
private:
  void begin(bool enable,rclcpp::Service<Trigger>::SharedPtr,
    std::shared_ptr<rmw_request_id_t>);
  void tick();
  void finish(bool success,const std::string &reason);
  struct Pending {
    bool enable;
    bool sent{false};
    rclcpp::Service<Trigger>::SharedPtr service;
    std::shared_ptr<rmw_request_id_t> header;
    std::chrono::steady_clock::time_point started,deadline;
  };
  JAKAZuRobot &robot_;
  std::atomic_bool &logged_;
  std::atomic<ControlOwner> &owner_;
  std::mutex &sdk_mutex_;
  std::mutex mutex_;
  std::optional<Pending> pending_;
  double timeout_;
  bool uncertain_{false};
  bool unresolved_enable_{false};
  rclcpp::Logger logger_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<Trigger>::SharedPtr power_,enable_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
#endif
