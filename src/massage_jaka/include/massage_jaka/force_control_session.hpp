#ifndef MASSAGE_JAKA__FORCE_CONTROL_SESSION_HPP_
#define MASSAGE_JAKA__FORCE_CONTROL_SESSION_HPP_
#include "massage_jaka/feedback_source_registry.hpp"
#include "massage_jaka/jaka_lifecycle_client.hpp"
#include "massage_motion/force_control_preparation.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include <condition_variable>
#include "massage_msgs/robot_state_evidence.hpp"
namespace massage_jaka {
// Runs on the owning task worker. Intake and graph/future execution are independent.
// A try-lock prevents a preparation service and a task from preparing concurrently.
class ForceControlSession final : public massage_motion::IForceControlPreparation {
public:
  using Configure=std::function<massage_motion::ComplianceOperationResult(const massage_motion::ComplianceRequest &)>;
  ForceControlSession(rclcpp::Node::SharedPtr,std::shared_ptr<FeedbackSourceRegistry>,Configure,
    massage_msgs::FeedbackTimingPolicy policy = {});
  ~ForceControlSession();
  massage_motion::ComplianceResult prepare(const massage_motion::ComplianceRequest &,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &,
    const ConfigurationObserver &observer = {}) override;
  std::string state() const;
private:
  void transition(const std::string &,const std::string &);
  bool feedback_ready(std::string &reason);
  bool fresh_robot(std::string &reason,bool require_enabled);
  const massage_msgs::FeedbackTimingPolicy configured_policy_;
  massage_msgs::FeedbackTimingPolicy policy_;
  std::string robot_identity_;
  uint64_t robot_batch_{0};
  bool robot_fault_{false};
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<FeedbackSourceRegistry> sources_;
  Configure configure_;
  std::unique_ptr<massage_motion::ExecutionCallbackExecutor> intake_;
  JakaLifecycleClient lifecycle_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  mutable std::mutex mutex_;
  std::mutex run_mutex_;
  std::condition_variable changed_;
  std::array<int64_t,6> receive_ns_{};
  std::array<int64_t,6> source_ros_ns_{};
  std::array<uint64_t,6> deliveries_{};
  massage_msgs::msg::RobotMsg robot_;
  std::string diagnostic_,diagnostic_identity_,state_{"Idle"};
  uint64_t parsed_diagnostic_{0};
  bool outcome_unknown_{false};
  std::atomic_bool closing_{false};
};
}
#endif
