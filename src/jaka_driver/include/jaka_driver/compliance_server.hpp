#ifndef JAKA_DRIVER__COMPLIANCE_SERVER_HPP_
#define JAKA_DRIVER__COMPLIANCE_SERVER_HPP_
#include "jaka_driver/compliance_operation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "massage_msgs/srv/set_compliance_profile.hpp"
#include "massage_msgs/srv/get_compliance_operation.hpp"
#include "std_srvs/srv/trigger.hpp"
namespace jaka_driver {
class ComplianceServer {
public:
  ComplianceServer(rclcpp::Node::SharedPtr, ComplianceOperations &,
    rclcpp::CallbackGroup::SharedPtr configuration_group);
private:
  ComplianceOperations & operations_;
  rclcpp::CallbackGroup::SharedPtr query_group_;
  rclcpp::Service<massage_msgs::srv::SetComplianceProfile>::SharedPtr set_;
  rclcpp::Service<massage_msgs::srv::GetComplianceOperation>::SharedPtr query_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr read_;
};
}
#endif
