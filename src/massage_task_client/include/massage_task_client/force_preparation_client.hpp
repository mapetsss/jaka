#ifndef MASSAGE_TASK_CLIENT__FORCE_PREPARATION_CLIENT_HPP_
#define MASSAGE_TASK_CLIENT__FORCE_PREPARATION_CLIENT_HPP_
#include "rclcpp/rclcpp.hpp"
namespace massage_task_client {
struct ForcePreparationReply {bool success{false};std::string delivery;std::string message;};
// One request, never automatically repeated after submission or an unknown result.
ForcePreparationReply prepare_force_control(const rclcpp::Node::SharedPtr &,double timeout=90.0);
}
#endif
