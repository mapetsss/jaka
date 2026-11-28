#include "jaka_driver/force_sensor_services.hpp"

namespace jaka_driver {
rclcpp::CallbackGroup::SharedPtr register_force_sensor_services(
  rclcpp::Node & node, ForceSensorResources resources,
  std::vector<rclcpp::ServiceBase::SharedPtr> & service_handles)
{
  // Admit concurrent callbacks immediately; the one SDK mutex still serializes
  // actual SDK access, and its try_lock returns BUSY instead of queueing work.
  const auto group = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  service_handles.push_back(node.create_service<std_srvs::srv::Trigger>(
    "/jaka_driver/zero_ft_sensor",
    [resources](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      *response = zero_force_sensor(resources);
    }, rmw_qos_profile_services_default, group));
  service_handles.push_back(node.create_service<std_srvs::srv::Trigger>(
    "/jaka_driver/get_ft_sensor_status",
    [resources](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      *response = check_force_sensor(resources);
    }, rmw_qos_profile_services_default, group));
  return group;
}
} // namespace jaka_driver
