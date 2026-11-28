#ifndef JAKA_DRIVER__FORCE_SENSOR_SERVICES_HPP_
#define JAKA_DRIVER__FORCE_SENSOR_SERVICES_HPP_

#include "jaka_driver/force_sensor_modules.hpp"
#include "rclcpp/rclcpp.hpp"

namespace jaka_driver {
// Resources must outlive the service handles; the caller owns both handles and group.
rclcpp::CallbackGroup::SharedPtr register_force_sensor_services(
  rclcpp::Node & node, ForceSensorResources resources,
  std::vector<rclcpp::ServiceBase::SharedPtr> & service_handles);
} // namespace jaka_driver
#endif
