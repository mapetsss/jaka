#ifndef JAKA_DRIVER__FORCE_SENSOR_MODULES_HPP_
#define JAKA_DRIVER__FORCE_SENSOR_MODULES_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <vector>
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/control_ownership.hpp"
#include "jaka_driver/driver_read_identity.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace jaka_driver {
// The existing serialized SDK session is borrowed, never connected or enabled here.
struct ForceSensorResources {
  JAKAZuRobot & robot;
  std::atomic<bool> & logged_in;
  std::atomic<ControlOwner> & owner;
  std::mutex & mutex;
  const std::vector<int64_t> & healthy_status_codes;
  std::shared_ptr<DriverReadIdentity> read_identity;
};
std_srvs::srv::Trigger::Response check_force_sensor(ForceSensorResources resources);
std_srvs::srv::Trigger::Response zero_force_sensor(ForceSensorResources resources);
} // namespace jaka_driver
#endif
