#ifndef JAKA_DRIVER__DRIVER_READ_IDENTITY_HPP_
#define JAKA_DRIVER__DRIVER_READ_IDENTITY_HPP_
#include "massage_msgs/host_read_clock.hpp"
#include <atomic>
#include <cstdint>
#include <string>
namespace jaka_driver
{
// All canonical readers of one serialized SDK session share this sequence.
// One identity with separate per-service counters would permit batch replay.
struct DriverReadIdentity
{
  const std::string instance_id{massage_msgs::host_clock::instance_id()};
  std::atomic<std::uint64_t> next_batch{0};
  // Zeroing changes the meaning of every force measurement, even when an SDK
  // reply is lost. Preserve the sequence but never reuse the old baseline ID.
  std::atomic<std::uint64_t> sensor_calibration_epoch{0};
  std::string measurement_instance_id() const {
    const auto epoch=sensor_calibration_epoch.load();
    return epoch ? instance_id+"/sensor-zero/"+std::to_string(epoch) : instance_id;
  }
  void invalidate_sensor_calibration() {++sensor_calibration_epoch;}
};
} // namespace jaka_driver
#endif
