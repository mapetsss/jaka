#include "jaka_driver/manual_admittance_session.hpp"
#include "jaka_driver/stop_control.hpp"

namespace jaka_driver
{
ManualAdmittanceResult set_manual_admittance(
  JAKAZuRobot & robot, std::mutex & session_mutex,
  const std::atomic<bool> & logged_in, std::atomic<ControlOwner> & owner,
  std::atomic<bool> & commanded, bool enable)
{
  std::lock_guard<std::mutex> lock(session_mutex);
  if (!logged_in.load()) return {false, "SDK is not logged in"};
  bool acquired = false;
  if (owner.load() != ControlOwner::kCompliance) {
    acquired = try_acquire_control(owner, ControlOwner::kCompliance);
    if (!acquired) {
      return {false, std::string("Control is owned by ") + control_owner_name(owner.load())};
    }
  }

  int ret = 0;
  if (enable && !acquired) {
    return {false, "Manual admittance lease already held; stop/reconcile before another enable"};
  }
  if (enable) {
    int sensor_mode = 0;
    ret = robot.get_torque_sensor_mode(&sensor_mode);
    if (ret == 0 && sensor_mode == 0) {
      if (acquired) release_control(owner, ControlOwner::kCompliance);
      return {false, "Torque sensor is not enabled"};
    }
    const bool attempted = ret == 0;
    if (attempted) {
      ret = robot.enable_admittance_ctrl(1);
      if (ret == 0) commanded.store(true);
    }
    if (ret != 0 && acquired && !attempted) release_control(owner, ControlOwner::kCompliance);
  } else {
    const auto stopped = stop_control_locked(robot, owner, commanded);
    return {stopped.confirmed, stopped.detail};
  }
  return {ret == 0, ret == 0 ?
    (enable ? "Manual admittance enabled" : "Manual admittance disabled") :
    "JAKA manual-admittance operation failed: " + std::to_string(ret)};
}
}  // namespace jaka_driver
