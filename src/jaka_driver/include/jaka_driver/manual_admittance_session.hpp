#ifndef JAKA_DRIVER__MANUAL_ADMITTANCE_SESSION_HPP_
#define JAKA_DRIVER__MANUAL_ADMITTANCE_SESSION_HPP_
#include <mutex>
#include <string>
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/control_ownership.hpp"

namespace jaka_driver
{
struct ManualAdmittanceResult
{
  bool success;
  std::string message;
};

// Serializes SDK commands while keeping their acknowledged state distinct from
// the ownership lease and from cabinet constant-force state.
ManualAdmittanceResult set_manual_admittance(
  JAKAZuRobot & robot, std::mutex & session_mutex,
  const std::atomic<bool> & logged_in, std::atomic<ControlOwner> & owner,
  std::atomic<bool> & commanded, bool enable);
}  // namespace jaka_driver
#endif
