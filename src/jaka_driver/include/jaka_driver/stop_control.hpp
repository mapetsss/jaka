#ifndef JAKA_DRIVER__STOP_CONTROL_HPP_
#define JAKA_DRIVER__STOP_CONTROL_HPP_

#include <string>
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/control_ownership.hpp"

namespace jaka_driver
{
// Pure projection of an already completed synchronous motion read. Backend
// mode, freshness, lease, cleanup-code and consecutive-sample gates stay local.
struct StopObservation
{
  int motion_code{-10001};
  int inpos{-1};
  int queue{-1};
  int active_queue{-1};
};
namespace detail
{
inline bool stopped_motion_fields(const StopObservation & observation) noexcept
{
  return observation.inpos == 1 && observation.queue == 0 && observation.active_queue == 0;
}
} // namespace detail
inline bool is_stopped(const StopObservation & observation) noexcept
{return observation.motion_code == 0 && detail::stopped_motion_fields(observation);}
// All functions require the caller to hold the existing session_mutex. A new
// synchronous SDK read bounds local evidence age, not the cabinet's cache age.
struct StopControlResult
{
  bool confirmed{false};
  int code{-1};
  std::string detail;
};

StopControlResult read_stopped_locked(JAKAZuRobot & robot);

// Only synchronous legacy/tool/manual owners may be released here. Action,
// configuration and strict force leases have their own recovery contracts.
StopControlResult stop_control_locked(
  JAKAZuRobot & robot, std::atomic<ControlOwner> & owner,
  std::atomic<bool> & manual_commanded, bool disable_robot = false);
}  // namespace jaka_driver
#endif
