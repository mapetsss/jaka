#ifndef JAKA_DRIVER__CONTROLLER_DIAGNOSTIC_HPP_
#define JAKA_DRIVER__CONTROLLER_DIAGNOSTIC_HPP_
#include <cstdint>
#include <string>
namespace jaka_driver {
// Host read metadata. Neither sequence nor time is a hardware sample counter/clock.
struct ControllerDiagnostic {
  uint64_t sequence{0}, session_epoch{0};
  int64_t read_monotonic_ns{0}, read_unix_ns{0};
  int sdk_read_error{0};
  bool valid{false};
  bool controller_status_valid{false};
  int controller_code{0};
  std::string controller_text;
  int motion_state{-1}, power_state{-1}, servo_state{-1}, collision_state{-1};
};
}
#endif
