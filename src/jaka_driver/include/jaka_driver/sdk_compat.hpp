#ifndef JAKA_DRIVER_SDK_COMPAT_HPP_
#define JAKA_DRIVER_SDK_COMPAT_HPP_
#include "jaka_driver/JAKAZuRobot.h"
#include <cstddef>
#ifndef JAKA_SDK_ABI
#error "Select a matched JakaSDK::API target or explicitly declare JAKA_SDK_ABI=222 for vendored test doubles"
#endif
#if JAKA_SDK_ABI != 231 && JAKA_SDK_ABI != 222
#error "Unsupported JAKA SDK ABI"
#endif
namespace jaka_driver::sdk_compat {
// Keep vendor class and symbol names intact. New argument choices are explicit here.
// robot_id=0 preserves the single-robot session. Queue/DO outputs are unused.
inline errno_t login_in(JAKAZuRobot& robot, const char* ip, bool grpc = false) {
#if JAKA_SDK_ABI == 231
  return robot.login_in(ip, grpc ? TRUE : FALSE, nullptr, nullptr);
#else
  return robot.login_in(ip, grpc);
#endif
}
inline errno_t servo_move_enable(JAKAZuRobot& robot, BOOL enable) {
#if JAKA_SDK_ABI == 231
  return robot.servo_move_enable(enable, TRUE, 0);
#else
  return robot.servo_move_enable(enable);
#endif
}
inline errno_t is_in_servomove(JAKAZuRobot& robot, BOOL* enabled) {
#if JAKA_SDK_ABI == 231
  return robot.is_in_servomove(enabled, 0);
#else
  return robot.is_in_servomove(enabled);
#endif
}
inline errno_t servo_j(JAKAZuRobot& robot, const JointValue* value, MoveMode mode, unsigned step) {
#if JAKA_SDK_ABI == 231
  return robot.servo_j(value, mode, step, nullptr, nullptr, 0);
#else
  return robot.servo_j(value, mode, step);
#endif
}
inline errno_t servo_p(JAKAZuRobot& robot, const CartesianPose* value, MoveMode mode, unsigned step) {
#if JAKA_SDK_ABI == 231
  return robot.servo_p(value, mode, step, nullptr, nullptr, 0);
#else
  return robot.servo_p(value, mode, step);
#endif
}
inline errno_t servo_move_use_none_filter(JAKAZuRobot& robot) {
#if JAKA_SDK_ABI == 231
  return robot.servo_move_use_none_filter(0);
#else
  return robot.servo_move_use_none_filter();
#endif
}
inline errno_t servo_move_use_joint_LPF(JAKAZuRobot& robot, double cutoff) {
#if JAKA_SDK_ABI == 231
  return robot.servo_move_use_joint_LPF(cutoff, 0);
#else
  return robot.servo_move_use_joint_LPF(cutoff);
#endif
}
inline errno_t servo_move_use_joint_NLF(JAKAZuRobot& robot, double velocity, double acceleration, double jerk) {
#if JAKA_SDK_ABI == 231
  return robot.servo_move_use_joint_NLF(velocity, acceleration, jerk, 0);
#else
  return robot.servo_move_use_joint_NLF(velocity, acceleration, jerk);
#endif
}
inline errno_t servo_speed_foresight(JAKAZuRobot& robot, int buffer, double kp) {
#if JAKA_SDK_ABI == 231
  return robot.servo_speed_foresight(buffer, kp, 0, 0);
#else
  return robot.servo_speed_foresight(buffer, kp);
#endif
}
// Require all motion parameters; caller must choose acceleration (old default 90 vs new 3.5).
inline errno_t joint_move(JAKAZuRobot& robot, const JointValue* target, MoveMode mode,
    BOOL blocking, double speed, double acceleration, double tolerance, const OptionalCond* condition) {
  return robot.joint_move(target, mode, blocking, speed, acceleration, tolerance, condition);
}
inline errno_t set_network_exception_handle(JAKAZuRobot& robot, float milliseconds, ProcessType process) {
#if JAKA_SDK_ABI == 231
  return robot.set_network_exception_handle(milliseconds, process, nullptr, 0);
#else
  return robot.set_network_exception_handle(milliseconds, process);
#endif
}
inline errno_t set_payload_preserving_id(JAKAZuRobot& robot, const PayLoad& requested) {
  PayLoad payload = requested;
#if JAKA_SDK_ABI == 231
  static_assert(sizeof(PayLoad) == 40 && offsetof(PayLoad, payload_id) == 32,
      "V2.3.1 beta3 payload must use matching vendor types");
  // Service has no payload_id field. Preserve the controller's active ID, never guess it.
  PayLoad current{};
  const auto read = robot.get_payload(&current);
  if (read != 0) return read;
  payload.payload_id = current.payload_id;
#else
  static_assert(sizeof(PayLoad) == 32, "Vendored payload must use matching vendor types");
#endif
  return robot.set_payload(&payload);
}
} // namespace jaka_driver::sdk_compat
#endif
