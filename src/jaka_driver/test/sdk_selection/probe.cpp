// Build/link evidence only. This ELF must never be executed in software validation.
#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/edg_transport.hpp"
#include <cstddef>
using namespace jaka_driver;
#if JAKA_SDK_ABI == 231
static_assert(sizeof(PayLoad) == 40);
static_assert(offsetof(PayLoad, payload_id) == 32);
#else
static_assert(sizeof(PayLoad) == 32);
#endif
int exercise_abi(JAKAZuRobot& robot, const JointValue& joints, const CartesianPose& pose) {
  BOOL mode = FALSE;
  int code = sdk_compat::login_in(robot, "127.0.0.1", false);
  code += sdk_compat::servo_move_enable(robot, TRUE);
  code += sdk_compat::is_in_servomove(robot, &mode);
  code += sdk_compat::servo_j(robot, &joints, ABS, 1);
  code += sdk_compat::servo_p(robot, &pose, ABS, 1);
  code += sdk_compat::servo_move_use_none_filter(robot);
  code += sdk_compat::servo_move_use_joint_LPF(robot, 1.0);
  code += sdk_compat::servo_move_use_joint_NLF(robot, 1, 1, 1);
  code += sdk_compat::servo_speed_foresight(robot, 3, 1);
  code += sdk_compat::joint_move(robot, &joints, ABS, FALSE, 1, 90, 0, nullptr);
  PayLoad payload{};
  code += sdk_compat::set_payload_preserving_id(robot, payload);
  code += robot.get_robot_status(nullptr); // Matching enlarged PayLoad is embedded here too.
  code += robot.set_status_data_update_time_interval(100.0f);
  code += robot.set_block_wait_timeout(120.0f);
  code += sdk_compat::set_network_exception_handle(robot, 100.0f, static_cast<ProcessType>(0));
  return code;
}
int main() { return 0; }
