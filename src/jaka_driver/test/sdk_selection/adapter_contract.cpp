// Defines every called vendor symbol locally. Never links or loads libjakaAPI.
#include "jaka_driver/sdk_compat.hpp"
#include <cassert>
#if JAKA_SDK_ABI == 231
class JAKARobotInterface {};
#endif
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
namespace {int calls = 0; int read_result = 0; int writes = 0;}
#if JAKA_SDK_ABI == 231
errno_t JAKAZuRobot::login_in(const char*, BOOL grpc, const char* username, const char* password) {
  assert(grpc == FALSE && !username && !password); ++calls; return -200;
}
errno_t JAKAZuRobot::servo_move_enable(BOOL en, BOOL block, int id) {
  assert(en == TRUE && block == TRUE && id == 0); ++calls; return -201;
}
errno_t JAKAZuRobot::is_in_servomove(BOOL* en, int id) {assert(en && id == 0); ++calls; return -202;}
errno_t JAKAZuRobot::servo_j(const JointValue* p, MoveMode mode, unsigned step, int* queue, DOInfo* io, int id) {
  assert(p && mode == ABS && step == 3 && !queue && !io && id == 0); ++calls; return -203;
}
errno_t JAKAZuRobot::servo_p(const CartesianPose* p, MoveMode mode, unsigned step, int* queue, DOInfo* io, int id) {
  assert(p && mode == INCR && step == 2 && !queue && !io && id == 0); ++calls; return -204;
}
errno_t JAKAZuRobot::servo_move_use_none_filter(int id) {assert(id == 0); ++calls; return -205;}
errno_t JAKAZuRobot::servo_move_use_joint_LPF(double hz, int id) {assert(hz == 4 && id == 0); ++calls; return -206;}
errno_t JAKAZuRobot::servo_move_use_joint_NLF(double v, double a, double j, int id) {assert(v == 5 && a == 6 && j == 7 && id == 0); ++calls; return -207;}
errno_t JAKAZuRobot::servo_speed_foresight(int b, double kp, int quat, int id) {assert(b == 8 && kp == 9 && quat == 0 && id == 0); ++calls; return -208;}
#else
errno_t JAKAZuRobot::login_in(const char*, bool grpc) {assert(!grpc); ++calls; return -200;}
errno_t JAKAZuRobot::servo_move_enable(BOOL en) {assert(en == TRUE); ++calls; return -201;}
errno_t JAKAZuRobot::is_in_servomove(BOOL* en) {assert(en); ++calls; return -202;}
errno_t JAKAZuRobot::servo_j(const JointValue* p, MoveMode mode, unsigned step) {assert(p && mode == ABS && step == 3); ++calls; return -203;}
errno_t JAKAZuRobot::servo_p(const CartesianPose* p, MoveMode mode, unsigned step) {assert(p && mode == INCR && step == 2); ++calls; return -204;}
errno_t JAKAZuRobot::servo_move_use_none_filter() {++calls; return -205;}
errno_t JAKAZuRobot::servo_move_use_joint_LPF(double hz) {assert(hz == 4); ++calls; return -206;}
errno_t JAKAZuRobot::servo_move_use_joint_NLF(double v, double a, double j) {assert(v == 5 && a == 6 && j == 7); ++calls; return -207;}
errno_t JAKAZuRobot::servo_speed_foresight(int b, double kp) {assert(b == 8 && kp == 9); ++calls; return -208;}
#endif
errno_t JAKAZuRobot::get_payload(PayLoad* p) {
#if JAKA_SDK_ABI == 231
  p->payload_id = 17;
#else
  (void)p;
#endif
  return read_result;
}
errno_t JAKAZuRobot::set_payload(const PayLoad* p) {
  assert(p->mass == 1.5 && p->centroid.x == 2.5);
#if JAKA_SDK_ABI == 231
  assert(p->payload_id == 17);
#endif
  ++writes;
  return -209;
}
int main() {
  using namespace jaka_driver::sdk_compat;
  JAKAZuRobot robot;
  JointValue joints{};
  CartesianPose pose{};
  BOOL mode{};
  assert(login_in(robot, "unused", false) == -200);
  assert(servo_move_enable(robot, TRUE) == -201);
  assert(is_in_servomove(robot, &mode) == -202);
  assert(servo_j(robot, &joints, ABS, 3) == -203);
  assert(servo_p(robot, &pose, INCR, 2) == -204);
  assert(servo_move_use_none_filter(robot) == -205);
  assert(servo_move_use_joint_LPF(robot, 4) == -206);
  assert(servo_move_use_joint_NLF(robot, 5, 6, 7) == -207);
  assert(servo_speed_foresight(robot, 8, 9) == -208);
  assert(calls == 9);
  PayLoad payload{};
  payload.mass = 1.5;
  payload.centroid.x = 2.5;
  assert(set_payload_preserving_id(robot, payload) == -209);
  assert(writes == 1);
#if JAKA_SDK_ABI == 231
  read_result = -301;
  assert(set_payload_preserving_id(robot, payload) == -301);
  assert(writes == 1); // Failed identity read must never write a guessed ID.
#endif
}
