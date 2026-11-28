#include "JAKAZuRobot.h"
#include <chrono>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <cstdint>
#include <sys/mman.h>
#include <unistd.h>
extern CartesianPose seen_pose;
extern MoveMode seen_mode;
extern unsigned seen_step;
static void run()
{
  // Constructor/destructor are empty fake definitions; no vendor DSO or connection.
  JAKAZuRobot instance;
  auto *robot = &instance;
  int expected = 0;
  const int fail = getenv("FAKE_FAIL") ? atoi(getenv("FAKE_FAIL")) : -1;
  RobotStatus status{};
  MotionStatus motion{};
  ProgramState program{};
  CartesianPose pose{};
  JointValue joints{};
  int integer{};
  FTFrameType frame{};
  TorqSensorData force{};
#define CALL(id, expression)                                                                        \
  do                                                                                                \
  {                                                                                                 \
    const int ret = (expression);                                                                   \
    if (ret != (fail == id ? -77 : expected) || errno != EAGAIN)                                       \
      abort();                                                                                      \
    if (ret && getenv("SHORT"))                                                                     \
      return;                                                                                       \
  } while (0)
  CALL(0, robot->get_robot_status(&status));
  if (status.errcode != -17 || status.powered_on != 1 || status.enabled != 0 || status.on_soft_limit != 2)
    abort();
  CALL(1, robot->get_motion_status(&motion));
  CALL(2, robot->get_program_state(&program));
  CALL(3, robot->get_tcp_position(&pose));
  CALL(4, robot->get_joint_position(&joints));
  CALL(5, robot->get_tool_id(&integer));
  CALL(6, robot->get_tool_data(17, &pose));
  CALL(7, robot->get_user_frame_id(&integer));
  CALL(8, robot->get_ft_ctrl_mode(&integer));
  CALL(9, robot->is_in_servomove(&integer));
  CALL(10, robot->get_ft_ctrl_frame(&frame));
  CALL(11, robot->get_torque_ref_point(&integer));
  CALL(12, robot->get_torque_sensor_data(3, &force));
  pose = {{1, 2, 3}, {4, 5, 6}};
  CALL(13, robot->servo_p(&pose, MoveMode::INCR, 7));
  if (memcmp(&pose, &seen_pose, sizeof(pose)) || seen_mode != MoveMode::INCR || seen_step != 7)
    abort();
}
int main()
{
  const int loops = getenv("LOOPS") ? atoi(getenv("LOOPS")) : 1;
  const auto start = std::chrono::steady_clock::now();
  try
  {
    if (getenv("MOTION_ONLY"))
    {
      JAKAZuRobot instance;
      const long page_size = sysconf(_SC_PAGESIZE);
      void *memory = mmap(nullptr, page_size * 2, PROT_READ | PROT_WRITE,
                          MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
      if (memory == MAP_FAILED || mprotect(static_cast<char *>(memory) + page_size,
                                          page_size, PROT_NONE))
        abort();
      // Exactly sizeof(MotionStatus) accessible bytes before a guard page.
      auto *value = reinterpret_cast<MotionStatus *>(static_cast<char *>(memory) + page_size -
                                                     sizeof(MotionStatus));
      if (getenv("GUARD_UNREADABLE"))
        value = reinterpret_cast<MotionStatus *>(static_cast<char *>(memory) + page_size);
      int32_t expected[11]{};
      if (getenv("FAKE_MOTION_NORMAL"))
      {
        expected[0] = 17;
        expected[1] = -23;
        expected[2] = 1;
        expected[4] = 5;
        expected[5] = 2;
      }
      if (getenv("FAKE_MOTION_FIELD") && getenv("FAKE_MOTION_RAW"))
        expected[atoi(getenv("FAKE_MOTION_FIELD"))] = strtol(getenv("FAKE_MOTION_RAW"), nullptr, 10);
      for (int i = 0; i < loops; ++i)
      {
        errno = E2BIG;
        const int ret = instance.get_motion_status(value);
        const int wanted = getenv("FAKE_FAIL") && atoi(getenv("FAKE_FAIL")) == 1 ? -77 : 0;
        if (ret != wanted || errno != EAGAIN ||
            (!getenv("FAKE_MOTION_NO_WRITE") && memcmp(value, expected, sizeof(expected))))
          abort();
      }
      munmap(memory, page_size * 2);
    }
    else if (getenv("THREADS"))
    {
      // Multi-thread tests omit servo to avoid the fake's shared argument oracle race.
      JAKAZuRobot shared;
      auto getter = [&shared]
      {
        JAKAZuRobot instance;
        auto *r = getenv("THREAD_SHARED") ? &shared : &instance;
        for (int i = 0; i < 100; ++i)
        {
          int n{};
          r->get_tool_id(&n);
          r->get_user_frame_id(&n);
        }
      };
      std::thread a(getter);
      std::thread b(getter);
      a.join();
      b.join();
    }
    else
    {
      for (int i = 0; i < loops; ++i)
        run();
    }
  }
  catch (const std::runtime_error &e)
  {
    if (!getenv("FAKE_THROW") || strcmp(e.what(), "fake exception") || errno != EINTR)
      return 8;
  }
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - start).count();
  printf("%lld\n", static_cast<long long>(ns));
}
