#include "JAKAZuRobot.h"
#include <cstdlib>
#include <cerrno>
#include <stdexcept>
#include <unistd.h>
#include <cstring>
#include <cstdint>
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
CartesianPose seen_pose{};
MoveMode seen_mode{};
unsigned seen_step{};
static int behavior(int api)
{
  const char *input_errno = getenv("FAKE_INPUT_ERRNO");
  if (input_errno && errno != atoi(input_errno))
    abort();
  const char *delay = getenv("FAKE_DELAY");
  if (delay)
    usleep(atoi(delay));
  if (getenv("FAKE_COMBO"))
    usleep(api == 13 ? 3000 : 462);
  const char *fail = getenv("FAKE_FAIL");
  if (fail && atoi(fail) == api)
    return -77;
  const char *exception = getenv("FAKE_THROW");
  if (exception && atoi(exception) == api)
  {
    std::runtime_error error("fake exception");
    errno = EINTR;
    throw error;
  }
  const char *hang = getenv("FAKE_HANG");
  if (hang && atoi(hang) == api)
    for (;;)
      pause();
  return 0;
}
static void fill_motion(MotionStatus *value)
{
  const char *normal = getenv("FAKE_MOTION_NORMAL");
  if (normal)
  {
    value->motion_line = 17;
    value->motion_line_sdk = -23;
    value->inpos = 1;
    value->err_add_line = 0;
    value->queue = 5;
    value->active_queue = 2;
    value->queue_full = 0;
  }
  const char *field = getenv("FAKE_MOTION_FIELD");
  const char *raw = getenv("FAKE_MOTION_RAW");
  if (field && raw)
  {
    const int index = atoi(field);
    const int32_t number = static_cast<int32_t>(strtol(raw, nullptr, 10));
    if (index >= 0 && index < 11)
      std::memcpy(reinterpret_cast<unsigned char *>(value) + index * 4, &number, 4);
  }
}
#include "fake.inc"
