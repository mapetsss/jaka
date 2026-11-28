#include "layout.hpp"
#include "JAKAZuRobot.h"
#include "motion_layout.hpp"
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
namespace
{
void *functions[14]{};
Header *header{};
Record *records{};
thread_local bool inside __attribute__((tls_model("initial-exec"))){false};
struct Guard
{
  Guard()
  {
    inside = true;
  }
  ~Guard()
  {
    inside = false;
  }
};
[[noreturn]] void fail_closed()
{
  const char text[] = "cabinet monitor: unusable initialization; refusing startup\n";
  write(2, text, sizeof(text) - 1);
  _exit(125);
}
uint64_t now_ns()
{
  timespec value{};
  clock_gettime(CLOCK_MONOTONIC, &value);
  return uint64_t(value.tv_sec) * 1000000000ULL + value.tv_nsec;
}
void copy_pose(Record &r, const CartesianPose *value)
{
  r.d[0] = value->tran.x;
  r.d[1] = value->tran.y;
  r.d[2] = value->tran.z;
  r.d[3] = value->rpy.rx;
  r.d[4] = value->rpy.ry;
  r.d[5] = value->rpy.rz;
}
void copy_motion_bytes(Record &r, const MotionStatus *value)
{
  static_assert(sizeof(MotionStatus) <= sizeof(r.i) - 8 * sizeof(r.i[0]) - 16,
                "raw MotionStatus does not fit reserved record storage");
  // i[0..6] retain the v1 scalar projection. i[8..13] hold bytes, never int64 values.
  r.i[7] = motion_evidence::layout_id();
  std::memcpy(&r.i[8], value, sizeof(MotionStatus));
  r.i[14] = sizeof(MotionStatus);
  r.i[15] = 1;  // Raw-payload encoding version, distinct from record version.
}

void publish(Record &r)
{
  if (!header)
    return;
  const uint64_t slot = __atomic_fetch_add(&header->reserved, 1, __ATOMIC_RELAXED);
  if (slot >= header->capacity)
  {
    __atomic_fetch_add(&header->dropped, 1, __ATOMIC_RELAXED);
    return;
  }
  r.sequence = slot + 1;
  records[slot] = r;
  __atomic_store_n(&records[slot].published, slot + 1, __ATOMIC_RELEASE);
}
void enter(Record &r)
{
  r.version = kRecordVersion;
  r.call = header ? __atomic_add_fetch(&header->calls, 1, __ATOMIC_RELAXED) : 0;
  r.tid = syscall(SYS_gettid);
  r.kind = 1;
  r.start = now_ns();
  publish(r);
}
__attribute__((constructor)) void initialize()
{
  inside = true;
  const char *names[] = {
#include "symbols.inc"
  };
  for (unsigned i = 0; i < 14; ++i)
  {
    dlerror();
    functions[i] = dlsym(RTLD_NEXT, names[i]);
    if (!functions[i] || dlerror())
      fail_closed();
  }
  const char *path = getenv("JAKA_MONITOR_SHM");
  // Explicit mapping is required: no accidental silently unrecorded enablement.
  if (!path)
    fail_closed();
  const int fd = open(path, O_RDWR | O_NOFOLLOW);
  struct stat st{};
  if (fd < 0 || fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_uid != getuid() ||
      (st.st_mode & 0077) || st.st_size < 64)
    fail_closed();
  void *memory = mmap(nullptr, st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  close(fd);
  if (memory == MAP_FAILED)
    fail_closed();
  header = static_cast<Header *>(memory);
  if (memcmp(header->magic, kRecordMagic, 8) || header->version != kRecordVersion ||
      !header->capacity || header->capacity > 1000000 ||
      uint64_t(st.st_size) != 64 + header->capacity * 256 ||
      header->reserved || header->calls || header->dropped)
    fail_closed();
  uint64_t expected = 0;
  if (!__atomic_compare_exchange_n(&header->pid, &expected, getpid(), false,
                                   __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
    fail_closed();
  records = reinterpret_cast<Record *>(header + 1);
  // Prefault every page outside SDK calls. This is not an mlock/hard-RT guarantee.
  volatile unsigned char *pages = static_cast<unsigned char *>(memory);
  for (off_t offset = 0; offset < st.st_size; offset += 4096)
    pages[offset] = pages[offset];
  __atomic_store_n(&header->ready, 1, __ATOMIC_RELEASE);
  inside = false;
}
}
#include "wrappers.inc"
