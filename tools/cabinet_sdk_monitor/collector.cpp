#include "layout.hpp"
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
static volatile sig_atomic_t stop_requested{};
static void stop(int)
{
  stop_requested = 1;
}
int main(int argc, char **argv)
{
  if (argc != 4)
    return 2;
  signal(SIGINT, stop);
  signal(SIGTERM, stop);
  const uint64_t capacity = strtoull(argv[3], nullptr, 10);
  if (!capacity || capacity > 1000000)
    return 2;
  const size_t size = 64 + capacity * 256;
  umask(0077);
  const int fd = open(argv[1], O_CREAT | O_EXCL | O_RDWR, 0600);
  if (fd < 0 || ftruncate(fd, size) || posix_fallocate(fd, 0, size))
    return 3;
  auto *h = static_cast<Header *>(mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
  if (h == MAP_FAILED)
    return 3;
  memcpy(h->magic, kRecordMagic, 8);
  h->version = kRecordVersion;
  h->capacity = capacity;
  auto *r = reinterpret_cast<Record *>(h + 1);
  FILE *out = fopen(argv[2], "wbx");
  if (!out)
    return 3;
  if (fwrite(h, 64, 1, out) != 1)
    return 4;
  auto *seen = static_cast<unsigned char *>(calloc(capacity, 1));
  if (!seen)
    return 3;
  for (;;)
  {
    // Always scan once after observing stop, including a signal during usleep/write.
    const bool final_pass = stop_requested;
    const uint64_t limit = __atomic_load_n(&h->reserved, __ATOMIC_ACQUIRE);
    for (uint64_t i = 0; i < capacity && i < limit; ++i)
    {
      if (!seen[i] && __atomic_load_n(&r[i].published, __ATOMIC_ACQUIRE) == i + 1)
      {
        if (fwrite(&r[i], 256, 1, out) != 1)
          return 4;
        seen[i] = 1;
      }
    }
    // Header is a live counter snapshot, never evidence of clean producer termination.
    Header snapshot{};
    memcpy(snapshot.magic, h->magic, 8);
    snapshot.version = kRecordVersion;
    snapshot.capacity = capacity;
    snapshot.reserved = __atomic_load_n(&h->reserved, __ATOMIC_ACQUIRE);
    snapshot.dropped = __atomic_load_n(&h->dropped, __ATOMIC_ACQUIRE);
    snapshot.calls = __atomic_load_n(&h->calls, __ATOMIC_ACQUIRE);
    snapshot.pid = __atomic_load_n(&h->pid, __ATOMIC_ACQUIRE);
    snapshot.ready = __atomic_load_n(&h->ready, __ATOMIC_ACQUIRE);
    if (fflush(out) || pwrite(fileno(out), &snapshot, 64, 0) != 64)
      return 4;
    if (final_pass)
      break;
    if (!stop_requested)
      usleep(10000);
  }
  if (fclose(out))
    return 4;
  return 0;
}
