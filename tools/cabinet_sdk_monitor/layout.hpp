#ifndef CABINET_SDK_MONITOR_LAYOUT_HPP_
#define CABINET_SDK_MONITOR_LAYOUT_HPP_
#include <cstdint>
#include <cstddef>
constexpr char kRecordMagic[] = "JKMON002";
constexpr uint64_t kRecordVersion = 2;

struct alignas(64) Header
{
  char magic[8];
  uint64_t version;
  uint64_t capacity;
  uint64_t reserved;
  uint64_t dropped;
  uint64_t calls;
  uint64_t pid;
  uint64_t ready;
};
struct alignas(64) Record
{
  uint64_t published;
  uint64_t sequence;
  uint64_t call;
  uint64_t tid;
  uint64_t object;
  uint64_t start;
  uint64_t end;
  uint32_t api;
  uint32_t kind;
  int32_t ret;
  uint32_t valid;
  int64_t i[16];
  double d[6];
  uint64_t version;
};
static_assert(sizeof(Header) == 64, "header ABI");
static_assert(sizeof(Record) == 256, "record ABI");
static_assert(offsetof(Record, published) == 0 && offsetof(Record, i) == 72 &&
                  offsetof(Record, d) == 200 && offsetof(Record, version) == 248,
              "record offsets must match versioned decoder");
static_assert(alignof(Header) == 64 && alignof(Record) == 64 && offsetof(Header, ready) == 56,
              "shared publication/counter alignment ABI");
static_assert(__atomic_always_lock_free(8, nullptr), "requires native x86_64 atomics");
#endif
