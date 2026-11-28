#ifndef CABINET_SDK_MONITOR_MOTION_LAYOUT_HPP_
#define CABINET_SDK_MONITOR_MOTION_LAYOUT_HPP_

#include "JAKAZuRobot.h"
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace motion_evidence
{
// A different vendor layout requires an explicit schema/decoder review, not a silent memcpy.
constexpr std::size_t kOffsets[] = {
    offsetof(MotionStatus, motion_line), offsetof(MotionStatus, motion_line_sdk),
    offsetof(MotionStatus, inpos), offsetof(MotionStatus, err_add_line),
    offsetof(MotionStatus, queue), offsetof(MotionStatus, active_queue),
    offsetof(MotionStatus, queue_full), offsetof(MotionStatus, paused),
    offsetof(MotionStatus, isOnLimit), offsetof(MotionStatus, isInEstop),
    offsetof(MotionStatus, isInCollision)};
constexpr const char *kNames[] = {
    "motion_line", "motion_line_sdk", "inpos", "err_add_line", "queue", "active_queue",
    "queue_full", "paused", "isOnLimit", "isInEstop", "isInCollision"};
constexpr const char *kTypes[] = {
    "int32", "int32", "BOOL:int32", "BOOL:int32", "int32", "int32", "BOOL:int32",
    "BOOL:int32", "BOOL:int32", "BOOL:int32", "BOOL:int32"};
constexpr uint64_t layout_id()
{
  // Stable 63-bit rolling identity: size/alignment, scalar sizes, endian, offsets/types.
  uint64_t value = 222;
  for (const auto part : {sizeof(MotionStatus), alignof(MotionStatus), sizeof(int), sizeof(BOOL),
                          std::size_t(1)})
    value = (value * 131 + part) & 0x7fffffffffffffffULL;
  for (std::size_t i = 0; i < 11; ++i)
  {
    value = (value * 131 + kOffsets[i]) & 0x7fffffffffffffffULL;
    value = (value * 131 + 4) & 0x7fffffffffffffffULL;
    const bool is_bool = i == 2 || i == 3 || i >= 6;
    value = (value * 131 + (is_bool ? 2 : 1)) & 0x7fffffffffffffffULL;
  }
  return value;
}
#define ASSERT_FIELD_TYPE(name) \
  static_assert(std::is_same<decltype(MotionStatus::name), int>::value, "unsupported MotionStatus field type")
ASSERT_FIELD_TYPE(motion_line);
ASSERT_FIELD_TYPE(motion_line_sdk);
ASSERT_FIELD_TYPE(inpos);
ASSERT_FIELD_TYPE(err_add_line);
ASSERT_FIELD_TYPE(queue);
ASSERT_FIELD_TYPE(active_queue);
ASSERT_FIELD_TYPE(queue_full);
ASSERT_FIELD_TYPE(paused);
ASSERT_FIELD_TYPE(isOnLimit);
ASSERT_FIELD_TYPE(isInEstop);
ASSERT_FIELD_TYPE(isInCollision);
#undef ASSERT_FIELD_TYPE
static_assert(std::is_standard_layout<MotionStatus>::value, "MotionStatus must be standard layout");
static_assert(std::is_same<BOOL, int>::value && sizeof(int) == 4, "unsupported field type ABI");
static_assert(sizeof(MotionStatus) == 44 && alignof(MotionStatus) == 4,
              "MotionStatus layout changed: refuse build until schema review");
constexpr bool supported_offsets()
{
  for (std::size_t i = 0; i < 11; ++i)
    if (kOffsets[i] != i * 4)
      return false;
  return true;
}
static_assert(supported_offsets(), "MotionStatus offsets changed: refuse incorrect decoding");
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "v2 supports little endian x86_64 only");
}  // namespace motion_evidence
#endif
