#include "motion_layout.hpp"
#include <cstdio>

int main()
{
  std::printf("{\"layout_id\":%llu,\"sizeof\":%zu,\"alignof\":%zu,"
              "\"byte_order\":\"little\",\"int_size\":%zu,\"BOOL_size\":%zu,\"fields\":[",
              static_cast<unsigned long long>(motion_evidence::layout_id()), sizeof(MotionStatus),
              alignof(MotionStatus), sizeof(int), sizeof(BOOL));
  for (std::size_t i = 0; i < 11; ++i)
  {
    std::printf("%s{\"name\":\"%s\",\"type\":\"%s\",\"offset\":%zu,\"size\":4}",
                i ? "," : "", motion_evidence::kNames[i], motion_evidence::kTypes[i],
                motion_evidence::kOffsets[i]);
  }
  std::printf("]}\n");
}
