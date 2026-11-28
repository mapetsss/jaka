#pragma once
#include <chrono>
#include <cmath>

namespace massage_motion::detail
{
// 用单调时钟生成期限；巨大但有限的秒数饱和到 time_point::max，避免整数转换溢出。
inline std::chrono::steady_clock::time_point steady_deadline(double seconds,
  std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now())
{
  using Clock = std::chrono::steady_clock;
  if (!std::isfinite(seconds) || seconds <= 0.0) return start;
  const double available = std::chrono::duration<double>(Clock::time_point::max() - start).count();
  if (seconds >= available) return Clock::time_point::max();
  return start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
}
}  // namespace massage_motion::detail
