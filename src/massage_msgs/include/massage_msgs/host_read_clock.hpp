#ifndef MASSAGE_MSGS__HOST_READ_CLOCK_HPP_
#define MASSAGE_MSGS__HOST_READ_CLOCK_HPP_
#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>
#include <unistd.h>

namespace massage_msgs::host_clock
{
inline int64_t monotonic_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline int64_t unix_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}
inline const std::string & host_id()
{
  static const std::string id = [] {
    char name[256]{};
    return ::gethostname(name, sizeof(name) - 1) == 0 ? std::string(name) : std::string{};
  }();
  return id;
}
inline const std::string & boot_id()
{
  static const std::string id = [] {
    std::ifstream input("/proc/sys/kernel/random/boot_id");
    std::string value;
    std::getline(input, value);
    return value;
  }();
  return id;
}
inline std::string instance_id()
{
  return boot_id() + "/" + std::to_string(::getpid()) + "/" + std::to_string(monotonic_ns());
}
// Shared ordinary-feedback reader identity; STATE readers keep their existing identities.
inline const std::string & feedback_reader_id() {
  static const std::string id=instance_id();return id;
}
}  // namespace massage_msgs::host_clock
#endif
