#ifndef JAKA_TESTS__ISOLATED_ROS_DOMAIN_HPP_
#define JAKA_TESTS__ISOLATED_ROS_DOMAIN_HPP_

#include <charconv>
#include <cstdlib>
#include <stdexcept>
#include <string_view>

namespace jaka::test
{
// The Python runner checks process environments and DDS sockets first. Tests
// independently reject missing/mismatched metadata before initializing ROS.
inline unsigned isolated_domain()
{
  const char *expected = std::getenv("JAKA_TEST_DOMAIN_ID");
  const char *actual = std::getenv("ROS_DOMAIN_ID");
  const char *localhost = std::getenv("ROS_LOCALHOST_ONLY");
  if (!expected || !actual || !localhost || std::string_view(localhost) != "1")
    throw std::runtime_error("test requires an explicitly isolated ROS domain and localhost-only");
  unsigned domain = 0;
  const std::string_view text(expected);
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), domain);
  if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() || domain < 1 ||
      domain > 101 || domain == 66 || text != actual)
    throw std::runtime_error("test ROS domain is invalid or differs from the isolation runner");
  return domain;
}
} // namespace jaka::test
#endif
