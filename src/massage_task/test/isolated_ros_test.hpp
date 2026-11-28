#ifndef MASSAGE_TASK__ISOLATED_ROS_TEST_HPP_
#define MASSAGE_TASK__ISOLATED_ROS_TEST_HPP_

#include <charconv>
#include <cstdlib>
#include <stdexcept>
#include <string_view>

namespace massage_task::test
{
// 必须在 ROS 初始化前调用；测试域由外部隔离运行器选择，本入口不使用固定域。
inline unsigned isolated_domain()
{
  const char * expected = std::getenv("JAKA_TEST_DOMAIN_ID");
  const char * actual = std::getenv("ROS_DOMAIN_ID");
  const char * localhost = std::getenv("ROS_LOCALHOST_ONLY");
  if (!expected || !actual || !localhost || std::string_view(localhost) != "1")
    throw std::runtime_error("测试要求显式隔离通信域和 ROS_LOCALHOST_ONLY=1");
  unsigned domain = 0;
  const std::string_view text(expected);
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), domain);
  if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() ||
    domain < 1U || domain > 101U || domain == 66U || text != actual)
    throw std::runtime_error("测试通信域缺失、非法或与 ROS_DOMAIN_ID 不一致");
  return domain;
}
}  // 命名空间 massage_task::test
#endif
