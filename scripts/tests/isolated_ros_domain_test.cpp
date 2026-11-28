#include "isolated_ros_domain.hpp"
#include <gtest/gtest.h>
#include <optional>
#include <string>

namespace
{
class DomainEnvironment
{
public:
  DomainEnvironment()
  {
    for (std::size_t i = 0; i < 3; ++i)
      if (const char *value = std::getenv(names[i]))
        saved[i] = value;
  }
  ~DomainEnvironment()
  {
    for (std::size_t i = 0; i < 3; ++i)
      if (saved[i])
        setenv(names[i], saved[i]->c_str(), 1);
      else
        unsetenv(names[i]);
  }
  const char *names[3] = {"JAKA_TEST_DOMAIN_ID", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY"};
  std::optional<std::string> saved[3];
};

TEST(IsolatedRosDomain, RequiresConsistentRunnerMetadata)
{
  DomainEnvironment environment;
  setenv("JAKA_TEST_DOMAIN_ID", "80", 1);
  setenv("ROS_DOMAIN_ID", "80", 1);
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  EXPECT_EQ(jaka::test::isolated_domain(), 80U);
  setenv("ROS_DOMAIN_ID", "81", 1);
  EXPECT_THROW(jaka::test::isolated_domain(), std::runtime_error);
  setenv("ROS_DOMAIN_ID", "80", 1);
  unsetenv("JAKA_TEST_DOMAIN_ID");
  EXPECT_THROW(jaka::test::isolated_domain(), std::runtime_error);
}

TEST(IsolatedRosDomain, RejectsHardwareDefaultInvalidAndNonlocalDomains)
{
  DomainEnvironment environment;
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  for (const char *domain : {"0", "66", "102", "-1", "80invalid"})
  {
    setenv("JAKA_TEST_DOMAIN_ID", domain, 1);
    setenv("ROS_DOMAIN_ID", domain, 1);
    EXPECT_THROW(jaka::test::isolated_domain(), std::runtime_error);
  }
  setenv("JAKA_TEST_DOMAIN_ID", "80", 1);
  setenv("ROS_DOMAIN_ID", "80", 1);
  setenv("ROS_LOCALHOST_ONLY", "0", 1);
  EXPECT_THROW(jaka::test::isolated_domain(), std::runtime_error);
}
} // namespace
