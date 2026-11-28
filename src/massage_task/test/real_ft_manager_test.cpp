#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "real_contact_adapters.hpp"

#include <atomic>
#include <gtest/gtest.h>
#include <thread>

namespace
{
using Trigger = std_srvs::srv::Trigger;
using Wrench = geometry_msgs::msg::WrenchStamped;
using massage_task::real::RealFtManager;
using namespace std::chrono_literals;

// Spin the adapter's actual default callback group with a bounded loop. Only
// fixture endpoints are used; the production zero service is never created.
class FtFixture
{
public:
  FtFixture()
  {
    node = std::make_shared<rclcpp::Node>("ft_baseline_adapter_fixture");
    executor_.add_node(node);
  }
  ~FtFixture()
  {
    stop();
    executor_.remove_node(node);
  }

  // Declare after callback resources so callbacks stop before their captures
  // and the adapter are destroyed, including exceptional test unwinding.
  struct SpinScope
  {
    explicit SpinScope(FtFixture &owner) : owner_(owner)
    {
      owner_.start();
    }
    ~SpinScope()
    {
      owner_.stop();
    }
    FtFixture &owner_;
  };

  massage_task::real::RealFtConfig config() const
  {
    return {"/refactor_ft_fixture/wrench", "world", 0.5, 3U, 0.2,
            "/refactor_ft_fixture/zero",   0.05};
  }

  rclcpp::Node::SharedPtr node;

private:
  void start()
  {
    running_.store(true);
    thread_ = std::thread(
        [this]()
        {
          while (running_.load())
          {
            executor_.spin_some(20ms);
            std::this_thread::sleep_for(1ms);
          }
        });
  }
  void stop()
  {
    running_.store(false);
    if (thread_.joinable())
      thread_.join();
  }
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

TEST(RealFtManager, UnavailableServiceDoesNotProduceBaselineSuccess)
{
  FtFixture fixture;
  RealFtManager adapter(fixture.node, fixture.config());
  FtFixture::SpinScope spin(fixture);
  const auto result = adapter.zero_and_validate();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "zero_ft_sensor service unavailable");
}

TEST(RealFtManager, RejectedZeroDoesNotStartSamplingWindowOrRetry)
{
  FtFixture fixture;
  std::atomic<unsigned> requests{0U};
  auto server = fixture.node->create_service<Trigger>(
      fixture.config().zero_service,
      [&requests](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
      {
        ++requests;
        response->success = false;
      });
  RealFtManager adapter(fixture.node, fixture.config());
  FtFixture::SpinScope spin(fixture);
  const auto result = adapter.zero_and_validate();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "FT zeroing failed");
  EXPECT_EQ(requests.load(), 1U);
}

TEST(RealFtManager, MissingSamplesAfterSuccessfulZeroAreReportedSeparately)
{
  FtFixture fixture;
  auto server = fixture.node->create_service<Trigger>(
      fixture.config().zero_service,
      [](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
      { response->success = true; });
  RealFtManager adapter(fixture.node, fixture.config());
  FtFixture::SpinScope spin(fixture);
  const auto result = adapter.zero_and_validate();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "timed out waiting for world-frame FT feedback");
}

TEST(RealFtManager, LateZeroResponseRemainsUnknownAndIsNotResent)
{
  FtFixture fixture;
  std::atomic<unsigned> requests{0U};
  auto server = fixture.node->create_service<Trigger>(
      fixture.config().zero_service,
      [&requests](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
      {
        ++requests;
        std::this_thread::sleep_for(300ms);
        response->success = true;
      });
  RealFtManager adapter(fixture.node, fixture.config());
  massage_task::ForceTorqueResult result;
  {
    FtFixture::SpinScope spin(fixture);
    result = adapter.zero_and_validate();
  } // wait for the delayed fixture reply and stop callbacks before assertions
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "FT zero response unknown");
  EXPECT_EQ(requests.load(), 1U);
}

TEST(RealFtManager, SuccessfulZeroAndPostResponseWorldSamplesPass)
{
  FtFixture fixture;
  std::atomic<bool> zeroed{false};
  auto server = fixture.node->create_service<Trigger>(
      fixture.config().zero_service,
      [&zeroed](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
      {
        zeroed.store(true);
        response->success = true;
      });
  auto publisher = fixture.node->create_publisher<Wrench>(fixture.config().wrench_topic,
                                                          rclcpp::SensorDataQoS());
  auto timer = fixture.node->create_wall_timer(10ms,
                                               [&]()
                                               {
                                                 if (!zeroed.load())
                                                   return;
                                                 Wrench message;
                                                 message.header.stamp = fixture.node->now();
                                                 message.header.frame_id = "world";
                                                 message.wrench.force.z = 0.1;
                                                 message.wrench.torque.z = 0.01;
                                                 publisher->publish(message);
                                               });
  RealFtManager adapter(fixture.node, fixture.config());
  FtFixture::SpinScope spin(fixture);
  const auto result = adapter.zero_and_validate();
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.message, "real FT baseline passed");
  EXPECT_DOUBLE_EQ(result.maximum_absolute_bias, 0.1);
}
} // namespace

int main(int argc, char **argv)
{
  rclcpp::InitOptions options;
  options.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(argc, argv, options);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
