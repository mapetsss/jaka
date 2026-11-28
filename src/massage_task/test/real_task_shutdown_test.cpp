#include <gtest/gtest.h>
#include <future>
#include <thread>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_task/real_task_shutdown.hpp"
#include "massage_task/real_task_process_lock.hpp"

using namespace std::chrono_literals;
namespace
{
class Planner : public massage_motion::IMotionPlanner
{
  massage_motion::PlanResult plan(const massage_motion::MotionRequest &) override
  {
    massage_motion::PlanResult result;
    return result;
  }
};
class Executor : public massage_motion::ITrajectoryExecutor
{
  massage_motion::ExecutionResult execute(const massage_motion::ExecutionRequest &) override
  {
    return {};
  }
  massage_motion::CancelRequestResult request_cancel() override
  {
    return {};
  }
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {
    return massage_motion::ExecutionResponsibility::None;
  }
  massage_motion::ExecutionStatus status() const override
  {
    return massage_motion::ExecutionStatus::kIdle;
  }
};
class RealTaskShutdownTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::InitOptions options;
    options.set_domain_id(jaka::test::isolated_domain());
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("shutdown_task_mock");
    driver = std::make_shared<rclcpp::Node>("jaka_driver_mock");
    move_group = std::make_shared<rclcpp::Node>("move_group_mock");
    massage_task::MotionFlowConfig config;
    config.joint_names = {"joint_1"};
    flow = std::make_shared<massage_task::MotionFlow>(config, std::make_shared<Planner>(),
        std::make_shared<Executor>(), []
        {
          massage_task::FlowObservation observation;
          return observation;
        });
    shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
        [this] { return finished; }, [this](int64_t after)
        {
          boundaries.push_back(after);
          massage_task::FlowResult result;
          result.success = stopped;
          return result;
        });
    client = driver->create_client<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow");
    ros.add_node(node);
    ros.add_node(driver);
    ros.add_node(move_group);
    ASSERT_TRUE(client->wait_for_service(2s));
  }
  void TearDown() override
  {
    // Keep callback groups alive until the node has left the executor.
    ros.remove_node(node);
    ros.remove_node(driver);
    ros.remove_node(move_group);
    shutdown.reset();
  }
  void cancel()
  {
    auto response = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_EQ(ros.spin_until_future_complete(response, 2s), rclcpp::FutureReturnCode::SUCCESS);
    const auto value = response.get();
    ASSERT_TRUE(value->success);
    EXPECT_NE(value->message.find("awaiting stop_move"), std::string::npos);
  }
  rclcpp::Node::SharedPtr node, driver, move_group;
  rclcpp::executors::SingleThreadedExecutor ros;
  std::shared_ptr<massage_task::MotionFlow> flow;
  std::unique_ptr<massage_task::real::RealTaskShutdown> shutdown;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client;
  bool finished{true}, stopped{false};
  std::vector<int64_t> boundaries;
};

TEST_F(RealTaskShutdownTest, IdleCancelRespondsClosesAdmissionAndWaitsForStop)
{
  EXPECT_FALSE(shutdown->poll().success);
  auto session = flow->acquire();
  ASSERT_TRUE(session);
  cancel();
  EXPECT_TRUE(session->cancellation->canceled());
  session.reset();
  EXPECT_TRUE(flow->closing());
  EXPECT_FALSE(flow->acquire());
  EXPECT_FALSE(shutdown->poll().success);
  stopped = true;
  EXPECT_TRUE(shutdown->poll().success);
  EXPECT_TRUE(rclcpp::ok());
  EXPECT_EQ(driver->get_name(), std::string("jaka_driver_mock"));
  EXPECT_EQ(move_group->get_name(), std::string("move_group_mock"));
}
TEST_F(RealTaskShutdownTest, ManagedReadinessReadsCurrentFeedbackWithoutClaimingGoal)
{
  shutdown.reset();
  const std::string identity(32, '4');
  bool feedback_ready = false;
  std::size_t reads = 0U;
  shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
      [this] { return finished; }, [](int64_t) { return massage_task::FlowResult{}; },
      identity, "/massage_task/push", massage_task::real::RealTaskShutdown::ConfirmStop{}, [&]
      {
        ++reads;
        massage_task::FlowResult result;
        result.success = feedback_ready;
        result.message = "ROBOT_FEEDBACK_MISSING";
        return result;
      });
  auto ready = driver->create_client<std_srvs::srv::Trigger>(
      "/massage_task/session_" + identity + "/ready");
  ASSERT_TRUE(ready->wait_for_service(2s));
  const auto query = [&]
  {
    auto response = ready->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto status = ros.spin_until_future_complete(response, 2s);
    EXPECT_EQ(status, rclcpp::FutureReturnCode::SUCCESS);
    if (status != rclcpp::FutureReturnCode::SUCCESS)
      return std::make_shared<std_srvs::srv::Trigger::Response>();
    return response.get();
  };
  auto response = query();
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->message.find("ROBOT_FEEDBACK_MISSING"), std::string::npos);
  feedback_ready = true;
  response = query();
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->message, identity);
  feedback_ready = false;
  EXPECT_FALSE(query()->success);
  EXPECT_EQ(reads, 3U);
  rclcpp_action::GoalUUID id;
  id.fill(0x44);
  EXPECT_TRUE(shutdown->admit("/massage_task/push", id));
  EXPECT_FALSE(shutdown->admit("/massage_task/push", id));
  EXPECT_FALSE(query()->success);
  EXPECT_EQ(reads, 3U);
}
TEST_F(RealTaskShutdownTest, CancelRespondsDuringReadinessAndInvalidatesItsSuccess)
{
  shutdown.reset();
  const std::string identity(32, '5');
  std::promise<void> entered, release;
  auto entered_future = entered.get_future();
  auto release_future = release.get_future().share();
  shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
      [this] { return finished; }, [](int64_t) { return massage_task::FlowResult{}; },
      identity, "/massage_task/push", massage_task::real::RealTaskShutdown::ConfirmStop{}, [&]
      {
        entered.set_value();
        release_future.wait_for(3s);
        massage_task::FlowResult result;
        result.success = true;
        return result;
      });
  auto ready = driver->create_client<std_srvs::srv::Trigger>(
      "/massage_task/session_" + identity + "/ready");
  ASSERT_TRUE(ready->wait_for_service(2s));
  ros.remove_node(node);
  ros.remove_node(driver);
  ros.remove_node(move_group);
  rclcpp::executors::MultiThreadedExecutor concurrent(rclcpp::ExecutorOptions(), 2);
  concurrent.add_node(node);
  concurrent.add_node(driver);
  concurrent.add_node(move_group);
  std::thread spinner([&] { concurrent.spin(); });
  auto response = ready->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto started = entered_future.wait_for(2s);
  auto canceled = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  const auto cancel_status = canceled.wait_for(2s);
  release.set_value();
  const auto ready_status = response.wait_for(2s);
  concurrent.cancel();
  spinner.join();
  concurrent.remove_node(node);
  concurrent.remove_node(driver);
  concurrent.remove_node(move_group);
  ros.add_node(node);
  ros.add_node(driver);
  ros.add_node(move_group);
  ASSERT_EQ(started, std::future_status::ready);
  ASSERT_EQ(cancel_status, std::future_status::ready);
  EXPECT_TRUE(canceled.get()->success);
  ASSERT_EQ(ready_status, std::future_status::ready);
  EXPECT_FALSE(response.get()->success);
  EXPECT_TRUE(flow->closing());
  EXPECT_FALSE(shutdown->poll().success);
}

TEST_F(RealTaskShutdownTest, RepeatedCancelKeepsOriginalBoundaryAndWaitsForWorker)
{
  finished = false;
  stopped = true;
  cancel();
  EXPECT_FALSE(shutdown->poll().success);
  // Stop review continues while task cleanup/recovery still prevents exit.
  ASSERT_EQ(boundaries.size(), 1U);
  finished = true;
  stopped = false;
  EXPECT_FALSE(shutdown->poll().success);
  ASSERT_EQ(boundaries.size(), 2U);
  cancel();
  stopped = true;
  ASSERT_TRUE(shutdown->poll().success);
  EXPECT_EQ(boundaries.front(), boundaries.back());
}

TEST_F(RealTaskShutdownTest, ManagedCompletionWaitsForClientReceiptAndUsesCompletionReview)
{
  shutdown.reset();
  const std::string identity(32, '1');
  bool completed = false;
  shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
      [this] { return finished; }, [this](int64_t)
      {
        ADD_FAILURE() << "normal completion must not require a stop_move receipt";
        return massage_task::FlowResult{};
      }, identity, "/massage_task/push", [&](int64_t after)
      {
        EXPECT_GT(after, 0);
        massage_task::FlowResult result;
        result.success = completed;
        return result;
      });
  rclcpp_action::GoalUUID id;
  id.fill(0x11);
  EXPECT_FALSE(shutdown->admit("/massage_task/press", id));
  EXPECT_TRUE(shutdown->admit("/massage_task/push", id));
  EXPECT_FALSE(shutdown->admit("/massage_task/push", id));
  completed = true;
  EXPECT_FALSE(shutdown->poll().success);
  auto received = driver->create_client<std_srvs::srv::Trigger>(
      "/massage_task/session_" + identity + "/result_received");
  ASSERT_TRUE(received->wait_for_service(2s));
  auto response = received->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(ros.spin_until_future_complete(response, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(response.get()->success);
  EXPECT_TRUE(flow->closing());
  finished = false;
  EXPECT_FALSE(shutdown->poll().success);
  finished = true;
  EXPECT_TRUE(shutdown->poll().success);
}

TEST_F(RealTaskShutdownTest, ManagedCancellationRequiresBothResultReceiptAndStopReview)
{
  shutdown.reset();
  const std::string identity(32, '2');
  shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
      [this] { return finished; }, [this](int64_t)
      {
        massage_task::FlowResult result;
        result.success = stopped;
        return result;
      }, identity, "/massage_task/descend_to_force");
  rclcpp_action::GoalUUID id;
  id.fill(0x22);
  ASSERT_TRUE(shutdown->admit("/massage_task/descend_to_force", id));
  cancel();
  stopped = true;
  EXPECT_FALSE(shutdown->poll().success);
  auto received = driver->create_client<std_srvs::srv::Trigger>(
      "/massage_task/session_" + identity + "/result_received");
  ASSERT_TRUE(received->wait_for_service(2s));
  auto response = received->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(ros.spin_until_future_complete(response, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(response.get()->success);
  stopped = false;
  EXPECT_FALSE(shutdown->poll().success);
  stopped = true;
  EXPECT_TRUE(shutdown->poll().success);
}

TEST_F(RealTaskShutdownTest, CancellationDuringCompletionReadInvalidatesThatExitDecision)
{
  shutdown.reset();
  const std::string identity(32, '3');
  shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
      [this] { return finished; }, [this](int64_t)
      {
        massage_task::FlowResult result;
        result.success = stopped;
        return result;
      }, identity, "/massage_task/press", [this](int64_t)
      {
        cancel();
        massage_task::FlowResult result;
        result.success = true;
        return result;
      });
  auto received = driver->create_client<std_srvs::srv::Trigger>(
      "/massage_task/session_" + identity + "/result_received");
  ASSERT_TRUE(received->wait_for_service(2s));
  auto response = received->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(ros.spin_until_future_complete(response, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(response.get()->success);
  EXPECT_FALSE(shutdown->poll().success);
  stopped = true;
  EXPECT_TRUE(shutdown->poll().success);
}

TEST_F(RealTaskShutdownTest, InstanceLockSurvivesUntilOwnerDestructionWithoutUnlinking)
{
  const auto domain = node->get_node_base_interface()->get_context()->get_domain_id();
  {
    massage_task::real::RealTaskProcessLock first(domain);
    EXPECT_THROW(massage_task::real::RealTaskProcessLock second(domain), std::runtime_error);
  }
  EXPECT_NO_THROW(massage_task::real::RealTaskProcessLock next(domain));
}

TEST_F(RealTaskShutdownTest, StopReviewExceptionRetainsNodeAndCanBeRetried)
{
  shutdown.reset();
  bool fail = true;
  shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
      [this] { return finished; }, [&](int64_t)
      {
        if (fail)
          throw std::runtime_error("mock feedback unavailable");
        massage_task::FlowResult result;
        result.success = true;
        return result;
      });
  cancel();
  const auto result = shutdown->poll();
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("node retained"), std::string::npos);
  EXPECT_TRUE(rclcpp::ok());
  fail = false;
  EXPECT_TRUE(shutdown->poll().success);
}
}  // namespace
