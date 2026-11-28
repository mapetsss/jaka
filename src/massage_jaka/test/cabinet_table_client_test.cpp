#include "massage_jaka/cabinet_table_client.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <thread>

using namespace std::chrono_literals;
namespace
{
class CabinetClientTest : public testing::Test
{
public:
  using Action = massage_jaka::CabinetTableClient::Action;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    node = std::make_shared<rclcpp::Node>("cabinet_client_fixture");
    server = rclcpp_action::create_server<Action>(node, "/jaka_driver/execute_point_table",
      [this](const auto &, const auto &) {
        ++submissions;
        if (delay_acceptance) std::this_thread::sleep_for(3300ms);
        return reject ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      }, [this](const auto &) {
        ++cancels;
        return rclcpp_action::CancelResponse::ACCEPT;
      }, [this](const std::shared_ptr<Handle> handle) {
        if (hold_result)
          worker = std::thread([this, handle] {
            while (!closing && !handle->is_canceling()) std::this_thread::sleep_for(2ms);
            if (!closing)
            {
              auto result = std::make_shared<Action::Result>();
              result->stop_confirmed = result->force_disabled = result->configuration_restored = result->control_released = true;
              handle->canceled(result);
            }
          });
        else
        {
          auto result = std::make_shared<Action::Result>();
          result->success = true; result->completed_cycles = 1;
          result->stop_confirmed = result->force_disabled = result->configuration_restored = result->control_released = true;
          if (abort_result) handle->abort(result); else handle->succeed(result);
        }
      });
    executor->add_node(node);
    spinner = std::thread([this] { executor->spin(); });
  }
  void TearDown() override
  {
    closing = true;
    executor->cancel(); spinner.join();
    if (worker.joinable()) worker.join();
    executor->remove_node(node); executor.reset(); server.reset(); node.reset(); rclcpp::shutdown();
  }
  Action::Goal goal()
  {
    Action::Goal g;
    g.task_id = std::string(32, '1'); g.technique = "press";
    g.points.resize(2); return g;
  }
  rclcpp::Node::SharedPtr node;
  rclcpp_action::Server<Action>::SharedPtr server;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::thread spinner, worker;
  std::atomic_bool closing{false};
  std::atomic<int> submissions{0}, cancels{0};
  std::atomic_bool reject{false}, delay_acceptance{false}, hold_result{false}, abort_result{false};
};
TEST_F(CabinetClientTest, SuccessAndActualCompletionAreReturned)
{
  massage_jaka::CabinetTableClient client(node);
  const auto r = client.run(goal(), [] { return false; }, {});
  EXPECT_TRUE(r.success); EXPECT_EQ(r.completed_cycles, 1U); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_EQ(submissions, 1);
}
TEST_F(CabinetClientTest, RejectionIsNotRetried)
{
  reject = true;
  massage_jaka::CabinetTableClient client(node);
  const auto r = client.run(goal(), [] { return false; }, {});
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code, "CABINET_GOAL_REJECTED");
  EXPECT_EQ(submissions, 1); EXPECT_EQ(cancels, 0);
}
TEST_F(CabinetClientTest, PreSubmissionCancellationNeverSendsGoal)
{
  massage_jaka::CabinetTableClient client(node);
  const auto r = client.run(goal(), [] { return true; }, {});
  EXPECT_FALSE(r.success); EXPECT_EQ(submissions, 0);
}
TEST_F(CabinetClientTest, AbortedActionCannotBecomeBusinessSuccess)
{
  abort_result = true;
  massage_jaka::CabinetTableClient client(node);
  const auto r = client.run(goal(), [] { return false; }, {});
  EXPECT_FALSE(r.success); EXPECT_EQ(submissions, 1);
}
TEST_F(CabinetClientTest, LateAcceptanceIsCanceledWithoutResubmission)
{
  delay_acceptance = hold_result = true;
  massage_jaka::CabinetTableClient client(node);
  const auto r = client.run(goal(), [] { return false; }, {});
  EXPECT_FALSE(r.success); EXPECT_TRUE(r.recovery_required);
  const auto until = std::chrono::steady_clock::now() + 2s;
  while (!cancels && std::chrono::steady_clock::now() < until) std::this_thread::sleep_for(5ms);
  EXPECT_EQ(submissions, 1); EXPECT_EQ(cancels, 1);
}
TEST_F(CabinetClientTest, ActiveCancellationTargetsOneOwnedGoal)
{
  hold_result = true;
  massage_jaka::CabinetTableClient client(node);
  const auto r = client.run(goal(), [this] { return submissions.load() > 0; }, {});
  EXPECT_FALSE(r.success); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_EQ(submissions, 1); EXPECT_EQ(cancels, 1);
}
}  // namespace
