// Actual recovery Action/query and backend assembly, with in-process dependency
// doubles. This executable never links/loads the vendor SDK or starts a driver.
#include "isolated_ros_test.hpp"
#include "massage_task/current_native_recovery_ros.hpp"
#include "native_current_backend_test_support.hpp"
#include "rclcpp/rclcpp.hpp"
#include <atomic>
#include <future>
#include <gtest/gtest.h>
#include <thread>
using namespace std::chrono_literals;
namespace
{
class CurrentRecoveryRosTest : public ::testing::Test
{
protected:
  using Server = massage_task::CurrentNativeRecoveryRos;
  using Action = Server::Action;
  using ClientHandle = rclcpp_action::ClientGoalHandle<Action>;
  static void SetUpTestSuite()
  {
    (void)massage_task::test::isolated_domain();
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
  virtual bool scene_only_failure() const
  {
    return false;
  }
  virtual void prepare_debt()
  {
    if (scene_only_failure())
      rig.scene->prepare_ok = false;
    const auto loaded = rig.run(massage_task::CurrentTechniqueStage::kLoad);
    ASSERT_EQ(loaded.success, !scene_only_failure()) << loaded.message;
    rig.backend->abort();
    flow = rig.flow();
    flow->block();
  }
  void SetUp() override
  {
    prepare_debt();
    ASSERT_TRUE(flow);
    node = std::make_shared<rclcpp::Node>("offline_current_recovery_assembly");
    server = std::make_unique<Server>(node, rig.backend, flow, 1.0);
    client = rclcpp_action::create_client<Action>(node, "/massage_task/recover_current_contact");
    query_client =
        node->create_client<std_srvs::srv::Trigger>("/massage_task/get_current_contact_recovery");
    executor.add_node(node);
    spin = std::thread([this] { executor.spin(); });
    ASSERT_TRUE(client->wait_for_action_server(3s));
    ASSERT_TRUE(query_client->wait_for_service(3s));
  }
  void TearDown() override
  {
    executor.cancel();
    if (spin.joinable())
      spin.join();
    if (node)
      executor.remove_node(node);
    server.reset();
    client.reset();
    query_client.reset();
    node.reset();
  }
  Action::Goal goal(const std::string &id = "recover_one") const
  {
    const auto identity = rig.backend->pending_identity();
    Action::Goal g;
    g.recovery_id = id;
    g.task_id = identity.task_id;
    g.expected_revision = identity.revision;
    g.force_session_id = identity.force_session_id;
    g.control_kind = identity.control_kind;
    g.position_guard_id = identity.position_guard_id;
    g.execute = g.parameters_confirmed = true;
    return g;
  }
  std::shared_ptr<ClientHandle> send(const Action::Goal &g)
  {
    auto future = client->async_send_goal(g);
    EXPECT_EQ(future.wait_for(3s), std::future_status::ready);
    return future.wait_for(0s) == std::future_status::ready ? future.get() : nullptr;
  }
  ClientHandle::WrappedResult result(const std::shared_ptr<ClientHandle> &h)
  {
    auto f = client->async_get_result(h);
    EXPECT_EQ(f.wait_for(3s), std::future_status::ready);
    if (f.wait_for(0s) != std::future_status::ready)
      return {};
    return f.get();
  }
  std::string query()
  {
    auto f = query_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    EXPECT_EQ(f.wait_for(3s), std::future_status::ready);
    if (f.wait_for(0s) != std::future_status::ready)
      return {};
    const auto r = f.get();
    EXPECT_TRUE(r->success);
    return r->message;
  }
  native_current_test::NativeRig rig;
  std::shared_ptr<massage_task::MotionFlow> flow;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<Server> server;
  rclcpp_action::Client<Action>::SharedPtr client;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr query_client;
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 4};
  std::thread spin;
};
TEST_F(CurrentRecoveryRosTest, ProbeAndWrongIdentityDoNotReserveOrQueryController)
{
  const auto batch = rig.force->batch;
  const auto begins = rig.force->begins, moves = rig.contact->calls;
  auto probe = goal();
  probe.communication_probe = true;
  EXPECT_FALSE(send(probe));
  auto wrong = goal("wrong");
  wrong.force_session_id = "foreign";
  EXPECT_FALSE(send(wrong));
  const auto json = query();
  EXPECT_NE(json.find("frozen_recovery_responsibility_not_measurement"), std::string::npos);
  EXPECT_NE(json.find("\"pending\":true"), std::string::npos);
  EXPECT_NE(json.find("\"force_session_id\":\"" + rig.force->id + "\""), std::string::npos);
  EXPECT_EQ(rig.force->batch, batch);
  EXPECT_EQ(rig.force->begins, begins);
  EXPECT_EQ(rig.contact->calls, moves);
  EXPECT_TRUE(flow->blocked());
}
TEST_F(CurrentRecoveryRosTest, FailureBurnsRecoveryIdAndSuccessConfirmsFlowFromFreshState)
{
  rig.force->fail_begin = true;
  const auto first_goal = goal("one_attempt");
  auto h = send(first_goal);
  ASSERT_TRUE(h);
  const auto failed = result(h);
  ASSERT_TRUE(failed.result);
  EXPECT_FALSE(failed.result->success);
  EXPECT_TRUE(failed.result->recovery_required);
  const auto begins = rig.force->begins;
  EXPECT_FALSE(send(first_goal));
  EXPECT_EQ(rig.force->begins, begins);
  EXPECT_TRUE(flow->blocked());
  rig.force->fail_begin = false;
  rig.force->cached_complete_snapshot = true;
  auto next = send(goal("second_attempt"));
  ASSERT_TRUE(next);
  const auto recovered = result(next);
  ASSERT_TRUE(recovered.result);
  EXPECT_TRUE(recovered.result->success) << recovered.result->message;
  EXPECT_TRUE(recovered.result->recovery_confirmed);
  EXPECT_FALSE(recovered.result->recovery_required);
  EXPECT_FALSE(flow->blocked());
  EXPECT_FALSE(rig.backend->pending_identity().pending);
  EXPECT_EQ(rig.force->starts, 1);
  EXPECT_NE(query().find("\"pending\":false"), std::string::npos);
  EXPECT_FALSE(send(first_goal));
}
TEST_F(CurrentRecoveryRosTest,
       ConcurrentGoalRejectedAndCancelKeepsOriginalDebtUntilExplicitRecovery)
{
  std::promise<void> entered, release;
  auto entered_future = entered.get_future();
  auto released = release.get_future().share();
  rig.force->on_begin = [&]
  {
    entered.set_value();
    released.wait_for(2s);
  };
  auto h = send(goal("cancelled_attempt"));
  ASSERT_TRUE(h);
  ASSERT_EQ(entered_future.wait_for(2s), std::future_status::ready);
  EXPECT_FALSE(send(goal("concurrent_attempt")));
  auto canceled = client->async_cancel_goal(h);
  EXPECT_EQ(canceled.wait_for(2s), std::future_status::ready);
  release.set_value();
  const auto stopped = result(h);
  ASSERT_TRUE(stopped.result);
  EXPECT_EQ(stopped.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(stopped.result->recovery_required);
  EXPECT_TRUE(flow->blocked());
  EXPECT_TRUE(rig.backend->pending_identity().pending);
  EXPECT_EQ(rig.force->starts, 1);
  rig.force->on_begin = {};
  std::this_thread::sleep_for(10ms);
  auto next = send(goal("explicit_retry"));
  ASSERT_TRUE(next);
  const auto recovered = result(next);
  ASSERT_TRUE(recovered.result);
  EXPECT_TRUE(recovered.result->success) << recovered.result->message;
  EXPECT_FALSE(flow->blocked());
  EXPECT_EQ(rig.force->starts, 1);
}
class CurrentSceneOnlyRecoveryRosTest : public CurrentRecoveryRosTest
{
  bool scene_only_failure() const override
  {
    return true;
  }
};
TEST_F(CurrentSceneOnlyRecoveryRosTest, RestoresSceneAndFlowWithoutCreatingPhysicalContact)
{
  auto handle = send(goal("scene_only"));
  ASSERT_TRUE(handle);
  const auto recovered = result(handle);
  ASSERT_TRUE(recovered.result);
  EXPECT_TRUE(recovered.result->success) << recovered.result->message;
  EXPECT_FALSE(flow->blocked());
  EXPECT_FALSE(rig.backend->pending_identity().pending);
  EXPECT_EQ(rig.force->starts, 0);
  EXPECT_EQ(rig.force->stops, 0);
  EXPECT_EQ(rig.force->begins, 0);
  EXPECT_EQ(rig.force->completes, 0);
  EXPECT_EQ(rig.contact->calls, 0);
  EXPECT_EQ(rig.free->calls, 0);
  EXPECT_EQ(rig.scene->restores, 1);
}
class CurrentSceneHandoffRetryRosTest : public CurrentRecoveryRosTest
{
  std::atomic_bool fail_first_handoff{true};
  void prepare_debt() override
  {
    // An idle driver that never entered force mode need not claim a restored
    // force configuration. This raw flag must remain false throughout recovery.
    rig.force->configured = false;
    rig.scene->prepare_ok = false;
    const auto loaded = rig.run(massage_task::CurrentTechniqueStage::kLoad);
    ASSERT_FALSE(loaded.success);
    rig.backend->abort();
    flow = rig.flow(
        [this]
        {
          auto value = rig.observe();
          if (rig.scene->restores > 0 && fail_first_handoff.exchange(false))
            value.valid = false;
          return value;
        });
    flow->block();
  }
};
TEST_F(CurrentSceneHandoffRetryRosTest,
       FailedFlowConfirmationRetriesOnlyMeasurementWithUnchangedForceConfiguration)
{
  const auto first_goal = goal("scene_first_handoff");
  auto first = send(first_goal);
  ASSERT_TRUE(first);
  const auto failed = result(first);
  ASSERT_TRUE(failed.result);
  EXPECT_FALSE(failed.result->success);
  EXPECT_TRUE(failed.result->recovery_required);
  EXPECT_TRUE(flow->blocked());
  EXPECT_TRUE(rig.backend->pending_identity().pending);
  EXPECT_FALSE(rig.force->configured);
  EXPECT_EQ(rig.scene->restores, 1);
  const auto batch = rig.force->batch;
  const auto resets = rig.force->resets;
  EXPECT_FALSE(send(first_goal));

  auto retry = send(goal("scene_second_handoff"));
  ASSERT_TRUE(retry);
  const auto recovered = result(retry);
  ASSERT_TRUE(recovered.result);
  EXPECT_TRUE(recovered.result->success) << recovered.result->message;
  EXPECT_TRUE(recovered.result->recovery_confirmed);
  EXPECT_FALSE(recovered.result->recovery_required);
  EXPECT_FALSE(flow->blocked());
  EXPECT_FALSE(rig.backend->pending_identity().pending);
  EXPECT_GT(rig.force->batch, batch);
  EXPECT_FALSE(rig.force->configured);
  EXPECT_EQ(rig.scene->restores, 1);
  EXPECT_EQ(rig.force->resets, resets);
  EXPECT_EQ(rig.force->starts, 0);
  EXPECT_EQ(rig.force->stops, 0);
  EXPECT_EQ(rig.force->begins, 0);
  EXPECT_EQ(rig.force->completes, 0);
  EXPECT_EQ(rig.contact->calls, 0);
  EXPECT_EQ(rig.free->calls, 0);
  EXPECT_NE(query().find("\"pending\":false"), std::string::npos);
}
class CurrentHandoffRecoveryRosTest : public CurrentRecoveryRosTest
{
  bool fail_final_observation = true;
  void prepare_debt() override
  {
    rig.configure_timed_push_runner();
    rig.request.cycles = 1;
    flow = rig.flow(
        [this]
        {
          auto value = rig.observe();
          if (fail_final_observation && rig.force->completes > 0)
            value.valid = false;
          return value;
        });
    massage_task::CurrentTechniqueRunner runner(flow, rig.config, rig.backend);
    ASSERT_TRUE(runner.preflight_at(rig.request, rig.observe()).empty());
    const auto failed = runner.run(rig.request);
    ASSERT_TRUE(failed.motion_submitted) << failed.message;
    ASSERT_GT(rig.force->completes, 0) << failed.message;
    ASSERT_FALSE(failed.success) << failed.message;
    ASSERT_TRUE(flow->blocked());
    ASSERT_TRUE(rig.backend->pending_identity().pending);
    fail_final_observation = false;
  }
};
TEST_F(CurrentHandoffRecoveryRosTest,
       FinalRunnerObservationFailureCanQueryAndRecoverWithoutMotionReplay)
{
  const auto frozen = rig.backend->pending_identity();
  ASSERT_FALSE(frozen.force_session_id.empty());
  EXPECT_TRUE(rig.force->id.empty());
  const auto starts = rig.force->starts, begins = rig.force->begins,
             completes = rig.force->completes, moves = rig.contact->calls;
  EXPECT_NE(query().find(frozen.force_session_id), std::string::npos);
  auto handle = send(goal("final_handoff_only"));
  ASSERT_TRUE(handle);
  const auto recovered = result(handle);
  ASSERT_TRUE(recovered.result);
  EXPECT_TRUE(recovered.result->success) << recovered.result->message;
  EXPECT_FALSE(flow->blocked());
  EXPECT_EQ(rig.force->starts, starts);
  EXPECT_EQ(rig.force->begins, begins);
  EXPECT_EQ(rig.force->completes, completes);
  EXPECT_EQ(rig.contact->calls, moves);
}
} // namespace
