#include <atomic>
#include <thread>
#include "gtest/gtest.h"
#include "current_technique_test_support.hpp"
#include "isolated_ros_test.hpp"
#include "massage_task/current_technique_ros.hpp"

namespace
{
using Interface = massage_task::CurrentTechniqueRosInterface;
using Action = Interface::Action;
using namespace std::chrono_literals;

class CurrentTechniqueRosTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    (void)massage_task::test::isolated_domain();
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("offline_current_action");
    current_test::identify(rig);
    flow = rig.flow();
    backend = std::make_shared<current_test::Backend>(rig);
    auto runner = std::make_shared<massage_task::CurrentTechniqueRunner>(
        flow, config, backend);
    server = std::make_unique<Interface>(node, runner, [this] { return task_busy.load(); });
    client = rclcpp_action::create_client<Action>(node, "/massage_task/run_current_technique");
    executor.add_node(node);
    spin = std::thread([this] { executor.spin(); });
    ASSERT_TRUE(client->wait_for_action_server(3s));
  }
  void TearDown() override
  {
    server.reset();
    executor.cancel();
    if (spin.joinable())
      spin.join();
    executor.remove_node(node);
  }
  Action::Goal goal(const std::string &id = "offline_action")
  {
    Action::Goal value;
    value.task_id = id;
    value.revision = 1U;
    value.technique = Action::Goal::KNEAD;
    value.parameters.enabled = true;
    value.parameters.cycles = 2U;
    value.parameters.force_n = 1.0;
    value.parameters.duration_s = 5.0;
    value.parameters.speed_mm_s = 10.0;
    value.parameters.radius_mm = 1.0;
    return value;
  }
  rclcpp_action::ClientGoalHandle<Action>::SharedPtr send(const Action::Goal &value)
  {
    auto future = client->async_send_goal(value);
    if (future.wait_for(3s) != std::future_status::ready)
    {
      ADD_FAILURE() << "offline action admission timeout";
      return {};
    }
    return future.get();
  }
  flow_test::Rig rig;
  massage_task::CurrentTechniqueConfig config{current_test::config()};
  std::shared_ptr<massage_task::MotionFlow> flow;
  std::shared_ptr<current_test::Backend> backend;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<Interface> server;
  rclcpp_action::Client<Action>::SharedPtr client;
  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread spin;
  std::atomic_bool task_busy{false};
};
}  // namespace

TEST_F(CurrentTechniqueRosTest, ActionConsumesNamedFieldsAndReportsConfirmedExit)
{
  const auto handle = send(goal());
  ASSERT_TRUE(handle);
  auto future = client->async_get_result(handle);
  ASSERT_EQ(future.wait_for(3s), std::future_status::ready);
  const auto result = future.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.result->success);
  EXPECT_EQ(result.result->completed_cycles, 2U);
  EXPECT_DOUBLE_EQ(result.result->requested_duration_s, 10.0);
  EXPECT_DOUBLE_EQ(result.result->effective_duration_s, 10.0);
  EXPECT_TRUE(result.result->actual_exit_valid);
  EXPECT_TRUE(result.result->mode_exited);
  EXPECT_TRUE(result.result->configuration_restored);
  EXPECT_TRUE(result.result->unloaded);
  EXPECT_TRUE(result.result->separated);
  EXPECT_FALSE(result.result->recovery_required);
  EXPECT_TRUE(rig.executions.empty());
  ASSERT_FALSE(backend->requests.empty());
  EXPECT_DOUBLE_EQ(backend->requests.front().radius_m, 0.001);
}

TEST_F(CurrentTechniqueRosTest, MissingProfileLimitReturnsNamedResultWithoutMotion)
{
  server.reset();
  config.force_profile.load_speed = 0;
  auto runner = std::make_shared<massage_task::CurrentTechniqueRunner>(flow, config, backend);
  server = std::make_unique<Interface>(node, runner, [this] { return task_busy.load(); });
  ASSERT_TRUE(client->wait_for_action_server(3s));
  auto value = goal("missing_profile_limit");
  value.technique = Action::Goal::PRESS;
  value.parameters = massage_msgs::msg::CurrentTechniqueParameters{};
  value.parameters.enabled = true;
  value.parameters.frequency_per_min = 6;
  value.parameters.run_duration_s = 10;
  value.parameters.force_n = 1;
  const auto handle = send(value);
  ASSERT_TRUE(handle);
  const auto result = client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_NE(result.get().result->message.find("press_force.load_speed"), std::string::npos);
  EXPECT_TRUE(backend->stages.empty());
}

TEST_F(CurrentTechniqueRosTest, BusyInvalidAndRepeatedRevisionAreRejected)
{
  task_busy.store(true);
  EXPECT_FALSE(send(goal()));
  task_busy.store(false);
  auto invalid = goal();
  invalid.parameters.cycles = 0U;
  EXPECT_FALSE(send(invalid));
  const auto handle = send(goal());
  ASSERT_TRUE(handle);
  auto future = client->async_get_result(handle);
  ASSERT_EQ(future.wait_for(3s), std::future_status::ready);
  // 等待本 Goal 结果后，同一业务身份/版本不允许再次施术。
  EXPECT_FALSE(send(goal()));
}

TEST_F(CurrentTechniqueRosTest, PersistentClientWorksBeyond256RequestsWithoutEvictingReplayIdentities)
{
  const auto run = [&](const std::string &id, std::uint64_t revision) {
    auto value = goal(id);
    value.revision = revision;
    const auto handle = send(value);
    if (!handle) return false;
    auto result = client->async_get_result(handle);
    return result.wait_for(3s) == std::future_status::ready;
  };
  for (std::uint64_t revision = 1; revision <= 300; ++revision)
    ASSERT_TRUE(run("persistent_client", revision)) << revision;
  // Fill the bounded identity ledger; the original identity must remain usable and protected.
  for (std::size_t index = 0; index < 255; ++index)
    ASSERT_TRUE(run("other_client_" + std::to_string(index), 1)) << index;
  EXPECT_FALSE(send(goal("one_identity_too_many")));
  EXPECT_TRUE(run("persistent_client", 301));
  auto repeated = goal("persistent_client");
  repeated.revision = 300;
  EXPECT_FALSE(send(repeated));
}

TEST_F(CurrentTechniqueRosTest, CancellationPropagatesToCurrentStageAndPreventsReturn)
{
  std::atomic_bool entered{false};
  backend->on_execute = [&](const auto &stage, const auto &token, auto deadline) {
    if (stage.stage != massage_task::CurrentTechniqueStage::kSpiral)
      return;
    entered.store(true);
    while (!token->canceled() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(1ms);
  };
  const auto handle = send(goal());
  ASSERT_TRUE(handle);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!entered.load() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(1ms);
  ASSERT_TRUE(entered.load());
  EXPECT_FALSE(send(goal("concurrent")));
  auto cancellation = client->async_cancel_goal(handle);
  ASSERT_EQ(cancellation.wait_for(3s), std::future_status::ready);
  auto result = client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->completed_cycles, 0U);
  EXPECT_TRUE(result.get().result->recovery_required);
  EXPECT_TRUE(flow->blocked());
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_EQ(backend->stages.back(), massage_task::CurrentTechniqueStage::kSpiral);
}

TEST_F(CurrentTechniqueRosTest, ParameterLoaderConvertsGeometryOnceAndKeepsMissingValues)
{
  auto missing_node = std::make_shared<rclcpp::Node>("offline_missing_geometry");
  const auto missing = massage_task::load_current_technique_config(
      missing_node, current_test::profile());
  EXPECT_FALSE(missing.normal);
  EXPECT_FALSE(missing.tangent);
  EXPECT_TRUE(missing.frame_id.empty());
  EXPECT_DOUBLE_EQ(missing.lift_m, 0.0);
  EXPECT_DOUBLE_EQ(missing.limits.press_maximum_force_n, 0.0);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("current_technique.frame_id", "world"),
      rclcpp::Parameter("current_technique.normal", std::vector<double>{0.0, 1.0, 0.0}),
      rclcpp::Parameter("current_technique.tangent", std::vector<double>{1.0, 0.0, 0.0}),
      rclcpp::Parameter("current_technique.push_length_mm", 8.0),
      rclcpp::Parameter("current_technique.lift_mm", 6.0),
      rclcpp::Parameter("current_technique.press_maximum_travel_mm", 8.0),
      rclcpp::Parameter("contact_defaults.press_contact_threshold_n", 0.5),
      rclcpp::Parameter("current_technique.return_speed_mm_s", 9.0),
      rclcpp::Parameter("current_technique.acceleration_mm_s2", 100.0),
      rclcpp::Parameter("current_technique.spiral_turns", 2.5),
      rclcpp::Parameter("current_technique.limits.press.maximum_force_n", 49.0),
      rclcpp::Parameter("current_technique.limits.knead.maximum_force_n", 22.0),
      rclcpp::Parameter("current_technique.limits.push.maximum_length_mm", 450.0),
      rclcpp::Parameter("current_technique.limits.knead.maximum_radius_mm", 40.0),
      rclcpp::Parameter("current_technique.limits.push.maximum_requested_duration_s", 280.0),
      rclcpp::Parameter("current_technique.limits.knead.maximum_requested_duration_s", 290.0),
      rclcpp::Parameter("current_technique.sample_period_s", 0.02)});
  auto configured_node = std::make_shared<rclcpp::Node>("offline_geometry", options);
  const auto config = massage_task::load_current_technique_config(
      configured_node, current_test::profile());
  EXPECT_DOUBLE_EQ(config.push_length_m, 0.008);
  EXPECT_DOUBLE_EQ(config.press_maximum_travel_m, 0.008);
  EXPECT_DOUBLE_EQ(config.press_contact_threshold_n, 0.5);
  EXPECT_DOUBLE_EQ(config.lift_m, 0.006);
  EXPECT_DOUBLE_EQ(config.return_speed_m_s, 0.009);
  EXPECT_DOUBLE_EQ(config.acceleration_m_s2, 0.1);
  EXPECT_DOUBLE_EQ(config.spiral_turns, 2.5);
  EXPECT_DOUBLE_EQ(config.limits.press_maximum_force_n, 49.0);
  EXPECT_DOUBLE_EQ(config.limits.knead_maximum_force_n, 22.0);
  EXPECT_DOUBLE_EQ(config.limits.push_maximum_length_m, 0.45);
  EXPECT_DOUBLE_EQ(config.limits.knead_maximum_radius_m, 0.04);
  EXPECT_DOUBLE_EQ(config.limits.push_maximum_requested_duration_s, 280.0);
  EXPECT_DOUBLE_EQ(config.limits.knead_maximum_requested_duration_s, 290.0);
  ASSERT_TRUE(config.normal);
  EXPECT_DOUBLE_EQ((*config.normal)[1], 1.0);
}

TEST_F(CurrentTechniqueRosTest, PressRequiresExplicitModeAndPublishesLearnedPositionGuardEvidence)
{
  auto g=goal("explicit_press_mode");
  g.technique=Action::Goal::PRESS;
  g.parameters.radius_mm=0;
  EXPECT_FALSE(send(g)); // old hold schema cannot silently become round trip
  g.parameters.press_mode=1U;
  auto h=send(g); ASSERT_TRUE(h);
  auto future=client->async_get_result(h);
  ASSERT_EQ(future.wait_for(3s),std::future_status::ready);
  auto r=future.get(); ASSERT_TRUE(r.result);
  ASSERT_TRUE(r.result->success)<<r.result->message;
  EXPECT_EQ(r.result->control_kind,1U);
  EXPECT_EQ(r.result->position_guard_id,"offline_position_guard");
  EXPECT_TRUE(r.result->force_session_id.empty());
  EXPECT_TRUE(r.result->trigger_valid);
  EXPECT_FALSE(r.result->force_trigger_batch.force_enabled);
  EXPECT_EQ(r.result->force_trigger_batch.session_id,"");
  EXPECT_TRUE(r.result->press_positions_learned);
  EXPECT_GT(r.result->press_upper_pose.pose.position.z,r.result->press_lower_pose.pose.position.z);
  EXPECT_DOUBLE_EQ(r.result->maximum_travel_mm,4.0);
  EXPECT_EQ(r.result->completed_cycles,2U);
}
