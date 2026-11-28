#include "massage_jaka/guarded_position_controller.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <atomic>
#include <gtest/gtest.h>
#include <thread>
namespace
{
class GuardedClientTest : public testing::Test
{
protected:
  using Service = massage_msgs::srv::GuardedPositionControl;
  rclcpp::Node::SharedPtr server_node, client_node;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Service<Service>::SharedPtr service;
  std::thread worker;
  std::atomic<int> starts{0}, completes{0};
  std::atomic<bool> active{false}, foreign_completion{false}, pending_witnesses{false};
  uint64_t sequence = 0;
  std::string id, completed;
  std::unique_ptr<massage_jaka::JakaGuardedPositionController> client;
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
      rclcpp::init(0, nullptr);
  }
  void SetUp() override
  {
    server_node = std::make_shared<rclcpp::Node>("guarded_fake_server");
    client_node = std::make_shared<rclcpp::Node>("guarded_fake_client");
    service = server_node->create_service<Service>(
        "/guarded_position_stub",
        [this](std::shared_ptr<Service::Request> q, std::shared_ptr<Service::Response> r)
        {
          if (q->command == q->START)
          {
            ++starts;
            active = true;
            id = q->guard_id;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
          if (q->command == q->COMPLETE)
          {
            ++completes;
            completed = id;
            active = false;
            id.clear();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
          r->success = true;
          r->command_id = q->command_id;
          r->active = active.load();
          r->guard_id = id;
          r->completed_guard_id = foreign_completion.load() ? "unrelated_guard" : completed;
          r->motion_stopped = true;
          r->completion_confirmed = !active.load() && !completed.empty();
          r->configuration_unchanged = true;
          r->unloaded = true;
          r->separated = true;
          auto &b = r->read_batch;
          b.host_id = massage_msgs::host_clock::host_id();
          b.boot_id = massage_msgs::host_clock::boot_id();
          b.reader_instance_id = "canonical_stub_reader";
          b.feedback_source = "state_sdk";
          b.batch_id = ++sequence;
          b.start_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
          b.start_unix_ns = massage_msgs::host_clock::unix_ns();
          b.end_monotonic_ns = b.start_monotonic_ns;
          b.end_unix_ns = b.start_unix_ns;
          b.valid = b.mode_valid = b.tool_valid = b.joints_valid = b.robot_state_valid =
              b.robot_idle = b.robot_motion_allowed = b.sensor_health_available = b.sensor_healthy =
                  true;
          b.tool_id = 3;
          b.user_frame_id = 0;
          b.torque_reference = 1;
          b.force_frame = 1;
          b.tcp_raw_mm_rad[2] = 5;
          b.signal_names = {"mode",
                            "get_tcp_position",
                            "get_joint_position",
                            "get_ft_ctrl_frame",
                            "get_torque_ref_point",
                            "get_torque_sensor_data",
                            "get_tool_id",
                            "get_tool_data",
                            "get_user_frame_id",
                            "get_robot_status_simple",
                            "get_motion_status",
                            "get_program_state",
                            "is_in_drag_mode"};
          b.signal_start_monotonic_ns.assign(b.signal_names.size(), b.start_monotonic_ns);
          b.signal_end_monotonic_ns.assign(b.signal_names.size(), b.end_monotonic_ns);
          b.signal_error_codes.assign(b.signal_names.size(), 0);
          if (pending_witnesses.load())
          {
            if (b.batch_id < 3)
            {
              sequence = 3;
              b.batch_id = sequence;
            }
            b.robot_idle = false;
            b.tcp_raw_mm_rad[2] = 2.8;
            b.compensated_wrench_raw[2] = .4;
            r->world_wrench[2] = .4;
            const auto historical = [&](uint64_t batch_id, int64_t age_ns, double z, double force)
            {
              auto witness = b;
              witness.batch_id = batch_id;
              witness.start_monotonic_ns -= age_ns;
              witness.end_monotonic_ns -= age_ns;
              witness.start_unix_ns -= age_ns;
              witness.end_unix_ns -= age_ns;
              witness.signal_start_monotonic_ns.assign(witness.signal_names.size(),
                                                       witness.start_monotonic_ns);
              witness.signal_end_monotonic_ns.assign(witness.signal_names.size(),
                                                     witness.end_monotonic_ns);
              witness.tcp_raw_mm_rad[2] = z;
              witness.compensated_wrench_raw[2] = force;
              return witness;
            };
            r->upper_witness = historical(b.batch_id - 2, 2000000, 4, .6);
            r->lower_witness = historical(b.batch_id - 1, 1000000, 3, 1.1);
            r->upper_world_wrench[2] = .6;
            r->lower_world_wrench[2] = 1.1;
            r->upper_registered = r->lower_registered = false;
          }
          r->response_send_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
          r->response_send_unix_ns = massage_msgs::host_clock::unix_ns();
        });
    executor.add_node(server_node);
    worker = std::thread([this] { executor.spin(); });
    auto discovery = client_node->create_client<Service>("/guarded_position_stub");
    ASSERT_TRUE(discovery->wait_for_service(std::chrono::seconds(2)));
    client = std::make_unique<massage_jaka::JakaGuardedPositionController>(
        client_node, "/guarded_position_stub", std::chrono::milliseconds(40));
    ASSERT_TRUE(service);
  }
  void TearDown() override
  {
    client.reset();
    executor.cancel();
    if (worker.joinable())
      worker.join();
    executor.remove_node(server_node);
    service.reset();
    client_node.reset();
    server_node.reset();
  }
};
TEST_F(GuardedClientTest, UnknownStartKeepsOriginalIdentityAndNeverReplaysPress)
{
  massage_motion::GuardedPositionRequest request;
  request.guard_id = "original";
  request.task_id = "task";
  request.protection.feedback_timeout = 1;
  const auto start = client->start(request);
  EXPECT_FALSE(start.success);
  EXPECT_EQ(start.evidence.delivery, massage_motion::CommandDelivery::kUnknown);
  EXPECT_EQ(client->guard_id(), "original");
  request.guard_id = "replacement";
  EXPECT_FALSE(client->start(request).success);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  const auto state = client->state();
  EXPECT_TRUE(state.success);
  EXPECT_TRUE(state.active);
  EXPECT_EQ(state.guard_id, "original");
  EXPECT_EQ(starts.load(), 1);
  EXPECT_FALSE(state.feedback.force_enabled);
  EXPECT_TRUE(state.feedback.session_id.empty());
  EXPECT_TRUE(state.feedback.read_batch.session_id.empty());
}
TEST_F(GuardedClientTest, UnknownCompleteRequiresExactOriginalIdentityFreshRead)
{
  massage_motion::GuardedPositionRequest request;
  request.guard_id = "original";
  request.task_id = "task";
  request.protection.feedback_timeout = 1;
  client->start(request);
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  ASSERT_TRUE(client->state().success);
  const auto complete = client->complete();
  EXPECT_FALSE(complete.success);
  EXPECT_EQ(complete.evidence.delivery, massage_motion::CommandDelivery::kUnknown);
  EXPECT_EQ(client->guard_id(), "original");
  foreign_completion = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  client->state();
  EXPECT_EQ(client->guard_id(), "original");
  foreign_completion = false;
  const auto reconciled = client->state();
  EXPECT_TRUE(reconciled.completion_confirmed);
  EXPECT_EQ(reconciled.completed_guard_id, "original");
  EXPECT_TRUE(client->guard_id().empty());
  EXPECT_EQ(completes.load(), 1);
}
TEST_F(GuardedClientTest, PendingWatchdogCrossingsDecodeExactlyWithoutRegistrationClaims)
{
  active = true;
  id = "original";
  pending_witnesses = true;
  const auto state = client->state();
  ASSERT_TRUE(state.success);
  EXPECT_FALSE(state.upper_registered);
  EXPECT_FALSE(state.lower_registered);
  EXPECT_DOUBLE_EQ(state.feedback.wrench[2], .4);
  EXPECT_EQ(state.upper_feedback.read_batch.batch_id, state.feedback.read_batch.batch_id - 2);
  EXPECT_EQ(state.lower_feedback.read_batch.batch_id, state.feedback.read_batch.batch_id - 1);
  EXPECT_DOUBLE_EQ(state.upper_feedback.wrench[2], .6);
  EXPECT_DOUBLE_EQ(state.lower_feedback.wrench[2], 1.1);
  EXPECT_DOUBLE_EQ(state.upper_feedback.tcp_position[2], .004);
  EXPECT_DOUBLE_EQ(state.lower_feedback.tcp_position[2], .003);
  EXPECT_LT(state.upper_feedback.read_batch.start_monotonic_ns,
            state.lower_feedback.read_batch.start_monotonic_ns);
  EXPECT_LT(state.lower_feedback.read_batch.start_monotonic_ns,
            state.feedback.read_batch.start_monotonic_ns);
  EXPECT_FALSE(state.upper_feedback.stale);
  EXPECT_FALSE(state.lower_feedback.stale);
}
} // namespace
