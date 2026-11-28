#include <atomic>
#include <thread>
#include <gtest/gtest.h>
#include "isolated_ros_test.hpp"
#include "massage_task/real_flow_feedback.hpp"

class RealFlowFeedbackTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    (void)massage_task::test::isolated_domain();
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override
  {
    mock = std::make_shared<rclcpp::Node>("flow_feedback_mock");
    consumer = std::make_shared<rclcpp::Node>("flow_feedback_consumer");
    cached_start = massage_msgs::host_clock::monotonic_ns();
    publisher = mock->create_publisher<massage_msgs::msg::RobotMsg>("/jaka_driver/robot_states", 10);
    timer = mock->create_wall_timer(std::chrono::milliseconds(5), [this] {
      if (missing_safety)
        return;
      massage_msgs::msg::RobotMsg message;
      message.host_id = massage_msgs::host_clock::host_id();
      message.boot_id = massage_msgs::host_clock::boot_id();
      message.reader_instance_id = changed_identity ? "foreign_fixture" : "safety_fixture";
      message.session_epoch = 1;
      message.feedback_sequence = ++safety_sequence;
      message.read_start_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
      message.read_end_monotonic_ns = message.read_start_monotonic_ns;
      message.safety_valid = true;
      message.collision_state = safety_fault ? 1 : 0;
      if (stale_safety)
      {
        message.read_start_monotonic_ns -= 1000000000LL;
        message.read_end_monotonic_ns = message.read_start_monotonic_ns;
      }
      message.power_state = message.servo_state = 1;
      publisher->publish(message);
    });
    using Service = massage_msgs::srv::NativeForceControl;
    service = mock->create_service<Service>("/jaka_driver/native_force_control",
        [this](Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
          EXPECT_EQ(request->command, Service::Request::STATE);
          const auto call = ++calls;
          if (slow_response)
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
          const bool cached = cached_forever || call <= 2;
          auto &batch = response->read_batch;
          batch.host_id = massage_msgs::host_clock::host_id();
          batch.boot_id = massage_msgs::host_clock::boot_id();
          batch.reader_instance_id = changed_batch_identity ? "foreign_state" : "state_fixture";
          batch.feedback_source = "state_sdk";
          batch.batch_id = cached ? 100 : 100 + call;
          batch.start_monotonic_ns = cached ? cached_start : massage_msgs::host_clock::monotonic_ns();
          batch.end_monotonic_ns = batch.start_monotonic_ns;
          batch.valid = batch.mode_valid = batch.joints_valid = batch.tool_valid = true;
          batch.tool_id = 1;
          batch.user_frame_id = 0;
          if (invalid_batch)
          {
            batch.valid = false;
            batch.signal_names = {"get_tcp_position"};
            batch.signal_error_codes = {-42};
          }
          if (stale_batch)
          {
            batch.start_monotonic_ns -= 1000000000LL;
            batch.end_monotonic_ns = batch.start_monotonic_ns;
          }
          batch.robot_state_valid = true;
          batch.robot_idle = idle;
          response->control_released = released;
          response->stop_move_response_monotonic_ns = stop_response_ns;
          response->recovery_required = recovery;
          batch.force_enabled = force_enabled;
          response->success = response->mode_valid = true;
        });
    reader = std::make_unique<massage_task::real::RealFlowFeedback>(consumer, .2, true);
    executor.add_node(mock);
    worker = std::thread([this] { executor.spin(); });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!publisher->get_subscription_count() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    ASSERT_GT(publisher->get_subscription_count(), 0U);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  void TearDown() override
  {
    reader.reset();
    executor.cancel();
    if (worker.joinable()) worker.join();
    executor.remove_node(mock);
  }
  void record_stop_response_after(int64_t canceled_at)
  {
    int64_t sent_at;
    do
    {
      sent_at = massage_msgs::host_clock::monotonic_ns();
    } while (sent_at <= canceled_at);
    stop_response_ns = sent_at;
  }
  std::atomic<bool> cached_forever{false};
  std::atomic<bool> missing_safety{false}, invalid_batch{false}, stale_batch{false};
  std::atomic<bool> slow_response{false}, changed_batch_identity{false};
  std::atomic<bool> safety_fault{false}, stale_safety{false}, changed_identity{false};
  std::atomic<bool> idle{true}, released{true}, recovery{false}, force_enabled{false};
  std::atomic<int64_t> stop_response_ns{0};
  std::atomic<uint64_t> calls{0};
  uint64_t safety_sequence{0};
  int64_t cached_start{0};
  rclcpp::Node::SharedPtr mock, consumer;
  rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr publisher;
  rclcpp::Service<massage_msgs::srv::NativeForceControl>::SharedPtr service;
  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread worker;
  std::unique_ptr<massage_task::real::RealFlowFeedback> reader;
};
TEST_F(RealFlowFeedbackTest, PreviouslyUnseenCachedBatchCannotProveIndependentObservation)
{
  cached_forever = true;
  const auto result = reader->observe();
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.diagnostic.find("STATE_BATCH_NOT_ADVANCED"), std::string::npos);
}
TEST_F(RealFlowFeedbackTest, ResponseTimeoutIsDistinctFromInvalidSdkFeedback)
{
  slow_response = true;
  const auto result = reader->observe();
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.diagnostic.find("STATE_RESPONSE_TIMEOUT"), std::string::npos);
}
TEST_F(RealFlowFeedbackTest, MissingInitialSafetyCanArriveLaterWithoutCachingReadiness)
{
  missing_safety = true;
  reader.reset();
  reader = std::make_unique<massage_task::real::RealFlowFeedback>(consumer, .2, true);
  const auto missing = reader->observe();
  EXPECT_FALSE(missing.valid);
  EXPECT_NE(missing.diagnostic.find("ROBOT_FEEDBACK_MISSING"), std::string::npos);
  missing_safety = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  bool valid = false;
  while (!valid && std::chrono::steady_clock::now() < deadline)
    valid = reader->observe().valid;
  ASSERT_TRUE(valid);
  invalid_batch = true;
  const auto invalid = reader->observe();
  EXPECT_FALSE(invalid.valid);
  EXPECT_NE(invalid.diagnostic.find("SDK_READ_ERROR signal=get_tcp_position code=-42"),
            std::string::npos);
}
TEST_F(RealFlowFeedbackTest, StaleBatchAndChangedBatchIdentityRemainRejectedWithDiagnostics)
{
  ASSERT_TRUE(reader->observe().valid);
  stale_batch = true;
  const auto stale = reader->observe();
  EXPECT_FALSE(stale.valid);
  EXPECT_NE(stale.diagnostic.find("STATE_BATCH_TIME_INVALID_OR_STALE"), std::string::npos);
  stale_batch = false;
  changed_batch_identity = true;
  const auto changed = reader->observe();
  EXPECT_FALSE(changed.valid);
  EXPECT_NE(changed.diagnostic.find("FEEDBACK_IDENTITY_INVALID_OR_CHANGED"), std::string::npos);
  EXPECT_FALSE(reader->confirm_completion(massage_msgs::host_clock::monotonic_ns()).success);
}
TEST_F(RealFlowFeedbackTest, WaitsForNewReadAfterThisObservationBeganWithoutRetimestamping)
{
  const auto before = std::chrono::steady_clock::now();
  const auto result = reader->observe();
  ASSERT_TRUE(result.valid);
  EXPECT_GT(calls.load(), 2U);
  EXPECT_GT(result.sampled_at, before);
  EXPECT_GT(result.sequence, 100U);
}

TEST_F(RealFlowFeedbackTest, StopReadBypassesOnlyLocalFaultLatchAndNeverResetsIt)
{
  ASSERT_TRUE(reader->observe().valid);
  safety_fault = true;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (reader->observe().motion_allowed && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_FALSE(reader->observe().motion_allowed);
  safety_fault = false;
  const auto canceled_at = massage_msgs::host_clock::monotonic_ns();
  record_stop_response_after(canceled_at);
  bool confirmed = false;
  while (!confirmed && std::chrono::steady_clock::now() < deadline)
  {
    confirmed = reader->confirm_stop(canceled_at).success;
    if (!confirmed)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_TRUE(confirmed) << "cancel_ns=" << canceled_at << " receipt_ns=" << stop_response_ns.load();
  EXPECT_TRUE(reader->confirm_completion(canceled_at).success);
  EXPECT_FALSE(reader->observe().valid);
}

TEST_F(RealFlowFeedbackTest, RequiresPostCancelReceiptPhysicalStopModeExitAndReleasedOwner)
{
  const auto canceled_at = massage_msgs::host_clock::monotonic_ns();
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  stop_response_ns = canceled_at - 1;
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  record_stop_response_after(canceled_at);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!reader->confirm_stop(canceled_at).success && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_TRUE(reader->confirm_stop(canceled_at).success);
  idle = false;
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  idle = true;
  released = false;
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  released = true;
  recovery = true;
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  recovery = false;
  force_enabled = true;
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  force_enabled = false;
  EXPECT_TRUE(reader->confirm_stop(canceled_at).success);
}

TEST_F(RealFlowFeedbackTest, StaleBatchesCannotConfirmStop)
{
  const auto canceled_at = massage_msgs::host_clock::monotonic_ns();
  record_stop_response_after(canceled_at);
  cached_forever = true;
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
}

TEST_F(RealFlowFeedbackTest, StaleSafetyAndChangedIdentityCannotConfirmStop)
{
  ASSERT_TRUE(reader->observe().valid);
  const auto canceled_at = massage_msgs::host_clock::monotonic_ns();
  record_stop_response_after(canceled_at);
  stale_safety = true;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  // Wait for a sample carrying the injected fault, not for a presumed network delay.
  while (reader->observe().valid && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  stale_safety = false;
  changed_identity = true;
  while (reader->observe().source.find("/foreign_fixture/") == std::string::npos &&
         std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  EXPECT_NE(reader->observe().source.find("/foreign_fixture/"), std::string::npos);
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  EXPECT_FALSE(reader->confirm_completion(canceled_at).success);
}

TEST_F(RealFlowFeedbackTest, MissingInitialSafetyDoesNotPinAnEmptyIdentity)
{
  timer->cancel();
  reader.reset();
  reader = std::make_unique<massage_task::real::RealFlowFeedback>(consumer, .2, true);
  const auto canceled_at = massage_msgs::host_clock::monotonic_ns();
  record_stop_response_after(canceled_at);
  EXPECT_FALSE(reader->confirm_stop(canceled_at).success);
  timer->reset();
  bool confirmed = false;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!confirmed && std::chrono::steady_clock::now() < deadline)
  {
    confirmed = reader->confirm_stop(canceled_at).success;
    if (!confirmed)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_TRUE(confirmed);
}

TEST_F(RealFlowFeedbackTest, CompletionUsesFreshIdleAndReleaseWithoutStopServiceReceipt)
{
  const auto received_at = massage_msgs::host_clock::monotonic_ns();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  bool confirmed = false;
  while (!confirmed && std::chrono::steady_clock::now() < deadline)
  {
    confirmed = reader->confirm_completion(received_at).success;
    if (!confirmed)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(confirmed);
  EXPECT_EQ(stop_response_ns.load(), 0);
  EXPECT_FALSE(reader->confirm_stop(received_at).success);
  idle = false;
  EXPECT_FALSE(reader->confirm_completion(received_at).success);
  idle = true;
  released = false;
  EXPECT_FALSE(reader->confirm_completion(received_at).success);
  released = true;
  force_enabled = true;
  EXPECT_FALSE(reader->confirm_completion(received_at).success);
  force_enabled = false;
  recovery = true;
  EXPECT_FALSE(reader->confirm_completion(received_at).success);
  recovery = false;
  cached_forever = true;
  EXPECT_FALSE(reader->confirm_completion(received_at).success);
}
