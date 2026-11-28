#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include <atomic>
#include <charconv>
#include <cstdlib>
#include <cmath>
#include <thread>
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "../src/force/native_force_request.hpp"
#include "massage_msgs/host_read_clock.hpp"

using namespace massage_jaka;
using namespace massage_motion;
using namespace std::chrono_literals;

namespace {
template<class Receipt>
void expect_operation_value_unchanged(const Receipt & value, const Receipt & frozen)
{
  SCOPED_TRACE("previous operation return must remain a value after later commands");
  EXPECT_EQ(value.result.success, frozen.result.success);
  EXPECT_EQ(value.result.error, frozen.result.error);
  EXPECT_EQ(value.result.backend_error_code, frozen.result.backend_error_code);
  EXPECT_EQ(value.result.message, frozen.result.message);
  EXPECT_EQ(value.result.status, frozen.result.status);
  EXPECT_EQ(value.result.peak_absolute_wrench, frozen.result.peak_absolute_wrench);
  EXPECT_EQ(value.result.peak_joint_displacement, frozen.result.peak_joint_displacement);
  EXPECT_EQ(value.result.peak_selected_axis_translation, frozen.result.peak_selected_axis_translation);
  EXPECT_EQ(value.evidence.operation, frozen.evidence.operation);
  EXPECT_EQ(value.evidence.delivery, frozen.evidence.delivery);
  EXPECT_EQ(value.evidence.outcome, frozen.evidence.outcome);
  EXPECT_EQ(value.evidence.reason, frozen.evidence.reason);
  EXPECT_EQ(value.evidence.recovery_required, frozen.evidence.recovery_required);
  EXPECT_EQ(value.evidence.command_identity.logical_request_id,
    frozen.evidence.command_identity.logical_request_id);
  EXPECT_EQ(value.evidence.command_identity.target_session_id,
    frozen.evidence.command_identity.target_session_id);
  EXPECT_EQ(value.snapshot.read_batch, frozen.snapshot.read_batch);
  EXPECT_EQ(value.snapshot.feedback_source, frozen.snapshot.feedback_source);
  EXPECT_EQ(value.snapshot.receive_monotonic_ns, frozen.snapshot.receive_monotonic_ns);
  EXPECT_EQ(value.snapshot.used_monotonic_ns, frozen.snapshot.used_monotonic_ns);
  EXPECT_EQ(value.snapshot.response_send_monotonic_ns, frozen.snapshot.response_send_monotonic_ns);
  EXPECT_EQ(value.snapshot.response_send_unix_ns, frozen.snapshot.response_send_unix_ns);
  EXPECT_EQ(value.snapshot.ros_clock_type, frozen.snapshot.ros_clock_type);
  EXPECT_EQ(value.snapshot.mode_valid, frozen.snapshot.mode_valid);
  EXPECT_EQ(value.snapshot.force_enabled, frozen.snapshot.force_enabled);
  EXPECT_EQ(value.snapshot.release_active, frozen.snapshot.release_active);
  EXPECT_EQ(value.snapshot.stop_confirmed, frozen.snapshot.stop_confirmed);
  EXPECT_EQ(value.snapshot.configuration_restored, frozen.snapshot.configuration_restored);
  EXPECT_EQ(value.snapshot.unloaded, frozen.snapshot.unloaded);
  EXPECT_EQ(value.snapshot.separated, frozen.snapshot.separated);
  EXPECT_EQ(value.snapshot.session_id, frozen.snapshot.session_id);
  EXPECT_EQ(value.snapshot.status, frozen.snapshot.status);
  EXPECT_EQ(value.snapshot.wrench, frozen.snapshot.wrench);
  EXPECT_EQ(value.snapshot.joint_names, frozen.snapshot.joint_names);
  EXPECT_EQ(value.snapshot.joint_positions, frozen.snapshot.joint_positions);
  EXPECT_EQ(value.snapshot.wrench_stamp_nanoseconds, frozen.snapshot.wrench_stamp_nanoseconds);
  EXPECT_EQ(value.snapshot.stale, frozen.snapshot.stale);
  const auto same_number = [](double after, double before) {
    if (std::isnan(before)) {
      EXPECT_TRUE(std::isnan(after));
    } else {
      EXPECT_EQ(after, before);
      EXPECT_EQ(std::signbit(after), std::signbit(before));
    }
  };
  for (std::size_t axis = 0; axis < frozen.snapshot.tcp_position.size(); ++axis) {
    same_number(value.snapshot.tcp_position[axis], frozen.snapshot.tcp_position[axis]);
  }
  same_number(value.snapshot.age, frozen.snapshot.age);
  same_number(value.snapshot.tcp_age, frozen.snapshot.tcp_age);
  same_number(value.snapshot.mode_age, frozen.snapshot.mode_age);
}
} // namespace

class NativeForceClientTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const auto domain=jaka::test::isolated_domain();
    if (!rclcpp::ok()) {rclcpp::InitOptions init;init.set_domain_id(domain);rclcpp::init(0,nullptr,init);}
  }
  using Service = massage_msgs::srv::NativeForceControl;
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 3};
  std::thread spin;
  std::shared_ptr<JakaNativeForceController> client;
  rclcpp::Service<Service>::SharedPtr service;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints;
  rclcpp::TimerBase::SharedPtr timer;
  std::atomic<bool> enabled{false}, fail_stop{false}, fail_start_after_enable{false}, stale{false};
  std::atomic<bool> delay_state{false}, delay_start_reply{false};
  std::atomic<int> state_delay_ms{0}, batch_age_ms{0};
  std::atomic<int> state_requests{0};
  std::atomic<int> write_requests{0},backend_problem{0};
  std::atomic<bool> foreign_clock{false}, future_end{false}, unix_jump{false};
  std::atomic<bool> driver_strict_lease_debt{false};
  std::atomic<int> malformed{0};
  uint64_t batch_id{0};
  std::atomic<bool> release{false}, hold_old_state{false}, old_state_captured{false}, deliver_old_state{false};
  std::mutex plant_mutex;
  rclcpp::CallbackGroup::SharedPtr service_group;
  std::atomic<int> starts{0}, stops{0};
  std::atomic<int> commissions{0};
  std::atomic<bool> commissioning_mode_evidence{true};
  double position{0};
  std::atomic<double> batch_joint_position{0};
  std::string owner;
  std::string complete_release_target; // guarded by the existing plant_mutex
  bool release_completed{false};
  std::atomic<bool> delay_complete_reply{false};
  std::atomic<int> completes{0}, completion_state_variant{0};
  massage_msgs::msg::FeedbackReadBatch prior_plant_batch, complete_baseline;

  JakaNativeForceConfig fixture_config;
  void SetUp() override
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("native_force_client_test");
    service_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service = node->create_service<Service>("/test_force", [this](
      Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
      if(request->command==Service::Request::STATE) {
        ++state_requests;
        if(state_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(state_delay_ms.load()));
      } else ++write_requests;
      if (delay_state && request->command==Service::Request::STATE) std::this_thread::sleep_for(150ms);
      std::unique_lock<std::mutex> lock(plant_mutex);
      response->success = true; response->mode_valid = true;
      response->faulted=backend_problem==1;
      response->stopping=backend_problem==2;
      response->recovery_required=backend_problem==3;
      response->sampled_at_unix_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
      if (request->command == Service::Request::START || request->command == Service::Request::COMMISSION) {
        ++starts; enabled = true; owner = request->session_id; release_completed = false;
        if (request->command==Service::Request::COMMISSION) {
          ++commissions;commissioning_mode_evidence=request->mode_switch_confirmed;
        }
        response->success = !fail_start_after_enable;
      } else if (request->command == Service::Request::CONFIGURE) {
        ++starts;
      } else if (request->command == Service::Request::STOP) {
        ++stops; response->success = !fail_stop;
        if (!fail_stop) {enabled = false; owner.clear();}
      } else if (request->command == Service::Request::BEGIN_RELEASE) {
        enabled = false; release = true; release_completed = false;
      } else if (request->command == Service::Request::COMPLETE_RELEASE) {
        ++completes;
        complete_baseline = prior_plant_batch;
        complete_release_target = request->session_id;
        enabled = false; release = false; owner.clear(); release_completed = true;
      }
      response->configuration_restored = release_completed;
      response->unloaded = release_completed;
      response->separated = release_completed;
      response->stop_confirmed = release_completed;
      response->force_control_enabled = enabled; response->session_id = owner;
      response->release_active = release;
      response->force_disabled = !enabled;
      response->recovery_required |= driver_strict_lease_debt && !owner.empty();
      auto &batch=response->read_batch;
      batch.host_id=massage_msgs::host_clock::host_id();
      batch.boot_id=foreign_clock ? "foreign-boot" : massage_msgs::host_clock::boot_id();
      batch.reader_instance_id="service-fixture";batch.feedback_source="state_sdk";
      batch.session_id=owner;batch.batch_id=++batch_id;batch.valid=!stale;batch.mode_valid=batch.joints_valid=true;
      batch.start_monotonic_ns=massage_msgs::host_clock::monotonic_ns()-int64_t(batch_age_ms)*1000000LL;
      batch.end_monotonic_ns=batch.start_monotonic_ns+(future_end ? 1000000000LL : 0);
      batch.start_unix_ns=response->sampled_at_unix_ns+(unix_jump ? -900000000000LL : 0);
      batch.end_unix_ns=batch.start_unix_ns;batch.force_enabled=enabled;
      response->world_wrench={0,0,1,0,0,0};response->tcp_position_mm={0,0,10};
      batch.tcp_raw_mm_rad={0,0,10,0,0,0};
      batch.joint_position_rad.fill(batch_joint_position);
      batch.tool_valid = true; batch.tool_id = 1; batch.user_frame_id = 0;
      batch.force_frame = 0; batch.torque_reference = 1;
      batch.sensor_health_available = batch.sensor_healthy = true;
      batch.robot_state_valid = batch.robot_powered = batch.robot_enabled = true;
      batch.robot_motion_allowed = batch.robot_idle = true;
      batch.signal_names = {"mode", "get_robot_status_simple", "get_motion_status", "get_tcp_position",
        "get_joint_position", "get_ft_ctrl_frame", "get_torque_ref_point", "get_torque_sensor_data",
        "get_program_state", "is_in_drag_mode", "get_tool_id", "get_user_frame_id", "get_tool_data"};
      batch.signal_error_codes.assign(batch.signal_names.size(), 0);
      batch.signal_start_monotonic_ns.assign(batch.signal_names.size(), batch.start_monotonic_ns);
      batch.signal_end_monotonic_ns.assign(batch.signal_names.size(), batch.end_monotonic_ns);
      prior_plant_batch = batch;
      if (release_completed && request->command == Service::Request::STATE) {
        switch (completion_state_variant.load()) {
          case 1: batch.reader_instance_id = "foreign-reader"; break;
          case 2: batch.session_id = response->session_id = "foreign-session"; break;
          case 3: batch = complete_baseline; batch.session_id.clear(); batch.force_enabled = false; break;
          case 4: response->configuration_restored = false; break;
          case 5: response->unloaded = false; break;
          case 6: response->separated = false; break;
          case 7: response->stop_confirmed = false; break;
          case 8: response->faulted = true; break;
          case 9: response->stopping = true; break;
          case 10: batch.tool_id = 2; break;
          case 11: batch.force_frame = 1; break;
          case 12: batch.boot_id = "foreign-boot"; break;
          case 13: response->recovery_required = true; break;
          case 14: batch.tool_tcp_mm_rad[0] = 1; break;
          case 15: batch.torque_reference = 0; break;
          case 16: batch.user_frame_id = 1; break;
          case 17: batch.batch_id = complete_baseline.batch_id; break;
          case 18: batch.sensor_health_available = false; break;
          case 19: batch.sensor_healthy = false; break;
          case 20: batch.sensor_error_code = -3; break;
          case 21: batch.joints_valid = false; break;
          case 22: batch.tool_valid = false; break;
          case 23: batch.robot_state_valid = false; break;
          case 24: batch.signal_error_codes[0] = -4; break;
          case 25: batch.signal_end_monotonic_ns.clear(); break;
          case 26: response->world_wrench[0] = NAN; break;
          case 27: batch.tcp_raw_mm_rad[0] = NAN; break;
          case 28: batch.joint_position_rad[0] = NAN; break;
          case 29: batch.tool_tcp_mm_rad[0] = NAN; break;
          case 30: batch.force_enabled = true; break;
          case 31: response->force_disabled = false; break;
          case 32: batch.robot_idle = false; break;
        }
      }
      if(malformed==1)batch.reader_instance_id.clear();
      if(malformed==2)batch.batch_id=0;
      if(malformed==3)batch.session_id="wrong-session";
      if(malformed==4)batch.feedback_source="wrong-source";
      if(malformed==5)response->mode_valid=false;
      const bool old = request->command == Service::Request::STATE && hold_old_state.exchange(false);
      lock.unlock();
      // The command already took effect. Let STOP cleanup run while its reply
      // is withheld, without introducing an unrelated late START side effect.
      if ((request->command == Service::Request::START || request->command == Service::Request::COMMISSION) && delay_start_reply)
        std::this_thread::sleep_for(350ms);
      if (request->command == Service::Request::COMPLETE_RELEASE && delay_complete_reply)
        std::this_thread::sleep_for(350ms);
      if (old) {
        old_state_captured = true;
        const auto deadline = std::chrono::steady_clock::now() + 80ms;
        while (!deliver_old_state && std::chrono::steady_clock::now() < deadline)
          std::this_thread::sleep_for(1ms);
      }
    }, rmw_qos_profile_services_default, service_group);
    wrench = node->create_publisher<geometry_msgs::msg::WrenchStamped>("/test_wrench", 10);
    joints = node->create_publisher<sensor_msgs::msg::JointState>("/test_joints", 10);
    timer = node->create_wall_timer(10ms, [this] {
      if (stale) return;
      geometry_msgs::msg::WrenchStamped w; w.header.stamp = node->now();
      w.header.frame_id = "world"; w.wrench.force.z = 1.0; wrench->publish(w);
      sensor_msgs::msg::JointState j; j.header.stamp = w.header.stamp;
      j.name = {"joint_1"}; j.position = {position}; joints->publish(j);
    });
    auto &config=fixture_config;
    config.service = "/test_force"; config.wrench_topic = "/test_wrench";
    config.wrench_frame = "world"; config.joint_topic = "/test_joints";
    config.damping[2] = 10; config.compliance_speed_mm_s = 1;
    config.approach_speed_mm_s = 2; config.angular_speed_rad_s = .1;
    config.service_timeout = .15; config.feedback_timeout = .1;
    jaka::test::require_graph(node,{"native_force_client_test"},{{"/test_force","native_force_client_test"}},
      {{"/test_wrench","native_force_client_test"},{"/test_joints","native_force_client_test"}});
    client = std::make_shared<JakaNativeForceController>(node, config);
    executor.add_node(node); spin = std::thread([this] {executor.spin();});
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (client->feedback().stale && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(10ms);
    ASSERT_FALSE(client->feedback().stale);
  }
  void TearDown() override
  {
    executor.cancel(); if (spin.joinable()) spin.join();
    executor.remove_node(node); client.reset(); timer.reset(); service.reset();
    wrench.reset(); joints.reset(); service_group.reset(); node.reset();
  }
  ComplianceRequest request()
  {
    ComplianceRequest r; r.request_id = "force_client";
    r.enabled_axes[2] = true; r.target_wrench[2] = -1;
    r.max_absolute_wrench = {5,5,5,1,1,1};
    r.max_joint_displacement = .2; r.max_linear_displacement = .01; r.timeout = 3;
    return r;
  }
  ComplianceRequest strict_request()
  {
    auto r=request(); r.require_release_confirmation=r.mode_switch_confirmed=r.sensor_frame_confirmed=true;
    r.expected_tool_id=1;r.surface_position={0,0,0};r.minimum_release_clearance=.002;
    r.maximum_press_depth=.004;r.maximum_lateral_displacement=.002;r.maximum_release_distance=.02;
    r.release_speed=.001;r.release_acceleration=.005;r.release_force_threshold=.5;
    r.release_torque_threshold=.1;r.release_confirmation_duration=.01;r.release_timeout=1;
    r.feedback_timeout=.1;r.compressive_force_sign=1;r.maximum_sensor_wrench={5,5,5,1,1,1};
    return r;
  }
  ComplianceRequest commissioning_request()
  {
    auto r=strict_request();r.mode_switch_confirmed=false;
    r.max_joint_displacement=.04;r.maximum_press_depth=.002;
    r.maximum_lateral_displacement=.001;r.maximum_release_distance=.012;
    r.release_confirmation_duration=.3;return r;
  }
};

TEST_F(NativeForceClientTest, ReadOnlyIdleReportsBackendFaultAndClosesWithoutWrites)
{
  EXPECT_EQ(write_requests,0);
  for(int problem:{1,2,3}) {
    backend_problem=problem;
    auto until=std::chrono::steady_clock::now()+1s;
    while(client->feedback().status!=ComplianceStatus::kFault && std::chrono::steady_clock::now()<until)
      std::this_thread::sleep_for(2ms);
    EXPECT_EQ(client->feedback().status,ComplianceStatus::kFault);
    backend_problem=0;until=std::chrono::steady_clock::now()+1s;
    while(client->feedback().status==ComplianceStatus::kFault && std::chrono::steady_clock::now()<until)
      std::this_thread::sleep_for(2ms);
    EXPECT_NE(client->feedback().status,ComplianceStatus::kFault);
  }
  client.reset(); // destructor must only cancel polling, including on a rejected probe
  EXPECT_EQ(write_requests,0);EXPECT_EQ(starts,0);EXPECT_EQ(stops,0);
}

TEST_F(NativeForceClientTest, CommissioningUsesDistinctCommandWithoutInventingModeEvidence)
{
  const auto r=commissioning_request();
  EXPECT_FALSE(client->start(r).result.success);EXPECT_FALSE(client->configure(r).result.success);
  EXPECT_EQ(starts,0);
  const auto commissioned = client->commission(r);
  EXPECT_TRUE(commissioned.result.success);
  EXPECT_EQ(commissions,1);EXPECT_FALSE(commissioning_mode_evidence);
  EXPECT_EQ(commissioned.evidence.operation,"COMMISSION");
  EXPECT_FALSE(r.mode_switch_confirmed);EXPECT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, CommissioningRejectsLargeForceAndCanceledRequestWithoutSending)
{
  auto r=commissioning_request();r.target_wrench[2]=-10;
  EXPECT_FALSE(client->commission(r).result.success);EXPECT_EQ(starts,0);
  r=commissioning_request();r.cancellation=std::make_shared<ExecutionCancellation>();
  r.cancellation->cancel();EXPECT_FALSE(client->commission(r).result.success);EXPECT_EQ(starts,0);
}

TEST_F(NativeForceClientTest, CommissioningUnknownEnableReplyRetainsRecoveryWithoutReplay)
{
  delay_start_reply=true;fail_stop=true;
  const auto result=client->commission(commissioning_request());
  EXPECT_FALSE(result.result.success);EXPECT_EQ(commissions,1);
  EXPECT_EQ(result.evidence.delivery,CommandDelivery::kUnknown);
  EXPECT_FALSE(client->session_id().empty());
  EXPECT_FALSE(client->commission(commissioning_request()).result.success);EXPECT_EQ(commissions,1);
  fail_stop=false;delay_start_reply=false;ASSERT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, StrictLatchesChangedClockAndRejectsFutureEndWhileUnixJumpStaysValid)
{
  ASSERT_TRUE(client->start(strict_request()).result.success);
  unix_jump=true;
  std::this_thread::sleep_for(70ms);
  auto sample=client->feedback();
  EXPECT_FALSE(sample.stale);EXPECT_GE(sample.age,0);EXPECT_LT(sample.age,.1);
  EXPECT_EQ(sample.joint_positions.size(),6U);
  unix_jump=false;future_end=true;
  std::this_thread::sleep_for(70ms);
  EXPECT_TRUE(client->feedback().stale);
  future_end=false;foreign_clock=true;
  std::this_thread::sleep_for(70ms);
  sample=client->feedback();
  EXPECT_TRUE(sample.stale);EXPECT_EQ(sample.feedback_source,"state_sdk");
  foreign_clock=false;std::this_thread::sleep_for(70ms);
  EXPECT_TRUE(client->feedback().stale); // A later original identity cannot clear the latch.
  ASSERT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, StrictRejectsMalformedBatchWithoutFallback)
{
  ASSERT_TRUE(client->start(strict_request()).result.success);
  for(int value=1;value<=5;++value) {
    malformed=value;std::this_thread::sleep_for(70ms);
    const auto sample=client->feedback();EXPECT_TRUE(sample.stale)<<value;
    EXPECT_EQ(sample.feedback_source,"state_sdk");
  }
  malformed=0;ASSERT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, StrictJointLimitUsesAlignedStateBaseline)
{
  // Topic still says zero. The coherent STATE batch is the accepted baseline.
  batch_joint_position=1.0;std::this_thread::sleep_for(70ms);
  ASSERT_FALSE(client->feedback().stale);
  ASSERT_TRUE(client->start(strict_request()).result.success);
  EXPECT_NE(client->feedback().status,ComplianceStatus::kFault);
  batch_joint_position=1.3;std::this_thread::sleep_for(70ms);
  EXPECT_EQ(client->feedback().status,ComplianceStatus::kFault);
  ASSERT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, NativeModeNeverClaimsStreamingCapability)
{
  EXPECT_FALSE(client->capabilities().reference_tracking);
  EXPECT_TRUE(client->capabilities().force_target_management);
  EXPECT_FALSE(client->update_reference({}));
  EXPECT_EQ(client->update_reference_with_result({}).result.error, ComplianceError::kUnsupportedOperation);
  ASSERT_TRUE(client->start(request()).result.success); EXPECT_EQ(starts, 1);
  EXPECT_EQ(client->feedback().status, ComplianceStatus::kActive);
  const auto blocked_reset = client->reset_with_result();
  EXPECT_FALSE(blocked_reset.result.success);
  EXPECT_NE(blocked_reset.result.message.find("force_client"), std::string::npos);
  ASSERT_TRUE(client->stop().result.success);
  EXPECT_TRUE(client->session_id().empty()); EXPECT_TRUE(client->reset());
}

TEST_F(NativeForceClientTest, ConfigureOnlyNeverEnablesOrRetainsIdentity)
{
  const auto result = client->configure(request());
  ASSERT_TRUE(result.result.success);
  EXPECT_EQ(starts, 1);
  EXPECT_FALSE(enabled);
  EXPECT_TRUE(client->session_id().empty());
  EXPECT_EQ(client->status(), ComplianceStatus::kStopped);
  const auto & evidence = result.evidence;
  EXPECT_EQ(evidence.operation, "CONFIGURE");
  EXPECT_EQ(evidence.delivery, CommandDelivery::kReplyReceived);
  EXPECT_EQ(evidence.outcome, CommandOutcome::kSucceeded);
  EXPECT_FALSE(evidence.recovery_required);
  ASSERT_TRUE(evidence.command_identity.logical_request_id.has_value());
  EXPECT_EQ(*evidence.command_identity.logical_request_id, "force_client");
  ASSERT_TRUE(evidence.command_identity.target_session_id.has_value());
  EXPECT_EQ(*evidence.command_identity.target_session_id, "force_client");
  EXPECT_TRUE(result.snapshot.mode_valid);
  EXPECT_FALSE(result.snapshot.force_enabled);
  EXPECT_TRUE(result.snapshot.session_id.empty());
  EXPECT_TRUE(client->reset());
}

TEST_F(NativeForceClientTest, FailedEnableResponseStillTriggersCleanup)
{
  fail_start_after_enable = true;
  const auto started = client->start(request());
  EXPECT_FALSE(started.result.success);
  EXPECT_GE(stops, 1); EXPECT_FALSE(enabled); EXPECT_TRUE(client->session_id().empty());
  const auto & evidence = started.evidence;
  EXPECT_EQ(evidence.operation, "START"); // cleanup must not overwrite the failed operation
  EXPECT_EQ(evidence.outcome, CommandOutcome::kFailed);
  EXPECT_FALSE(evidence.recovery_required);
}

TEST_F(NativeForceClientTest, FailedCleanupRetainsIdentityAndBlocksReset)
{
  ASSERT_TRUE(client->start(request()).result.success); fail_stop = true;
  EXPECT_FALSE(client->stop().result.success); EXPECT_TRUE(enabled);
  EXPECT_EQ(client->session_id(), "force_client"); EXPECT_FALSE(client->reset());
  fail_stop = false; EXPECT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, StaleWrenchAndLostModeAreNotHealthyFeedback)
{
  ASSERT_TRUE(client->start(request()).result.success); enabled = false;
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(client->feedback().status, ComplianceStatus::kFault);
  enabled = true; stale = true; std::this_thread::sleep_for(150ms);
  EXPECT_TRUE(client->feedback().stale); EXPECT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, FeedbackNeverWaitsForDelayedStateService)
{
 ASSERT_TRUE(client->start(request()).result.success);delay_state=true;
 std::this_thread::sleep_for(30ms);
 const auto began=std::chrono::steady_clock::now();
 for (int i=0;i<50;++i) (void)client->feedback();
 EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count(),.1);
 delay_state=false;
}

TEST_F(NativeForceClientTest, PreReleaseStateReplyCannotReenableReportedMode)
{
  ASSERT_TRUE(client->start(request()).result.success);
  hold_old_state = true;
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (!old_state_captured && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(1ms);
  ASSERT_TRUE(old_state_captured);
  ASSERT_TRUE(client->begin_release().result.success);
  deliver_old_state = true;
  for (int i = 0; i < 65; ++i) {
    const auto sample = client->feedback();
    EXPECT_FALSE(sample.force_enabled) << "old STATE rolled mode back at sample " << i;
    EXPECT_TRUE(sample.release_active);
    EXPECT_EQ(sample.session_id, "force_client");
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(client->stop().result.success);
}

TEST_F(NativeForceClientTest, InvalidStrictRequestDoesNotStartOrAcquireSession)
{
  auto strict = request();
  strict.require_release_confirmation = true;
  const auto result = client->start(strict);
  EXPECT_FALSE(result.result.success);
  EXPECT_EQ(result.result.error, ComplianceError::kInvalidRequest);
  EXPECT_NE(result.result.message.find("mode_switch_confirmed"), std::string::npos);
  EXPECT_EQ(starts, 0);
  EXPECT_TRUE(client->session_id().empty());
}

TEST(NativeForceRequestMapping, CommandsShareFieldsAndKeepUnitsAndBoundsSeparate)
{
  using Service = JakaNativeForceController::Service;
  ComplianceRequest request;
  request.request_id = "mapping";
  request.max_absolute_wrench = {11, 12, 13, 1, 2, 3};
  request.maximum_sensor_wrench = {21, 22, 23, 4, 5, 6};
  request.max_linear_displacement = .034;
  request.surface_position = {.101, -.202, .303};
  request.surface_uncertainty = .001;
  request.minimum_release_clearance = .002;
  request.maximum_press_depth = .003;
  request.maximum_lateral_displacement = .004;
  request.maximum_release_distance = .005;
  request.release_speed = .006;
  request.release_acceleration = .007;
  request.release_force_threshold = .8;
  request.release_torque_threshold = .9;
  request.release_confirmation_duration = 1.2;
  request.release_timeout = 2.3;
  request.feedback_timeout = .15;
  request.require_release_confirmation = true;
  request.mode_switch_confirmed = request.sensor_frame_confirmed = true;
  request.expected_tool_id = 7;
  request.compressive_force_sign = -1;
  request.enabled_axes[2] = true;
  request.target_wrench[2] = -10;
  request.timeout = 9;
  JakaNativeForceConfig config;
  config.damping[2] = 14;
  config.rebound[2] = 15;
  config.compliance_speed_mm_s = 16;
  config.approach_speed_mm_s = 17;
  config.angular_speed_rad_s = .18;
  auto configure = detail::make_native_force_request(request, config, Service::Request::CONFIGURE);
  const auto start = detail::make_native_force_request(request, config, Service::Request::START);
  EXPECT_EQ(configure.command, Service::Request::CONFIGURE);
  configure.command = Service::Request::START;
  EXPECT_EQ(configure, start);
  EXPECT_EQ(start.session_id, "mapping");
  EXPECT_EQ(start.frame, 1);
  EXPECT_EQ(start.enabled_axes, request.enabled_axes);
  EXPECT_EQ(start.target_wrench, request.target_wrench);
  EXPECT_EQ(start.damping, config.damping);
  EXPECT_EQ(start.rebound, config.rebound);
  EXPECT_EQ(start.maximum_world_wrench, request.max_absolute_wrench);
  EXPECT_EQ(start.maximum_absolute_wrench, request.maximum_sensor_wrench);
  EXPECT_DOUBLE_EQ(start.maximum_displacement_mm, 34);
  const std::array<double, 3> position_mm{101, -202, 303};
  EXPECT_EQ(start.surface_position_mm, position_mm);
  EXPECT_DOUBLE_EQ(start.surface_uncertainty_mm, 1);
  EXPECT_DOUBLE_EQ(start.minimum_release_clearance_mm, 2);
  EXPECT_DOUBLE_EQ(start.maximum_press_depth_mm, 3);
  EXPECT_DOUBLE_EQ(start.maximum_lateral_displacement_mm, 4);
  EXPECT_DOUBLE_EQ(start.maximum_release_distance_mm, 5);
  EXPECT_DOUBLE_EQ(start.release_speed_mm_s, 6);
  EXPECT_DOUBLE_EQ(start.release_acceleration_mm_s2, 7);
  EXPECT_DOUBLE_EQ(start.compliance_speed_mm_s, 16);
  EXPECT_DOUBLE_EQ(start.approach_speed_mm_s, 17);
  EXPECT_DOUBLE_EQ(start.compliance_angular_speed_rad_s, .18);
  EXPECT_DOUBLE_EQ(start.approach_angular_speed_rad_s, .18);
  EXPECT_DOUBLE_EQ(start.release_force_threshold, .8);
  EXPECT_DOUBLE_EQ(start.release_torque_threshold, .9);
  EXPECT_DOUBLE_EQ(start.release_confirmation_duration, 1.2);
  EXPECT_DOUBLE_EQ(start.release_timeout, 2.3);
  EXPECT_DOUBLE_EQ(start.feedback_timeout, .15);
  EXPECT_DOUBLE_EQ(start.timeout, 9);
  EXPECT_TRUE(start.require_release_confirmation);
  EXPECT_TRUE(start.mode_switch_confirmed);
  EXPECT_TRUE(start.sensor_frame_confirmed);
  EXPECT_EQ(start.expected_tool_id, 7);
  EXPECT_EQ(start.compressive_force_sign, -1);
  request.require_release_confirmation = false;
  EXPECT_EQ(detail::make_native_force_request(request, config, Service::Request::START).maximum_absolute_wrench,
            request.max_absolute_wrench);
}

TEST_F(NativeForceClientTest, RejectedCommandKeepsExistingRecoveryResponsibility)
{
  auto invalid = request();
  invalid.request_id = "rejected-before-send";
  invalid.timeout = -1;
  const auto invalid_result = client->start(invalid);
  EXPECT_FALSE(invalid_result.result.success);
  EXPECT_EQ(invalid_result.evidence.delivery, CommandDelivery::kNotSent);
  EXPECT_EQ(invalid_result.evidence.outcome, CommandOutcome::kRejected);
  EXPECT_FALSE(invalid_result.evidence.recovery_required);
  EXPECT_FALSE(invalid_result.evidence.reason.empty());
  ASSERT_TRUE(invalid_result.evidence.command_identity.logical_request_id.has_value());
  EXPECT_EQ(*invalid_result.evidence.command_identity.logical_request_id, invalid.request_id);
  EXPECT_FALSE(invalid_result.evidence.command_identity.target_session_id.has_value());
  EXPECT_EQ(starts, 0);
  const auto active = client->start(request());
  ASSERT_TRUE(active.result.success);
  const auto frozen_active = active;

  auto next_configure = request();
  next_configure.request_id = "new-configure-request";
  const auto rejected_configure = client->configure(next_configure);
  EXPECT_FALSE(rejected_configure.result.success);
  EXPECT_EQ(rejected_configure.evidence.operation, "CONFIGURE");
  EXPECT_EQ(rejected_configure.evidence.delivery, CommandDelivery::kNotSent);
  EXPECT_EQ(rejected_configure.evidence.outcome, CommandOutcome::kRejected);
  EXPECT_TRUE(rejected_configure.evidence.recovery_required);
  ASSERT_TRUE(rejected_configure.evidence.command_identity.logical_request_id.has_value());
  EXPECT_EQ(*rejected_configure.evidence.command_identity.logical_request_id, next_configure.request_id);
  EXPECT_FALSE(rejected_configure.evidence.command_identity.target_session_id.has_value());
  EXPECT_EQ(rejected_configure.snapshot.session_id, "force_client"); // observation, not this command's target
  EXPECT_EQ(starts, 1);

  auto next_start = request();
  next_start.request_id = "new-start-request";
  const auto rejected_start = client->start(next_start);
  EXPECT_FALSE(rejected_start.result.success);
  EXPECT_TRUE(rejected_start.evidence.recovery_required);
  EXPECT_EQ(rejected_start.evidence.delivery, CommandDelivery::kNotSent);
  EXPECT_EQ(rejected_start.evidence.outcome, CommandOutcome::kRejected);
  ASSERT_TRUE(rejected_start.evidence.command_identity.logical_request_id.has_value());
  EXPECT_EQ(*rejected_start.evidence.command_identity.logical_request_id, next_start.request_id);
  EXPECT_FALSE(rejected_start.evidence.command_identity.target_session_id.has_value());
  EXPECT_EQ(starts, 1);
  ASSERT_TRUE(client->stop().result.success);
  expect_operation_value_unchanged(active, frozen_active);
}

TEST_F(NativeForceClientTest, MissingServiceReportsNotSentAndRetainsCleanupResponsibility)
{
  JakaNativeForceConfig config;
  config.service = "/test_force_unavailable";
  config.wrench_topic = "/test_wrench";
  config.wrench_frame = "world";
  config.joint_topic = "/test_joints";
  config.service_timeout = .05;
  config.feedback_timeout = .1;
  JakaNativeForceController unavailable(node, config);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (unavailable.feedback().stale && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(10ms);
  ASSERT_FALSE(unavailable.feedback().stale);
  const auto result = unavailable.start(request());
  EXPECT_FALSE(result.result.success);
  const auto & evidence = result.evidence;
  EXPECT_EQ(evidence.operation, "START");
  EXPECT_EQ(evidence.delivery, CommandDelivery::kNotSent);
  EXPECT_EQ(evidence.outcome, CommandOutcome::kNotAttempted);
  EXPECT_NE(evidence.reason.find("not sent"), std::string::npos);
  EXPECT_TRUE(evidence.recovery_required); // preserve the existing conservative lease latch
  EXPECT_FALSE(unavailable.reset());
  EXPECT_EQ(starts, 0);
}

TEST_F(NativeForceClientTest, LostStartReplyKeepsUnknownOutcomeAfterSuccessfulCleanup)
{
  delay_start_reply = true;
  const auto result = client->start(request());
  ASSERT_FALSE(result.result.success);
  EXPECT_EQ(starts, 1);
  EXPECT_GE(stops, 1);
  EXPECT_FALSE(enabled);
  const auto & evidence = result.evidence;
  EXPECT_EQ(evidence.operation, "START");
  EXPECT_EQ(evidence.delivery, CommandDelivery::kUnknown);
  EXPECT_EQ(evidence.outcome, CommandOutcome::kUnknown);
  EXPECT_NE(evidence.reason.find("timed out"), std::string::npos);
  EXPECT_FALSE(evidence.recovery_required);
  ASSERT_TRUE(evidence.command_identity.logical_request_id.has_value());
  EXPECT_EQ(*evidence.command_identity.logical_request_id, "force_client");
  ASSERT_TRUE(evidence.command_identity.target_session_id.has_value());
  EXPECT_EQ(*evidence.command_identity.target_session_id, "force_client");
  EXPECT_TRUE(result.snapshot.mode_valid);
  EXPECT_FALSE(result.snapshot.force_enabled);
  EXPECT_TRUE(result.snapshot.session_id.empty());
  const auto frozen = result;
  const auto explicit_stop = client->stop();
  EXPECT_TRUE(explicit_stop.result.success);
  EXPECT_EQ(explicit_stop.evidence.operation, "STOP");
  EXPECT_EQ(explicit_stop.evidence.delivery, CommandDelivery::kNotSent);
  EXPECT_EQ(explicit_stop.evidence.outcome, CommandOutcome::kNotAttempted);
  EXPECT_FALSE(explicit_stop.evidence.command_identity.logical_request_id.has_value());
  EXPECT_FALSE(explicit_stop.evidence.command_identity.target_session_id.has_value());
  expect_operation_value_unchanged(result, frozen);
}

TEST_F(NativeForceClientTest, CompleteReleaseRetainsOriginalTargetAfterSnapshotClearsSession)
{
  const auto started = client->start(strict_request());
  ASSERT_TRUE(started.result.success);
  const auto frozen_start = started;
  const auto releasing = client->begin_release();
  ASSERT_TRUE(releasing.result.success);
  const auto completed = client->complete_release();
  ASSERT_TRUE(completed.result.success) << completed.result.message;
  EXPECT_EQ(completed.evidence.operation, "COMPLETE_RELEASE");
  EXPECT_EQ(completed.evidence.delivery, CommandDelivery::kReplyReceived);
  EXPECT_EQ(completed.evidence.outcome, CommandOutcome::kSucceeded);
  EXPECT_FALSE(completed.evidence.recovery_required);
  ASSERT_TRUE(completed.evidence.command_identity.target_session_id.has_value());
  {
    std::lock_guard<std::mutex> lock(plant_mutex);
    EXPECT_EQ(complete_release_target, "force_client");
    EXPECT_EQ(*completed.evidence.command_identity.target_session_id, complete_release_target);
  }
  EXPECT_TRUE(completed.snapshot.mode_valid);
  EXPECT_FALSE(completed.snapshot.force_enabled);
  EXPECT_FALSE(completed.snapshot.release_active);
  EXPECT_TRUE(completed.snapshot.configuration_restored);
  EXPECT_TRUE(completed.snapshot.unloaded);
  EXPECT_TRUE(completed.snapshot.separated);
  EXPECT_TRUE(completed.snapshot.session_id.empty());
  expect_operation_value_unchanged(started, frozen_start);
}

TEST_F(NativeForceClientTest, UnifiedStateWaitDoesNotRenewOldBatchOrBlockStop)
{
  client.reset();fixture_config.feedback_timeout=massage_msgs::FeedbackTimingPolicy::control_seconds;
  client=std::make_shared<JakaNativeForceController>(node,fixture_config);
  const auto ready=std::chrono::steady_clock::now()+1s;
  while(client->feedback().stale && std::chrono::steady_clock::now()<ready)std::this_thread::sleep_for(2ms);
  ASSERT_FALSE(client->feedback().stale);
  ASSERT_TRUE(client->start(request()).result.success);
  state_delay_ms=180;batch_age_ms=201;
  const auto initial_batch=client->feedback().read_batch.batch_id;
  const auto deadline=std::chrono::steady_clock::now()+1s;
  // A request counter marks entry, not response adoption. Wait for the returned
  // batch itself; an in-flight pre-test STATE can otherwise satisfy the counter.
  while(std::chrono::steady_clock::now()<deadline) {
    const auto f=client->feedback();
    if(f.read_batch.batch_id>initial_batch && f.stale)break;
    std::this_thread::sleep_for(2ms);
  }
  ASSERT_GT(client->feedback().read_batch.batch_id,initial_batch);
  EXPECT_TRUE(client->feedback().stale); // reply time cannot reset batch source time.
  batch_age_ms=0;
  const auto fresh_deadline=std::chrono::steady_clock::now()+500ms;
  while(client->feedback().stale && std::chrono::steady_clock::now()<fresh_deadline)std::this_thread::sleep_for(2ms);
  EXPECT_FALSE(client->feedback().stale); // same response delay, genuinely new read.
  const int before_stop=state_requests;
  const auto pending_deadline=std::chrono::steady_clock::now()+500ms;
  while(state_requests<=before_stop && std::chrono::steady_clock::now()<pending_deadline)std::this_thread::sleep_for(1ms);
  ASSERT_GT(state_requests,before_stop);
  const auto stop_at=std::chrono::steady_clock::now();
  ASSERT_TRUE(client->stop().result.success);
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-stop_at).count(),.150);
  state_delay_ms=0;
}

TEST_F(NativeForceClientTest, OwnStrictLeaseDebtIsActiveButForeignRecoveryStillFaults)
{
  driver_strict_lease_debt = true; // Driver STATE: every strict lease has release responsibility.
  ASSERT_TRUE(client->start(strict_request()).result.success);
  const auto until = std::chrono::steady_clock::now() + 200ms;
  while ((client->feedback().stale || client->feedback().read_batch.batch_id == 0) &&
         std::chrono::steady_clock::now() < until)
    std::this_thread::sleep_for(1ms);
  const auto active = client->feedback();
  EXPECT_FALSE(active.stale);
  EXPECT_EQ(active.status, ComplianceStatus::kActive);
  EXPECT_TRUE(active.force_enabled);
  EXPECT_EQ(active.session_id, "force_client");
  ASSERT_TRUE(client->begin_release().result.success);
  const auto releasing = client->feedback();
  EXPECT_TRUE(releasing.release_active);
  EXPECT_NE(releasing.status, ComplianceStatus::kFault);
  ASSERT_TRUE(client->complete_release().result.success);
  backend_problem = 3; // Unowned recovery after lease cleared is a fault.
  const auto fault_deadline = std::chrono::steady_clock::now() + 200ms;
  while (client->feedback().status != ComplianceStatus::kFault &&
         std::chrono::steady_clock::now() < fault_deadline)
    std::this_thread::sleep_for(1ms);
  EXPECT_EQ(client->feedback().status, ComplianceStatus::kFault);
}

TEST_F(NativeForceClientTest, UnknownCompleteIsReconciledOnlyByFreshCanonicalStateWithoutReplay)
{
  ASSERT_TRUE(client->start(strict_request()).result.success);
  ASSERT_TRUE(client->begin_release().result.success);
  delay_complete_reply = true;
  const auto completed = client->complete_release();
  const auto frozen = completed;
  ASSERT_FALSE(completed.result.success);
  ASSERT_EQ(completed.evidence.delivery, CommandDelivery::kUnknown);
  ASSERT_EQ(completed.evidence.outcome, CommandOutcome::kUnknown);
  ASSERT_TRUE(completed.evidence.command_identity.target_session_id.has_value());
  EXPECT_EQ(*completed.evidence.command_identity.target_session_id, "force_client");
  const auto until = std::chrono::steady_clock::now() + 500ms;
  while (!client->session_id().empty() && std::chrono::steady_clock::now() < until)
    std::this_thread::sleep_for(2ms);
  EXPECT_TRUE(client->session_id().empty());
  const auto sample = client->feedback();
  EXPECT_FALSE(sample.stale);
  EXPECT_TRUE(sample.mode_valid);
  EXPECT_FALSE(sample.force_enabled);
  EXPECT_TRUE(sample.stop_confirmed && sample.configuration_restored && sample.unloaded && sample.separated);
  EXPECT_EQ(sample.status, ComplianceStatus::kStopped);
  EXPECT_EQ(completes, 1);
  EXPECT_EQ(stops, 0);
  expect_operation_value_unchanged(completed, frozen);
}

TEST_F(NativeForceClientTest, UnknownCompleteRejectsForeignOldAndIncompleteCanonicalProof)
{
  // A new local object/strict session is used for every negative proof; no command is replayed.
  for (int variant = 1; variant <= 32; ++variant) {
    SCOPED_TRACE(variant);
    client.reset();
    {
      std::lock_guard<std::mutex> lock(plant_mutex);
      enabled = false; release = false; release_completed = false; owner.clear();
    }
    completion_state_variant = 0;
    client = std::make_shared<JakaNativeForceController>(node, fixture_config);
    const auto ready = std::chrono::steady_clock::now() + 300ms;
    while (client->feedback().stale && std::chrono::steady_clock::now() < ready)
      std::this_thread::sleep_for(2ms);
    ASSERT_TRUE(client->start(strict_request()).result.success);
    ASSERT_TRUE(client->begin_release().result.success);
    completion_state_variant = variant;
    delay_complete_reply = true;
    const auto complete_count = completes.load();
    const auto stop_count = stops.load();
    const auto completed = client->complete_release();
    const auto frozen = completed;
    ASSERT_EQ(completed.evidence.outcome, CommandOutcome::kUnknown);
    std::this_thread::sleep_for(80ms);
    EXPECT_EQ(client->session_id(), "force_client");
    EXPECT_EQ(completes, complete_count+1);
    EXPECT_EQ(stops, stop_count);
    expect_operation_value_unchanged(completed, frozen);
    // Do not reset the fake while a deliberately withheld service callback is still active.
    std::this_thread::sleep_for(130ms);
  }
}

TEST_F(NativeForceClientTest, EmptyCanonicalReleaseFlagsWithoutCompleteAttemptCannotClearOwnedSession)
{
  ASSERT_TRUE(client->start(strict_request()).result.success);
  ASSERT_TRUE(client->begin_release().result.success);
  {
    std::lock_guard<std::mutex> lock(plant_mutex);
    enabled = false; release = false; release_completed = true; owner.clear();
  }
  std::this_thread::sleep_for(80ms);
  EXPECT_EQ(client->session_id(), "force_client");
  EXPECT_TRUE(client->feedback().stale);
  EXPECT_EQ(completes, 0);
  EXPECT_EQ(stops, 0);
}

TEST_F(NativeForceClientTest, UnknownCompleteProofCannotCrossLaterModeWriteGeneration)
{
  ASSERT_TRUE(client->start(strict_request()).result.success);
  ASSERT_TRUE(client->begin_release().result.success);
  completion_state_variant = 4; // Keep local debt until a later explicit command.
  delay_complete_reply = true;
  const auto completed = client->complete_release();
  const auto frozen = completed;
  ASSERT_EQ(completed.evidence.outcome, CommandOutcome::kUnknown);
  ASSERT_EQ(client->session_id(), "force_client");
  // The explicit new BEGIN changes generation. Its reply does not match the old owner.
  EXPECT_FALSE(client->begin_release().result.success);
  {
    std::lock_guard<std::mutex> lock(plant_mutex);
    enabled = false; release = false; release_completed = true; owner.clear();
  }
  completion_state_variant = 0;
  std::this_thread::sleep_for(80ms);
  EXPECT_EQ(client->session_id(), "force_client");
  EXPECT_EQ(completes, 1);
  EXPECT_EQ(stops, 0);
  expect_operation_value_unchanged(completed, frozen);
}

TEST_F(NativeForceClientTest, UnknownCompleteDoesNotHideTransientForeignReaderDuringAdoption)
{
  ASSERT_TRUE(client->start(strict_request()).result.success);
  ASSERT_TRUE(client->begin_release().result.success);
  completion_state_variant = 1;
  delay_complete_reply = true;
  const auto completed = client->complete_release();
  const auto frozen = completed;
  ASSERT_EQ(completed.evidence.outcome, CommandOutcome::kUnknown);
  std::this_thread::sleep_for(80ms);
  ASSERT_EQ(client->feedback().read_batch.reader_instance_id, "foreign-reader");
  completion_state_variant = 0;
  std::this_thread::sleep_for(80ms);
  EXPECT_EQ(client->session_id(), "force_client");
  EXPECT_EQ(client->feedback().status, ComplianceStatus::kFault);
  EXPECT_EQ(completes, 1);
  EXPECT_EQ(stops, 0);
  expect_operation_value_unchanged(completed, frozen);
}
