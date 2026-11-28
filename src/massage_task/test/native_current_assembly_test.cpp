// Cross-layer software assembly: the production ROS force client and current
// backend/runner talk only to this local fake service. No SDK/driver is created.
#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include "current_technique_test_support.hpp"
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/current_native_backend.hpp"
#include <mutex>
#include <optional>
#include <thread>

namespace
{
using namespace std::chrono_literals;
using namespace massage_task;
using namespace massage_motion;
using Service = massage_msgs::srv::NativeForceControl;

// All positions, forces and durations below are synthetic software test inputs.
// The service deliberately reports normal strict lease recovery_required=true;
// it never replaces the production ROS force adapter with a FakeCompliance.
struct Plant
{
  std::mutex mutex;
  geometry_msgs::msg::PoseStamped pose;
  std::string session;
  bool force_enabled{false}, release_active{false}, configuration_restored{true};
  bool release_motion_complete{false}, fail_begin{false};
  std::uint64_t batch{0U}, completed_batch{0U};
  std::size_t starts{0U}, begins{0U}, completes{0U}, stops{0U}, post_complete_reads{0U};
  std::vector<std::uint8_t> commands;
  std::optional<Service::Request> last_start_request;
  Plant()
  {
    pose.header.frame_id = "world";
    pose.pose.orientation.w = 1.0;
    pose.pose.position.z = 0.02;
  }
  void command(const Service::Request &request, Service::Response &response)
  {
    std::lock_guard<std::mutex> lock(mutex);
    commands.push_back(request.command);
    response.success = true;
    response.message = "isolated synthetic native-force service";
    if (request.command == Service::Request::START)
    {
      ++starts;
      last_start_request = request;
      session = request.session_id;
      force_enabled = true;
      release_active = false;
      configuration_restored = false;
      release_motion_complete = false;
    }
    else if (request.command == Service::Request::STOP)
    {
      ++stops;
      // A strict STOP disables force but retains the original release debt.
      force_enabled = false;
    }
    else if (request.command == Service::Request::BEGIN_RELEASE)
    {
      ++begins;
      if (fail_begin || session.empty() || request.session_id != session)
      {
        response.success = false;
        response.error_code = -31;
        response.message = "synthetic BEGIN_RELEASE rejection; original lease retained";
      }
      else
      {
        force_enabled = false;
        release_active = true;
      }
    }
    else if (request.command == Service::Request::COMPLETE_RELEASE)
    {
      ++completes;
      if (!release_active || !release_motion_complete || request.session_id != session)
      {
        response.success = false;
        response.error_code = -32;
      }
      else
      {
        force_enabled = false;
        release_active = false;
        configuration_restored = true;
        session.clear();
      }
    }
    const auto monotonic = massage_msgs::host_clock::monotonic_ns();
    const auto unix_ns = massage_msgs::host_clock::unix_ns();
    auto &b = response.read_batch;
    b.valid = b.mode_valid = b.joints_valid = b.tool_valid = true;
    b.sensor_health_available = b.sensor_healthy = true;
    b.sensor_status = 7;  // Explicit fixture health classification, no vendor-code claim.
    b.sensor_error_code = 0;
    b.sensor_health_reason = "fixture status 7 explicitly classified healthy";
    b.robot_state_valid = b.robot_powered = b.robot_enabled = true;
    b.robot_motion_allowed = b.robot_idle = true;
    b.feedback_source = "state_sdk";
    b.host_id = massage_msgs::host_clock::host_id();
    b.boot_id = massage_msgs::host_clock::boot_id();
    b.reader_instance_id = "native_current_assembly_reader";
    b.batch_id = ++batch;
    b.start_monotonic_ns = b.end_monotonic_ns = monotonic;
    b.start_unix_ns = b.end_unix_ns = unix_ns;
    b.session_id = session;
    b.force_enabled = force_enabled;
    b.force_frame = 1;
    b.torque_reference = 1;
    b.tool_id = 1;
    b.user_frame_id = 0;
    b.tool_tcp_mm_rad = {0.0, 0.0, 50.0, 0.0, 0.0, 0.0};
    b.tcp_raw_mm_rad = {pose.pose.position.x * 1000.0, pose.pose.position.y * 1000.0,
                        pose.pose.position.z * 1000.0, 0.0, 0.0, 0.0};
    b.joint_position_rad.fill(0.0);
    b.compensated_wrench_raw = {0.0, 0.0, force_enabled ? 1.0 : 0.0, 0.0, 0.0, 0.0};
    response.mode_valid = true;
    response.force_control_enabled = force_enabled;
    response.force_disabled = !force_enabled;
    response.session_id = session;
    response.release_active = release_active;
    response.recovery_required = !session.empty();
    response.stop_confirmed = true;
    response.configuration_restored = configuration_restored;
    response.unloaded = release_motion_complete && !force_enabled;
    response.separated = response.unloaded && pose.pose.position.z >= 0.005;
    response.world_wrench = b.compensated_wrench_raw;
    response.tcp_position_mm = {b.tcp_raw_mm_rad[0], b.tcp_raw_mm_rad[1], b.tcp_raw_mm_rad[2]};
    response.sampled_at_unix_ns = unix_ns;
    response.response_send_monotonic_ns = monotonic;
    response.response_send_unix_ns = unix_ns;
    if (request.command == Service::Request::COMPLETE_RELEASE && response.success)
      completed_batch = b.batch_id;
    if (request.command == Service::Request::STATE && completed_batch)
      ++post_complete_reads;
  }
};

class Planner final : public IMotionPlanner
{
public:
  PlanResult plan(const MotionRequest &request) override
  {
    PlanResult result;
    result.success = request.start_state.has_value();
    result.planner_id = "synthetic_assembly_planner";
    if (!result.success)
      return result;
    auto &trajectory = result.trajectory.joint_trajectory;
    trajectory.joint_names = request.start_state->joint_state.name;
    trajectory.points.resize(2U);
    trajectory.points.front().positions = trajectory.points.back().positions =
        request.start_state->joint_state.position;
    trajectory.points.back().time_from_start.nanosec = 1000000U;
    return result;
  }
};

class Contact final : public IContactMotionExecutor
{
public:
  explicit Contact(Plant &plant) : plant_(plant) {}
  std::size_t searches{0U}, references{0U}, releases{0U};
  ContactMotionResult execute(const PlanResult &plan, const std::function<ContactMotionDecision()> &monitor,
      std::shared_ptr<ContactMotionContinuation>) override
  {
    if (plan.execution_segments.front().request_id.find("/reference/") != std::string::npos)
    {
      ++references;
      {
        std::lock_guard<std::mutex> lock(plant_.mutex);
        plant_.pose = std::get<PoseTarget>(plan.execution_segments.front().target).pose;
      }
      return result(monitor() != ContactMotionDecision::kFault, "synthetic timed LIN reference");
    }
    ++searches;
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < deadline)
    {
      const auto decision = monitor();
      if (decision != ContactMotionDecision::kContinue)
        return result(decision == ContactMotionDecision::kStop, "synthetic guarded load");
      std::this_thread::sleep_for(2ms);
    }
    return result(false, "synthetic load monitor deadline");
  }
  ContactMotionResult execute_release(const PlanResult &plan,
      const std::function<ContactMotionDecision()> &monitor) override
  {
    ++releases;
    if (monitor() == ContactMotionDecision::kFault)
      return result(false, "synthetic release guard rejected");
    {
      std::lock_guard<std::mutex> lock(plant_.mutex);
      plant_.pose = std::get<PoseTarget>(plan.execution_segments.back().target).pose;
      plant_.release_motion_complete = true;
    }
    return result(true, "synthetic protected separation complete");
  }
  ExecutionResponsibility execution_responsibility() const override
  { return ExecutionResponsibility::None; }
  void cancel() override {}
private:
  static ContactMotionResult result(bool success, const std::string &message)
  {
    ContactMotionResult value;
    value.success = success;
    value.message = message;
    value.stop_confirmed = true;
    value.execution_evidence = {MotionSubmission::Submitted, StopEvidence::Confirmed};
    return value;
  }
  Plant &plant_;
};

class Free final : public ITrajectoryExecutor
{
public:
  explicit Free(Plant &plant) : plant_(plant) {}
  ExecutionResult execute(const ExecutionRequest &request) override
  {
    std::lock_guard<std::mutex> lock(plant_.mutex);
    plant_.pose = std::get<PoseTarget>(request.motion_target).pose;
    ExecutionResult result;
    result.success = true;
    result.status = ExecutionStatus::kSucceeded;
    result.evidence = {MotionSubmission::Submitted, StopEvidence::Confirmed};
    return result;
  }
  CancelRequestResult request_cancel() override { return {}; }
  ExecutionStatus status() const override { return ExecutionStatus::kIdle; }
  ExecutionResponsibility execution_responsibility() const override
  { return ExecutionResponsibility::None; }
private:
  Plant &plant_;
};

class Scene final : public IContactSceneManager
{
public:
  std::size_t restores{0U};
  bool prepare() override { return true; }
  bool allow_tool_contact(bool) override { return true; }
  bool restore() override { ++restores; return true; }
};

class NativeCurrentAssemblyTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const auto domain = jaka::test::isolated_domain();
    rclcpp::InitOptions options;
    options.set_domain_id(domain);
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("native_current_assembly_fixture");
    service_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service_ = node_->create_service<Service>("/assembly/native_force_control",
        [this](Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
          plant_.command(*request, *response);
        }, rmw_qos_profile_services_default, service_group_);
    jaka::test::require_graph(node_, {"native_current_assembly_fixture"},
        {{"/assembly/native_force_control", "native_current_assembly_fixture"}});
    massage_jaka::JakaNativeForceConfig native;
    native.service = "/assembly/native_force_control";
    native.wrench_topic = "/assembly/unused_wrench_topic";
    native.joint_topic = "/assembly/unused_joint_topic";
    native.wrench_frame = "world";
    native.damping[2] = 10.0;
    native.compliance_speed_mm_s = native.approach_speed_mm_s = 10.0;
    native.angular_speed_rad_s = 0.1;
    native.feedback_timeout = native.state_response_timeout = 0.15;
    native.service_timeout = 0.4;
    force_ = std::make_shared<massage_jaka::JakaNativeForceController>(node_, native);
    executor_.add_node(node_);
    spinning_ = std::thread([this] { executor_.spin(); });
    const auto available = std::chrono::steady_clock::now() + 2s;
    while (force_->feedback().stale && std::chrono::steady_clock::now() < available)
      std::this_thread::sleep_for(5ms);
    ASSERT_FALSE(force_->feedback().stale);
    config_ = current_test::config();
    config_.sample_period_s = 0.03;
    config_.operation_timeout_s = 5.0;
    config_.maximum_feedback_age_s = 0.15;
    config_.force_profile.feedback_timeout = 0.15;
    config_.force_profile.contact_duration = 0.01;
    config_.force_profile.stable_duration = 0.02;
    config_.force_profile.search_timeout = config_.force_profile.build_timeout = 0.4;
    config_.force_profile.hold_wall_margin = 0.4;
    config_.force_profile.release_timeout = 0.5;
    config_.force_profile.release_confirmation_duration = 0.02;
    request_ = current_test::request(TechniquePathType::kPush);
    config_.push_length_m = .00001; // short offline native-force path, not a PRESS surrogate
    request_.task_id = "native_current_assembly";
    request_.cycles = 1U;
    request_.duration_s = 0.04;
    planner_ = std::make_shared<Planner>();
    contact_ = std::make_shared<Contact>(plant_);
    free_ = std::make_shared<Free>(plant_);
    scene_ = std::make_shared<Scene>();
    MotionFlowConfig flow_config;
    flow_config.maximum_feedback_age_s = 0.15;
    for (std::size_t joint = 1U; joint <= 6U; ++joint)
      flow_config.joint_names.push_back("joint_" + std::to_string(joint));
    flow_ = std::make_shared<MotionFlow>(flow_config, planner_, free_, [this] { return observe(); });
    backend_ = std::make_shared<NativeCurrentTechniqueBackend>(force_, planner_, contact_, free_,
        scene_, [this] { return observe(); });
    runner_ = std::make_shared<CurrentTechniqueRunner>(flow_, config_, backend_);
  }
  void TearDown() override
  {
    runner_.reset();
    backend_.reset();
    flow_.reset();
    force_.reset();
    executor_.cancel();
    if (spinning_.joinable()) spinning_.join();
    if (node_) executor_.remove_node(node_);
    service_.reset();
    node_.reset();
  }
  FlowObservation observe()
  {
    // The Flow contract promises an independent observation. Wait for a real
    // subsequent STATE batch, even when the backend already advanced the same
    // client's cursor since the previous Flow call. Never relabel a cached batch.
    const auto after_read_ns = std::max(observed_read_ns_, massage_msgs::host_clock::monotonic_ns());
    auto feedback = force_->feedback();
    const auto deadline = std::chrono::steady_clock::now() + 200ms;
    while (feedback.read_batch.start_monotonic_ns <= after_read_ns &&
           std::chrono::steady_clock::now() < deadline)
    {
      force_->wait_for_feedback(after_read_ns, 0.01);
      feedback = force_->feedback();
    }
    const auto &b = feedback.read_batch;
    observed_read_ns_ = b.start_monotonic_ns;
    FlowObservation result;
    result.valid = b.start_monotonic_ns > after_read_ns && !feedback.stale &&
        b.valid && b.joints_valid && b.sensor_health_available &&
        b.sensor_healthy && b.robot_state_valid && b.tool_valid;
    result.powered = b.robot_powered;
    result.enabled = b.robot_enabled;
    result.motion_allowed = b.robot_motion_allowed;
    result.idle = b.robot_idle;
    result.mode_valid = feedback.mode_valid;
    result.force_disabled = !feedback.force_enabled;
    result.recovery_required = !feedback.session_id.empty() || feedback.release_active;
    result.source = b.host_id + "/" + b.boot_id + "/" + b.reader_instance_id + "/assembly_safety";
    result.sequence = b.batch_id;
    result.sampled_at = std::chrono::steady_clock::time_point(
        std::chrono::nanoseconds(b.start_monotonic_ns));
    result.state.joint_state.name = feedback.joint_names;
    result.state.joint_state.position = feedback.joint_positions;
    result.state.is_diff = false;
    result.tool_valid = b.tool_valid;
    result.tool_id = b.tool_id;
    result.user_frame_id = b.user_frame_id;
    result.tool_tcp_mm_rad = b.tool_tcp_mm_rad;
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "world";
    pose.pose.orientation.w = 1.0;
    pose.pose.position.x = feedback.tcp_position[0];
    pose.pose.position.y = feedback.tcp_position[1];
    pose.pose.position.z = feedback.tcp_position[2];
    result.tcp = pose;
    return result;
  }
  Plant plant_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 3U};
  std::thread spinning_;
  std::shared_ptr<massage_jaka::JakaNativeForceController> force_;
  std::shared_ptr<Planner> planner_;
  std::shared_ptr<Contact> contact_;
  std::shared_ptr<Free> free_;
  std::shared_ptr<Scene> scene_;
  std::shared_ptr<MotionFlow> flow_;
  std::shared_ptr<NativeCurrentTechniqueBackend> backend_;
  std::shared_ptr<CurrentTechniqueRunner> runner_;
  CurrentTechniqueConfig config_;
  CurrentTechniqueRequest request_;
  int64_t observed_read_ns_{0};
};

TEST_F(NativeCurrentAssemblyTest, ProductionForceAdapterCompletesStrictSinglePushAndMeasuredRelease)
{
  const auto result = runner_->run(request_);
  ASSERT_TRUE(result.success) << result.message << "; backend=" << result.evidence.message;
  ASSERT_TRUE(result.handoff);
  EXPECT_EQ(result.completed_cycles, 1U);
  EXPECT_NEAR(result.effective_duration_s, request_.duration_s, config_.sample_period_s);
  EXPECT_TRUE(result.handoff->stop_confirmed);
  EXPECT_TRUE(result.handoff->unloaded && result.handoff->separated);
  EXPECT_TRUE(result.handoff->configuration_restored && result.handoff->control_released);
  EXPECT_FALSE(result.handoff->recovery_required);
  EXPECT_FALSE(backend_->pending_identity().pending);
  EXPECT_TRUE(force_->force_session_id().empty());
  EXPECT_FALSE(flow_->blocked());
  std::lock_guard<std::mutex> lock(plant_.mutex);
  EXPECT_EQ(plant_.starts, 1U);
  ASSERT_TRUE(plant_.last_start_request);
  const auto &start = *plant_.last_start_request;
  EXPECT_TRUE(start.require_release_confirmation && start.mode_switch_confirmed &&
              start.sensor_frame_confirmed);
  EXPECT_EQ(start.expected_tool_id, 1);
  EXPECT_EQ(start.frame, 1);
  EXPECT_EQ(start.enabled_axes, (std::array<bool, 6>{false, false, true, false, false, false}));
  EXPECT_DOUBLE_EQ(start.target_wrench[2], config_.force_profile.native_force_sign * request_.force_n);
  EXPECT_DOUBLE_EQ(start.maximum_displacement_mm, config_.force_profile.maximum_total_displacement * 1000.0);
  EXPECT_DOUBLE_EQ(start.release_speed_mm_s, config_.force_profile.release_speed * 1000.0);
  EXPECT_DOUBLE_EQ(start.release_acceleration_mm_s2, config_.force_profile.release_acceleration * 1000.0);
  EXPECT_GT(contact_->references, 0U);
  EXPECT_NEAR(plant_.pose.pose.position.x, config_.push_length_m, 1e-12);
  EXPECT_EQ(plant_.begins, 1U);
  EXPECT_EQ(plant_.completes, 1U);
  EXPECT_GT(plant_.post_complete_reads, 0U);
  EXPECT_GT(result.handoff->actual_exit.sequence, plant_.completed_batch);
}

TEST_F(NativeCurrentAssemblyTest, BeginReleaseFailureRetainsIdentityAndRecoversWithoutRepeatingPush)
{
  plant_.fail_begin = true;
  const auto failed = runner_->run(request_);
  ASSERT_FALSE(failed.success);
  EXPECT_EQ(failed.completed_cycles, 0U);
  EXPECT_TRUE(flow_->blocked());
  const auto identity = backend_->pending_identity();
  ASSERT_TRUE(identity.pending);
  ASSERT_FALSE(identity.force_session_id.empty());
  EXPECT_EQ(identity.task_id, request_.task_id);
  EXPECT_EQ(identity.revision, request_.revision);
  {
    std::lock_guard<std::mutex> lock(plant_.mutex);
    EXPECT_EQ(plant_.starts, 1U);
    EXPECT_GT(plant_.begins, 0U);
    plant_.fail_begin = false;
  }
  auto owner = flow_->acquire(true);
  ASSERT_TRUE(owner);
  const auto recovered = backend_->recover(request_.task_id, request_.revision, {},
      std::chrono::steady_clock::now() + 2s);
  ASSERT_TRUE(recovered.success) << recovered.message;
  EXPECT_TRUE(recovered.stop_confirmed && recovered.mode_exited && recovered.configuration_restored);
  EXPECT_TRUE(recovered.unloaded && recovered.separated && recovered.control_released);
  EXPECT_FALSE(recovered.recovery_required);
  massage_msgs::msg::PressContactState evidence;
  evidence.stage = evidence.SEPARATED;
  evidence.stop_confirmed = recovered.stop_confirmed;
  evidence.force_disabled = recovered.mode_exited;
  evidence.configuration_restored = recovered.configuration_restored;
  evidence.unloaded = recovered.unloaded;
  evidence.separated = recovered.separated;
  EXPECT_TRUE(flow_->confirm_recovery(*owner, evidence).success);
  EXPECT_FALSE(flow_->blocked());
  std::lock_guard<std::mutex> lock(plant_.mutex);
  EXPECT_EQ(plant_.starts, 1U);
  EXPECT_EQ(plant_.completes, 1U);
}
}  // namespace
