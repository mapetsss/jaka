#include <atomic>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <thread>

#include "gtest/gtest.h"
#include "massage_motion/ros2_control_compliance_controller.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "ros_test_context.hpp"

namespace massage_motion
{
namespace
{
using namespace std::chrono_literals;

// 仅软件 controller_manager 替身；不构造驱动或真实执行器。
class ComplianceBackendTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() {init_isolated_ros_test();}
    static void TearDownTestSuite() {rclcpp::shutdown();}

    void SetUp() override
    {
        static unsigned sequence = 0;
        const auto suffix = std::to_string(++sequence);
        backend_node = std::make_shared<rclcpp::Node>("compliance_backend_" + suffix);
        server_node = std::make_shared<rclcpp::Node>("compliance_fixture_" + suffix);
        config.joint_names = {"joint_1"};
        config.controller_manager = "/fixture_" + suffix;
        config.admittance_controller = "admittance_" + suffix;
        config.trajectory_controller = "trajectory_" + suffix;
        config.reference_topic = "/fixture_" + suffix + "/reference";
        config.joint_state_topic = "/fixture_" + suffix + "/joints";
        config.wrench_topic = "/fixture_" + suffix + "/wrench";
        config.cartesian_tool_frame = "tool_" + suffix;
        config.wrench_sensor_frame = "sensor_" + suffix;
        config.service_timeout = 0.1;
        config.feedback_timeout = 0.5;
        config.monitor_period = 0.005;
        config.wrench_limit_arming_delay = 0.0;
        group = server_node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        switch_service = server_node->create_service<controller_manager_msgs::srv::SwitchController>(
            config.controller_manager + "/switch_controller",
            [this](const std::shared_ptr<controller_manager_msgs::srv::SwitchController::Request> request,
                std::shared_ptr<controller_manager_msgs::srv::SwitchController::Response> response) {
                const bool activating = request->activate_controllers.front() == config.admittance_controller;
                if (activating) {
                    ++activation_requests;
                    std::this_thread::sleep_for(std::chrono::milliseconds(activation_delay_ms.load()));
                }
                response->ok = activating || !reject_stop.load();
                if (response->ok) admittance_active.store(activating);
            }, rmw_qos_profile_services_default, group);
        list_service = server_node->create_service<controller_manager_msgs::srv::ListControllers>(
            config.controller_manager + "/list_controllers",
            [this](std::shared_ptr<controller_manager_msgs::srv::ListControllers::Request>,
                std::shared_ptr<controller_manager_msgs::srv::ListControllers::Response> response) {
                controller_manager_msgs::msg::ControllerState trajectory;
                trajectory.name = config.trajectory_controller;
                trajectory.state = admittance_active.load() ? "inactive" : "active";
                auto admittance = trajectory;
                admittance.name = config.admittance_controller;
                admittance.state = admittance_active.load() ? "active" : "inactive";
                response->controller = {trajectory, admittance};
            }, rmw_qos_profile_services_default, group);
        parameter_service = server_node->create_service<rcl_interfaces::srv::GetParameters>(
            config.admittance_controller + "/get_parameters",
            [this](std::shared_ptr<rcl_interfaces::srv::GetParameters::Request>,
                std::shared_ptr<rcl_interfaces::srv::GetParameters::Response> response) {
                rcl_interfaces::msg::ParameterValue axes;
                axes.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL_ARRAY;
                axes.bool_array_value = {false, false, !wrong_selected_axes.load(), false, false, false};
                rcl_interfaces::msg::ParameterValue world;
                world.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
                world.string_value = config.cartesian_reference_frame;
                auto sensor = world;
                sensor.string_value = config.wrench_sensor_frame;
                rcl_interfaces::msg::ParameterValue joints;
                joints.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY;
                joints.string_array_value = config.joint_names;
                response->values = {axes, world, sensor, joints};
            }, rmw_qos_profile_services_default, group);
        joint_publisher = server_node->create_publisher<sensor_msgs::msg::JointState>(config.joint_state_topic, rclcpp::SensorDataQoS());
        wrench_publisher = server_node->create_publisher<geometry_msgs::msg::WrenchStamped>(config.wrench_topic, rclcpp::SensorDataQoS());
        broadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(server_node);
        geometry_msgs::msg::TransformStamped sensor;
        sensor.header.frame_id = "world";
        sensor.header.stamp = server_node->now();
        sensor.child_frame_id = config.wrench_sensor_frame;
        sensor.transform.rotation.w = 1.0;
        auto tool = sensor;
        tool.child_frame_id = config.cartesian_tool_frame;
        broadcaster->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{sensor, tool});
        timer = server_node->create_wall_timer(10ms, [this]() {
            if (!publish_feedback.load()) return;
            sensor_msgs::msg::JointState joints;
            joints.header.stamp = server_node->now();
            joints.name = config.joint_names;
            joints.position = {bad_joint.load() ? std::numeric_limits<double>::quiet_NaN() : 0.0};
            joint_publisher->publish(joints);
            geometry_msgs::msg::WrenchStamped wrench;
            wrench.header.stamp = joints.header.stamp;
            wrench.header.frame_id = wrong_frame.load() ? "unexpected" : config.wrench_sensor_frame;
            wrench.wrench.force.z = bad_wrench.load() ? std::numeric_limits<double>::quiet_NaN() : 0.0;
            wrench_publisher->publish(wrench);
        }, group);
        executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
        executor->add_node(server_node);
        worker = std::thread([this]() {executor->spin();});
        controller = std::make_unique<Ros2ControlComplianceController>(backend_node, config);
        ASSERT_TRUE(wait_until([this]() {return !controller->feedback().stale;}));
    }

    void TearDown() override
    {
        activation_delay_ms.store(0);
        reject_stop.store(false);
        if (controller) {controller->stop(); controller.reset();}
        executor->cancel();
        if (worker.joinable()) worker.join();
    }

    bool wait_until(const std::function<bool()> & predicate)
    {
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate()) return true;
            std::this_thread::sleep_for(5ms);
        }
        return predicate();
    }

    ComplianceRequest request()
    {
        ComplianceRequest result;
        result.request_id = "software_fixture";
        result.enabled_axes[2] = true;
        result.max_absolute_wrench[2] = 5.0;
        result.max_joint_displacement = 0.1;
        result.max_linear_displacement = 0.01;
        result.timeout = 5.0;
        return result;
    }

    Ros2ControlComplianceConfig config;
    rclcpp::Node::SharedPtr backend_node, server_node;
    std::unique_ptr<Ros2ControlComplianceController> controller;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster;
    rclcpp::CallbackGroup::SharedPtr group;
    rclcpp::Service<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_service;
    rclcpp::Service<controller_manager_msgs::srv::ListControllers>::SharedPtr list_service;
    rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr parameter_service;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_publisher;
    rclcpp::TimerBase::SharedPtr timer;
    std::thread worker;
    std::atomic_bool admittance_active{false}, reject_stop{false}, bad_joint{false}, bad_wrench{false};
    std::atomic_bool wrong_frame{false}, wrong_selected_axes{false}, publish_feedback{true};
    std::atomic_int activation_delay_ms{0}, activation_requests{0};
};

TEST_F(ComplianceBackendTest, RejectsUnsupportedForceTargetBeforeSwitch)
{
    EXPECT_FALSE(controller->capabilities().force_target_management);
    auto goal = request();
    goal.target_wrench[2] = 2.0;
    const auto result = controller->start(goal);
    EXPECT_FALSE(result.result.success);
    EXPECT_NE(result.result.message.find("target_wrench"), std::string::npos);
    EXPECT_EQ(activation_requests.load(), 0);
}

TEST_F(ComplianceBackendTest, RejectsSelectedAxesReadbackMismatch)
{
    wrong_selected_axes.store(true);
    const auto result = controller->start(request());
    EXPECT_FALSE(result.result.success);
    EXPECT_NE(result.result.message.find("readback mismatch"), std::string::npos);
    EXPECT_EQ(activation_requests.load(), 0);
}

TEST_F(ComplianceBackendTest, DelayedSwitchRequiresSettlementStopAndExplicitReset)
{
    activation_delay_ms.store(400);
    EXPECT_FALSE(controller->start(request()).result.success);
    EXPECT_FALSE(controller->reset_with_result().result.success);
    EXPECT_FALSE(controller->start(request()).result.success);
    EXPECT_EQ(activation_requests.load(), 1);
    ASSERT_TRUE(wait_until([this]() {return admittance_active.load();}));
    EXPECT_FALSE(controller->reset_with_result().result.success);
    controller->stop();
    EXPECT_FALSE(admittance_active.load());
    ASSERT_TRUE(controller->reset_with_result().result.success);
    activation_delay_ms.store(0);
    ASSERT_TRUE(controller->start(request()).result.success);
    EXPECT_TRUE(controller->stop().result.success);
}

TEST_F(ComplianceBackendTest, InvalidFeedbackPreservesPrimaryFailureWhenSwitchBackFails)
{
    ASSERT_TRUE(controller->start(request()).result.success);
    reject_stop.store(true);
    bad_wrench.store(true);
    ASSERT_TRUE(wait_until([this]() {return controller->last_result().error != ComplianceError::kNone;}));
    controller->stop();
    const auto result = controller->last_result();
    EXPECT_EQ(result.error, ComplianceError::kFeedbackUnavailable);
    EXPECT_NE(result.message.find("axis=Fz"), std::string::npos);
    EXPECT_NE(result.message.find("cleanup="), std::string::npos);
    EXPECT_FALSE(controller->reset_with_result().result.success);
    EXPECT_FALSE(controller->start(request()).result.success);
    reject_stop.store(false);
    bad_wrench.store(false);
    controller->stop();
    EXPECT_EQ(controller->last_result().error, ComplianceError::kFeedbackUnavailable);
    EXPECT_TRUE(controller->reset_with_result().result.success);
}

TEST_F(ComplianceBackendTest, InvalidJointAndWrongFrameTriggerFeedbackProtection)
{
    ASSERT_TRUE(controller->start(request()).result.success);
    bad_joint.store(true);
    ASSERT_TRUE(wait_until([this]() {return controller->status() != ComplianceStatus::kActive;}));
    controller->stop();
    EXPECT_EQ(controller->last_result().error, ComplianceError::kFeedbackUnavailable);
    bad_joint.store(false);
    ASSERT_TRUE(controller->reset_with_result().result.success);
    ASSERT_TRUE(wait_until([this]() {return !controller->feedback().stale;}));
    ASSERT_TRUE(controller->start(request()).result.success);
    wrong_frame.store(true);
    ASSERT_TRUE(wait_until([this]() {return controller->status() != ComplianceStatus::kActive;}));
    controller->stop();
    EXPECT_NE(controller->last_result().message.find("frame="), std::string::npos);
}

TEST_F(ComplianceBackendTest, StaleInitialFeedbackCannotActivate)
{
    publish_feedback.store(false);
    ASSERT_TRUE(wait_until([this]() {return controller->feedback().stale;}));
    EXPECT_FALSE(controller->start(request()).result.success);
    EXPECT_EQ(activation_requests.load(), 0);
}

TEST_F(ComplianceBackendTest, ImmediateReferenceAndNormalStopHaveExplicitContracts)
{
    ASSERT_TRUE(controller->start(request()).result.success);
    ComplianceReference reference;
    reference.joint_names = config.joint_names;
    reference.positions = {0.0};
    reference.time_from_start = 1.0;
    EXPECT_FALSE(controller->update_reference(reference));
    reference.time_from_start = 0.0;
    EXPECT_TRUE(controller->update_reference(reference));
    const auto stopped = controller->stop();
    EXPECT_TRUE(stopped.result.success);
    EXPECT_EQ(stopped.result.status, ComplianceStatus::kStopped);
    EXPECT_FALSE(controller->feedback().stop_confirmed);
    EXPECT_FALSE(controller->update_reference(reference));
}

TEST_F(ComplianceBackendTest, RejectsNullNodeAndInvalidConfiguration)
{
    EXPECT_THROW(Ros2ControlComplianceController(nullptr, config), std::invalid_argument);
    auto invalid = config;
    invalid.monitor_period = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(Ros2ControlComplianceController(backend_node, invalid), std::invalid_argument);
    invalid = config;
    invalid.joint_names = {"joint_1", "joint_1"};
    EXPECT_THROW(Ros2ControlComplianceController(backend_node, invalid), std::invalid_argument);
}

void expect_receipt_unchanged(
    const ComplianceOperationResult & value, const ComplianceOperationResult & frozen)
{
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
    EXPECT_EQ(value.snapshot.status, frozen.snapshot.status);
    EXPECT_EQ(value.snapshot.joint_names, frozen.snapshot.joint_names);
    EXPECT_EQ(value.snapshot.joint_positions, frozen.snapshot.joint_positions);
    EXPECT_EQ(value.snapshot.wrench, frozen.snapshot.wrench);
    EXPECT_EQ(value.snapshot.wrench_stamp_nanoseconds, frozen.snapshot.wrench_stamp_nanoseconds);
    EXPECT_EQ(value.snapshot.stale, frozen.snapshot.stale);
    EXPECT_EQ(value.snapshot.age, frozen.snapshot.age);
    EXPECT_EQ(value.snapshot.mode_valid, frozen.snapshot.mode_valid);
    EXPECT_EQ(value.snapshot.stop_confirmed, frozen.snapshot.stop_confirmed);
    EXPECT_EQ(value.snapshot.session_id, frozen.snapshot.session_id);
    EXPECT_EQ(value.snapshot.tcp_age, frozen.snapshot.tcp_age);
    EXPECT_EQ(value.snapshot.mode_age, frozen.snapshot.mode_age);
    for (std::size_t axis = 0; axis < value.snapshot.tcp_position.size(); ++axis) {
        EXPECT_TRUE(std::isnan(value.snapshot.tcp_position[axis]));
        EXPECT_TRUE(std::isnan(frozen.snapshot.tcp_position[axis]));
    }
}

void expect_unavailable(const ComplianceFeedback & snapshot)
{
    EXPECT_EQ(snapshot.feedback_source, "unavailable");
    EXPECT_TRUE(snapshot.stale);
    EXPECT_EQ(snapshot.age, std::numeric_limits<double>::infinity());
    EXPECT_EQ(snapshot.tcp_age, std::numeric_limits<double>::infinity());
    EXPECT_EQ(snapshot.mode_age, std::numeric_limits<double>::infinity());
    EXPECT_FALSE(snapshot.mode_valid);
    EXPECT_TRUE(snapshot.joint_positions.empty());
    EXPECT_TRUE(snapshot.session_id.empty());
    for (const auto coordinate : snapshot.tcp_position) EXPECT_TRUE(std::isnan(coordinate));
}

// The defaults must not manufacture an atomic observation from older bool/query APIs.
class UnsupportedDefaults : public IComplianceController
{
public:
    ComplianceCapabilities capabilities() const override {return {true, false};}
    ComplianceOperationResult start(const ComplianceRequest &) override {return {};}
    ComplianceOperationResult stop() override {return {};}
    bool reset() override {++old_bool_calls; return true;}
    bool update_reference(const ComplianceReference &) override {++old_bool_calls; return true;}
    ComplianceFeedback feedback() const override {++query_calls; ComplianceFeedback value; value.stale = false; return value;}
    ComplianceStatus status() const override {++query_calls; return ComplianceStatus::kActive;}
    unsigned old_bool_calls{0};
    mutable unsigned query_calls{0};
};

TEST(ComplianceOperationDefaultsTest, UnsupportedHasNoBorrowedObservationOrLegacyBoolCall)
{
    UnsupportedDefaults controller;
    const auto begin = controller.begin_release();
    const auto complete = controller.complete_release();
    const auto reset = controller.reset_with_result();
    const auto reference = controller.update_reference_with_result({});
    for (const auto * receipt : {&begin, &complete, &reset, &reference}) {
        EXPECT_FALSE(receipt->result.success);
        EXPECT_EQ(receipt->result.error, ComplianceError::kUnsupportedOperation);
        EXPECT_EQ(receipt->evidence.delivery, CommandDelivery::kNotSent);
        EXPECT_EQ(receipt->evidence.outcome, CommandOutcome::kRejected);
        EXPECT_FALSE(receipt->evidence.reason.empty());
        EXPECT_FALSE(receipt->evidence.command_identity.logical_request_id.has_value());
        EXPECT_FALSE(receipt->evidence.command_identity.target_session_id.has_value());
        expect_unavailable(receipt->snapshot);
    }
    EXPECT_EQ(begin.evidence.operation, "BEGIN_RELEASE");
    EXPECT_EQ(complete.evidence.operation, "COMPLETE_RELEASE");
    EXPECT_EQ(reset.evidence.operation, "RESET");
    EXPECT_EQ(reference.evidence.operation, "REFERENCE");
    EXPECT_EQ(controller.old_bool_calls, 0U);
    EXPECT_EQ(controller.query_calls, 0U);
}

class AtomicBoolAdapters : public IComplianceController
{
public:
    ComplianceOperationResult start(const ComplianceRequest &) override {return {};}
    ComplianceOperationResult stop() override {return {};}
    ComplianceFeedback feedback() const override {return {};}
    ComplianceStatus status() const override {return ComplianceStatus::kIdle;}
    ComplianceOperationResult reset_with_result() override
    {++resets; ComplianceOperationResult value; value.result.success = accept; return value;}
    ComplianceOperationResult update_reference_with_result(const ComplianceReference &) override
    {++references; ComplianceOperationResult value; value.result.success = accept; return value;}
    bool accept{true};
    unsigned resets{0}, references{0};
};

TEST(ComplianceOperationDefaultsTest, BoolAdaptersDelegateOnlyToAtomicOperations)
{
    AtomicBoolAdapters controller;
    EXPECT_TRUE(controller.reset());
    EXPECT_TRUE(controller.update_reference({}));
    controller.accept = false;
    EXPECT_FALSE(controller.reset());
    EXPECT_FALSE(controller.update_reference({}));
    EXPECT_EQ(controller.resets, 2U);
    EXPECT_EQ(controller.references, 2U);
}

TEST_F(ComplianceBackendTest, EarlyRejectedStartUsesNewIdentityAndKeepsOriginalReceipt)
{
    auto first = request();
    first.request_id = "original-active-request";
    const auto started = controller->start(first);
    ASSERT_TRUE(started.result.success);
    const auto frozen = started;
    EXPECT_EQ(started.evidence.operation, "START");
    EXPECT_EQ(started.evidence.delivery, CommandDelivery::kReplyReceived);
    EXPECT_EQ(started.evidence.outcome, CommandOutcome::kSucceeded);
    ASSERT_TRUE(started.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*started.evidence.command_identity.logical_request_id, first.request_id);
    EXPECT_FALSE(started.evidence.command_identity.target_session_id.has_value());
    EXPECT_EQ(started.snapshot.feedback_source, "topic");
    EXPECT_EQ(started.snapshot.joint_names, config.joint_names);
    EXPECT_EQ(started.snapshot.status, ComplianceStatus::kActive);
    EXPECT_FALSE(started.snapshot.stop_confirmed);
    auto next = first;
    next.request_id = "new-rejected-request";
    const auto rejected = controller->start(next);
    EXPECT_FALSE(rejected.result.success);
    EXPECT_EQ(rejected.result.error, ComplianceError::kAlreadyActive);
    EXPECT_EQ(rejected.evidence.delivery, CommandDelivery::kNotSent);
    EXPECT_EQ(rejected.evidence.outcome, CommandOutcome::kRejected);
    EXPECT_TRUE(rejected.evidence.recovery_required);
    ASSERT_TRUE(rejected.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*rejected.evidence.command_identity.logical_request_id, next.request_id);
    EXPECT_FALSE(rejected.evidence.command_identity.target_session_id.has_value());
    expect_unavailable(rejected.snapshot);
    EXPECT_EQ(activation_requests.load(), 1);
    EXPECT_TRUE(controller->stop().result.success);
    EXPECT_TRUE(controller->reset_with_result().result.success);
    expect_receipt_unchanged(started, frozen);
}

TEST_F(ComplianceBackendTest, UnknownSwitchReceiptSurvivesExplicitStopAndReset)
{
    activation_delay_ms.store(400);
    auto goal = request();
    goal.request_id = "timed-out-switch-request";
    const auto unknown = controller->start(goal);
    EXPECT_FALSE(unknown.result.success);
    EXPECT_EQ(unknown.evidence.operation, "START");
    EXPECT_EQ(unknown.evidence.delivery, CommandDelivery::kUnknown);
    EXPECT_EQ(unknown.evidence.outcome, CommandOutcome::kUnknown);
    EXPECT_TRUE(unknown.evidence.recovery_required);
    ASSERT_TRUE(unknown.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*unknown.evidence.command_identity.logical_request_id, goal.request_id);
    EXPECT_FALSE(unknown.evidence.command_identity.target_session_id.has_value());
    EXPECT_EQ(unknown.snapshot.status, ComplianceStatus::kFault);
    EXPECT_EQ(unknown.snapshot.joint_names, config.joint_names);
    const auto frozen = unknown;
    ASSERT_TRUE(wait_until([this]() {return admittance_active.load();}));
    const auto stopped = controller->stop();
    EXPECT_EQ(stopped.evidence.operation, "STOP");
    EXPECT_EQ(stopped.evidence.delivery, CommandDelivery::kReplyReceived);
    EXPECT_EQ(stopped.evidence.outcome, CommandOutcome::kSucceeded);
    EXPECT_FALSE(admittance_active.load());
    // The original primary failure still requires an explicit reset.
    EXPECT_FALSE(stopped.result.success);
    EXPECT_TRUE(controller->reset_with_result().result.success);
    expect_receipt_unchanged(unknown, frozen);
}

TEST_F(ComplianceBackendTest, EmptyRequestIdentityIsUnavailable)
{
    auto goal = request();
    goal.request_id.clear();
    goal.target_wrench[2] = 2.0;
    const auto rejected = controller->start(goal);
    EXPECT_FALSE(rejected.result.success);
    EXPECT_EQ(rejected.evidence.delivery, CommandDelivery::kNotSent);
    EXPECT_EQ(rejected.evidence.outcome, CommandOutcome::kRejected);
    EXPECT_FALSE(rejected.evidence.command_identity.logical_request_id.has_value());
    EXPECT_FALSE(rejected.evidence.command_identity.target_session_id.has_value());
    EXPECT_EQ(activation_requests.load(), 0);
}

TEST_F(ComplianceBackendTest, ReferencePublicationHasNoInventedReplyOrFeedbackRead)
{
    ASSERT_TRUE(controller->start(request()).result.success);
    ComplianceReference reference;
    reference.joint_names = config.joint_names;
    reference.positions = {0.0};
    const auto published = controller->update_reference_with_result(reference);
    EXPECT_TRUE(published.result.success);
    EXPECT_EQ(published.evidence.operation, "REFERENCE");
    EXPECT_EQ(published.evidence.delivery, CommandDelivery::kUnknown);
    EXPECT_EQ(published.evidence.outcome, CommandOutcome::kUnknown);
    EXPECT_FALSE(published.evidence.command_identity.target_session_id.has_value());
    expect_unavailable(published.snapshot);
    const auto stopped = controller->stop();
    EXPECT_FALSE(stopped.snapshot.stop_confirmed);
}

TEST_F(ComplianceBackendTest, FirstStopOwnsMonitorSwitchAndSecondStopDoesNotBorrowIt)
{
    const auto started = controller->start(request());
    ASSERT_TRUE(started.result.success);
    const auto first = controller->stop();
    EXPECT_TRUE(first.result.success);
    EXPECT_EQ(first.evidence.operation, "STOP");
    EXPECT_EQ(first.evidence.delivery, CommandDelivery::kReplyReceived);
    EXPECT_EQ(first.evidence.outcome, CommandOutcome::kSucceeded);
    ASSERT_TRUE(first.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*first.evidence.command_identity.logical_request_id, request().request_id);
    EXPECT_FALSE(first.evidence.command_identity.target_session_id.has_value());
    EXPECT_EQ(first.snapshot.status, ComplianceStatus::kStopped);
    EXPECT_FALSE(first.snapshot.stop_confirmed);
    const auto frozen = first;
    const auto second = controller->stop();
    EXPECT_TRUE(second.result.success);
    EXPECT_EQ(second.evidence.operation, "STOP");
    EXPECT_EQ(second.evidence.delivery, CommandDelivery::kNotSent);
    EXPECT_EQ(second.evidence.outcome, CommandOutcome::kNotAttempted);
    EXPECT_FALSE(second.evidence.recovery_required);
    EXPECT_EQ(activation_requests.load(), 1);
    expect_receipt_unchanged(first, frozen);
}


TEST_F(ComplianceBackendTest, NoOpStopHasNoPriorRunIdentity)
{
    auto goal = request();
    goal.request_id = "completed-run-not-a-new-stop-target";
    ASSERT_TRUE(controller->start(goal).result.success);
    const auto first = controller->stop();
    ASSERT_TRUE(first.result.success);
    ASSERT_TRUE(first.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*first.evidence.command_identity.logical_request_id, goal.request_id);
    EXPECT_EQ(first.evidence.delivery, CommandDelivery::kReplyReceived);
    const auto frozen = first;
    const auto no_op = controller->stop();
    EXPECT_TRUE(no_op.result.success);
    EXPECT_EQ(no_op.evidence.delivery, CommandDelivery::kNotSent);
    EXPECT_EQ(no_op.evidence.outcome, CommandOutcome::kNotAttempted);
    EXPECT_FALSE(no_op.evidence.recovery_required);
    EXPECT_FALSE(no_op.evidence.command_identity.logical_request_id.has_value());
    EXPECT_FALSE(no_op.evidence.command_identity.target_session_id.has_value());
    EXPECT_EQ(activation_requests.load(), 1);
    expect_receipt_unchanged(first, frozen);
}

TEST_F(ComplianceBackendTest, IdleReferenceAndRepeatedResetHaveNoPriorRunIdentity)
{
    auto goal = request();
    goal.request_id = "primary-failure-until-explicit-reset";
    goal.target_wrench[2] = 2.0;
    const auto rejected = controller->start(goal);
    ASSERT_FALSE(rejected.result.success);
    EXPECT_EQ(activation_requests.load(), 0);
    const auto recovered = controller->reset_with_result();
    ASSERT_TRUE(recovered.result.success);
    ASSERT_TRUE(recovered.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*recovered.evidence.command_identity.logical_request_id, goal.request_id);
    const auto frozen = recovered;
    ComplianceReference reference;
    reference.joint_names = config.joint_names;
    reference.positions = {0.0};
    const auto idle_reference = controller->update_reference_with_result(reference);
    EXPECT_FALSE(idle_reference.result.success);
    EXPECT_EQ(idle_reference.evidence.delivery, CommandDelivery::kNotSent);
    EXPECT_EQ(idle_reference.evidence.outcome, CommandOutcome::kRejected);
    EXPECT_FALSE(idle_reference.evidence.command_identity.logical_request_id.has_value());
    EXPECT_FALSE(idle_reference.evidence.command_identity.target_session_id.has_value());
    const auto idle_reset = controller->reset_with_result();
    EXPECT_TRUE(idle_reset.result.success);
    EXPECT_FALSE(idle_reset.evidence.command_identity.logical_request_id.has_value());
    EXPECT_FALSE(idle_reset.evidence.command_identity.target_session_id.has_value());
    expect_receipt_unchanged(recovered, frozen);
}

}  // namespace
}  // namespace massage_motion
