#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <charconv>
#include <condition_variable>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "gtest/gtest.h"
#include "massage_msgs/msg/robot_msg.hpp"
#include "massage_msgs/srv/get_admittance_state.hpp"
#include "massage_msgs/srv/set_admittance_config.hpp"
#include "massage_msgs/srv/set_force_control_frame.hpp"
#include "massage_msgs/srv/set_torque_sensor_soft_limit.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

#include "massage_jaka/jaka_compliance_controller.hpp"
#include "massage_motion/compliance_operation_evidence.hpp"

namespace
{

using namespace std::chrono_literals;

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

class JakaComplianceControllerTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        // 加载 ROS 前拒绝缺失/非法域和真机域；测试只使用隔离的服务替身。
        const char * raw = std::getenv("ROS_DOMAIN_ID");
        const char * local = std::getenv("ROS_LOCALHOST_ONLY");
        const std::string text = raw ? raw : "";
        int domain = 0;
        const auto parsed = std::from_chars(text.data(), text.data() + text.size(), domain);
        ASSERT_EQ(parsed.ec, std::errc{});
        ASSERT_EQ(parsed.ptr, text.data() + text.size());
        ASSERT_GT(domain, 0);
        ASSERT_LE(domain, 232);
        ASSERT_NE(domain, 66);
        ASSERT_TRUE(local && std::string(local) == "1");
        if (!rclcpp::ok())
        {
            rclcpp::InitOptions options;
            options.set_domain_id(domain);
            rclcpp::init(0, nullptr, options);
        }
    }

    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }
};

massage_motion::ComplianceRequest make_request()
{
    massage_motion::ComplianceRequest request;
    request.request_id = "fake_jaka_compliance";
    request.enabled_axes[2] = true;
    request.target_wrench[2] = 0.4;
    request.max_absolute_wrench = {5.0, 5.0, 5.0, 1.0, 1.0, 1.0};
    request.max_joint_displacement = 0.1;
    request.max_linear_displacement = 0.1;
    request.timeout = 1.0;
    return request;
}

TEST_F(JakaComplianceControllerTest, ConfiguresStartsMonitorsStopsAndResets)
{
    auto adapter_node = std::make_shared<rclcpp::Node>(
        "jaka_compliance_adapter_test");
    auto backend_node = std::make_shared<rclcpp::Node>(
        "jaka_compliance_backend_test");

    std::atomic<int> soft_limit_calls{0};
    std::atomic<int> config_calls{0};
    std::mutex config_mutex;
    std::vector<massage_msgs::srv::SetAdmittanceConfig::Request> config_requests;
    std::array<double, 6> configured_soft_limits{};
    std::array<massage_msgs::srv::SetAdmittanceConfig::Request, 6>
        configured_axes;
    std::int32_t configured_frame = 0;
    bool force_control_enabled = false;
    std::string control_owner{"idle"};
    std::mutex enable_mutex;
    std::vector<bool> enable_requests;
    auto soft_limit_service = backend_node->create_service<
        massage_msgs::srv::SetTorqueSensorSoftLimit>(
        "/test_jaka/set_ft_soft_limit",
        [&soft_limit_calls, &config_mutex, &configured_soft_limits](
            const std::shared_ptr<
                massage_msgs::srv::SetTorqueSensorSoftLimit::Request> request,
            std::shared_ptr<
                massage_msgs::srv::SetTorqueSensorSoftLimit::Response> response)
        {
            ++soft_limit_calls;
            {
                std::lock_guard<std::mutex> lock(config_mutex);
                configured_soft_limits = request->limits;
            }
            response->success = true;
        });
    auto config_service = backend_node->create_service<
        massage_msgs::srv::SetAdmittanceConfig>(
        "/test_jaka/set_admittance_config",
        [&config_calls, &config_mutex, &config_requests, &configured_axes](
            const std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Request>
            request,
            std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Response> response)
        {
            ++config_calls;
            {
                std::lock_guard<std::mutex> lock(config_mutex);
                config_requests.push_back(*request);
                configured_axes[static_cast<std::size_t>(request->axis)] =
                    *request;
            }
            response->success = true;
        });
    auto frame_service = backend_node->create_service<
        massage_msgs::srv::SetForceControlFrame>(
        "/test_jaka/set_force_control_frame",
        [&config_mutex, &configured_frame](
            const std::shared_ptr<
                massage_msgs::srv::SetForceControlFrame::Request> request,
            std::shared_ptr<
                massage_msgs::srv::SetForceControlFrame::Response> response)
        {
            std::lock_guard<std::mutex> lock(config_mutex);
            configured_frame = request->frame;
            response->success = true;
            response->message = "fake frame configured";
        });
    auto enable_service = backend_node->create_service<std_srvs::srv::SetBool>(
        "/test_jaka/enable_admittance",
        [&enable_mutex, &enable_requests, &config_mutex,
        &force_control_enabled, &control_owner](
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
            {
                std::lock_guard<std::mutex> lock(enable_mutex);
                enable_requests.push_back(request->data);
            }
            {
                std::lock_guard<std::mutex> lock(config_mutex);
                force_control_enabled = request->data;
                control_owner = request->data ? "compliance" : "idle";
            }
            response->success = true;
            response->message = request->data ? "fake enabled" : "fake disabled";
        });
    auto state_service = backend_node->create_service<
        massage_msgs::srv::GetAdmittanceState>(
        "/test_jaka/get_admittance_state",
        [&config_mutex, &configured_soft_limits, &configured_axes,
        &configured_frame, &force_control_enabled, &control_owner](
            const std::shared_ptr<
                massage_msgs::srv::GetAdmittanceState::Request>,
            std::shared_ptr<
                massage_msgs::srv::GetAdmittanceState::Response> response)
        {
            std::lock_guard<std::mutex> lock(config_mutex);
            response->success = true;
            response->soft_limits = configured_soft_limits;
            // Manual admittance must work without claiming cabinet constant
            // force mode. The internal owner label is diagnostic, not an API.
            response->force_control_enabled = false;
            response->manual_admittance_commanded = force_control_enabled;
            response->control_idle = control_owner == "idle";
            response->force_control_frame = configured_frame;
            response->control_owner = "diagnostic_label_not_used_by_client";
            for (std::size_t axis = 0; axis < configured_axes.size(); ++axis)
            {
                const auto & config = configured_axes[axis];
                response->axis_options[axis] = config.option;
                response->maximum_speed_wrench[axis] =
                    config.maximum_speed_wrench;
                response->constant_wrench[axis] = config.constant_wrench;
                response->normal_track[axis] = config.normal_track;
                response->rebound_wrench[axis] = config.rebound_wrench;
            }
        });

    auto wrench_publisher = backend_node->create_publisher<
        geometry_msgs::msg::WrenchStamped>(
        "/test_jaka/wrench", rclcpp::SensorDataQoS());
    auto joint_publisher = backend_node->create_publisher<sensor_msgs::msg::JointState>(
        "/test_jaka/joint_states", rclcpp::SensorDataQoS());
    auto robot_state_publisher = backend_node->create_publisher<
        massage_msgs::msg::RobotMsg>(
        "/test_jaka/robot_states", rclcpp::SensorDataQoS());
    tf2_ros::StaticTransformBroadcaster static_broadcaster(backend_node);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = backend_node->now();
    transform.header.frame_id = "test_world";
    transform.child_frame_id = "test_tool";
    transform.transform.rotation.w = 1.0;
    static_broadcaster.sendTransform(transform);

    massage_jaka::JakaComplianceConfig config;
    config.wrench_topic = "/test_jaka/wrench";
    config.soft_limit_service = "/test_jaka/set_ft_soft_limit";
    config.config_service = "/test_jaka/set_admittance_config";
    config.enable_service = "/test_jaka/enable_admittance";
    config.force_control_frame_service =
        "/test_jaka/set_force_control_frame";
    config.admittance_state_service = "/test_jaka/get_admittance_state";
    config.joint_state_topic = "/test_jaka/joint_states";
    config.robot_state_topic = "/test_jaka/robot_states";
    config.wrench_frame = "test_ft";
    config.base_frame = "test_world";
    config.tool_frame = "test_tool";
    config.service_timeout = 0.5;
    config.feedback_timeout = 0.2;
    config.state_timeout = 0.2;
    config.monitor_period = 0.005;
    config.maximum_speed_wrench[2] = 3.0;
    config.rebound_wrench[2] = 0.2;
    auto controller = std::make_shared<massage_jaka::JakaComplianceController>(
        adapter_node, config);

    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 4);
    executor.add_node(adapter_node);
    executor.add_node(backend_node);
    std::thread spin_thread([&executor]() {executor.spin();});
    const auto shutdown = [&]()
        {
            if (controller->status() ==
                massage_motion::ComplianceStatus::kActive)
            {
                controller->stop();
            }
            if (controller->status() != massage_motion::ComplianceStatus::kIdle)
            {
                controller->reset();
            }
            controller.reset();
            executor.cancel();
            if (spin_thread.joinable())
            {
                spin_thread.join();
            }
        };

    sensor_msgs::msg::JointState joint_state;
    joint_state.header.stamp = backend_node->now();
    joint_state.name.assign(config.joint_names.begin(), config.joint_names.end());
    joint_state.position.assign(config.joint_names.size(), 0.0);
    geometry_msgs::msg::WrenchStamped wrench;
    wrench.header.stamp = backend_node->now();
    wrench.header.frame_id = config.wrench_frame;
    wrench.wrench.force.z = 0.2;
    massage_msgs::msg::RobotMsg robot_state;
    robot_state.motion_state = 0;
    robot_state.power_state = 1;
    robot_state.servo_state = 1;
    robot_state.collision_state = 0;

    bool feedback_ready = false;
    const auto feedback_deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < feedback_deadline)
    {
        joint_publisher->publish(joint_state);
        wrench_publisher->publish(wrench);
        robot_state_publisher->publish(robot_state);
        if (!controller->feedback().stale)
        {
            feedback_ready = true;
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    if (!feedback_ready)
    {
        shutdown();
        FAIL() << "未收到新鲜的假关节和 FT 反馈";
        return;
    }

    wrench.wrench.force.z = std::numeric_limits<double>::quiet_NaN();
    const auto invalid_feedback_deadline =
        std::chrono::steady_clock::now() + 250ms;
    while (std::chrono::steady_clock::now() < invalid_feedback_deadline)
    {
        joint_publisher->publish(joint_state);
        wrench_publisher->publish(wrench);
        robot_state_publisher->publish(robot_state);
        std::this_thread::sleep_for(10ms);
    }
    EXPECT_TRUE(controller->feedback().stale);

    wrench.wrench.force.z = 0.2;
    feedback_ready = false;
    const auto recovery_deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < recovery_deadline)
    {
        joint_publisher->publish(joint_state);
        wrench_publisher->publish(wrench);
        robot_state_publisher->publish(robot_state);
        if (!controller->feedback().stale)
        {
            feedback_ready = true;
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    if (!feedback_ready)
    {
        shutdown();
        FAIL() << "有效 FT 反馈恢复后适配器仍报告过期";
        return;
    }
    // 为控制器内部 TF listener 留出接收静态变换的时间。
    std::this_thread::sleep_for(50ms);

    robot_state.power_state = 0;
    for (int attempt = 0; attempt < 5; ++attempt)
    {
        robot_state_publisher->publish(robot_state);
        std::this_thread::sleep_for(10ms);
    }
    const auto unpowered_result = controller->start(make_request());
    EXPECT_FALSE(unpowered_result.result.success);
    EXPECT_EQ(
        unpowered_result.result.error,
        massage_motion::ComplianceError::kBackendUnavailable);
    robot_state.power_state = 1;
    for (int attempt = 0; attempt < 5; ++attempt)
    {
        robot_state_publisher->publish(robot_state);
        joint_publisher->publish(joint_state);
        wrench_publisher->publish(wrench);
        std::this_thread::sleep_for(10ms);
    }

    auto strict_request = make_request();
    strict_request.require_release_confirmation = true;
    EXPECT_EQ(controller->configure(strict_request).result.error,
        massage_motion::ComplianceError::kUnsupportedOperation);
    EXPECT_EQ(controller->start(strict_request).result.error,
        massage_motion::ComplianceError::kUnsupportedOperation);
    EXPECT_EQ(config_calls.load(), 0);
    EXPECT_EQ(soft_limit_calls.load(), 0);

    const auto configure_result = controller->configure(make_request());
    ASSERT_TRUE(configure_result.result.success) << configure_result.result.message;
    EXPECT_EQ(
        controller->status(), massage_motion::ComplianceStatus::kIdle);
    {
        std::lock_guard<std::mutex> lock(enable_mutex);
        EXPECT_TRUE(enable_requests.empty());
    }
    soft_limit_calls.store(0);
    config_calls.store(0);
    {
        std::lock_guard<std::mutex> lock(config_mutex);
        config_requests.clear();
    }

    const auto start_result = controller->start(make_request());
    if (!start_result.result.success)
    {
        shutdown();
        FAIL() << start_result.result.message;
        return;
    }
    EXPECT_EQ(
        controller->status(),
        massage_motion::ComplianceStatus::kActive);
    massage_motion::ComplianceReference invalid_reference;
    invalid_reference.joint_names = {"joint_1"};
    invalid_reference.positions = {0.0};
    EXPECT_FALSE(controller->update_reference(invalid_reference));

    massage_motion::ComplianceReference valid_reference;
    valid_reference.joint_names.assign(
        config.joint_names.begin(), config.joint_names.end());
    valid_reference.positions.assign(config.joint_names.size(), 0.0);
    EXPECT_FALSE(controller->update_reference(valid_reference));

    const auto stop_result = controller->stop();
    EXPECT_TRUE(stop_result.result.success) << stop_result.result.message;
    EXPECT_EQ(
        controller->status(),
        massage_motion::ComplianceStatus::kStopped);
    EXPECT_EQ(soft_limit_calls.load(), 1);
    EXPECT_EQ(config_calls.load(), 6);
    {
        std::lock_guard<std::mutex> lock(config_mutex);
        const auto enabled_axis = std::find_if(
            config_requests.begin(), config_requests.end(),
            [](const auto & request) {return request.axis == 2;});
        ASSERT_NE(enabled_axis, config_requests.end());
        EXPECT_EQ(enabled_axis->option, 1);
        EXPECT_DOUBLE_EQ(enabled_axis->maximum_speed_wrench, 3.0);
        EXPECT_DOUBLE_EQ(enabled_axis->constant_wrench, 0.4);
        EXPECT_DOUBLE_EQ(enabled_axis->rebound_wrench, 0.2);
    }
    {
        std::lock_guard<std::mutex> lock(enable_mutex);
        EXPECT_EQ(enable_requests.size(), 2U);
        if (enable_requests.size() >= 2U)
        {
            EXPECT_TRUE(enable_requests[0]);
            EXPECT_FALSE(enable_requests[1]);
        }
    }
    EXPECT_TRUE(controller->reset());
    EXPECT_EQ(controller->status(), massage_motion::ComplianceStatus::kIdle);

    wrench.wrench.force.z = 0.2;
    for (int attempt = 0; attempt < 5; ++attempt)
    {
        joint_publisher->publish(joint_state);
        wrench_publisher->publish(wrench);
        robot_state_publisher->publish(robot_state);
        std::this_thread::sleep_for(10ms);
    }
    const auto second_start = controller->start(make_request());
    ASSERT_TRUE(second_start.result.success) << second_start.result.message;
    wrench.wrench.force.z = 6.0;
    const auto fault_deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < fault_deadline &&
        controller->status() == massage_motion::ComplianceStatus::kActive)
    {
        joint_publisher->publish(joint_state);
        wrench_publisher->publish(wrench);
        robot_state_publisher->publish(robot_state);
        std::this_thread::sleep_for(10ms);
    }
    EXPECT_EQ(
        controller->status(), massage_motion::ComplianceStatus::kStopped);
    const auto preserved_fault = controller->stop();
    EXPECT_FALSE(preserved_fault.result.success);
    EXPECT_EQ(
        preserved_fault.result.error,
        massage_motion::ComplianceError::kLimitExceeded);
    // The real monitor limit fault remains the primary result. Its successful
    // false reply/off readback is an independent STOP command receipt.
    EXPECT_EQ(preserved_fault.evidence.operation, "STOP");
    EXPECT_EQ(preserved_fault.evidence.delivery,
        massage_motion::CommandDelivery::kReplyReceived);
    EXPECT_EQ(preserved_fault.evidence.outcome,
        massage_motion::CommandOutcome::kSucceeded);
    EXPECT_FALSE(preserved_fault.evidence.recovery_required);
    EXPECT_EQ(preserved_fault.evidence.command_identity.logical_request_id,
        std::optional<std::string>(make_request().request_id));
    EXPECT_FALSE(preserved_fault.evidence.command_identity.target_session_id.has_value());
    EXPECT_TRUE(controller->reset());

    shutdown();
    (void)soft_limit_service;
    (void)config_service;
    (void)enable_service;
    (void)frame_service;
    (void)state_service;
}

// Keep the original controller, transport and healthy feedback live while a
// particular enable request remains unresolved. A deferred reply returns from
// the service callback, so the same callback group can receive cleanup disable.
class LegacyEnableDebtFixture
{
public:
    using Enable = std_srvs::srv::SetBool;
    struct Event
    {
        std::string phase;
        bool enabled;
        rmw_request_id_t identity;
    };
    struct Writes
    {
        std::array<unsigned, 3> configuration{};  // frame, soft limits, axes
        std::vector<bool> enable;
    };
    static bool same_request(const Event & left, const Event & right)
    {
        return left.identity.sequence_number == right.identity.sequence_number &&
            std::equal(std::begin(left.identity.writer_guid), std::end(left.identity.writer_guid),
                std::begin(right.identity.writer_guid));
    }

    LegacyEnableDebtFixture()
        : adapter_(std::make_shared<rclcpp::Node>("legacy_enable_debt_adapter")),
          backend_(std::make_shared<rclcpp::Node>("legacy_enable_debt_backend")),
          executor_(rclcpp::ExecutorOptions(), 4)
    {
        config_.wrench_topic = "/test_jaka/wrench";
        config_.soft_limit_service = "/test_jaka/set_ft_soft_limit";
        config_.config_service = "/test_jaka/set_admittance_config";
        config_.enable_service = "/test_jaka/enable_admittance";
        config_.force_control_frame_service = "/test_jaka/set_force_control_frame";
        config_.admittance_state_service = "/test_jaka/get_admittance_state";
        config_.joint_state_topic = "/test_jaka/joint_states";
        config_.robot_state_topic = "/test_jaka/robot_states";
        config_.wrench_frame = "test_ft";
        config_.base_frame = "test_world";
        config_.tool_frame = "test_tool";
        config_.service_timeout = 0.5;
        config_.feedback_timeout = 0.2;
        config_.state_timeout = 0.2;
        config_.monitor_period = 0.005;
        config_.maximum_speed_wrench[2] = 3.0;
        config_.rebound_wrench[2] = 0.2;
        services_.push_back(backend_->create_service<
            massage_msgs::srv::SetTorqueSensorSoftLimit>(
            config_.soft_limit_service,
            [this](std::shared_ptr<massage_msgs::srv::SetTorqueSensorSoftLimit::Request> request,
                std::shared_ptr<massage_msgs::srv::SetTorqueSensorSoftLimit::Response> response)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++writes_.configuration[1];
                soft_limits_ = request->limits;
                response->success = true;
            }));
        services_.push_back(backend_->create_service<
            massage_msgs::srv::SetAdmittanceConfig>(
            config_.config_service,
            [this](std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Request> request,
                std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Response> response)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++writes_.configuration[2];
                axes_[static_cast<std::size_t>(request->axis)] = *request;
                response->success = true;
            }));
        services_.push_back(backend_->create_service<
            massage_msgs::srv::SetForceControlFrame>(
            config_.force_control_frame_service,
            [this](std::shared_ptr<massage_msgs::srv::SetForceControlFrame::Request> request,
                std::shared_ptr<massage_msgs::srv::SetForceControlFrame::Response> response)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++writes_.configuration[0];
                frame_ = request->frame;
                response->success = true;
            }));
        enable_service_ = backend_->create_service<Enable>(config_.enable_service,
            [this](rclcpp::Service<Enable>::SharedPtr service,
                std::shared_ptr<rmw_request_id_t> identity,
                std::shared_ptr<Enable::Request> request)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                writes_.enable.push_back(request->data);
                events_.push_back({"received", request->data, *identity});
                if (request->data)
                {
                    pending_enables_.push_back(identity);
                    changed_.notify_all();
                    return;
                }
                enabled_ = false;
                Enable::Response response;
                response.success = true;
                response.message = "fake disable replied; earlier enable still unresolved";
                service->send_response(*identity, response);
                events_.push_back({"replied", false, *identity});
                changed_.notify_all();
            });
        services_.push_back(backend_->create_service<
            massage_msgs::srv::GetAdmittanceState>(
            config_.admittance_state_service,
            [this](std::shared_ptr<massage_msgs::srv::GetAdmittanceState::Request>,
                std::shared_ptr<massage_msgs::srv::GetAdmittanceState::Response> response)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                response->success = true;
                response->soft_limits = soft_limits_;
                response->force_control_enabled = false;
                response->manual_admittance_commanded = enabled_;
                response->control_idle = !enabled_;
                response->control_owner = enabled_ ? "compliance" : "idle";
                response->force_control_frame = frame_;
                for (std::size_t axis = 0; axis < axes_.size(); ++axis)
                {
                    response->axis_options[axis] = axes_[axis].option;
                    response->maximum_speed_wrench[axis] = axes_[axis].maximum_speed_wrench;
                    response->constant_wrench[axis] = axes_[axis].constant_wrench;
                    response->normal_track[axis] = axes_[axis].normal_track;
                    response->rebound_wrench[axis] = axes_[axis].rebound_wrench;
                }
            }));
        wrench_ = backend_->create_publisher<geometry_msgs::msg::WrenchStamped>(
            config_.wrench_topic, rclcpp::SensorDataQoS());
        joints_ = backend_->create_publisher<sensor_msgs::msg::JointState>(
            config_.joint_state_topic, rclcpp::SensorDataQoS());
        robot_ = backend_->create_publisher<massage_msgs::msg::RobotMsg>(
            config_.robot_state_topic, rclcpp::SensorDataQoS());
        controller = std::make_shared<massage_jaka::JakaComplianceController>(adapter_, config_);
        broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(backend_);
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = backend_->now();
        transform.header.frame_id = config_.base_frame;
        transform.child_frame_id = config_.tool_frame;
        transform.transform.rotation.w = 1.0;
        broadcaster_->sendTransform(transform);
        // The existing fixture's 10ms feedback cadence, not a delayed-enable
        // sleep. No callback is held while the service reply is deferred.
        publisher_ = backend_->create_wall_timer(10ms, [this]()
            {
                sensor_msgs::msg::JointState joints;
                joints.header.stamp = backend_->now();
                joints.name.assign(config_.joint_names.begin(), config_.joint_names.end());
                joints.position.assign(config_.joint_names.size(), 0.0);
                geometry_msgs::msg::WrenchStamped wrench;
                wrench.header.stamp = backend_->now();
                wrench.header.frame_id = config_.wrench_frame;
                wrench.wrench.force.z = 0.2;
                massage_msgs::msg::RobotMsg robot;
                robot.power_state = 1;
                robot.servo_state = 1;
                robot.motion_state = 0;
                robot.collision_state = 0;
                joints_->publish(joints);
                wrench_->publish(wrench);
                robot_->publish(robot);
                changed_.notify_all();
            });
        executor_.add_node(adapter_);
        executor_.add_node(backend_);
        spin_ = std::thread([this]() {executor_.spin();});
    }

    ~LegacyEnableDebtFixture()
    {
        // Cleanup is outside the oracle and still has an executor for replies.
        // A failed/throwing cleanup must not skip subscription quiescence.
        bool cleanup_threw = false;
        try
        {
            (void)controller->stop();
        }
        catch (...)
        {
            cleanup_threw = true;
        }
        publisher_->cancel();
        executor_.cancel();
        if (spin_.joinable()) {spin_.join();}
        // No executor callback can now reach the controller's captured this.
        // On an exceptional setup/cleanup path its original destructor may
        // still perform the existing bounded disable wait without a responder.
        controller.reset();
        if (cleanup_threw)
        {
            ADD_FAILURE() << "fixture stop cleanup threw; callbacks quiesced before destruction";
        }
    }

    bool wait_for_feedback()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return changed_.wait_for(lock, 1s, [this]() {return !controller->feedback().stale;});
    }
    massage_motion::ComplianceOperationResult configure_after_initial_feedback()
    {
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        auto result = controller->configure(make_request());
        // Wrench/joint readiness does not imply the separate robot-state
        // callback has run. Only await that initial, pre-write rejection;
        // never retry a configuration write or hide another backend failure.
        while (!result.result.success &&
            result.result.error == massage_motion::ComplianceError::kBackendUnavailable &&
            result.result.message == "JAKA 机器人状态尚未收到" &&
            result.evidence.delivery == massage_motion::CommandDelivery::kNotSent &&
            std::chrono::steady_clock::now() < deadline)
        {
            const auto pending_writes = writes();
            const bool no_writes = pending_writes.configuration == std::array<unsigned, 3>{} &&
                pending_writes.enable.empty();
            EXPECT_TRUE(no_writes) << "initial robot-state wait must not repeat a write";
            if (!no_writes) {return result;}
            {
                std::unique_lock<std::mutex> lock(mutex_);
                changed_.wait_until(lock, deadline);
            }
            result = controller->configure(make_request());
        }
        return result;
    }
    Writes writes() const
    {std::lock_guard<std::mutex> lock(mutex_); return writes_;}
    std::vector<Event> events() const
    {std::lock_guard<std::mutex> lock(mutex_); return events_;}
    bool enabled() const
    {std::lock_guard<std::mutex> lock(mutex_); return enabled_;}
    std::size_t unresolved() const
    {std::lock_guard<std::mutex> lock(mutex_); return pending_enables_.size();}
    void apply_and_reply_to_first_enable()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto identity = pending_enables_.at(0);
        enabled_ = true;
        events_.push_back({"applied", true, *identity});
        Enable::Response response;
        response.success = true;
        response.message = "fake original enable completed after disable reply";
        enable_service_->send_response(*identity, response);
        events_.push_back({"replied", true, *identity});
        pending_enables_.erase(pending_enables_.begin());
    }

    std::shared_ptr<massage_jaka::JakaComplianceController> controller;

private:
    rclcpp::Node::SharedPtr adapter_, backend_;
    massage_jaka::JakaComplianceConfig config_;
    mutable std::mutex mutex_;
    std::condition_variable changed_;
    Writes writes_;
    std::vector<Event> events_;
    std::vector<std::shared_ptr<rmw_request_id_t>> pending_enables_;
    bool enabled_{false};
    std::int32_t frame_{0};
    std::array<double, 6> soft_limits_{};
    std::array<massage_msgs::srv::SetAdmittanceConfig::Request, 6> axes_{};
    std::vector<rclcpp::ServiceBase::SharedPtr> services_;
    rclcpp::Service<Enable>::SharedPtr enable_service_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
    rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr robot_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
    rclcpp::TimerBase::SharedPtr publisher_;
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread spin_;
};

TEST_F(JakaComplianceControllerTest, LateEnableKeepsRecoveryDebtAfterDisableReply)
{
    LegacyEnableDebtFixture fixture;
    ASSERT_TRUE(fixture.wait_for_feedback());
    // A real positive configure/readback must succeed before testing UNKNOWN.
    const auto configured = fixture.configure_after_initial_feedback();
    ASSERT_TRUE(configured.result.success) << configured.result.message;
    const auto started = fixture.controller->start(make_request());
    ASSERT_FALSE(started.result.success);
    ASSERT_EQ(started.result.error, massage_motion::ComplianceError::kControlFailed);
    ASSERT_NE(started.result.message.find("fake disable replied; earlier enable still unresolved"),
        std::string::npos) << started.result.message;
    EXPECT_EQ(started.evidence.operation, "START");
    EXPECT_EQ(started.evidence.delivery, massage_motion::CommandDelivery::kUnknown);
    EXPECT_EQ(started.evidence.outcome, massage_motion::CommandOutcome::kUnknown);
    EXPECT_TRUE(started.evidence.recovery_required);
    ASSERT_TRUE(started.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*started.evidence.command_identity.logical_request_id, make_request().request_id);
    EXPECT_FALSE(started.evidence.command_identity.target_session_id.has_value());
    EXPECT_FALSE(started.snapshot.stale);
    const auto frozen_started = started;
    const auto before_late = fixture.events();
    ASSERT_EQ(before_late.size(), 3U);
    EXPECT_EQ(before_late[0].phase, "received");
    EXPECT_TRUE(before_late[0].enabled);
    EXPECT_EQ(before_late[1].phase, "received");
    EXPECT_FALSE(before_late[1].enabled);
    EXPECT_EQ(before_late[2].phase, "replied");
    EXPECT_FALSE(before_late[2].enabled);
    EXPECT_TRUE(LegacyEnableDebtFixture::same_request(before_late[1], before_late[2]));
    EXPECT_FALSE(LegacyEnableDebtFixture::same_request(before_late[0], before_late[1]));
    ASSERT_EQ(fixture.unresolved(), 1U);
    ASSERT_FALSE(fixture.enabled());

    // A successful false reply cannot settle that original unresolved true.
    const auto unresolved_stop = fixture.controller->stop();
    EXPECT_FALSE(unresolved_stop.result.success);
    EXPECT_EQ(unresolved_stop.evidence.operation, "STOP");
    EXPECT_TRUE(unresolved_stop.evidence.recovery_required);
    EXPECT_FALSE(unresolved_stop.evidence.command_identity.target_session_id.has_value());
    expect_operation_value_unchanged(started, frozen_started);
    const auto commands_before_late = fixture.writes().enable.size();
    fixture.apply_and_reply_to_first_enable();
    ASSERT_TRUE(fixture.enabled());
    const auto after_late = fixture.events();
    ASSERT_GE(after_late.size(), 5U);
    const auto & late_reply = after_late.back();
    const auto & late_apply = after_late[after_late.size() - 2];
    EXPECT_EQ(late_apply.phase, "applied");
    EXPECT_TRUE(LegacyEnableDebtFixture::same_request(late_apply, before_late[0]));
    EXPECT_EQ(late_reply.phase, "replied");
    EXPECT_TRUE(late_reply.enabled);
    EXPECT_TRUE(LegacyEnableDebtFixture::same_request(late_reply, before_late[0]));
    // Once the old enable really completes, cleanup still owes a real disable.
    const auto settled_stop = fixture.controller->stop();
    EXPECT_FALSE(settled_stop.evidence.command_identity.target_session_id.has_value());
    EXPECT_GT(fixture.writes().enable.size(), commands_before_late);
    EXPECT_FALSE(fixture.enabled());
    expect_operation_value_unchanged(started, frozen_started);
}

TEST_F(JakaComplianceControllerTest, UnknownEnableRejectsStartAndReset)
{
    LegacyEnableDebtFixture fixture;
    ASSERT_TRUE(fixture.wait_for_feedback());
    const auto configured = fixture.configure_after_initial_feedback();
    ASSERT_TRUE(configured.result.success) << configured.result.message;
    const auto first = fixture.controller->start(make_request());
    ASSERT_FALSE(first.result.success);
    ASSERT_EQ(first.result.error, massage_motion::ComplianceError::kControlFailed);
    ASSERT_NE(first.result.message.find("fake disable replied; earlier enable still unresolved"),
        std::string::npos) << first.result.message;
    EXPECT_EQ(first.evidence.operation, "START");
    EXPECT_EQ(first.evidence.delivery, massage_motion::CommandDelivery::kUnknown);
    EXPECT_EQ(first.evidence.outcome, massage_motion::CommandOutcome::kUnknown);
    EXPECT_TRUE(first.evidence.recovery_required);
    ASSERT_TRUE(first.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*first.evidence.command_identity.logical_request_id, make_request().request_id);
    EXPECT_FALSE(first.evidence.command_identity.target_session_id.has_value());
    EXPECT_FALSE(first.snapshot.stale);
    const auto frozen_first = first;
    const auto unresolved_trace = fixture.events();
    ASSERT_EQ(unresolved_trace.size(), 3U);
    ASSERT_TRUE(unresolved_trace[0].enabled);
    ASSERT_EQ(unresolved_trace[0].phase, "received");
    ASSERT_FALSE(unresolved_trace[1].enabled);
    ASSERT_EQ(unresolved_trace[1].phase, "received");
    ASSERT_FALSE(unresolved_trace[2].enabled);
    ASSERT_EQ(unresolved_trace[2].phase, "replied");
    EXPECT_TRUE(LegacyEnableDebtFixture::same_request(unresolved_trace[1], unresolved_trace[2]));
    EXPECT_FALSE(LegacyEnableDebtFixture::same_request(unresolved_trace[0], unresolved_trace[1]));
    ASSERT_EQ(fixture.unresolved(), 1U);
    ASSERT_FALSE(fixture.enabled());
    ASSERT_FALSE(fixture.controller->feedback().stale);
    const auto before = fixture.writes();

    const auto reset = fixture.controller->reset_with_result();
    EXPECT_FALSE(reset.result.success);
    EXPECT_EQ(reset.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(reset.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_TRUE(reset.evidence.recovery_required);
    EXPECT_FALSE(reset.evidence.command_identity.target_session_id.has_value());
    expect_operation_value_unchanged(first, frozen_first);
    EXPECT_NE(fixture.controller->status(), massage_motion::ComplianceStatus::kIdle);
    const auto after_reset = fixture.writes();
    EXPECT_EQ(after_reset.configuration, before.configuration);
    EXPECT_EQ(after_reset.enable, before.enable);
    auto next = make_request();
    next.request_id = "unknown_enable_second_start";
    const auto restarted = fixture.controller->start(next);
    EXPECT_FALSE(restarted.result.success);
    EXPECT_EQ(restarted.evidence.operation, "START");
    EXPECT_EQ(restarted.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(restarted.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_TRUE(restarted.evidence.recovery_required);
    ASSERT_TRUE(restarted.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*restarted.evidence.command_identity.logical_request_id, next.request_id);
    EXPECT_FALSE(restarted.evidence.command_identity.target_session_id.has_value());
    expect_operation_value_unchanged(first, frozen_first);
    const auto after_start = fixture.writes();
    EXPECT_EQ(after_start.configuration, before.configuration);
    EXPECT_EQ(after_start.enable, before.enable);
    EXPECT_EQ(fixture.unresolved(), 1U);
    EXPECT_FALSE(fixture.enabled());
    // Do not release the first enable before testing the real rejection gate:
    // an enabled-state mismatch would mask the missing UNKNOWN start guard.
}

}  // namespace

namespace {
void expect_explicitly_unavailable(const massage_motion::ComplianceFeedback & snapshot)
{
    EXPECT_EQ(snapshot.feedback_source, "unavailable");
    EXPECT_TRUE(snapshot.stale);
    EXPECT_TRUE(std::isinf(snapshot.age));
    EXPECT_FALSE(snapshot.mode_valid);
}

TEST_F(JakaComplianceControllerTest, RejectedNewRequestsKeepTheirOwnIdentityWithoutWrites)
{
    LegacyEnableDebtFixture fixture;
    ASSERT_TRUE(fixture.wait_for_feedback());
    const auto configured = fixture.configure_after_initial_feedback();
    ASSERT_TRUE(configured.result.success) << configured.result.message;
    const auto frozen_configured = configured;
    const auto before = fixture.writes();

    auto invalid = make_request();
    invalid.request_id = "legacy_invalid_new_configuration";
    invalid.timeout = std::numeric_limits<double>::quiet_NaN();
    const auto rejected_configure = fixture.controller->configure(invalid);
    EXPECT_FALSE(rejected_configure.result.success);
    EXPECT_EQ(rejected_configure.evidence.operation, "CONFIGURE");
    EXPECT_EQ(rejected_configure.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(rejected_configure.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_FALSE(rejected_configure.evidence.recovery_required);
    ASSERT_TRUE(rejected_configure.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*rejected_configure.evidence.command_identity.logical_request_id, invalid.request_id);
    EXPECT_FALSE(rejected_configure.evidence.command_identity.target_session_id.has_value());
    expect_explicitly_unavailable(rejected_configure.snapshot);

    auto strict = make_request();
    strict.request_id = "legacy_unsupported_new_start";
    strict.require_release_confirmation = true;
    const auto rejected_start = fixture.controller->start(strict);
    EXPECT_FALSE(rejected_start.result.success);
    EXPECT_EQ(rejected_start.result.error, massage_motion::ComplianceError::kUnsupportedOperation);
    EXPECT_EQ(rejected_start.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(rejected_start.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    ASSERT_TRUE(rejected_start.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*rejected_start.evidence.command_identity.logical_request_id, strict.request_id);
    EXPECT_FALSE(rejected_start.evidence.command_identity.target_session_id.has_value());
    expect_explicitly_unavailable(rejected_start.snapshot);
    EXPECT_EQ(fixture.writes().configuration, before.configuration);
    EXPECT_EQ(fixture.writes().enable, before.enable);
    expect_operation_value_unchanged(configured, frozen_configured);
}

TEST_F(JakaComplianceControllerTest, ConfigureRefusesUnresolvedEnableWithoutWrites)
{
    LegacyEnableDebtFixture fixture;
    ASSERT_TRUE(fixture.wait_for_feedback());
    const auto configured = fixture.configure_after_initial_feedback();
    ASSERT_TRUE(configured.result.success) << configured.result.message;
    const auto frozen_configured = configured;
    const auto started = fixture.controller->start(make_request());
    ASSERT_FALSE(started.result.success);
    ASSERT_EQ(started.evidence.delivery, massage_motion::CommandDelivery::kUnknown);
    ASSERT_EQ(fixture.unresolved(), 1U);
    ASSERT_FALSE(fixture.enabled());
    const auto frozen_started = started;
    const auto before = fixture.writes();
    auto next = make_request();
    next.request_id = "legacy_configuration_while_enable_unknown";
    const auto rejected = fixture.controller->configure(next);
    EXPECT_FALSE(rejected.result.success);
    EXPECT_EQ(rejected.evidence.operation, "CONFIGURE");
    EXPECT_EQ(rejected.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(rejected.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_TRUE(rejected.evidence.recovery_required);
    ASSERT_TRUE(rejected.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*rejected.evidence.command_identity.logical_request_id, next.request_id);
    EXPECT_FALSE(rejected.evidence.command_identity.target_session_id.has_value());
    expect_explicitly_unavailable(rejected.snapshot);
    EXPECT_EQ(fixture.writes().configuration, before.configuration);
    EXPECT_EQ(fixture.writes().enable, before.enable);
    expect_operation_value_unchanged(configured, frozen_configured);
    expect_operation_value_unchanged(started, frozen_started);
}

TEST_F(JakaComplianceControllerTest, UnsupportedReferenceDoesNotBorrowConfigureIdentity)
{
    LegacyEnableDebtFixture fixture;
    ASSERT_TRUE(fixture.wait_for_feedback());
    const auto configured = fixture.configure_after_initial_feedback();
    ASSERT_TRUE(configured.result.success) << configured.result.message;
    const auto frozen_configured = configured;
    const auto before = fixture.writes();
    massage_motion::ComplianceReference reference;
    const auto rejected = fixture.controller->update_reference_with_result(reference);
    EXPECT_FALSE(rejected.result.success);
    EXPECT_EQ(rejected.result.error, massage_motion::ComplianceError::kUnsupportedOperation);
    EXPECT_EQ(rejected.evidence.operation, "UPDATE_REFERENCE");
    EXPECT_EQ(rejected.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(rejected.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_FALSE(rejected.evidence.command_identity.logical_request_id.has_value());
    EXPECT_FALSE(rejected.evidence.command_identity.target_session_id.has_value());
    expect_explicitly_unavailable(rejected.snapshot);
    EXPECT_EQ(fixture.writes().configuration, before.configuration);
    EXPECT_EQ(fixture.writes().enable, before.enable);
    expect_operation_value_unchanged(configured, frozen_configured);
}

TEST_F(JakaComplianceControllerTest, PreEnableRejectionDoesNotInventRecoveryDebt)
{
    LegacyEnableDebtFixture fixture;
    ASSERT_TRUE(fixture.wait_for_feedback());
    const auto before = fixture.writes();
    auto invalid = make_request();
    invalid.request_id = "legacy_invalid_before_enable";
    invalid.timeout = std::numeric_limits<double>::quiet_NaN();
    const auto rejected = fixture.controller->start(invalid);
    EXPECT_FALSE(rejected.result.success);
    EXPECT_EQ(rejected.evidence.operation, "START");
    EXPECT_EQ(rejected.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(rejected.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_FALSE(rejected.evidence.recovery_required);
    ASSERT_TRUE(rejected.evidence.command_identity.logical_request_id.has_value());
    EXPECT_EQ(*rejected.evidence.command_identity.logical_request_id, invalid.request_id);
    EXPECT_FALSE(rejected.evidence.command_identity.target_session_id.has_value());
    expect_explicitly_unavailable(rejected.snapshot);
    EXPECT_EQ(fixture.writes().configuration, before.configuration);
    EXPECT_EQ(fixture.writes().enable, before.enable);
}
} // namespace
