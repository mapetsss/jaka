#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include "gtest/gtest.h"
#include "massage_msgs/srv/get_tool_drive_state.hpp"
#include "massage_msgs/srv/set_tool_drive_config.hpp"
#include "massage_msgs/srv/set_tool_drive_frame.hpp"
#include "massage_msgs/srv/set_tool_drive_tuning.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "massage_jaka/jaka_tool_drive_client.hpp"
#include "massage_motion/compliance_operation_evidence.hpp"
#include "massage_motion/compliance_types.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"

namespace {
template<class Receipt>
void expect_tool_identity_unavailable(const Receipt & value)
{
    EXPECT_FALSE(value.evidence.command_identity.logical_request_id.has_value());
    EXPECT_FALSE(value.evidence.command_identity.target_session_id.has_value());
}

template<class Receipt>
void expect_tool_value_unchanged(const Receipt & value, const Receipt & frozen)
{
    SCOPED_TRACE("Tool return is a value, not the next operation's mutable state");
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
    EXPECT_EQ(value.snapshot.success, frozen.snapshot.success);
    EXPECT_EQ(value.snapshot.enabled, frozen.snapshot.enabled);
    EXPECT_EQ(value.snapshot.warning_state, frozen.snapshot.warning_state);
    EXPECT_EQ(value.snapshot.frame, frozen.snapshot.frame);
    EXPECT_EQ(value.snapshot.sensitivity_level, frozen.snapshot.sensitivity_level);
    EXPECT_EQ(value.snapshot.warning_range, frozen.snapshot.warning_range);
    EXPECT_EQ(value.snapshot.control_owner, frozen.snapshot.control_owner);
    EXPECT_EQ(value.snapshot.axis_options, frozen.snapshot.axis_options);
    EXPECT_EQ(value.snapshot.rebound, frozen.snapshot.rebound);
    EXPECT_EQ(value.snapshot.rigidity, frozen.snapshot.rigidity);
    EXPECT_EQ(value.snapshot.message, frozen.snapshot.message);
}
} // namespace

TEST(JakaToolDriveClientTest, ConfiguresStartsReadsAndStops)
{
    if (!rclcpp::ok())
    {
        int argc = 0;
        rclcpp::InitOptions options;
        options.set_domain_id(jaka::test::isolated_domain());
        rclcpp::init(argc, nullptr, options);
    }
    auto node = std::make_shared<rclcpp::Node>("jaka_tool_drive_client_test");
    std::array<std::int32_t, 6> options{};
    std::array<double, 6> rebound{};
    std::array<double, 6> rigidity{};
    std::int32_t frame = 0;
    std::int32_t sensitivity_level = 3;
    std::int32_t warning_range = 2;
    std::size_t tuning_calls = 0;
    std::atomic<int> enable_delay_ms{0};
    std::atomic<std::size_t> enable_calls{0};
    bool enabled = false;
    bool ignore_next_enable = false;
    std::size_t disable_calls = 0;

    auto config_service =
        node->create_service<massage_msgs::srv::SetToolDriveConfig>(
        "/test_tool_drive/config",
        [&](const massage_msgs::srv::SetToolDriveConfig::Request::SharedPtr request,
            massage_msgs::srv::SetToolDriveConfig::Response::SharedPtr response)
        {
            const auto axis = static_cast<std::size_t>(request->axis);
            options[axis] = request->option;
            rebound[axis] = request->rebound;
            rigidity[axis] = request->rigidity;
            response->success = true;
        });
    auto frame_service =
        node->create_service<massage_msgs::srv::SetToolDriveFrame>(
        "/test_tool_drive/frame",
        [&](const massage_msgs::srv::SetToolDriveFrame::Request::SharedPtr request,
            massage_msgs::srv::SetToolDriveFrame::Response::SharedPtr response)
        {
            frame = request->frame;
            response->success = true;
        });
    auto tuning_service =
        node->create_service<massage_msgs::srv::SetToolDriveTuning>(
        "/test_tool_drive/tuning",
        [&](const massage_msgs::srv::SetToolDriveTuning::Request::SharedPtr request,
            massage_msgs::srv::SetToolDriveTuning::Response::SharedPtr response)
        {
            sensitivity_level = request->sensitivity_level;
            warning_range = request->warning_range;
            ++tuning_calls;
            response->success = true;
        });
    auto state_service =
        node->create_service<massage_msgs::srv::GetToolDriveState>(
        "/test_tool_drive/state",
        [&](const massage_msgs::srv::GetToolDriveState::Request::SharedPtr,
            massage_msgs::srv::GetToolDriveState::Response::SharedPtr response)
        {
            response->success = true;
            response->enabled = enabled;
            response->frame = frame;
            response->sensitivity_level = sensitivity_level;
            response->warning_range = warning_range;
            response->control_owner = enabled ? "tool_drive" : "idle";
            response->axis_options = options;
            response->rebound = rebound;
            response->rigidity = rigidity;
        });
    auto enable_service = node->create_service<std_srvs::srv::SetBool>(
        "/test_tool_drive/enable",
        [&](const std_srvs::srv::SetBool::Request::SharedPtr request,
            std_srvs::srv::SetBool::Response::SharedPtr response)
        {
            if (request->data)
            {
                ++enable_calls;
            }
            if (request->data && ignore_next_enable)
            {
                ignore_next_enable = false;
            }
            else
            {
                enabled = request->data;
            }
            if (!request->data)
            {
                ++disable_calls;
            }
            if (request->data && enable_delay_ms.load() > 0)
                std::this_thread::sleep_for(std::chrono::milliseconds(enable_delay_ms.load()));
            response->success = true;
        });

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() {executor.spin();});

    massage_jaka::JakaToolDriveConfig config;
    config.config_service = "/test_tool_drive/config";
    config.frame_service = "/test_tool_drive/frame";
    config.tuning_service = "/test_tool_drive/tuning";
    config.state_service = "/test_tool_drive/state";
    config.enable_service = "/test_tool_drive/enable";
    config.axis = 2;
    config.frame = 0;
    config.rebound = 0.2;
    config.rigidity = 0.3;
    config.preserve_existing_axis_parameters = false;
    config.service_timeout = 1.0;
    massage_jaka::JakaToolDriveClient client(node, config);

    const auto configured = client.configure();
    EXPECT_TRUE(configured.result.success) << configured.result.message;
    EXPECT_EQ(configured.evidence.operation, "CONFIGURE");
    expect_tool_identity_unavailable(configured);
    EXPECT_TRUE(configured.snapshot.success); // valid readback, distinct from command success
    EXPECT_FALSE(configured.snapshot.enabled);
    EXPECT_EQ(configured.snapshot.frame, 0);
    EXPECT_EQ(configured.snapshot.control_owner, "idle");
    EXPECT_EQ(configured.snapshot.axis_options, options);
    EXPECT_EQ(configured.snapshot.rebound, rebound);
    EXPECT_EQ(configured.snapshot.rigidity, rigidity);
    const auto frozen_configured = configured;
    EXPECT_EQ(options[2], 1);
    EXPECT_DOUBLE_EQ(rebound[2], 0.2);
    EXPECT_DOUBLE_EQ(rigidity[2], 0.3);
    EXPECT_EQ(tuning_calls, 0U);
    EXPECT_EQ(client.state().sensitivity_level, 3);
    EXPECT_EQ(client.state().warning_range, 2);
    const auto started = client.start();
    EXPECT_TRUE(started.result.success) << started.result.message;
    EXPECT_EQ(started.evidence.operation, "START");
    EXPECT_EQ(started.evidence.delivery, massage_motion::CommandDelivery::kReplyReceived);
    EXPECT_EQ(started.evidence.outcome, massage_motion::CommandOutcome::kSucceeded);
    expect_tool_identity_unavailable(started);
    EXPECT_TRUE(started.snapshot.success);
    EXPECT_TRUE(started.snapshot.enabled);
    EXPECT_EQ(started.snapshot.control_owner, "tool_drive");
    EXPECT_EQ(started.snapshot.frame, 0);
    const auto frozen_started = started;
    EXPECT_TRUE(client.state().enabled);
    const auto stopped = client.stop();
    EXPECT_TRUE(stopped.result.success) << stopped.result.message;
    EXPECT_EQ(stopped.evidence.operation, "STOP");
    expect_tool_identity_unavailable(stopped);
    EXPECT_TRUE(stopped.snapshot.success);
    EXPECT_FALSE(stopped.snapshot.enabled);
    EXPECT_EQ(stopped.snapshot.control_owner, "idle");
    EXPECT_FALSE(client.state().enabled);
    expect_tool_value_unchanged(configured, frozen_configured);
    expect_tool_value_unchanged(started, frozen_started);

    auto preserve_config = config;
    preserve_config.rebound = 9.0;
    preserve_config.rigidity = 9.0;
    preserve_config.preserve_existing_axis_parameters = true;
    massage_jaka::JakaToolDriveClient preserving_client(
        node, preserve_config);
    const auto preserved = preserving_client.configure();
    EXPECT_TRUE(preserved.result.success) << preserved.result.message;
    expect_tool_identity_unavailable(preserved);
    EXPECT_DOUBLE_EQ(rebound[2], 0.2);
    EXPECT_DOUBLE_EQ(rigidity[2], 0.3);
    EXPECT_TRUE(preserved.snapshot.success);
    EXPECT_EQ(preserved.snapshot.rebound, rebound);
    EXPECT_EQ(preserved.snapshot.rigidity, rigidity);

    auto sensitivity_config = config;
    sensitivity_config.preserve_existing_sensitivity = false;
    sensitivity_config.sensitivity_level = 1;
    sensitivity_config.preserve_existing_warning_range = true;
    sensitivity_config.warning_range = 5;
    massage_jaka::JakaToolDriveClient sensitivity_client(
        node, sensitivity_config);
    const auto sensitivity_configured = sensitivity_client.configure();
    EXPECT_TRUE(sensitivity_configured.result.success) << sensitivity_configured.result.message;
    expect_tool_identity_unavailable(sensitivity_configured);
    EXPECT_EQ(tuning_calls, 1U);
    EXPECT_EQ(sensitivity_level, 1);
    EXPECT_EQ(warning_range, 2);
    EXPECT_TRUE(sensitivity_configured.snapshot.success);
    EXPECT_EQ(sensitivity_configured.snapshot.sensitivity_level, 1);
    EXPECT_EQ(sensitivity_configured.snapshot.warning_range, 2);
    const auto sensitivity_started = sensitivity_client.start();
    EXPECT_TRUE(sensitivity_started.result.success);
    expect_tool_identity_unavailable(sensitivity_started);
    const auto sensitivity_stopped = sensitivity_client.stop();
    EXPECT_TRUE(sensitivity_stopped.result.success);
    expect_tool_identity_unavailable(sensitivity_stopped);

    const auto disables_before_failed_start = disable_calls;
    ignore_next_enable = true;
    const auto failed_start = sensitivity_client.start();
    EXPECT_FALSE(failed_start.result.success);
    EXPECT_NE(failed_start.result.message.find("启用失败清理"), std::string::npos);
    expect_tool_identity_unavailable(failed_start);
    EXPECT_EQ(disable_calls, disables_before_failed_start + 1U);
    EXPECT_FALSE(sensitivity_client.state().enabled);
    EXPECT_TRUE(failed_start.snapshot.success); // cleanup's real verify read, not default false
    EXPECT_FALSE(failed_start.snapshot.enabled);
    EXPECT_EQ(failed_start.snapshot.control_owner, "idle");

    auto uncertain_config = sensitivity_config;
    uncertain_config.service_timeout = 0.05;
    massage_jaka::JakaToolDriveClient uncertain_client(node, uncertain_config);
    const auto uncertain_configured = uncertain_client.configure();
    EXPECT_TRUE(uncertain_configured.result.success) << uncertain_configured.result.message;
    expect_tool_identity_unavailable(uncertain_configured);
    const auto enables_before_unknown = enable_calls.load();
    enable_delay_ms = 250;
    const auto unknown = uncertain_client.start();
    EXPECT_FALSE(unknown.result.success);
    EXPECT_EQ(unknown.evidence.operation, "START");
    EXPECT_EQ(unknown.evidence.delivery, massage_motion::CommandDelivery::kUnknown);
    EXPECT_EQ(unknown.evidence.outcome, massage_motion::CommandOutcome::kUnknown);
    EXPECT_TRUE(unknown.evidence.recovery_required);
    expect_tool_identity_unavailable(unknown);
    const auto frozen_unknown = unknown;
    EXPECT_TRUE(uncertain_client.recovery_required());
    EXPECT_EQ(enable_calls.load(), enables_before_unknown + 1U);
    const auto rejected = uncertain_client.start(); // No second enable during UNKNOWN.
    EXPECT_FALSE(rejected.result.success);
    EXPECT_EQ(rejected.evidence.delivery, massage_motion::CommandDelivery::kNotSent);
    EXPECT_EQ(rejected.evidence.outcome, massage_motion::CommandOutcome::kRejected);
    EXPECT_TRUE(rejected.evidence.recovery_required);
    expect_tool_identity_unavailable(rejected);
    EXPECT_EQ(enable_calls.load(), enables_before_unknown + 1U);
    expect_tool_value_unchanged(unknown, frozen_unknown);
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    enable_delay_ms = 0;
    const auto settled = uncertain_client.stop();
    EXPECT_TRUE(settled.result.success) << settled.result.message;
    expect_tool_identity_unavailable(settled);
    EXPECT_FALSE(settled.evidence.recovery_required);
    EXPECT_TRUE(settled.snapshot.success);
    EXPECT_FALSE(settled.snapshot.enabled);
    EXPECT_EQ(settled.snapshot.control_owner, "idle");
    EXPECT_FALSE(uncertain_client.recovery_required());
    EXPECT_FALSE(uncertain_client.state().enabled);
    // The original true future is only waited ready by stop; its get is not
    // invented here. The existing new false future/readback performs settlement.
    expect_tool_value_unchanged(unknown, frozen_unknown);

    executor.cancel();
    spin_thread.join();
    (void)config_service;
    (void)frame_service;
    (void)tuning_service;
    (void)state_service;
    (void)enable_service;
    rclcpp::shutdown();
}
