#ifndef MASSAGE_JAKA__JAKA_TOOL_DRIVE_CLIENT_HPP_
#define MASSAGE_JAKA__JAKA_TOOL_DRIVE_CLIENT_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <future>
#include <cstdint>
#include <memory>
#include <string>

#include "massage_motion/compliance_types.hpp"
#include "massage_msgs/srv/get_tool_drive_state.hpp"
#include "massage_msgs/srv/set_tool_drive_config.hpp"
#include "massage_msgs/srv/set_tool_drive_frame.hpp"
#include "massage_msgs/srv/set_tool_drive_tuning.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace massage_jaka
{

struct JakaToolDriveConfig
{
    std::string config_service{"/jaka_driver/set_tool_drive_config"};
    std::string frame_service{"/jaka_driver/set_tool_drive_frame"};
    std::string tuning_service{"/jaka_driver/set_tool_drive_tuning"};
    std::string state_service{"/jaka_driver/get_tool_drive_state"};
    std::string enable_service{"/jaka_driver/enable_tool_drive"};
    std::int32_t axis{2};
    std::int32_t frame{0};
    double rebound{0.0};
    double rigidity{0.0};
    bool preserve_existing_axis_parameters{true};
    bool preserve_existing_sensitivity{true};
    bool preserve_existing_warning_range{true};
    std::int32_t sensitivity_level{1};
    std::int32_t warning_range{1};
    double service_timeout{3.0};
};

struct JakaToolDriveState
{
    bool success{false};
    bool enabled{false};
    std::int32_t warning_state{0};
    std::int32_t frame{0};
    std::int32_t sensitivity_level{0};
    std::int32_t warning_range{0};
    std::string control_owner;
    std::array<std::int32_t, 6> axis_options{};
    std::array<double, 6> rebound{};
    std::array<double, 6> rigidity{};
    std::string message;
};

// Tool readback validity is independent from the command's success/delivery.
struct ToolDriveOperationResult
{
    massage_motion::ComplianceResult result;
    massage_motion::ComplianceOperationEvidence evidence;
    JakaToolDriveState snapshot;
};

class JakaToolDriveClient
{
public:
    JakaToolDriveClient(
        rclcpp::Node::SharedPtr node,
        JakaToolDriveConfig config = {});

    ToolDriveOperationResult configure();
    ToolDriveOperationResult start();
    ToolDriveOperationResult stop();
    JakaToolDriveState state() const;
    bool recovery_required() const {return possible_enable_.cleanup_required.load();}

private:
    bool set_axis(
        std::int32_t axis, bool enabled, std::string & message,
        ToolDriveOperationResult & operation);
    bool verify(
        bool expected_enabled,
        const std::string & expected_owner,
        std::string & message, ToolDriveOperationResult & operation) const;
    JakaToolDriveState read_state(std::int32_t * backend_error_code) const;
    ToolDriveOperationResult stop_with_snapshot(JakaToolDriveState last_observation);
    ToolDriveOperationResult finish_operation(ToolDriveOperationResult operation,
        bool success, massage_motion::ComplianceError error, std::string message) const;

    // Same caller-sequenced ownership as the original SharedFuture. No new
    // concurrent configure/start/stop contract or mutex is introduced.
    struct PossibleEnable
    {
        rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future;
        std::chrono::steady_clock::time_point sent_at{};
        // Registered before async_send_request: invalid future is not settlement.
        std::atomic_bool cleanup_required{false};
        // Ready without get is a separate fact from a received true reply.
        // Future/time/completion are caller-sequenced, not concurrently mutable.
        enum class Completion {kNotSent, kAwaiting, kReadyUnconsumed, kReplyReceived, kUnavailable};
        Completion completion{Completion::kNotSent};
    };
    PossibleEnable possible_enable_;
    rclcpp::Node::SharedPtr node_;
    JakaToolDriveConfig config_;
    rclcpp::Client<massage_msgs::srv::SetToolDriveConfig>::SharedPtr
        config_client_;
    rclcpp::Client<massage_msgs::srv::SetToolDriveFrame>::SharedPtr frame_client_;
    rclcpp::Client<massage_msgs::srv::SetToolDriveTuning>::SharedPtr
        tuning_client_;
    rclcpp::Client<massage_msgs::srv::GetToolDriveState>::SharedPtr state_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr enable_client_;
};

}  // namespace massage_jaka

#endif  // MASSAGE_JAKA__JAKA_TOOL_DRIVE_CLIENT_HPP_
