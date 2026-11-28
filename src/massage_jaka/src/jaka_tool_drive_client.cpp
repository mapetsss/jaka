#include "massage_jaka/jaka_tool_drive_client.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>
#include <utility>

namespace massage_jaka
{
namespace
{
using massage_motion::CommandDelivery;
using massage_motion::CommandOutcome;
using massage_motion::ComplianceError;
using massage_motion::ComplianceStatus;

ToolDriveOperationResult operation_for(const char * operation, ComplianceStatus success_status)
{
    ToolDriveOperationResult value;
    value.result.status = success_status;
    value.evidence.operation = operation;
    value.evidence.delivery = CommandDelivery::kNotSent;
    value.evidence.outcome = CommandOutcome::kRejected;
    // Tool has no logical request/session business identity. Both stay absent.
    return value;
}

// A later unavailable CONFIGURE service cannot erase earlier actual deliveries.
void unavailable_command(ToolDriveOperationResult & operation)
{
    operation.evidence.outcome = operation.evidence.delivery == CommandDelivery::kNotSent ?
        CommandOutcome::kRejected : CommandOutcome::kFailed;
}

void sending_command(ToolDriveOperationResult & operation)
{
    operation.evidence.delivery = CommandDelivery::kUnknown;
    operation.evidence.outcome = CommandOutcome::kUnknown;
}

void received_command(ToolDriveOperationResult & operation, bool success)
{
    operation.evidence.delivery = CommandDelivery::kReplyReceived;
    operation.evidence.outcome = success ? CommandOutcome::kSucceeded : CommandOutcome::kRejected;
}
}  // namespace

JakaToolDriveClient::JakaToolDriveClient(
    rclcpp::Node::SharedPtr node,
    JakaToolDriveConfig config)
    : node_(std::move(node)), config_(std::move(config))
{
    if (!node_ || config_.axis < 0 || config_.axis >= 6 ||
        (config_.frame != 0 && config_.frame != 1) ||
        config_.sensitivity_level < 0 || config_.sensitivity_level > 5 ||
        config_.warning_range < 1 || config_.warning_range > 5 ||
        !std::isfinite(config_.rebound) || config_.rebound < 0.0 ||
        !std::isfinite(config_.rigidity) || config_.rigidity < 0.0 ||
        !std::isfinite(config_.service_timeout) ||
        config_.service_timeout <= 0.0)
    {
        throw std::invalid_argument("JAKA tool-drive 客户端配置无效");
    }
    config_client_ = node_->create_client<massage_msgs::srv::SetToolDriveConfig>(
        config_.config_service);
    frame_client_ = node_->create_client<massage_msgs::srv::SetToolDriveFrame>(
        config_.frame_service);
    tuning_client_ = node_->create_client<massage_msgs::srv::SetToolDriveTuning>(
        config_.tuning_service);
    state_client_ = node_->create_client<massage_msgs::srv::GetToolDriveState>(
        config_.state_service);
    enable_client_ = node_->create_client<std_srvs::srv::SetBool>(
        config_.enable_service);
}


ToolDriveOperationResult JakaToolDriveClient::finish_operation(
    ToolDriveOperationResult operation, bool success, ComplianceError error, std::string message) const
{
    operation.result.success = success;
    operation.result.error = error;
    operation.result.message = std::move(message);
    if (!success) operation.result.status = ComplianceStatus::kFault;
    operation.evidence.reason = operation.result.message;
    operation.evidence.recovery_required = possible_enable_.cleanup_required.load();
    return operation;
}

bool JakaToolDriveClient::set_axis(
    std::int32_t axis, bool enabled, std::string & message, ToolDriveOperationResult & operation)
{
    const auto timeout = std::chrono::duration<double>(config_.service_timeout);
    if (!config_client_->wait_for_service(timeout))
    {
        message = "set_tool_drive_config 服务不可用";
        unavailable_command(operation);
        operation.result.error = ComplianceError::kBackendUnavailable;
        return false;
    }
    auto request =
        std::make_shared<massage_msgs::srv::SetToolDriveConfig::Request>();
    request->axis = axis;
    request->option = enabled ? 1 : 0;
    request->rebound = enabled ? config_.rebound : 0.0;
    request->rigidity = enabled ? config_.rigidity : 0.0;
    sending_command(operation);
    auto future = config_client_->async_send_request(request);
    if (future.wait_for(timeout) != std::future_status::ready)
    {
        message = "set_tool_drive_config 调用超时";
        operation.result.error = ComplianceError::kTimeout;
        return false;
    }
    const auto response = future.get();
    received_command(operation, response->success);
    operation.result.backend_error_code = response->error_code;
    message = response->message;
    if (!response->success) operation.result.error = ComplianceError::kControlFailed;
    return response->success;
}

ToolDriveOperationResult JakaToolDriveClient::configure()
{
    auto operation = operation_for("CONFIGURE", ComplianceStatus::kIdle);
    std::string message;
    try {
        if (config_.preserve_existing_axis_parameters ||
            config_.preserve_existing_sensitivity ||
            config_.preserve_existing_warning_range)
        {
            operation.snapshot = read_state(&operation.result.backend_error_code);
            const auto & current = operation.snapshot;
            if (!current.success)
            {
                message = "读取现有 tool drive 参数失败: " + current.message;
                return finish_operation(std::move(operation), false, ComplianceError::kFeedbackUnavailable, message);
            }
            if (config_.preserve_existing_axis_parameters)
            {
                const auto axis = static_cast<std::size_t>(config_.axis);
                config_.rebound = current.rebound[axis];
                config_.rigidity = current.rigidity[axis];
            }
            if (config_.preserve_existing_sensitivity)
                config_.sensitivity_level = current.sensitivity_level;
            if (config_.preserve_existing_warning_range)
                config_.warning_range = current.warning_range;
        }
        for (std::int32_t axis = 0; axis < 6; ++axis)
        {
            if (!set_axis(axis, axis == config_.axis, message, operation)) {
                const auto error = operation.result.error;
                return finish_operation(std::move(operation), false, error, message);
            }
        }
        const auto timeout = std::chrono::duration<double>(config_.service_timeout);
        if (!frame_client_->wait_for_service(timeout))
        {
            message = "set_tool_drive_frame 服务不可用";
            unavailable_command(operation);
            return finish_operation(std::move(operation), false, ComplianceError::kBackendUnavailable, message);
        }
        auto request = std::make_shared<massage_msgs::srv::SetToolDriveFrame::Request>();
        request->frame = config_.frame;
        sending_command(operation);
        auto future = frame_client_->async_send_request(request);
        if (future.wait_for(timeout) != std::future_status::ready)
            return finish_operation(std::move(operation), false, ComplianceError::kTimeout,
                "set_tool_drive_frame 调用超时");
        const auto response = future.get();
        received_command(operation, response->success);
        operation.result.backend_error_code = response->error_code;
        if (!response->success)
            return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, response->message);
        if (!config_.preserve_existing_sensitivity || !config_.preserve_existing_warning_range)
        {
            if (!tuning_client_->wait_for_service(timeout))
            {
                unavailable_command(operation);
                return finish_operation(std::move(operation), false, ComplianceError::kBackendUnavailable,
                    "set_tool_drive_tuning 服务不可用");
            }
            auto tuning_request = std::make_shared<massage_msgs::srv::SetToolDriveTuning::Request>();
            tuning_request->sensitivity_level = config_.sensitivity_level;
            tuning_request->warning_range = config_.warning_range;
            sending_command(operation);
            auto tuning_future = tuning_client_->async_send_request(tuning_request);
            if (tuning_future.wait_for(timeout) != std::future_status::ready)
                return finish_operation(std::move(operation), false, ComplianceError::kTimeout,
                    "set_tool_drive_tuning 调用超时");
            const auto tuning_response = tuning_future.get();
            received_command(operation, tuning_response->success);
            operation.result.backend_error_code = tuning_response->error_code;
            if (!tuning_response->success)
                return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, tuning_response->message);
        }
        const bool verified = verify(false, "idle", message, operation);
        if (!verified) operation.evidence.outcome = CommandOutcome::kFailed;
        return finish_operation(std::move(operation), verified,
            verified ? ComplianceError::kNone : ComplianceError::kControlFailed, message);
    } catch (const std::exception & exception) {
        if (operation.evidence.delivery != CommandDelivery::kNotSent)
            operation.evidence.outcome = CommandOutcome::kUnknown;
        return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, exception.what());
    }
}

ToolDriveOperationResult JakaToolDriveClient::start()
{
    auto operation = operation_for("START", ComplianceStatus::kActive);
    if (possible_enable_.cleanup_required.load())
        return finish_operation(std::move(operation), false, ComplianceError::kControlFailed,
            "上一启用的停止/模式读回未确认，拒绝再次启用");
    bool awaiting_enable_completion = false;
    try {
        operation.snapshot = read_state(&operation.result.backend_error_code);
        const auto & before_start = operation.snapshot;
        if (!before_start.success) {
            const auto message = "启用前读取 tool drive 状态失败: " + before_start.message;
            return finish_operation(std::move(operation), false, ComplianceError::kFeedbackUnavailable, message);
        }
        if (before_start.sensitivity_level == 0)
            return finish_operation(std::move(operation), false, ComplianceError::kUnsupportedOperation,
                "fusion-drive sensitivity=0，tool-drive 功能处于关闭状态");
        const auto timeout = std::chrono::duration<double>(config_.service_timeout);
        if (!enable_client_->wait_for_service(timeout))
            return finish_operation(std::move(operation), false, ComplianceError::kBackendUnavailable,
                "enable_tool_drive 服务不可用");
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = true;
        // Register the complete possible-enable owner BEFORE send. An invalid
        // future/exception cannot prove that the remote enable was never sent.
        possible_enable_.future = {};
        possible_enable_.completion = PossibleEnable::Completion::kAwaiting;
        possible_enable_.sent_at = std::chrono::steady_clock::now();
        possible_enable_.cleanup_required.store(true);
        awaiting_enable_completion = true;
        sending_command(operation);
        possible_enable_.future = enable_client_->async_send_request(request).share();
        std::string enable_error;
        if (possible_enable_.future.wait_for(timeout) != std::future_status::ready)
            enable_error = "enable_tool_drive 启用结果未知";
        else {
            const auto response = possible_enable_.future.get();
            awaiting_enable_completion = false;
            possible_enable_.completion = PossibleEnable::Completion::kReplyReceived;
            received_command(operation, response->success);
            if (!response->success) enable_error = "enable_tool_drive 启用返回失败";
        }
        awaiting_enable_completion = false;
        if (!enable_error.empty()) {
            // Keep START's original delivery/outcome, and only carry the last
            // actually obtained observation through its existing cleanup path.
            auto cleanup = stop_with_snapshot(std::move(operation.snapshot));
            operation.snapshot = std::move(cleanup.snapshot);
            const auto message = enable_error + "; " +
                (cleanup.result.success ? "停止已确认: " : "停止未确认: ") + cleanup.result.message;
            return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, message);
        }
        std::string message;
        if (verify(true, "tool_drive", message, operation))
            return finish_operation(std::move(operation), true, ComplianceError::kNone, message);
        operation.evidence.outcome = CommandOutcome::kFailed;
        const std::string verification_error = message;
        auto cleanup = stop_with_snapshot(std::move(operation.snapshot));
        operation.snapshot = std::move(cleanup.snapshot);
        message = verification_error + "; 启用失败清理(" +
            (cleanup.result.success ? std::string("成功") : std::string("失败")) + "): " + cleanup.result.message;
        return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, message);
    } catch (const std::exception & exception) {
        if (awaiting_enable_completion)
            possible_enable_.completion = PossibleEnable::Completion::kUnavailable;
        if (operation.evidence.delivery != CommandDelivery::kNotSent)
            operation.evidence.outcome = CommandOutcome::kUnknown;
        // The old exceptional path did not send cleanup RPCs. Retain the owner
        // and return uncertainty; explicit STOP still uses its original policy.
        return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, exception.what());
    }
}

ToolDriveOperationResult JakaToolDriveClient::stop()
{return stop_with_snapshot({});}

ToolDriveOperationResult JakaToolDriveClient::stop_with_snapshot(JakaToolDriveState last_observation)
{
    auto operation = operation_for("STOP", ComplianceStatus::kStopped);
    operation.snapshot = std::move(last_observation);
    try {
        const auto timeout = std::chrono::duration<double>(config_.service_timeout);
        if (!enable_client_->wait_for_service(timeout))
            return finish_operation(std::move(operation), false, ComplianceError::kBackendUnavailable,
                "enable_tool_drive 服务不可用，无法关闭");
        // Preserve the original wait-ready check: never get the original true
        // future here. Invalid future PLUS outstanding responsibility is unknown.
        const bool has_enable_future = possible_enable_.future.valid();
        const bool enable_ready = has_enable_future ?
            possible_enable_.future.wait_for(timeout) == std::future_status::ready :
            !possible_enable_.cleanup_required.load();
        if (has_enable_future && enable_ready &&
            possible_enable_.completion == PossibleEnable::Completion::kAwaiting)
            possible_enable_.completion = PossibleEnable::Completion::kReadyUnconsumed;
        const bool enable_settled = enable_ready &&
            possible_enable_.completion != PossibleEnable::Completion::kUnavailable;
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = false;
        sending_command(operation);
        auto future = enable_client_->async_send_request(request);
        if (future.wait_for(timeout) != std::future_status::ready)
            return finish_operation(std::move(operation), false, ComplianceError::kTimeout,
                "enable_tool_drive 关闭调用超时");
        const auto response = future.get();
        received_command(operation, response->success);
        if (!response->success)
            return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, response->message);
        std::string message;
        const bool disabled = verify(false, "idle", message, operation);
        if (!disabled) operation.evidence.outcome = CommandOutcome::kFailed;
        if (!enable_settled) {
            // This disable's valid reply/readback cannot settle the earlier true.
            return finish_operation(std::move(operation), false, ComplianceError::kControlFailed,
                "启用回复仍未知，保留恢复责任；停用读回不解除该未知");
        }
        if (disabled) possible_enable_.cleanup_required.store(false);
        return finish_operation(std::move(operation), disabled,
            disabled ? ComplianceError::kNone : ComplianceError::kControlFailed, message);
    } catch (const std::exception & exception) {
        if (operation.evidence.delivery != CommandDelivery::kNotSent)
            operation.evidence.outcome = CommandOutcome::kUnknown;
        return finish_operation(std::move(operation), false, ComplianceError::kControlFailed, exception.what());
    }
}

JakaToolDriveState JakaToolDriveClient::state() const
{return read_state(nullptr);}

JakaToolDriveState JakaToolDriveClient::read_state(std::int32_t * backend_error_code) const
{
    JakaToolDriveState result;
    const auto timeout = std::chrono::duration<double>(config_.service_timeout);
    if (!state_client_->wait_for_service(timeout))
    {
        result.message = "get_tool_drive_state 服务不可用";
        return result;
    }
    auto request =
        std::make_shared<massage_msgs::srv::GetToolDriveState::Request>();
    auto future = state_client_->async_send_request(request);
    if (future.wait_for(timeout) != std::future_status::ready)
    {
        result.message = "get_tool_drive_state 调用超时";
        return result;
    }
    const auto response = future.get();
    if (backend_error_code) *backend_error_code = response->error_code;
    result.success = response->success;
    result.enabled = response->enabled;
    result.warning_state = response->warning_state;
    result.frame = response->frame;
    result.sensitivity_level = response->sensitivity_level;
    result.warning_range = response->warning_range;
    result.control_owner = response->control_owner;
    result.axis_options = response->axis_options;
    result.rebound = response->rebound;
    result.rigidity = response->rigidity;
    result.message = response->message;
    return result;
}

bool JakaToolDriveClient::verify(
    bool expected_enabled,
    const std::string & expected_owner,
    std::string & message, ToolDriveOperationResult & operation) const
{
    operation.snapshot = read_state(&operation.result.backend_error_code);
    const auto & current = operation.snapshot;
    if (!current.success)
    {
        message = current.message;
        return false;
    }
    if (current.enabled != expected_enabled ||
        current.control_owner != expected_owner ||
        current.frame != config_.frame ||
        current.sensitivity_level != config_.sensitivity_level ||
        current.warning_range != config_.warning_range)
    {
        message = "tool drive 状态读回不一致: enabled=" +
            std::string(current.enabled ? "true" : "false") +
            ", owner=" + current.control_owner +
            ", frame=" + std::to_string(current.frame) +
            ", sensitivity=" +
            std::to_string(current.sensitivity_level) +
            ", warning_range=" + std::to_string(current.warning_range) +
            ", warning=" + std::to_string(current.warning_state);
        return false;
    }
    for (std::size_t axis = 0; axis < current.axis_options.size(); ++axis)
    {
        const std::int32_t expected =
            axis == static_cast<std::size_t>(config_.axis) ? 1 : 0;
        const double expected_rebound = expected == 1 ? config_.rebound : 0.0;
        const double expected_rigidity = expected == 1 ? config_.rigidity : 0.0;
        if (current.axis_options[axis] != expected ||
            std::abs(current.rebound[axis] - expected_rebound) > 1e-9 ||
            std::abs(current.rigidity[axis] - expected_rigidity) > 1e-9)
        {
            message = "tool drive 轴参数读回不一致";
            return false;
        }
    }
    message = expected_enabled ?
        "tool drive 配置、启用状态和控制权读回一致" :
        "tool drive 配置、关闭状态和控制权读回一致";
    return true;
}

}  // namespace massage_jaka
