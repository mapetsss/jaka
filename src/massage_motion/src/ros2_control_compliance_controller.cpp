#include "massage_motion/ros2_control_compliance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <utility>

#include "massage_motion/compliance_validation.hpp"
#include "massage_motion/validation_checks.hpp"
#include "massage_motion/wrench_frame_transform.hpp"
#include "tf2/exceptions.h"
#include "rcl_interfaces/msg/parameter_type.hpp"

namespace massage_motion
{
namespace
{
constexpr const char * kAxes[] = {"Fx", "Fy", "Fz", "Tx", "Ty", "Tz"};

ComplianceOperationEvidence command_evidence(
    const char * operation, const std::string & logical_request_id,
    CommandDelivery delivery, CommandOutcome outcome, const std::string & reason,
    bool recovery_required)
{
    ComplianceOperationEvidence evidence{operation, delivery, outcome, reason, recovery_required, {}};
    if (!logical_request_id.empty()) evidence.command_identity.logical_request_id = logical_request_id;
    // ros2_control has no Native force-control lease/session identity.
    return evidence;
}

ComplianceOperationResult unavailable_result(
    ComplianceResult result, ComplianceOperationEvidence evidence)
{
    return {std::move(result), std::move(evidence), unavailable_compliance_feedback()};
}


void validate_config(const Ros2ControlComplianceConfig & config)
{
    if (auto error = detail::check_names(config.joint_names, "joint_names"); !error.empty())
        throw std::invalid_argument(error);
    for (const auto & field : std::vector<std::pair<std::string, std::string>>{
        {"controller_manager", config.controller_manager},
        {"trajectory_controller", config.trajectory_controller},
        {"admittance_controller", config.admittance_controller},
        {"joint_state_topic", config.joint_state_topic}, {"wrench_topic", config.wrench_topic},
        {"reference_topic", config.reference_topic},
        {"cartesian_reference_frame", config.cartesian_reference_frame},
        {"cartesian_tool_frame", config.cartesian_tool_frame},
        {"wrench_sensor_frame", config.wrench_sensor_frame}})
    {
        if (field.second.empty()) throw std::invalid_argument(field.first + " must not be empty");
    }
    if (config.trajectory_controller == config.admittance_controller)
        throw std::invalid_argument("trajectory_controller and admittance_controller must differ");
    for (const auto & field : std::vector<std::pair<std::string, double>>{
        {"service_timeout", config.service_timeout}, {"feedback_timeout", config.feedback_timeout},
        {"monitor_period", config.monitor_period}, {"transform_timeout", config.transform_timeout},
        {"startup_max_absolute_wrench", config.startup_max_absolute_wrench}})
    {
        if (!std::isfinite(field.second) || field.second <= 0.0)
            throw std::invalid_argument(field.first + "=" + detail::number(field.second) + " required finite >0");
    }
    if (!std::isfinite(config.wrench_limit_arming_delay) || config.wrench_limit_arming_delay < 0.0)
        throw std::invalid_argument("wrench_limit_arming_delay required finite >=0 s");
    if (config.transform_timeout > config.feedback_timeout)
        throw std::invalid_argument("transform_timeout must be <= feedback_timeout s");
    if (config.monitor_period > config.feedback_timeout)
        throw std::invalid_argument("monitor_period must be <= feedback_timeout s");
    if (std::none_of(config.selected_axes.begin(), config.selected_axes.end(), [](bool axis) {return axis;}))
        throw std::invalid_argument("selected_axes must enable at least one axis");
}

std::array<double, kCartesianDof> wrench_values(const geometry_msgs::msg::Wrench & wrench)
{
    return {wrench.force.x, wrench.force.y, wrench.force.z,
        wrench.torque.x, wrench.torque.y, wrench.torque.z};
}
}  // namespace

Ros2ControlComplianceController::Ros2ControlComplianceController(
    rclcpp::Node::SharedPtr node, Ros2ControlComplianceConfig config)
: node_(std::move(node)), config_(std::move(config)),
  logger_(node_ ? node_->get_logger() : rclcpp::get_logger("ros2_control_compliance"))
{
    if (!node_) throw std::invalid_argument("ros2_control compliance requires a node");
    validate_config(config_);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, true);
    callback_executor_ = std::make_unique<ExecutionCallbackExecutor>(node_);
    const auto group = callback_executor_->group();
    switch_client_ = node_->create_client<SwitchController>(
        config_.controller_manager + "/switch_controller", rmw_qos_profile_services_default, group);
    list_client_ = node_->create_client<ListControllers>(
        config_.controller_manager + "/list_controllers", rmw_qos_profile_services_default, group);
    parameter_client_ = node_->create_client<GetParameters>(
        config_.admittance_controller + "/get_parameters", rmw_qos_profile_services_default, group);
    reference_publisher_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectoryPoint>(
        config_.reference_topic, rclcpp::QoS(10).reliable());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    joint_subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        config_.joint_state_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::SharedPtr message) {receive_joint_state(*message);}, options);
    wrench_subscription_ = node_->create_subscription<geometry_msgs::msg::WrenchStamped>(
        config_.wrench_topic, rclcpp::SensorDataQoS(),
        [this](geometry_msgs::msg::WrenchStamped::SharedPtr message) {receive_wrench(*message);}, options);
}

Ros2ControlComplianceController::~Ros2ControlComplianceController()
{
    stop_requested_.store(true);
    if (monitor_thread_.joinable()) monitor_thread_.join();
    // 先停回调线程，再销毁其访问的数据和订阅，避免析构期间回调访问已释放成员。
    callback_executor_.reset();
    if (pending_switch_.valid()) switch_client_->remove_pending_request(pending_switch_id_);
}

ComplianceCapabilities Ros2ControlComplianceController::capabilities() const
{
    return {true, false};
}

std::string Ros2ControlComplianceController::validate_source_time(
    const builtin_interfaces::msg::Time & stamp) const
{
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U)
        return "invalid source stamp sec=" + std::to_string(stamp.sec) +
            " nanosec=" + std::to_string(stamp.nanosec);
    const auto age = (node_->now() - rclcpp::Time(stamp, node_->get_clock()->get_clock_type())).seconds();
    if (!std::isfinite(age) || age < 0.0 || age > config_.feedback_timeout)
        return "source_age=" + detail::number(age) + " s required [0," +
            detail::number(config_.feedback_timeout) + "] s";
    return {};
}

void Ros2ControlComplianceController::reject_feedback(
    const std::string & channel, const std::string & error)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    (channel == "joint" ? joint_error_ : wrench_error_) = error;
    if (status() == ComplianceStatus::kActive && feedback_fault_.empty())
        feedback_fault_ = channel + " " + error;
    feedback_condition_.notify_all();
}

void Ros2ControlComplianceController::receive_joint_state(const sensor_msgs::msg::JointState & message)
{
    try {
        if (auto error = detail::check_names(message.name, "joint_state.name"); !error.empty())
            return reject_feedback("joint", error);
        if (auto error = detail::check_numbers(message.position, message.name.size(), "joint_state.position"); !error.empty())
            return reject_feedback("joint", error);
        if (auto error = validate_source_time(message.header.stamp); !error.empty())
            return reject_feedback("joint", error);
        std::vector<double> positions;
        for (const auto & name : config_.joint_names) {
            const auto found = std::find(message.name.begin(), message.name.end(), name);
            if (found == message.name.end()) return reject_feedback("joint", "missing joint=" + name);
            positions.push_back(message.position[std::distance(message.name.begin(), found)]);
        }
        const auto stamp = rclcpp::Time(message.header.stamp).nanoseconds();
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (stamp <= latest_joint_stamp_) {
                joint_error_ = "source stamp=" + std::to_string(stamp) +
                    " ns required > " + std::to_string(latest_joint_stamp_) + " ns";
                if (status() == ComplianceStatus::kActive && feedback_fault_.empty())
                    feedback_fault_ = "joint " + joint_error_;
                return;
            }
            latest_joint_positions_ = std::move(positions);
            latest_joint_stamp_ = stamp;
            joint_receive_time_ = std::chrono::steady_clock::now();
            joint_error_.clear();
        }
        feedback_condition_.notify_all();
    } catch (const std::exception & error) {reject_feedback("joint", error.what());}
}

void Ros2ControlComplianceController::receive_wrench(const geometry_msgs::msg::WrenchStamped & message)
{
    try {
        if (message.header.frame_id != config_.wrench_sensor_frame)
            return reject_feedback("wrench", "frame=" + message.header.frame_id +
                " required=" + config_.wrench_sensor_frame);
        if (auto error = validate_source_time(message.header.stamp); !error.empty())
            return reject_feedback("wrench", error);
        const auto stamp = rclcpp::Time(message.header.stamp, node_->get_clock()->get_clock_type());
        const auto sensor = tf_buffer_->lookupTransform(config_.cartesian_reference_frame,
            config_.wrench_sensor_frame, stamp, rclcpp::Duration::from_seconds(config_.transform_timeout));
        const auto tool = tf_buffer_->lookupTransform(config_.cartesian_reference_frame,
            config_.cartesian_tool_frame, stamp, rclcpp::Duration::from_seconds(config_.transform_timeout));
        WrenchFrameTransformRequest transform;
        transform.source_wrench = wrench_values(message.wrench);
        transform.target_from_source_rotation = sensor.transform.rotation;
        transform.source_origin_in_target.x = sensor.transform.translation.x;
        transform.source_origin_in_target.y = sensor.transform.translation.y;
        transform.source_origin_in_target.z = sensor.transform.translation.z;
        transform.reference_origin_in_target.x = tool.transform.translation.x;
        transform.reference_origin_in_target.y = tool.transform.translation.y;
        transform.reference_origin_in_target.z = tool.transform.translation.z;
        const auto transformed = transform_wrench_to_reference(transform);
        if (!transformed.valid) return reject_feedback("wrench", transformed.message);
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (stamp.nanoseconds() <= latest_wrench_stamp_) {
                wrench_error_ = "source stamp=" + std::to_string(stamp.nanoseconds()) +
                    " ns required > " + std::to_string(latest_wrench_stamp_) + " ns";
                if (status() == ComplianceStatus::kActive && feedback_fault_.empty())
                    feedback_fault_ = "wrench " + wrench_error_;
                return;
            }
            latest_wrench_ = transformed.wrench;
            latest_wrench_stamp_ = stamp.nanoseconds();
            wrench_receive_time_ = std::chrono::steady_clock::now();
            wrench_error_.clear();
        }
        feedback_condition_.notify_all();
    } catch (const std::exception & error) {reject_feedback("wrench", error.what());}
}

bool Ros2ControlComplianceController::feedback_ready_locked(std::string & error) const
{
    if (!joint_error_.empty()) {error = "joint " + joint_error_; return false;}
    if (!wrench_error_.empty()) {error = "wrench " + wrench_error_; return false;}
    if (!feedback_fault_.empty()) {error = feedback_fault_; return false;}
    const auto now = std::chrono::steady_clock::now();
    const double age = std::chrono::duration<double>(now - std::min(joint_receive_time_, wrench_receive_time_)).count();
    if (age > config_.feedback_timeout) {
        error = "receive_age=" + detail::number(age) + " s required <= " +
            detail::number(config_.feedback_timeout) + " s";
        return false;
    }
    const auto source_now = node_->now().nanoseconds();
    for (const auto stamp : {latest_joint_stamp_, latest_wrench_stamp_}) {
        const double source_age = (source_now - stamp) * 1e-9;
        if (source_age < 0.0 || source_age > config_.feedback_timeout) {
            error = "source_age=" + detail::number(source_age) + " s required [0," +
                detail::number(config_.feedback_timeout) + "] s";
            return false;
        }
    }
    error.clear();
    return true;
}

bool Ros2ControlComplianceController::wait_for_initial_feedback(std::string & error)
{
    std::unique_lock<std::mutex> lock(data_mutex_);
    return feedback_condition_.wait_for(lock, std::chrono::duration<double>(config_.service_timeout),
        [this, &error]() {return feedback_ready_locked(error);});
}

ComplianceValidationResult Ros2ControlComplianceController::validate_backend_contract(const ComplianceRequest & request)
{
    const auto unsupported = [](const std::string & message) {
        return ComplianceValidationResult{false, ComplianceError::kUnsupportedOperation, message};
    };
    const auto unavailable = [](const std::string & message) {
        return ComplianceValidationResult{false, ComplianceError::kBackendUnavailable, message};
    };
    if (request.require_release_confirmation) return unsupported("strict guarded release unsupported");
    for (std::size_t axis = 0; axis < kCartesianDof; ++axis) {
        if (request.target_wrench[axis] != 0.0)
            return unsupported("target_wrench axis=" + std::string(kAxes[axis]) + " value=" +
                detail::number(request.target_wrench[axis]) + " required=0; force target management unsupported");
        if (request.enabled_axes[axis] != config_.selected_axes[axis])
            return unsupported("enabled_axes axis=" + std::string(kAxes[axis]) + " differs from configured selected_axes");
    }
    const auto timeout = std::chrono::duration<double>(config_.service_timeout);
    if (!parameter_client_->wait_for_service(timeout)) return unavailable("controller parameter service unavailable");
    auto query = std::make_shared<GetParameters::Request>();
    query->names = {"admittance.selected_axes", "control.frame.id", "ft_sensor.frame.id", "joints"};
    auto pending = parameter_client_->async_send_request(query);
    if (pending.wait_for(timeout) != std::future_status::ready) {
        parameter_client_->remove_pending_request(pending);
        return unavailable("controller parameter readback timed out");
    }
    const auto reply = pending.get();
    if (!reply || reply->values.size() != query->names.size()) return unavailable("controller parameter readback incomplete");
    const auto & axes = reply->values[0];
    if (axes.type != rcl_interfaces::msg::ParameterType::PARAMETER_BOOL_ARRAY ||
        axes.bool_array_value.size() != kCartesianDof) return unsupported("admittance.selected_axes type/dimension mismatch");
    for (std::size_t axis = 0; axis < kCartesianDof; ++axis)
        if (axes.bool_array_value[axis] != config_.selected_axes[axis])
            return unsupported("controller selected_axes axis=" + std::string(kAxes[axis]) + " readback mismatch");
    for (std::size_t index = 1; index <= 2; ++index) {
        const auto & expected = index == 1 ? config_.cartesian_reference_frame : config_.wrench_sensor_frame;
        if (reply->values[index].type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING ||
            reply->values[index].string_value != expected)
            return unsupported(query->names[index] + " readback=" + reply->values[index].string_value + " required=" + expected);
    }
    if (reply->values[3].type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY ||
        reply->values[3].string_array_value != config_.joint_names) return unsupported("controller joints readback/order mismatch");
    return {true, ComplianceError::kNone, {}};
}

Ros2ControlComplianceController::ControlOwner
Ros2ControlComplianceController::read_control_owner(std::string & error)
{
    const auto timeout = std::chrono::duration<double>(config_.service_timeout);
    if (!list_client_->wait_for_service(timeout)) {error = "list_controllers service unavailable"; return ControlOwner::kUnknown;}
    auto pending = list_client_->async_send_request(std::make_shared<ListControllers::Request>());
    if (pending.wait_for(timeout) != std::future_status::ready) {
        list_client_->remove_pending_request(pending);
        error = "list_controllers readback timed out";
        return ControlOwner::kUnknown;
    }
    const auto response = pending.get();
    std::string trajectory_state;
    std::string admittance_state;
    if (response) for (const auto & controller : response->controller) {
        if (controller.name == config_.trajectory_controller) trajectory_state = controller.state;
        if (controller.name == config_.admittance_controller) admittance_state = controller.state;
    }
    if (trajectory_state == "active" && admittance_state == "inactive") return ControlOwner::kTrajectory;
    if (trajectory_state == "inactive" && admittance_state == "active") return ControlOwner::kAdmittance;
    error = "controller states trajectory=" + trajectory_state + " admittance=" + admittance_state;
    return ControlOwner::kUnknown;
}

bool Ros2ControlComplianceController::settle_pending_switch(std::string & error)
{
    if (!pending_switch_.valid()) return true;
    if (pending_switch_.wait_for(std::chrono::duration<double>(config_.service_timeout)) != std::future_status::ready) {
        error = "previous switch reply still unknown; readback alone cannot exclude a delayed switch";
        return false;
    }
    try {
        pending_switch_.get();
        pending_switch_ = {};
        pending_switch_id_ = 0;
        return true;
    } catch (const std::exception & exception) {
        // 异常不等同于远端完成；移除本地等待也无法取消远端操作，继续锁存未知。
        error = std::string("previous switch completion unavailable: ") + exception.what();
        return false;
    }
}

Ros2ControlComplianceController::SwitchResult
Ros2ControlComplianceController::switch_controllers(bool activate_admittance)
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    std::string error;
    if (!settle_pending_switch(error)) return {SwitchOutcome::kUnknown, error, CommandDelivery::kNotSent};
    const auto timeout = std::chrono::duration<double>(config_.service_timeout);
    if (!switch_client_->wait_for_service(timeout)) return {SwitchOutcome::kNotSent, "switch_controller service unavailable", CommandDelivery::kNotSent};
    auto request = std::make_shared<SwitchController::Request>();
    request->activate_controllers = {activate_admittance ? config_.admittance_controller : config_.trajectory_controller};
    request->deactivate_controllers = {activate_admittance ? config_.trajectory_controller : config_.admittance_controller};
    request->strictness = SwitchController::Request::STRICT;
    request->activate_asap = true;
    request->timeout = static_cast<builtin_interfaces::msg::Duration>(rclcpp::Duration::from_seconds(config_.service_timeout));
    // 发送后先标未知；仅收到回复并读回预期状态，才能确认新的控制权。
    owner_.store(ControlOwner::kUnknown);
    auto delivery = CommandDelivery::kUnknown;
    try {
        auto pending = switch_client_->async_send_request(request);
        pending_switch_ = pending.future.share();
        pending_switch_id_ = pending.request_id;
        if (pending_switch_.wait_for(timeout) != std::future_status::ready)
            return {SwitchOutcome::kUnknown, "switch reply timeout; pending request retained for explicit recovery", CommandDelivery::kUnknown};
        const auto response = pending_switch_.get();
        delivery = CommandDelivery::kReplyReceived;
        pending_switch_ = {};
        pending_switch_id_ = 0;
        const auto observed = read_control_owner(error);
        owner_.store(observed);
        if (!response || !response->ok) return {SwitchOutcome::kRejected, "switch rejected; " + error, CommandDelivery::kReplyReceived};
        const auto expected = activate_admittance ? ControlOwner::kAdmittance : ControlOwner::kTrajectory;
        if (observed != expected) return {SwitchOutcome::kUnknown, "switch acknowledged but owner unconfirmed: " + error, CommandDelivery::kReplyReceived};
        return {SwitchOutcome::kConfirmed, "switch reply and controller state confirmed", CommandDelivery::kReplyReceived};
    } catch (const std::exception & exception) {
        return {SwitchOutcome::kUnknown, std::string("switch exception: ") + exception.what(), delivery};
    }
}

void Ros2ControlComplianceController::apply_switch_evidence(
    ComplianceOperationEvidence & evidence, const SwitchResult & switched)
{
    evidence.delivery = switched.delivery;
    evidence.reason = switched.message;
    switch (switched.outcome) {
        case SwitchOutcome::kNotSent: evidence.outcome = CommandOutcome::kNotAttempted; break;
        case SwitchOutcome::kRejected: evidence.outcome = CommandOutcome::kRejected; break;
        case SwitchOutcome::kConfirmed: evidence.outcome = CommandOutcome::kSucceeded; break;
        case SwitchOutcome::kUnknown: evidence.outcome = CommandOutcome::kUnknown; break;
    }
}

ComplianceOperationResult Ros2ControlComplianceController::operation_result_locked(
    ComplianceResult result, ComplianceOperationEvidence evidence) const
{
    ComplianceFeedback snapshot;
    snapshot.status = status_.load();
    snapshot.joint_names = config_.joint_names;
    snapshot.joint_positions = latest_joint_positions_;
    snapshot.wrench_stamp_nanoseconds = latest_wrench_stamp_;
    for (std::size_t axis = 0; axis < kCartesianDof; ++axis)
        snapshot.wrench[axis] = latest_wrench_[axis] - baseline_wrench_[axis];
    snapshot.age = std::chrono::duration<double>(std::chrono::steady_clock::now() -
        std::min(joint_receive_time_, wrench_receive_time_)).count();
    // This is the actual locked topic data, not a new full feedback() read.
    // TCP/source-clock freshness and physical mode were not observed here:
    // stale remains true, TCP stays NaN, ages infinite and mode_valid false.
    return {std::move(result), std::move(evidence), std::move(snapshot)};
}

ComplianceOperationResult Ros2ControlComplianceController::capture_result(
    ComplianceOperationEvidence evidence, bool consume_monitor_completion)
{
    // Replaces the pre-existing last_result() acquisition at these return sites.
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (consume_monitor_completion && monitor_completion_) {
        auto operation = std::move(*monitor_completion_);
        monitor_completion_.reset();
        return operation;
    }
    if (consume_monitor_completion) {
        evidence.delivery = CommandDelivery::kUnknown;
        evidence.outcome = CommandOutcome::kUnknown;
        evidence.reason = "joined monitor terminal receipt unavailable";
        evidence.recovery_required = true;
    }
    return operation_result_locked(last_result_, std::move(evidence));
}

ComplianceOperationResult Ros2ControlComplianceController::record_result(
    ComplianceResult result, ComplianceOperationEvidence evidence, bool monitor_completion)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    result.message = "request=" + active_request_.request_id + " " + result.message;
    last_result_ = result;
    status_.store(result.status);
    auto operation = operation_result_locked(std::move(result), std::move(evidence));
    if (monitor_completion) monitor_completion_ = operation;
    return operation;
}

ComplianceOperationResult Ros2ControlComplianceController::start(const ComplianceRequest & request)
{
    std::lock_guard<std::mutex> operation_lock(operation_mutex_);
    auto evidence = command_evidence("START", request.request_id, CommandDelivery::kNotSent,
        CommandOutcome::kRejected, "start blocked before switch", true);
    if (status() == ComplianceStatus::kActive)
        return unavailable_result({false, ComplianceError::kAlreadyActive, 0,
            "start blocked: backend active", status()}, evidence);
    if (status() == ComplianceStatus::kFault || owner_.load() == ControlOwner::kUnknown ||
        last_result().error != ComplianceError::kNone)
        return unavailable_result({false, ComplianceError::kControlFailed, 0,
            "start blocked: explicit stop/reset confirmation required", status()}, evidence);
    if (monitor_thread_.joinable()) monitor_thread_.join();
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        active_request_ = request;
        request_association_ = RequestAssociation::kCurrent;
        monitor_completion_.reset();
    }
    auto failure = [this, &evidence](ComplianceError error, const std::string & message) {
        evidence.reason = message;
        evidence.recovery_required = true;
        return record_result({false, error, 0, "stage=START " + message, ComplianceStatus::kFault}, evidence);
    };
    try {
        const auto validation = validate_compliance_request(request);
        if (!validation.valid) return failure(validation.error, validation.message);
        const auto contract = validate_backend_contract(request);
        if (!contract.valid) return failure(contract.error, contract.message);
        std::string error;
        const auto observed = read_control_owner(error);
        owner_.store(observed);
        if (observed != ControlOwner::kTrajectory)
            return failure(ComplianceError::kControlFailed, "trajectory owner not confirmed: " + error);
        if (!wait_for_initial_feedback(error)) return failure(ComplianceError::kFeedbackUnavailable, error);
        std::array<double, 3> tcp{};
        if (!lookup_cartesian_position(tcp, error)) return failure(ComplianceError::kFeedbackUnavailable, error);
        std::vector<double> positions;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            feedback_ready_locked(error);
            positions = latest_joint_positions_;
            baseline_joints_ = positions;
            baseline_cartesian_ = tcp;
            baseline_wrench_ = config_.subtract_startup_wrench_bias ? latest_wrench_ : std::array<double, kCartesianDof>{};
        }
        if (!error.empty()) return failure(ComplianceError::kFeedbackUnavailable, error);
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            if (!publish_reference_locked(positions, {}, error)) return failure(ComplianceError::kControlFailed, error);
        }
        const auto switched = switch_controllers(true);
        apply_switch_evidence(evidence, switched);
        if (switched.outcome != SwitchOutcome::kConfirmed) return failure(ComplianceError::kControlFailed, switched.message);
        // 接管后任何初始化失败都经过同一停止出口；未知切换不发第二次请求。
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            feedback_ready_locked(error);
        }
        if (error.empty()) {
            std::lock_guard<std::mutex> lock(command_mutex_);
            publish_reference_locked(positions, {}, error);
        }
        if (!error.empty()) {
            evidence.outcome = CommandOutcome::kFailed;
            evidence.reason = error;
            return finish_stop({false, ComplianceError::kFeedbackUnavailable, 0,
                "stage=START " + error, ComplianceStatus::kFault}, evidence, false);
        }
        stop_requested_.store(false);
        evidence.recovery_required = false;
        auto operation = record_result({true, ComplianceError::kNone, 0,
            "stage=START owner confirmed; monitor enabled", ComplianceStatus::kActive}, evidence);
        monitor_thread_ = std::thread(&Ros2ControlComplianceController::monitor_loop, this);
        return operation;
    } catch (const std::exception & exception) {
        if (evidence.outcome == CommandOutcome::kSucceeded) evidence.outcome = CommandOutcome::kFailed;
        evidence.reason = exception.what();
        evidence.recovery_required = true;
        if (owner_.load() == ControlOwner::kAdmittance) {
            return finish_stop({false, ComplianceError::kControlFailed, 0,
                std::string("stage=START exception: ") + exception.what(), ComplianceStatus::kFault}, evidence, false);
        }
        return failure(ComplianceError::kControlFailed, exception.what());
    }
}

ComplianceOperationResult Ros2ControlComplianceController::stop()
{
    std::lock_guard<std::mutex> operation_lock(operation_mutex_);
    stop_requested_.store(true);
    const bool joined_monitor = monitor_thread_.joinable();
    if (joined_monitor) monitor_thread_.join();
    const std::string unavailable_id;
    auto evidence = command_evidence("STOP", request_association_ == RequestAssociation::kCurrent ?
        active_request_.request_id : unavailable_id, CommandDelivery::kNotSent,
        CommandOutcome::kNotAttempted, "no switch sent by this stop", false);
    const auto complete_stop = [this](ComplianceOperationResult operation) {
        // Close only the run association, never its diagnostic request/result.
        // Primary failure, unknown owner or pending switch retains responsibility.
        if (operation.result.success && operation.result.error == ComplianceError::kNone &&
            !operation.evidence.recovery_required && owner_.load() == ControlOwner::kTrajectory &&
            !pending_switch_.valid())
            request_association_ = RequestAssociation::kHistorical;
        return operation;
    };
    if (owner_.load() == ControlOwner::kTrajectory) {
        auto operation = capture_result(evidence, joined_monitor);
        operation.evidence.recovery_required = operation.evidence.recovery_required ||
            operation.result.error != ComplianceError::kNone;
        return complete_stop(std::move(operation));
    }
    auto previous = capture_result(evidence, joined_monitor);
    // If the joined monitor already attempted the switch, retain that actual
    // command receipt through readback-only recovery. A new switch below replaces
    // it with that switch's facts, using the unchanged original recovery path.
    evidence = std::move(previous.evidence);
    auto result = std::move(previous.result);
    result.message = "stage=STOP explicit recovery; primary=" + result.message;
    std::string error;
    try {
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (!settle_pending_switch(error)) {
            result.success = false;
            result.status = ComplianceStatus::kFault;
            if (result.error == ComplianceError::kNone) result.error = ComplianceError::kControlFailed;
            result.message += "; cleanup=" + error;
            evidence.outcome = CommandOutcome::kUnknown;
            evidence.reason = error;
            evidence.recovery_required = true;
            return complete_stop(record_result(result, evidence));
        }
        owner_.store(read_control_owner(error));
    } catch (const std::exception & exception) {error = exception.what();}
    if (owner_.load() == ControlOwner::kTrajectory) {
        result.status = result.success ? ComplianceStatus::kStopped : ComplianceStatus::kFault;
        result.message += "; trajectory owner confirmed; physical stop not assessed";
        evidence.reason = "trajectory owner confirmed without a new switch; physical stop not assessed";
        evidence.recovery_required = !result.success;
        return complete_stop(record_result(result, evidence));
    }
    if (owner_.load() == ControlOwner::kAdmittance) return complete_stop(finish_stop(result, evidence));
    result.success = false;
    result.status = ComplianceStatus::kFault;
    if (result.error == ComplianceError::kNone) result.error = ComplianceError::kControlFailed;
    result.message += "; owner still unknown: " + error;
    evidence.outcome = CommandOutcome::kUnknown;
    evidence.reason = error;
    evidence.recovery_required = true;
    return complete_stop(record_result(result, evidence));
}

bool Ros2ControlComplianceController::reset() {return reset_with_result().result.success;}

ComplianceOperationResult Ros2ControlComplianceController::reset_with_result()
{
    std::lock_guard<std::mutex> operation_lock(operation_mutex_);
    const std::string unavailable_id;
    auto evidence = command_evidence("RESET", request_association_ == RequestAssociation::kCurrent ?
        active_request_.request_id : unavailable_id, CommandDelivery::kNotSent,
        CommandOutcome::kRejected, "software reset blocked", true);
    if (status() == ComplianceStatus::kActive)
        return unavailable_result({false, ComplianceError::kControlFailed, 0,
            "reset blocked: active", status()}, evidence);
    if (monitor_thread_.joinable()) monitor_thread_.join();
    std::string error;
    try {
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (!settle_pending_switch(error)) {
            evidence.reason = error;
            return unavailable_result({false, ComplianceError::kControlFailed, 0,
                "reset blocked: " + error, status()}, evidence);
        }
        owner_.store(read_control_owner(error));
        if (owner_.load() != ControlOwner::kTrajectory) {
            evidence.reason = "trajectory owner unconfirmed; " + error;
            return unavailable_result({false, ComplianceError::kControlFailed, 0,
                "reset blocked: trajectory owner unconfirmed; " + error, status()}, evidence);
        }
        {
            std::lock_guard<std::mutex> data_lock(data_mutex_);
            feedback_fault_.clear();
            baseline_wrench_ = {};
        }
        evidence.outcome = CommandOutcome::kSucceeded;
        evidence.reason = "software reset completed; trajectory owner confirmed";
        evidence.recovery_required = false;
        auto operation = record_result({true, ComplianceError::kNone, 0,
            "stage=RESET trajectory owner confirmed", ComplianceStatus::kIdle}, evidence);
        // Keep this reset's associated identity in its frozen value, then close
        // the run under the already-held operation lock for later idle calls.
        request_association_ = RequestAssociation::kHistorical;
        return operation;
    } catch (const std::exception & exception) {
        owner_.store(ControlOwner::kUnknown);
        evidence.outcome = CommandOutcome::kUnknown;
        evidence.reason = exception.what();
        return record_result({false, ComplianceError::kControlFailed, 0,
            exception.what(), ComplianceStatus::kFault}, evidence);
    }
}

bool Ros2ControlComplianceController::publish_reference_locked(
    const std::vector<double> & positions, const std::vector<double> & velocities, std::string & error)
{
    if (auto invalid = detail::check_numbers(positions, config_.joint_names.size(), "reference.positions"); !invalid.empty())
        {error = invalid; return false;}
    if (auto invalid = detail::check_numbers(velocities, positions.size(), "reference.velocities", true); !invalid.empty())
        {error = invalid; return false;}
    trajectory_msgs::msg::JointTrajectoryPoint reference;
    reference.positions = positions;
    reference.velocities = velocities.empty() ? std::vector<double>(positions.size(), 0.0) : velocities;
    try {reference_publisher_->publish(reference);}
    catch (const std::exception & exception) {error = exception.what(); return false;}
    error.clear();
    return true;
}

bool Ros2ControlComplianceController::update_reference(const ComplianceReference & reference)
{return update_reference_with_result(reference).result.success;}

ComplianceOperationResult Ros2ControlComplianceController::update_reference_with_result(const ComplianceReference & reference)
{
    std::lock_guard<std::mutex> operation_lock(operation_mutex_);
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    const std::string unavailable_id;
    auto evidence = command_evidence("REFERENCE", request_association_ == RequestAssociation::kCurrent ?
        active_request_.request_id : unavailable_id, CommandDelivery::kNotSent,
        CommandOutcome::kRejected, "reference rejected before publish", false);
    if (status() != ComplianceStatus::kActive || stop_requested_.load() || owner_.load() != ControlOwner::kAdmittance)
        return unavailable_result({false, ComplianceError::kControlFailed, 0,
            "stage=REFERENCE backend not active or stopping", status()}, evidence);
    const auto invalid = [this, &evidence](const std::string & error) {
        evidence.reason = error;
        return unavailable_result({false, ComplianceError::kInvalidRequest, 0,
            "stage=REFERENCE " + error, status()}, evidence);
    };
    if (auto error = detail::check_names(reference.joint_names, "reference.joint_names"); !error.empty()) return invalid(error);
    if (auto error = detail::check_numbers(reference.positions, reference.joint_names.size(), "reference.positions"); !error.empty()) return invalid(error);
    if (auto error = detail::check_numbers(reference.velocities, reference.joint_names.size(), "reference.velocities", true); !error.empty()) return invalid(error);
    // 下层接口是即时参考，没有时间调度能力，不能静默忽略非零时间。
    if (!std::isfinite(reference.time_from_start) || reference.time_from_start != 0.0)
        return invalid("time_from_start=" + detail::number(reference.time_from_start) + " s required=0 for immediate reference");
    std::vector<double> positions;
    std::vector<double> velocities;
    for (const auto & name : config_.joint_names) {
        const auto found = std::find(reference.joint_names.begin(), reference.joint_names.end(), name);
        if (found == reference.joint_names.end()) return invalid("missing joint=" + name);
        const auto index = std::distance(reference.joint_names.begin(), found);
        positions.push_back(reference.positions[index]);
        velocities.push_back(reference.velocities.empty() ? 0.0 : reference.velocities[index]);
    }
    std::string error;
    // Publication has no reply/remote adoption receipt. Do not invent one.
    evidence.delivery = CommandDelivery::kUnknown;
    evidence.outcome = CommandOutcome::kUnknown;
    if (!publish_reference_locked(positions, velocities, error)) {
        evidence.reason = error;
        return unavailable_result({false, ComplianceError::kControlFailed, 0,
            "stage=REFERENCE " + error, status()}, evidence);
    }
    evidence.reason = "local publish";  // No remote reply/adoption was observed.
    return unavailable_result({true, ComplianceError::kNone, 0, "immediate reference published", status()}, evidence);
}

bool Ros2ControlComplianceController::lookup_cartesian_position(
    std::array<double, 3> & position, std::string & error) const
{
    try {
        const auto transform = tf_buffer_->lookupTransform(config_.cartesian_reference_frame,
            config_.cartesian_tool_frame, tf2::TimePointZero);
        // tf2 纯静态链的最新时间为 0；动态链返回其最新公共时间，须检查时效。
        if (transform.header.stamp.sec != 0 || transform.header.stamp.nanosec != 0)
            if (auto invalid = validate_source_time(transform.header.stamp); !invalid.empty())
                {error = "TCP TF " + invalid; return false;}
        position = {transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z};
        for (std::size_t axis = 0; axis < position.size(); ++axis)
            if (!std::isfinite(position[axis])) {error = "TCP TF nonfinite axis=" + std::to_string(axis); return false;}
        error.clear();
        return true;
    } catch (const std::exception & exception) {error = exception.what(); return false;}
}

ComplianceOperationResult Ros2ControlComplianceController::finish_stop(
    ComplianceResult result, ComplianceOperationEvidence evidence, bool stopping_command, bool monitor_completion)
{
    // 先关参考入口再切回。服务回复/控制权读回不等同于物理停止、卸力或脱离。
    stop_requested_.store(true);
    status_.store(ComplianceStatus::kFault);
    try {
        const auto switched = switch_controllers(false);
        if (stopping_command) apply_switch_evidence(evidence, switched);
        if (switched.outcome != SwitchOutcome::kConfirmed) {
            result.success = false;
            if (result.error == ComplianceError::kNone) result.error = ComplianceError::kControlFailed;
            result.status = ComplianceStatus::kFault;
            result.message += "; cleanup=" + switched.message;
        } else {
            result.status = ComplianceStatus::kStopped;
            result.message += "; trajectory owner confirmed; physical stop not assessed";
        }
    } catch (const std::exception & exception) {
        owner_.store(ControlOwner::kUnknown);
        if (stopping_command) {
            evidence.delivery = CommandDelivery::kUnknown;
            evidence.outcome = CommandOutcome::kUnknown;
            evidence.reason = exception.what();
        }
        result.success = false;
        if (result.error == ComplianceError::kNone) result.error = ComplianceError::kControlFailed;
        result.status = ComplianceStatus::kFault;
        result.message += std::string("; cleanup exception=") + exception.what();
    }
    evidence.recovery_required = !result.success || owner_.load() == ControlOwner::kUnknown;
    return record_result(result, evidence, monitor_completion);
}

void Ros2ControlComplianceController::monitor_loop()
{
    const auto started = std::chrono::steady_clock::now();
    ComplianceResult result{true, ComplianceError::kNone, 0, "stage=MONITOR stop requested", ComplianceStatus::kStopped};
    try {
        while (rclcpp::ok(node_->get_node_base_interface()->get_context()) && !stop_requested_.load()) {
            ComplianceRequest request;
            std::vector<double> positions;
            std::vector<double> baseline;
            std::array<double, 3> baseline_tcp{};
            std::array<double, kCartesianDof> wrench{};
            std::string error;
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                request = active_request_;
                if (!feedback_ready_locked(error)) {
                    result.error = ComplianceError::kFeedbackUnavailable;
                    result.message = "stage=MONITOR " + error;
                    break;
                }
                positions = latest_joint_positions_;
                baseline = baseline_joints_;
                baseline_tcp = baseline_cartesian_;
                for (std::size_t axis = 0; axis < kCartesianDof; ++axis) wrench[axis] = latest_wrench_[axis] - baseline_wrench_[axis];
            }
            for (std::size_t joint = 0; joint < positions.size(); ++joint) {
                const auto delta = std::abs(positions[joint] - baseline[joint]);
                if (!std::isfinite(delta) || delta > request.max_joint_displacement) {
                    result.error = ComplianceError::kLimitExceeded;
                    result.message = "joint=" + config_.joint_names[joint] + " displacement=" +
                        detail::number(delta) + " rad required <= " + detail::number(request.max_joint_displacement) + " rad";
                    break;
                }
                result.peak_joint_displacement = std::max(result.peak_joint_displacement, delta);
            }
            if (result.error != ComplianceError::kNone) break;
            const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            for (std::size_t axis = 0; axis < kCartesianDof; ++axis) {
                const double limit = elapsed < config_.wrench_limit_arming_delay ?
                    std::max(request.max_absolute_wrench[axis], config_.startup_max_absolute_wrench) : request.max_absolute_wrench[axis];
                if (!std::isfinite(wrench[axis]) || (request.enabled_axes[axis] && std::abs(wrench[axis]) > limit)) {
                    result.error = ComplianceError::kLimitExceeded;
                    result.message = "axis=" + std::string(kAxes[axis]) + " value=" + detail::number(wrench[axis]) +
                        " limit=" + detail::number(limit) + (axis < 3 ? " N" : " Nm") + " elapsed=" + detail::number(elapsed) + " s";
                    break;
                }
                result.peak_absolute_wrench[axis] = std::max(result.peak_absolute_wrench[axis], std::abs(wrench[axis]));
            }
            if (result.error != ComplianceError::kNone) break;
            std::array<double, 3> tcp{};
            if (!lookup_cartesian_position(tcp, error)) {
                result.error = ComplianceError::kFeedbackUnavailable;
                result.message = "stage=MONITOR " + error;
                break;
            }
            double displacement = 0.0;
            for (std::size_t axis = 0; axis < 3; ++axis)
                if (request.enabled_axes[axis]) displacement = std::hypot(displacement, tcp[axis] - baseline_tcp[axis]);
            if (!std::isfinite(displacement) || displacement > request.max_linear_displacement) {
                result.error = ComplianceError::kLimitExceeded;
                result.message = "TCP displacement=" + detail::number(displacement) + " m required <= " + detail::number(request.max_linear_displacement) + " m";
                break;
            }
            result.peak_selected_axis_translation = std::max(result.peak_selected_axis_translation, displacement);
            if (elapsed >= request.timeout) {
                result.error = ComplianceError::kTimeout;
                result.message = "elapsed=" + detail::number(elapsed) + " s limit=" + detail::number(request.timeout) + " s";
                break;
            }
            std::unique_lock<std::mutex> lock(data_mutex_);
            feedback_condition_.wait_for(lock, std::chrono::duration<double>(config_.monitor_period),
                [this]() {return stop_requested_.load() || !feedback_fault_.empty();});
        }
    } catch (const std::exception & exception) {
        result.error = ComplianceError::kControlFailed;
        result.message = std::string("stage=MONITOR exception=") + exception.what();
    } catch (...) {
        result.error = ComplianceError::kControlFailed;
        result.message = "stage=MONITOR unknown exception";
    }
    result.success = result.error == ComplianceError::kNone;
    finish_stop(result, command_evidence("STOP", active_request_.request_id,
        CommandDelivery::kNotSent, CommandOutcome::kNotAttempted, "monitor cleanup", true), true, true);
}

ComplianceFeedback Ros2ControlComplianceController::feedback() const
{
    ComplianceFeedback result;
    result.status = status();
    std::string error;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        result.stale = !feedback_ready_locked(error);
        result.joint_names = config_.joint_names;
        result.joint_positions = latest_joint_positions_;
        result.wrench_stamp_nanoseconds = latest_wrench_stamp_;
        for (std::size_t axis = 0; axis < kCartesianDof; ++axis) {
            result.wrench[axis] = latest_wrench_[axis] - baseline_wrench_[axis];
            result.stale = result.stale || !std::isfinite(result.wrench[axis]);
        }
        result.age = std::chrono::duration<double>(std::chrono::steady_clock::now() - std::min(joint_receive_time_, wrench_receive_time_)).count();
    }
    result.stale = !lookup_cartesian_position(result.tcp_position, error) || result.stale;
    return result;
}

ComplianceStatus Ros2ControlComplianceController::status() const {return status_.load();}
ComplianceResult Ros2ControlComplianceController::last_result() const
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_result_;
}
std::vector<double> Ros2ControlComplianceController::current_joint_positions() const
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::string error;
    return feedback_ready_locked(error) ? latest_joint_positions_ : std::vector<double>{};
}
}  // namespace massage_motion
