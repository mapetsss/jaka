#ifndef MASSAGE_MOTION__COMPLIANCE_TYPES_HPP_
#define MASSAGE_MOTION__COMPLIANCE_TYPES_HPP_

#include <array>
#include <memory>
#include "massage_motion/execution_cancellation.hpp"
#include "massage_motion/compliance_operation_evidence.hpp"
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
#include <limits>
#include <cmath>
#include "massage_msgs/msg/feedback_read_batch.hpp"

namespace massage_motion
{

// 柔顺控制的六个自由度顺序固定为 X、Y、Z、RX、RY、RZ。
constexpr std::size_t kCartesianDof = 6;

enum class ComplianceStatus : std::int32_t
{
    kIdle = 0,
    kActive,
    kStopped,
    kFault
};

enum class ComplianceError : std::int32_t
{
    kNone = 0,
    kInvalidRequest,
    kBackendUnavailable,
    kFeedbackUnavailable,
    kAlreadyActive,
    kControlFailed,
    kLimitExceeded,
    kTimeout,
    kUnsupportedOperation
};

// 该请求只描述所有柔顺后端都需要理解的公共语义。
// 具体的 ros2_control 控制器参数和 JAKA SDK 参数留在各自的适配器中。
struct ComplianceRequest
{
    // 严格接触会话要求受保护释放、卸力/脱离及配置恢复确认；普通后端必须明确拒绝。
    bool require_release_confirmation{false};
    // 已由现场核验的模式回切和传感器坐标系，不是软件推测值。
    bool mode_switch_confirmed{false};
    bool sensor_frame_confirmed{false};
    int expected_tool_id{-1};  // 工具身份；严格会话要求非负。
    std::array<double, 3> surface_position{};  // world 表面基准，单位 m。
    double surface_uncertainty{0.0};  // 单位 m，允许 0；需小于释放净空。
    // 以下位移限值单位 m，严格会话均为有限正数。
    double minimum_release_clearance{0.0};
    double maximum_press_depth{0.0};
    double maximum_lateral_displacement{0.0};
    double maximum_release_distance{0.0};
    double release_speed{0.0};  // m/s。
    double release_acceleration{0.0};  // m/s²。
    double release_force_threshold{0.0};  // N。
    double release_torque_threshold{0.0};  // N·m。
    double release_confirmation_duration{0.0};  // s，需小于 release_timeout。
    double release_timeout{0.0};  // s。
    double feedback_timeout{0.0};  // s，新鲜度上限。
    double compressive_force_sign{0.0};  // 受压反馈符号，严格会话要求 +1 或 -1。
    std::array<double, kCartesianDof> maximum_sensor_wrench{};  // 原始六轴限值，N/N·m。
    std::string request_id;
    std::array<bool, kCartesianDof> enabled_axes{};
    std::array<double, kCartesianDof> target_wrench{};
    std::array<double, kCartesianDof> max_absolute_wrench{};
    double max_joint_displacement{0.0};  // rad，有限正数。
    double max_linear_displacement{0.0};  // m，有限正数。
    double timeout{0.0};  // s，有限正数；0 不表示无限等待。
    std::shared_ptr<ExecutionCancellation> cancellation;
};

struct ComplianceResult
{
    bool success{false};
    ComplianceError error{ComplianceError::kNone};
    std::int32_t backend_error_code{0};
    std::string message;
    ComplianceStatus status{ComplianceStatus::kIdle};
    // 后端在本次运行中观测到的六轴绝对峰值，便于故障复盘和任务层汇总。
    std::array<double, kCartesianDof> peak_absolute_wrench{};
    double peak_joint_displacement{0.0};
    double peak_selected_axis_translation{0.0};
};

struct ComplianceValidationResult
{
    bool valid{false};
    ComplianceError error{ComplianceError::kNone};
    std::string message;
};

struct ComplianceCapabilities
{
    // 接触阶段持有控制权时，是否可接收随时间变化的名义轨迹。
    bool reference_tracking{false};
    // 是否在后端内部配置和保持目标力。
    bool force_target_management{false};
};

// 柔顺阶段的名义关节参考。控制器负责按 joint_names 映射到自身关节顺序。
struct ComplianceReference
{
    std::vector<std::string> joint_names;
    std::vector<double> positions;
    std::vector<double> velocities;
    double time_from_start{0.0};
};

// 后端无关的柔顺反馈。wrench 顺序固定为 X、Y、Z、RX、RY、RZ。
struct ComplianceFeedback
{
    // Empty metadata means unknown. Strict native observations carry one
    // immutable driver batch; repeated STATE replies keep the same identity.
    massage_msgs::msg::FeedbackReadBatch read_batch;
    std::string feedback_source{"topic"};
    std::int64_t receive_monotonic_ns{0};
    std::int64_t used_monotonic_ns{0};
    std::int64_t response_send_monotonic_ns{0};
    std::int64_t response_send_unix_ns{0};
    std::int32_t ros_clock_type{-1};
    std::array<double,3> tcp_position{{NAN,NAN,NAN}};
    double tcp_age{std::numeric_limits<double>::infinity()};
    double mode_age{std::numeric_limits<double>::infinity()};
    bool mode_valid{false};
    bool force_enabled{false};
    bool release_active{false};
    bool stop_confirmed{false};
    bool configuration_restored{false};
    bool unloaded{false};
    bool separated{false};
    std::string session_id;
    ComplianceStatus status{ComplianceStatus::kIdle};
    std::array<double, kCartesianDof> wrench{};
    std::vector<std::string> joint_names;
    std::vector<double> joint_positions;
    std::int64_t wrench_stamp_nanoseconds{0};
    double age{0.0};
    bool stale{true};
};


// No neighboring query is implied by this value. Unavailable status/zero fields
// are storage defaults, not observations; stale/source/ages carry that boundary.
inline ComplianceFeedback unavailable_compliance_feedback()
{
    ComplianceFeedback snapshot;
    snapshot.feedback_source = "unavailable";
    snapshot.age = std::numeric_limits<double>::infinity();
    return snapshot;
}

// One returned value owns this operation's result, command evidence and snapshot.
// Later callbacks/operations cannot amend a previously returned receipt.
struct ComplianceOperationResult
{
    ComplianceResult result;
    ComplianceOperationEvidence evidence;
    ComplianceFeedback snapshot{unavailable_compliance_feedback()};
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__COMPLIANCE_TYPES_HPP_
