#ifndef EXECUTION_TYPE_HPP_
#define EXECUTION_TYPE_HPP_


#include <cstdint>
#include <memory>
#include <string>
#include "massage_motion/execution_cancellation.hpp"

#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "massage_motion/motion_types.hpp"

namespace massage_motion
{

enum class ExecutionStatus : std::int32_t
{
    kIdle = 0,
    kExecuting,
    kSucceeded,
    kCanceled,
    kTimedOut,
    kFailed
};

enum class ExecutionError : std::int32_t
{
    kNone = 0,
    kInvalidRequest,
    kEmptyTrajectory,
    kBackendUnavailable,
    kRejected,
    kExecutionFailed,
    kCanceled,
    kTimeout
};

// A cancellation receipt describes propagation only, never execution completion.
enum class CancelPropagation {NoActiveOperation, Requested, PropagationFailed};
struct CancelRequestResult
{
    CancelPropagation propagation{CancelPropagation::NoActiveOperation};
    ExecutionError error{ExecutionError::kNone};
    std::int32_t backend_error_code{0};
    std::string message;
};

// Orthogonal to this request's submission: an older backend operation may
// still own responsibility even when this new request was never dispatched.
enum class ExecutionResponsibility {None, Pending};
enum class MotionSubmission {NotSubmitted, Submitted, Unknown};
enum class StopEvidence {Unobserved, Confirmed, Unconfirmed};
struct ExecutionEvidence
{
    MotionSubmission submission{MotionSubmission::NotSubmitted};
    StopEvidence stop{StopEvidence::Unobserved};
};

// Composition across delegated segments cannot erase an earlier motion or its
// unresolved responsibility when a later segment does not dispatch anything.
inline ExecutionEvidence accumulate_execution_evidence(ExecutionEvidence previous, ExecutionEvidence next)
{
    if (next.submission == MotionSubmission::NotSubmitted) return previous;
    if (previous.submission == MotionSubmission::NotSubmitted) return next;
    return {previous.submission == MotionSubmission::Unknown || next.submission == MotionSubmission::Unknown ?
        MotionSubmission::Unknown : MotionSubmission::Submitted,
        previous.stop == StopEvidence::Unconfirmed || next.stop == StopEvidence::Unconfirmed ?
        StopEvidence::Unconfirmed : (previous.stop == StopEvidence::Confirmed || next.stop == StopEvidence::Confirmed ?
        StopEvidence::Confirmed : StopEvidence::Unobserved)};
}

struct ExecutionRequest
{
    bool native_force_release{false};
    std::string request_id;
    moveit_msgs::msg::RobotTrajectory robot_trajectory;
    double timeout{0.0};  // 请求预算 s，有限正数；MoveIt 共用于准备和执行。
    // 原生 PTP 依柜端估算显式扩展 effective_timeout，实际值由结果/日志说明。
    bool has_motion_semantics{false};
    MotionType motion_type{MotionType::kPtp};
    double velocity_scale{0.0};
    double acceleration_scale{0.0};
    std::string planner_id;
    MotionTarget motion_target{JointTarget{}};
    // 0 表示使用执行器配置速度及请求倍率；非零单位为 m/s。
    double desired_cartesian_speed_m_s{0.0};
    double desired_cartesian_acceleration_m_s2{0.0};
    std::uint8_t knead_profile_version{0U};
    std::shared_ptr<ExecutionCancellation> cancellation;
    // 0 表示使用执行器的全局限值；手法任务显式提供更严格的限值。
    // 速度单位 m/s，加速度单位 m/s²。
    double maximum_cartesian_speed_m_s{0.0};
    double maximum_cartesian_acceleration_m_s2{0.0};
    // Opt-in LIN time scaling: clamp to existing effective/programmed bounds;
    // caller owns the longer wall budget. Legacy paths remain strict.
    bool allow_motion_time_scaling{false};
    // Derived native path length, not a public technique parameter. Allows a
    // longer physical execution window when the effective controller rate falls.
    double cartesian_path_length_m{0.0};
  // Derived endpoint distinguishability; 0 retains the existing executor tolerance.
  double translation_tolerance_m{0.0};
};

struct ExecutionResult
{
    bool success{false};
    ExecutionError error{ExecutionError::kNone};
    std::int32_t backend_error_code{0};
    std::string message;
    ExecutionStatus status{ExecutionStatus::kIdle};
    ExecutionEvidence evidence{};
    // None is the zero-dispatch/default value, never inferred from a busy
    // request. Actual busy/uncertain backend owners explicitly project Pending.
    ExecutionResponsibility responsibility{ExecutionResponsibility::None};
    std::vector<std::string> limiting_reasons{};
    // Transitional read-only projection. No submission is not observed stopping.
    bool stop_confirmed() const {return evidence.stop == StopEvidence::Confirmed;}
};

struct ExecutionValidationResult
{
    bool valid{false};
    ExecutionError error{ExecutionError::kNone};
    std::string message;
};

}// namespace massage_motion
#endif // EXECUTION_TYPE_HPP_
