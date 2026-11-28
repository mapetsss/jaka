#include "massage_motion/compliance_validation.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"

#include <cmath>
#include "massage_motion/validation_checks.hpp"

namespace massage_motion
{

namespace
{
ComplianceValidationResult validate_release_bounds(const ComplianceRequest & request,
    bool require_mode_evidence)
{
    const auto invalid = [&](const std::string & message) {
        return ComplianceValidationResult{false, ComplianceError::kInvalidRequest,
            "request=" + request.request_id + " stage=release_validation " + message};
    };
    if (require_mode_evidence && !request.mode_switch_confirmed) return invalid("mode_switch_confirmed required=true");
    if (!request.sensor_frame_confirmed) return invalid("sensor_frame_confirmed required=true");
    if (request.expected_tool_id < 0) return invalid("expected_tool_id=" + std::to_string(request.expected_tool_id) + " required>=0");
    if (!request.enabled_axes[2] || request.target_wrench[2] == 0.0)
        return invalid("strict release requires enabled world Z with nonzero target_wrench[2]");
    for (std::size_t index = 0; index < request.surface_position.size(); ++index) {
        if (!std::isfinite(request.surface_position[index]))
            return invalid("surface_position[" + std::to_string(index) + "]=" + detail::number(request.surface_position[index]) + " m required finite");
    }
    for (std::size_t index = 0; index < kCartesianDof; ++index) {
        const double world_limit = request.max_absolute_wrench[index];
        if (!std::isfinite(world_limit) || world_limit <= 0.0)
            return invalid("strict max_absolute_wrench[" + std::to_string(index) + "]=" +
                detail::number(world_limit) + " N/Nm required finite >0");
        const double limit = request.maximum_sensor_wrench[index];
        if (!std::isfinite(limit) || limit <= 0.0)
            return invalid("maximum_sensor_wrench[" + std::to_string(index) + "]=" + detail::number(limit) + " N/Nm required finite >0");
    }
    // 每个释放边界独立报告；关系约束在字段有效后再检查。
    for (const auto & field : {
        std::pair{"minimum_release_clearance (m)", request.minimum_release_clearance},
        std::pair{"maximum_press_depth (m)", request.maximum_press_depth},
        std::pair{"maximum_lateral_displacement (m)", request.maximum_lateral_displacement},
        std::pair{"maximum_release_distance (m)", request.maximum_release_distance},
        std::pair{"release_speed (m/s)", request.release_speed},
        std::pair{"release_acceleration (m/s2)", request.release_acceleration},
        std::pair{"release_force_threshold (N)", request.release_force_threshold},
        std::pair{"release_torque_threshold (Nm)", request.release_torque_threshold},
        std::pair{"release_confirmation_duration (s)", request.release_confirmation_duration},
        std::pair{"release_timeout (s)", request.release_timeout},
        std::pair{"feedback_timeout (s)", request.feedback_timeout}}) {
        if (!std::isfinite(field.second) || field.second <= 0.0)
            return invalid(std::string(field.first) + "=" + detail::number(field.second) + " required finite >0");
    }
    if (!std::isfinite(request.surface_uncertainty) || request.surface_uncertainty < 0.0)
        return invalid("surface_uncertainty=" + detail::number(request.surface_uncertainty) + " m required finite >=0");
    if (request.minimum_release_clearance <= request.surface_uncertainty)
        return invalid("minimum_release_clearance=" + detail::number(request.minimum_release_clearance) +
            " m required>surface_uncertainty=" + detail::number(request.surface_uncertainty) + " m");
    if (request.release_confirmation_duration >= request.release_timeout)
        return invalid("release_confirmation_duration=" + detail::number(request.release_confirmation_duration) +
            " s required<release_timeout=" + detail::number(request.release_timeout) + " s");
    if (request.compressive_force_sign != 1.0 && request.compressive_force_sign != -1.0)
        return invalid("compressive_force_sign=" + detail::number(request.compressive_force_sign) + " required +/-1");
    return {true, ComplianceError::kNone, "请求有效"};
}
}  // namespace

static ComplianceValidationResult validate_request(const ComplianceRequest & request,
    bool require_mode_evidence)
{
    const auto invalid = [&](const std::string & message) {
        return ComplianceValidationResult{false, ComplianceError::kInvalidRequest,
            "request=" + request.request_id + " stage=compliance_validation " + message};
    };
    if (request.request_id.empty()) return invalid("request_id must not be empty");
    bool has_enabled_axis = false;
    for (std::size_t axis = 0; axis < kCartesianDof; ++axis) {
        has_enabled_axis = has_enabled_axis || request.enabled_axes[axis];
        const auto location = "[" + std::to_string(axis) + "]";
        const double target = request.target_wrench[axis];
        const double limit = request.max_absolute_wrench[axis];
        if (!std::isfinite(target))
            return invalid("target_wrench" + location + "=" + detail::number(target) + " N/Nm required finite");
        if (!std::isfinite(limit) || limit < 0.0)
            return invalid("max_absolute_wrench" + location + "=" + detail::number(limit) + " N/Nm required finite >=0");
        if (request.enabled_axes[axis] && limit <= 0.0)
            return invalid("enabled axis max_absolute_wrench" + location + "=" + detail::number(limit) + " required>0");
        if (std::abs(target) > limit)
            return invalid("abs(target_wrench" + location + ")=" + detail::number(std::abs(target)) +
                " required<=max_absolute_wrench=" + detail::number(limit) + " N/Nm");
    }
    if (!has_enabled_axis) return invalid("at least one enabled_axes entry required");
    for (const auto & field : {std::pair{"max_joint_displacement (rad)", request.max_joint_displacement},
        std::pair{"max_linear_displacement (m)", request.max_linear_displacement},
        std::pair{"timeout (s)", request.timeout}}) {
        if (!std::isfinite(field.second) || field.second <= 0.0)
            return invalid(std::string(field.first) + "=" + detail::number(field.second) + " required finite >0");
    }
    if (request.require_release_confirmation) return validate_release_bounds(request, require_mode_evidence);
    return {true, ComplianceError::kNone, "请求有效"};
}

ComplianceValidationResult validate_compliance_request(const ComplianceRequest & request)
{
    return validate_request(request, true);
}

ComplianceValidationResult validate_force_commissioning_request(const ComplianceRequest & r)
{
    const auto base=validate_request(r, false);
    if (!base.valid) return base;
    const auto invalid=[] {return ComplianceValidationResult{false,ComplianceError::kInvalidRequest,
        "commissioning requires an unconfirmed strict world -Z 0.5..2N request within fixed limits"};};
    if (!r.require_release_confirmation || r.mode_switch_confirmed ||
        r.target_wrench[2]>-.5 || r.target_wrench[2]<-2 ||
        r.max_joint_displacement>.04 || r.max_linear_displacement>.010 || r.timeout>25 ||
        r.surface_uncertainty>.0012+1e-12 || r.minimum_release_clearance<.002 || r.minimum_release_clearance>.005 ||
        r.maximum_press_depth>.002 || r.maximum_lateral_displacement>.001 ||
        r.maximum_release_distance>.012 || r.release_speed>.008 ||
        r.release_acceleration>.060 || r.release_force_threshold>1 ||
        r.release_torque_threshold>.1 || r.release_confirmation_duration<.3 ||
        r.release_timeout>5 || r.feedback_timeout>massage_msgs::FeedbackTimingPolicy::control_seconds) return invalid();
    for (std::size_t i=0;i<6;++i) {
        const double cap=i<3?5.0:1.0;
        if (r.enabled_axes[i]!=(i==2) || (i!=2 && r.target_wrench[i]!=0) ||
            r.max_absolute_wrench[i]>cap || r.maximum_sensor_wrench[i]>cap) return invalid();
    }
    return base;
}
}  // namespace massage_motion
