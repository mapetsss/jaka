#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/driver_context.hpp"
#include "jaka_driver/stop_control.hpp"
#include "jaka_driver/sdk_diagnostic.hpp"
#include "jaka_driver/motion_capability_read.hpp"
#include "jaka_driver/force_sensor_modules.hpp"
#include "jaka_driver/force_sensor_services.hpp"
#include <cmath>
#include <functional>
#include "jaka_driver/conversion.h"
#include <iomanip>
#include <sstream>

using namespace std;
namespace jaka_driver
{
class DriverContext::ScopedLegacyControl
{
public:
    explicit ScopedLegacyControl(DriverContext & context)
        : context_(context), lock_(context.session_mutex), acquired_(context.sdk_logged_in.load() && !context.legacy_stop_required &&
              jaka_driver::try_acquire_control(context.control_owner, jaka_driver::ControlOwner::kLegacyMotion)) {}
    ~ScopedLegacyControl()
    {
        // Validation before any motion is the only unconditional release.
        if (acquired_ && !submitted_)
            jaka_driver::release_control(context_.control_owner, jaka_driver::ControlOwner::kLegacyMotion);
    }
    bool acquired() const {return acquired_;}
    void submitted() {submitted_ = true; context_.legacy_stop_required = true;}
    bool complete(std::string & message)
    {
        const auto evidence = jaka_driver::read_stopped_locked(context_.robot);
        if (evidence.confirmed) {
            jaka_driver::release_control(context_.control_owner, jaka_driver::ControlOwner::kLegacyMotion);
            context_.legacy_stop_required = false;
        } else message += "; control retained: " + evidence.detail;
        return evidence.confirmed;
    }
private:
    DriverContext & context_;
    std::unique_lock<std::mutex> lock_;
    bool acquired_{false};
    bool submitted_{false};
};


void DriverContext::set_torque_sensor_soft_limit_callback(
    const std::shared_ptr<massage_msgs::srv::SetTorqueSensorSoftLimit::Request> request,
    std::shared_ptr<massage_msgs::srv::SetTorqueSensorSoftLimit::Response> response)
{
    for (const double value : request->limits)
    {
        if (!std::isfinite(value) || value <= 0.0)
        {
            response->success = false;
            response->error_code = -2;
            response->message = "All FT soft limits must be finite and positive";
            return;
        }
    }

    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }

    if (control_owner.load() == jaka_driver::ControlOwner::kForceDescent ||
        control_owner.load() == jaka_driver::ControlOwner::kGuardedPosition ||
        control_owner.load() == jaka_driver::ControlOwner::kNativeForceControl ||
        control_owner.load() == jaka_driver::ControlOwner::kConfiguration) {
        response->success = false; response->error_code = -2;
        response->message = "Native force session owns configuration"; return;
    }
    FTxyz limits{
        request->limits[0], request->limits[1], request->limits[2],
        request->limits[3], request->limits[4], request->limits[5]};
    const int ret = robot.set_torque_sensor_soft_limit(limits);
    response->success = ret == 0;
    response->error_code = ret != 0 ? ret :
        (response->success ? 0 : -2);
    response->message = ret == 0 ?
        "Torque sensor soft limits configured" :
        "set_torque_sensor_soft_limit failed: " + std::to_string(ret);
}

void DriverContext::set_admittance_config_callback(
    const std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Request> request,
    std::shared_ptr<massage_msgs::srv::SetAdmittanceConfig::Response> response)
{
    if (request->axis < 0 || request->axis >= 6 ||
        (request->option != 0 && request->option != 1) ||
        !std::isfinite(request->maximum_speed_wrench) ||
        !std::isfinite(request->constant_wrench) ||
        !std::isfinite(request->rebound_wrench) ||
        request->maximum_speed_wrench < 0.0 ||
        request->rebound_wrench < 0.0 ||
        (request->option == 1 && request->maximum_speed_wrench <= 0.0))
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Invalid admittance configuration";
        return;
    }

    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->success = false; response->error_code = -2;
        response->message = "Active control freezes configuration"; return;
    }
    const int ret = robot.set_admit_ctrl_config(
        request->axis,
        request->option,
        request->maximum_speed_wrench,
        request->constant_wrench,
        request->normal_track,
        request->rebound_wrench);
    response->success = ret == 0;
    response->error_code = ret != 0 ? ret :
        (response->success ? 0 : -2);
    response->message = ret == 0 ?
        "Admittance axis configured" :
        "set_admit_ctrl_config failed: " + std::to_string(ret);
}

void DriverContext::set_force_control_frame_callback(
    const std::shared_ptr<massage_msgs::srv::SetForceControlFrame::Request> request,
    std::shared_ptr<massage_msgs::srv::SetForceControlFrame::Response> response)
{
    if (request->frame != static_cast<int>(FTFrame_Tool) &&
        request->frame != static_cast<int>(FTFrame_World))
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Force-control frame must be 0 (tool) or 1 (world)";
        return;
    }

    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->success = false; response->error_code = -2;
        response->message = "Active control freezes configuration"; return;
    }
    const int ret = robot.set_ft_ctrl_frame(
        static_cast<FTFrameType>(request->frame));
    response->success = ret == 0;
    response->error_code = ret;
    response->message = ret == 0 ?
        "Force-control frame configured" :
        "set_ft_ctrl_frame failed: " + std::to_string(ret);
}

void DriverContext::get_admittance_state_callback(
    const std::shared_ptr<massage_msgs::srv::GetAdmittanceState::Request>,
    std::shared_ptr<massage_msgs::srv::GetAdmittanceState::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }

    FTxyz soft_limits{};
    FTFrameType control_frame = FTFrame_Tool;
    BOOL control_enabled = 0;
    int sensor_compensation = 0;
    int compliance_type = 0;
    double compliance_linear_speed = 0.0;
    double compliance_angular_speed = 0.0;
    double approach_linear_speed = 0.0;
    double approach_angular_speed = 0.0;
    RobotAdmitCtrl configurations{};
    int ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_torque_sensor_soft_limit(&soft_limits));
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_admit_ctrl_config(&configurations));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_ft_ctrl_mode(&control_enabled));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_ft_ctrl_frame(&control_frame));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_compliant_type(
            &sensor_compensation, &compliance_type));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_compliant_speed_limit(
            &compliance_linear_speed, &compliance_angular_speed));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_admittance_state_callback", robot.get_approach_speed_limit(
            &approach_linear_speed, &approach_angular_speed));
    }
    if (ret != 0)
    {
        response->success = false;
        response->error_code = ret;
        response->message = "Reading JAKA admittance state failed: " +
            std::to_string(ret);
        return;
    }

    response->soft_limits = {
        soft_limits.fx, soft_limits.fy, soft_limits.fz,
        soft_limits.tx, soft_limits.ty, soft_limits.tz};
    for (std::size_t axis = 0; axis < 6U; ++axis)
    {
        const auto & config = configurations.admit_ctrl[axis];
        response->axis_options[axis] = config.opt;
        response->maximum_speed_wrench[axis] = config.ft_user;
        response->constant_wrench[axis] = config.ft_constant;
        response->normal_track[axis] = config.ft_normal_track;
        response->rebound_wrench[axis] = config.ft_rebound;
    }
    // Cabinet mode, acknowledged manual command and resource ownership have
    // different meanings. Never infer physical force mode from a local lease.
    response->force_control_enabled = control_enabled != 0;
    response->manual_admittance_commanded = manual_admittance_commanded.load();
    response->control_idle = control_owner.load() == jaka_driver::ControlOwner::kIdle;
    response->force_control_frame = static_cast<int>(control_frame);
    response->sensor_compensation = sensor_compensation;
    response->compliance_type = compliance_type;
    response->compliance_linear_speed_limit_mm_s = compliance_linear_speed;
    response->compliance_angular_speed_limit_rad_s = compliance_angular_speed;
    response->approach_linear_speed_limit_mm_s = approach_linear_speed;
    response->approach_angular_speed_limit_rad_s = approach_angular_speed;
    response->control_owner = jaka_driver::control_owner_name(
        control_owner.load());
    response->success = true;
    response->error_code = 0;
    response->message = "JAKA admittance state read successfully";
}

void DriverContext::set_tool_drive_config_callback(
    const std::shared_ptr<massage_msgs::srv::SetToolDriveConfig::Request> request,
    std::shared_ptr<massage_msgs::srv::SetToolDriveConfig::Response> response)
{
    if (request->axis < 0 || request->axis >= 6 ||
        (request->option != 0 && request->option != 1) ||
        !std::isfinite(request->rebound) || request->rebound < 0.0 ||
        !std::isfinite(request->rigidity) || request->rigidity < 0.0)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Invalid tool-drive configuration";
        return;
    }

    std::lock_guard<std::mutex> lock(session_mutex);
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Configuration is frozen while control is active";
        return;
    }
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }

    ToolDriveConfig configuration{};
    configuration.axis = request->axis;
    configuration.opt = request->option;
    configuration.rebound = request->rebound;
    configuration.rigidity = request->rigidity;
    const int ret = robot.set_tool_drive_config(configuration);
    response->success = ret == 0;
    response->error_code = ret;
    response->message = ret == 0 ?
        "Tool-drive axis configured" :
        "set_tool_drive_config failed: " + std::to_string(ret);
}

void DriverContext::set_tool_drive_frame_callback(
    const std::shared_ptr<massage_msgs::srv::SetToolDriveFrame::Request> request,
    std::shared_ptr<massage_msgs::srv::SetToolDriveFrame::Response> response)
{
    if (request->frame != 0 && request->frame != 1)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Tool-drive frame must be 0 or 1";
        return;
    }

    std::lock_guard<std::mutex> lock(session_mutex);
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Configuration is frozen while control is active";
        return;
    }
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }
    const int ret = robot.set_tool_drive_frame(
        static_cast<FTFrameType>(request->frame));
    response->success = ret == 0;
    response->error_code = ret;
    response->message = ret == 0 ?
        "Tool-drive frame configured" :
        "set_tool_drive_frame failed: " + std::to_string(ret);
}

void DriverContext::set_tool_drive_tuning_callback(
    const std::shared_ptr<massage_msgs::srv::SetToolDriveTuning::Request> request,
    std::shared_ptr<massage_msgs::srv::SetToolDriveTuning::Response> response)
{
    if (request->sensitivity_level < 0 || request->sensitivity_level > 5 ||
        request->warning_range < 1 || request->warning_range > 5)
    {
        response->success = false;
        response->error_code = -2;
        response->message =
            "Tool-drive sensitivity must be 0..5 and warning range 1..5";
        return;
    }

    std::lock_guard<std::mutex> lock(session_mutex);
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "Configuration is frozen while control is active";
        return;
    }
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }

    int previous_sensitivity = 0;
    int previous_warning_range = 0;
    int ret = robot.get_fusion_drive_sensitivity_level(
        &previous_sensitivity);
    if (ret == 0)
    {
        ret = robot.get_motion_limit_warning_range(
            &previous_warning_range);
    }
    bool sensitivity_changed = false;
    if (ret == 0)
    {
        ret = robot.set_fusion_drive_sensitivity_level(
            request->sensitivity_level);
        sensitivity_changed = ret == 0;
    }
    if (ret == 0)
    {
        ret = robot.set_motion_limit_warning_range(request->warning_range);
    }
    if (ret == 0)
    {
        int actual_sensitivity = 0;
        int actual_warning_range = 0;
        ret = robot.get_fusion_drive_sensitivity_level(&actual_sensitivity);
        if (ret == 0)
        {
            ret = robot.get_motion_limit_warning_range(&actual_warning_range);
        }
        if (ret == 0 &&
            (actual_sensitivity != request->sensitivity_level ||
            actual_warning_range != request->warning_range))
        {
            ret = -2;
            response->message = "Tool-drive tuning readback mismatch";
        }
    }

    if (ret != 0 && sensitivity_changed)
    {
        const int sensitivity_rollback =
            robot.set_fusion_drive_sensitivity_level(previous_sensitivity);
        const int warning_rollback =
            robot.set_motion_limit_warning_range(previous_warning_range);
        if (response->message.empty())
        {
            response->message =
                "Setting tool-drive tuning failed: " + std::to_string(ret);
        }
        response->message +=
            "; rollback sensitivity=" +
            std::to_string(sensitivity_rollback) +
            ", warning_range=" + std::to_string(warning_rollback);
    }

    response->success = ret == 0;
    response->error_code = ret;
    if (ret == 0)
    {
        response->message = "Tool-drive global tuning configured";
    }
    else if (response->message.empty())
    {
        response->message =
            "Reading or setting tool-drive global tuning failed: " +
            std::to_string(ret);
    }
}

void DriverContext::get_tool_drive_state_callback(
    const std::shared_ptr<massage_msgs::srv::GetToolDriveState::Request>,
    std::shared_ptr<massage_msgs::srv::GetToolDriveState::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "SDK is not logged in";
        return;
    }

    int enabled = 0;
    int warning_state = 0;
    int sensitivity_level = 0;
    int warning_range = 0;
    FTFrameType frame = FTFrame_Tool;
    RobotToolDriveCtrl configurations{};
    int ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_drive_state_callback", robot.get_tool_drive_state(&enabled, &warning_state));
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_drive_state_callback", robot.get_tool_drive_frame(&frame));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_drive_state_callback", robot.get_tool_drive_config(&configurations));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_drive_state_callback", robot.get_fusion_drive_sensitivity_level(&sensitivity_level));
    }
    if (ret == 0)
    {
        ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_drive_state_callback", robot.get_motion_limit_warning_range(&warning_range));
    }
    if (ret != 0)
    {
        response->success = false;
        response->error_code = ret;
        response->message =
            "Reading JAKA tool-drive state failed: " + std::to_string(ret);
        return;
    }

    response->enabled = enabled != 0;
    response->warning_state = warning_state;
    response->frame = static_cast<int>(frame);
    response->control_owner = jaka_driver::control_owner_name(
        control_owner.load());
    response->sensitivity_level = sensitivity_level;
    response->warning_range = warning_range;
    for (std::size_t axis = 0; axis < 6U; ++axis)
    {
        response->axis_options[axis] = configurations.config[axis].opt;
        response->rebound[axis] = configurations.config[axis].rebound;
        response->rigidity[axis] = configurations.config[axis].rigidity;
    }
    response->success = true;
    response->error_code = 0;
    response->message = "JAKA tool-drive state read successfully";
}

void DriverContext::set_tool_id_callback(
    const std::shared_ptr<massage_msgs::srv::SetToolId::Request> request,
    std::shared_ptr<massage_msgs::srv::SetToolId::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load() || control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->success = false;
        response->error_code = -1;
        response->message = "Tool selection requires a logged-in idle session";
        return;
    }
    response->error_code = robot.set_tool_id(request->tool_num);
    int actual = -1;
    if (response->error_code == 0) response->error_code = robot.get_tool_id(&actual);
    response->success = response->error_code == 0 && actual == request->tool_num;
    response->message = response->success ? "Tool selection verified" : "Tool selection failed";
}

void DriverContext::get_tool_configuration_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load() || control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->success = false;
        response->message = "Tool configuration read requires a logged-in idle session";
        return;
    }
    int id = -1;
    CartesianPose tcp{};
    PayLoad payload{};
    int ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_configuration_callback", robot.get_tool_id(&id));
    if (ret == 0) ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_configuration_callback", robot.get_tool_data(id, &tcp));
    if (ret == 0) ret = JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_tool_configuration_callback", robot.get_payload(&payload));
    response->success = ret == 0;
    if (ret != 0) {
        response->message = "Tool configuration read failed: " + std::to_string(ret);
        return;
    }
    std::ostringstream result;
    result << std::setprecision(17)
           << "{\"tool_id\":" << id
           << ",\"tcp_mm\":[" << tcp.tran.x << "," << tcp.tran.y << "," << tcp.tran.z
           << "],\"tcp_rpy_rad\":[" << tcp.rpy.rx << "," << tcp.rpy.ry << "," << tcp.rpy.rz
           << "],\"mass_kg\":" << payload.mass
           << ",\"centroid_mm\":[" << payload.centroid.x << "," << payload.centroid.y
           << "," << payload.centroid.z << "]}";
    response->message = result.str();
}

void DriverContext::zero_ft_sensor_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    *response=zero_force_sensor({robot,sdk_logged_in,control_owner,session_mutex,
        ft_healthy_status_codes,canonical_read_identity});
}

void DriverContext::get_ft_sensor_status_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    *response=check_force_sensor({robot,sdk_logged_in,control_owner,session_mutex,
        ft_healthy_status_codes,canonical_read_identity});
}

bool DriverContext::set_toolFrame_callback(const shared_ptr<massage_msgs::srv::SetTcpFrame::Request> request,
    shared_ptr<massage_msgs::srv::SetTcpFrame::Response> response)
{
    if (request->pose.size() < 6)
    {
        response->ret = 0;
        response->message = "Six Cartesian pose values are required";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->ret = 0; response->message = "Active control freezes tool configuration"; return false;
    }
    CartesianPose tool_frame;
    int tool_frame_id = request->tool_num;
    tool_frame.tran.x = request->pose[0];
    tool_frame.tran.y = request->pose[1];
    tool_frame.tran.z = request->pose[2];
    Eigen::Vector3d Angaxis = {request->pose[3],request->pose[4],request->pose[5]};
    RotMatrix Rot = Angaxis2Rot(Angaxis);
    robot.rot_matrix_to_rpy(&Rot, &(tool_frame.rpy));
    // Eigen::AngleAxisd rotation_vector(Angaxis.norm(), Angaxis.normalized());
    // auto rpy = rotation_vector.matrix().eulerAngles(0, 1, 2);
    // tool_frame.rpy.rx = rpy.x();
    // tool_frame.rpy.ry = rpy.y();
    // tool_frame.rpy.rz = rpy.z();

    int ret = robot.set_tool_data(tool_frame_id, &tool_frame, "ToolCoord");
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "set_toolFrame has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;
    }
    return true;
}

bool DriverContext::set_userFrame_callback(const shared_ptr<massage_msgs::srv::SetUserFrame::Request> request,
    shared_ptr<massage_msgs::srv::SetUserFrame::Response> response)
{
    if (request->pose.size() < 6)
    {
        response->ret = 0;
        response->message = "Six Cartesian pose values are required";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    CartesianPose user_frame;
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->ret = 0; response->message = "Active control freezes user frame configuration"; return false;
    }
    int user_frame_id = request->user_num; 
    user_frame.tran.x = request->pose[0];
    user_frame.tran.y = request->pose[1];
    user_frame.tran.z = request->pose[2];
    Eigen::Vector3d Angaxis = {request->pose[3],request->pose[4],request->pose[5]};
    RotMatrix Rot = Angaxis2Rot(Angaxis);
    robot.rot_matrix_to_rpy(&Rot, &(user_frame.rpy));
    // Eigen::AngleAxisd rotation_vector(Angaxis.norm(), Angaxis.normalized());
    // auto rpy = rotation_vector.matrix().eulerAngles(0, 1, 2);
    // user_frame.rpy.rx = rpy.x();
    // user_frame.rpy.ry = rpy.y();
    // user_frame.rpy.rz = rpy.z();
    int ret = robot.set_user_frame_data(user_frame_id, &user_frame, "BaseCoord");
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "set_userFrame has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;
    }
    return true;
}

bool DriverContext::set_payload_callback(const shared_ptr<massage_msgs::srv::SetPayload::Request> request,
    shared_ptr<massage_msgs::srv::SetPayload::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (control_owner.load() != jaka_driver::ControlOwner::kIdle) {
        response->ret = 0; response->message = "Active control freezes payload configuration"; return false;
    }
    PayLoad payload{};
    int tool_id = request->tool_num;

    payload.centroid.x = request->xc;
    payload.centroid.y = request->yc;
    payload.centroid.z = request->zc;
    payload.mass = request->mass;

    int ret = robot.set_tool_id(tool_id);
    if (ret == 0) ret = jaka_driver::sdk_compat::set_payload_preserving_id(robot, payload);

    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "set_payload has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;
    }

    return true;
}

bool DriverContext::set_collisionLevel_callback(const shared_ptr<massage_msgs::srv::SetCollision::Request> request,
    shared_ptr<massage_msgs::srv::SetCollision::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load() || control_owner.load() != jaka_driver::ControlOwner::kIdle)
    {
        response->ret = 0;
        response->message = "Collision configuration requires logged-in idle ownership";
        return false;
    }
    int collision_level;
    if(request->is_enable == 0)
    {
        collision_level = 0;
    }
    else
    {
        if(request->value <= 25)
        {
            collision_level = 1;
        }
        else if(request->value <= 50)
        {
            collision_level = 2;
        }
        else if(request->value <= 75)
        {
            collision_level = 3;
        }
        else if(request->value <=100)
        {
            collision_level = 4;
        }
        else
        {
            collision_level = 5;
        }
    }
    int ret = robot.set_collision_level(collision_level);
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "Collision level" + to_string(collision_level) + " has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;

    }
    return true;
}

bool DriverContext::set_io_callback(const shared_ptr<massage_msgs::srv::SetIO::Request> request,
    shared_ptr<massage_msgs::srv::SetIO::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    IOType type;
    int ret;
    switch(request->type)
    {
        case 0:
            type = IO_CABINET;
            break;
        case 1:
            type = IO_TOOL;
            break;
        case 2:
            type = IO_EXTEND;
            break;
        default:
            response->ret = 0;
            response->message = "Invalid IO type";
            return false;
    }
    float value = request->value;
    string signal = request->signal;
    int index = request->index;
    if(signal == "digital")
    {      
        BOOL digital_value;
        if(value)
        {
            digital_value = TRUE;
        }
        else
        {
            digital_value = FALSE;
        }
        ret = robot.set_digital_output(type, index, digital_value);
    }
    else if(signal == "analog")
    {
        ret = robot.set_analog_output(type, index, value);
    }
    else
    {
        response->ret = 0;
        response->message = "Invalid signal type";
        return false;
    }
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "set IO has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;
    }
    return true;
}

bool DriverContext::get_io_callback(const shared_ptr<massage_msgs::srv::GetIO::Request> request,
    shared_ptr<massage_msgs::srv::GetIO::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    IOType type;
    int ret;
    BOOL digital_result;
    float analog_result;
    switch(request->type)
    {
        case 0:
            type = IO_CABINET;
            break;
        case 1:
            type = IO_TOOL;
            break;
        case 2:
            type = IO_EXTEND;
            break;
        default:
            response->value = -999999;
            response->message = "Invalid IO type";
            return false;  // Add return if an invalid type is requested
    }
    string signal = request->signal;
    int index = request->index;
    int path = request->path;
    if(signal == "digital")
    {       
        if(path == 0)
        {
            ret = robot.get_digital_input(type, index, &digital_result);
        }
        else if(path == 1)
        {
            ret = robot.get_digital_output(type, index, &digital_result);
        }
        else
        {
            response->value = -999999;
            response->message = "Invalid path value";
            return false;  // Ensure return for invalid path
        }
        switch(ret)
        {
            case 0:
                response->value = float(digital_result);
                response->message = "get IO has been executed";
                break;
            default:
                response->value = -999999;
                response->message = "error occurred:" + sdk_error_text(ret);
        }
        return true;
    }
    else if(signal == "analog")
    {
        if(path == 0)
        {
            ret = robot.get_analog_input(type, index, &analog_result);
        }
        else if(path == 1)
        {
            ret = robot.get_analog_output(type, index, &analog_result);
        }
        else
        {
            response->value = -999999;
            response->message = "Invalid path value";
            return false;  // Ensure return for invalid path
        }
        switch(ret)
        {
            case 0:
                response->value = analog_result;
                response->message = "get IO has been executed";
                break;
            default:
                response->value = -999999;
                response->message = "error occurred:" + sdk_error_text(ret);

        }
    return true;
    }
    else 
    {
        // Handle case where signal is neither "digital" nor "analog"
        response->value = -999999;
        response->message = "Invalid signal type";
        return false;  // Return false if invalid signal
    }
    // This part is redundant but is here to prevent reaching the end without a return
    return true;
    
}

bool DriverContext::get_fk_callback(const shared_ptr<massage_msgs::srv::GetFK::Request> request,
    shared_ptr<massage_msgs::srv::GetFK::Response> response)
{
    if (request->joint.size() < 6)
    {
        response->message = "Six joint values are required";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    JointValue joint_pose;
    CartesianPose cartesian_pose;
    for(int i = 0; i < 6; i++)
    {
        joint_pose.jVal[i] = request->joint[i];
    }
    int ret = robot.kine_forward(&joint_pose, &cartesian_pose);
    switch(ret)
    {
        case 0:
            response->cartesian_pose.push_back(cartesian_pose.tran.x);
            response->cartesian_pose.push_back(cartesian_pose.tran.y);
            response->cartesian_pose.push_back(cartesian_pose.tran.z);
            response->cartesian_pose.push_back(cartesian_pose.rpy.rx);
            response->cartesian_pose.push_back(cartesian_pose.rpy.ry);
            response->cartesian_pose.push_back(cartesian_pose.rpy.rz);
            response->message = "get FK has been executed";
            break;
        default:
            float pose_init[6] = {9999.0, 9999.0, 9999.0, 9999.0, 9999.0, 9999.0};
            for(int i = 0; i < 6; i++)
            {
                response->cartesian_pose.push_back(pose_init[i]);
            }
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;
    }
    return true;

}

bool DriverContext::get_ik_callback(const shared_ptr<massage_msgs::srv::GetIK::Request> request,
    shared_ptr<massage_msgs::srv::GetIK::Response> response)
{
    if (request->ref_joint.size() < 6)
    {
        response->message = "Six reference joint values are required";
        return false;
    }

    if (request->cartesian_pose.size() < 6)
    {
        response->message = "Six Cartesian pose values are required";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    JointValue joint_pose;
    JointValue ref_joint;
    CartesianPose cartesian_pose;
    for(int i = 0; i < 6; i++)
    {
        ref_joint.jVal[i] = request->ref_joint[i];

    }
    cartesian_pose.tran.x = request->cartesian_pose[0];
    cartesian_pose.tran.y = request->cartesian_pose[1];
    cartesian_pose.tran.z = request->cartesian_pose[2];
    cartesian_pose.rpy.rx = request->cartesian_pose[3];
    cartesian_pose.rpy.ry = request->cartesian_pose[4];
    cartesian_pose.rpy.rz = request->cartesian_pose[5];
    int ret = robot.kine_inverse(&ref_joint, &cartesian_pose, &joint_pose);
    switch(ret)
    {
        case 0:
            for(int i = 0; i < 6; i++)
            {
                response->joint.push_back(joint_pose.jVal[i]);
            }
            response->message = "get IK has been executed";
            break;
        default:
            float joint_init[6] = {9999.0, 9999.0, 9999.0, 9999.0, 9999.0, 9999.0};
            for(int i = 0; i < 6; i++)
            {
                response->joint.push_back(joint_init[i]);
            }
            response->message = "error occurred:" + sdk_error_text(ret);
            return false;
    }
    return true;

}

void DriverContext::get_rapid_rate_callback(
    const std::shared_ptr<massage_msgs::srv::GetRapidRate::Request>,
    std::shared_ptr<massage_msgs::srv::GetRapidRate::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "JAKA SDK 尚未登录";
        return;
    }
    const auto capability=read_motion_capability(
        [&](double *rate){return JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_rapid_rate_callback", robot.get_rapidrate(rate));},
        [&](double *linear,double *angular){return JAKA_SDK_CALL(rclcpp::get_logger("jaka_driver"), "get_approach_speed_limit", robot.get_approach_speed_limit(linear,angular));});
    const double rapid_rate=capability.rapid_rate;
    const int ret=capability.rate_error;
    response->approach_limit_valid=capability.approach_valid;
    response->approach_linear_speed_limit_mm_s=capability.approach_mm_s;
    response->approach_angular_speed_limit_rad_s=capability.approach_angular_rad_s;
    response->approach_limit_error_code=capability.approach_error;
    response->success = ret == 0 && std::isfinite(rapid_rate) &&
        rapid_rate >= 0.0 && rapid_rate <= 1.0;
    response->error_code = ret;
    response->rapid_rate = rapid_rate;
    response->message = response->success ?
        "JAKA 全局速度倍率读取成功" :
        "JAKA 全局速度倍率读取失败: " + sdk_error_text(ret);
}

void DriverContext::set_rapid_rate_callback(
    const std::shared_ptr<massage_msgs::srv::SetRapidRate::Request> request,
    std::shared_ptr<massage_msgs::srv::SetRapidRate::Response> response)
{
    if (!std::isfinite(request->rapid_rate) || request->rapid_rate <= 0.0 ||
        request->rapid_rate > 1.0)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "rapid_rate 必须在 (0, 1] 内";
        return;
    }
    ScopedLegacyControl ownership(*this);
    if (!ownership.acquired())
    {
        response->success = false;
        response->error_code = -10;
        response->message = std::string("运动期间禁止修改速度倍率; owner=") +
            jaka_driver::control_owner_name(control_owner.load());
        return;
    }
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "JAKA SDK 尚未登录";
        return;
    }
    int ret = robot.set_rapidrate(request->rapid_rate);
    double actual = 0.0;
    if (ret == 0)
    {
        ret = robot.get_rapidrate(&actual);
    }
    response->success = ret == 0 && std::isfinite(actual) &&
        actual > 0.0 && actual <= 1.0;
    response->error_code = ret;
    response->actual_rapid_rate = actual;
    response->message = response->success ?
        "JAKA 全局速度倍率设置并读回成功" :
        "JAKA 全局速度倍率设置或读回失败: " + sdk_error_text(ret);
    if (response->success)
    {
        RCLCPP_INFO(
            rclcpp::get_logger("set_rapid_rate_callback"),
            "JAKA RAPID RATE: requested=%.3f, actual=%.3f",
            request->rapid_rate, actual);
    }
}

void DriverContext::set_approach_speed_limit_callback(
    const std::shared_ptr<massage_msgs::srv::SetApproachSpeedLimit::Request> request,
    std::shared_ptr<massage_msgs::srv::SetApproachSpeedLimit::Response> response)
{
    if (!std::isfinite(request->linear_speed_limit_mm_s) ||
        request->linear_speed_limit_mm_s <= 0.0 ||
        !std::isfinite(request->angular_speed_limit_rad_s) ||
        request->angular_speed_limit_rad_s <= 0.0)
    {
        response->success = false;
        response->error_code = -2;
        response->message = "接近速度上限必须是有限正数";
        return;
    }
    ScopedLegacyControl ownership(*this);
    if (!ownership.acquired())
    {
        response->success = false;
        response->error_code = -3;
        response->message = std::string("Control is owned by ") +
            jaka_driver::control_owner_name(control_owner.load());
        return;
    }
    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->error_code = -1;
        response->message = "JAKA SDK 尚未登录";
        return;
    }
    int ret = robot.set_approach_speed_limit(
        request->linear_speed_limit_mm_s,
        request->angular_speed_limit_rad_s);
    if (ret == 0)
    {
        ret = robot.get_approach_speed_limit(
            &response->actual_linear_speed_limit_mm_s,
            &response->actual_angular_speed_limit_rad_s);
    }
    response->success = ret == 0 &&
        std::isfinite(response->actual_linear_speed_limit_mm_s) &&
        response->actual_linear_speed_limit_mm_s > 0.0 &&
        std::isfinite(response->actual_angular_speed_limit_rad_s) &&
        response->actual_angular_speed_limit_rad_s > 0.0;
    response->error_code = ret;
    response->message = response->success ?
        "JAKA 接近速度上限设置并读回成功" :
        "JAKA 接近速度上限设置或读回失败: " + sdk_error_text(ret);
    if (response->success)
    {
        RCLCPP_INFO(
            rclcpp::get_logger("set_approach_speed_limit_callback"),
            "JAKA APPROACH SPEED LIMIT: requested=[%.3f mm/s %.6f rad/s], actual=[%.3f mm/s %.6f rad/s]",
            request->linear_speed_limit_mm_s,
            request->angular_speed_limit_rad_s,
            response->actual_linear_speed_limit_mm_s,
            response->actual_angular_speed_limit_rad_s);
    }
}

void register_configuration_services(rclcpp::Node & node, DriverContext & context)
{
    if (!context.node) context.node = node.shared_from_this();
    if (!context.sdk_callback_group)
        context.sdk_callback_group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    if (!context.interrupt_callback_group)
        context.interrupt_callback_group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetTcpFrame>("/jaka_driver/set_toolframe",
        std::bind(&DriverContext::set_toolFrame_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetUserFrame>("/jaka_driver/set_userframe",
        std::bind(&DriverContext::set_userFrame_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetPayload>("/jaka_driver/set_payload",
        std::bind(&DriverContext::set_payload_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetCollision>("/jaka_driver/set_collisionlevel",
        std::bind(&DriverContext::set_collisionLevel_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetIO>("jaka_driver/set_io",
        std::bind(&DriverContext::set_io_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::GetIO>("jaka_driver/get_io",
        std::bind(&DriverContext::get_io_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::GetFK>("jaka_driver/get_fk",
        std::bind(&DriverContext::get_fk_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::GetIK>("jaka_driver/get_ik",
        std::bind(&DriverContext::get_ik_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::GetRapidRate>("/jaka_driver/get_rapid_rate",
        std::bind(&DriverContext::get_rapid_rate_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetRapidRate>("/jaka_driver/set_rapid_rate",
        std::bind(&DriverContext::set_rapid_rate_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetApproachSpeedLimit>("/jaka_driver/set_approach_speed_limit",
        std::bind(&DriverContext::set_approach_speed_limit_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetTorqueSensorSoftLimit>("/jaka_driver/set_ft_soft_limit",
        std::bind(&DriverContext::set_torque_sensor_soft_limit_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetAdmittanceConfig>("/jaka_driver/set_admittance_config",
        std::bind(&DriverContext::set_admittance_config_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetForceControlFrame>("/jaka_driver/set_force_control_frame",
        std::bind(&DriverContext::set_force_control_frame_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::GetAdmittanceState>("/jaka_driver/get_admittance_state",
        std::bind(&DriverContext::get_admittance_state_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::Trigger>("/jaka_driver/get_tool_configuration",
        std::bind(&DriverContext::get_tool_configuration_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetToolId>("/jaka_driver/set_tool_id",
        std::bind(&DriverContext::set_tool_id_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.force_sensor_callback_group = register_force_sensor_services(node,
        {context.robot,context.sdk_logged_in,context.control_owner,context.session_mutex,
         context.ft_healthy_status_codes,context.canonical_read_identity},context.service_handles);
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetToolDriveConfig>("/jaka_driver/set_tool_drive_config",
        std::bind(&DriverContext::set_tool_drive_config_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetToolDriveFrame>("/jaka_driver/set_tool_drive_frame",
        std::bind(&DriverContext::set_tool_drive_frame_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::SetToolDriveTuning>("/jaka_driver/set_tool_drive_tuning",
        std::bind(&DriverContext::set_tool_drive_tuning_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::GetToolDriveState>("/jaka_driver/get_tool_drive_state",
        std::bind(&DriverContext::get_tool_drive_state_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
}
}  // namespace jaka_driver
