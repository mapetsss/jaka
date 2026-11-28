#include "jaka_driver/force_descent_server.hpp"
#include "jaka_driver/driver_context.hpp"
#include "jaka_driver/stop_control.hpp"
#include "jaka_driver/sdk_diagnostic.hpp"
#include "jaka_driver/sdk_compat.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include <cmath>
#include <functional>
#include "jaka_driver/compliance_operation.hpp"
#include "jaka_driver/manual_admittance_session.hpp"
#include "jaka_driver/lifecycle_preparation_server.hpp"
#include "jaka_driver/follow_joint_trajectory_server.hpp"
#include "jaka_driver/native_joint_move_server.hpp"
#include "jaka_driver/native_force_control_server.hpp"
#include "jaka_driver/guarded_position_control_server.hpp"
#include "jaka_driver/native_cartesian_move_server.hpp"
#include <chrono>

using namespace std;
namespace jaka_driver
{
void DriverContext::enable_admittance_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    const auto result = jaka_driver::set_manual_admittance(
        robot, session_mutex, sdk_logged_in, control_owner,
        manual_admittance_commanded, request->data);
    response->success = result.success;
    response->message = result.message;
}

void DriverContext::enable_tool_drive_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load()) {
        response->success = false; response->message = "SDK is not logged in"; return;
    }
    bool acquired = false;
    if (control_owner.load() != jaka_driver::ControlOwner::kToolDrive) {
        acquired = jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kToolDrive);
        if (!acquired) {
            response->success = false;
            response->message = std::string("Control is owned by ") + jaka_driver::control_owner_name(control_owner.load());
            return;
        }
    }
    if (!request->data) {
        const auto stopped = jaka_driver::stop_control_locked(robot, control_owner, manual_admittance_commanded);
        tool_stop_required = !stopped.confirmed;
        response->success = stopped.confirmed; response->message = stopped.detail; return;
    }
    if (tool_stop_required) {
        response->success = false; response->message = "Tool drive outcome unknown; retry stop before enabling"; return;
    }
    int sensor = 0, sensitivity = 0;
    int ret = robot.get_torque_sensor_mode(&sensor);
    if (!ret && !sensor) ret = -2;
    if (!ret) ret = robot.get_fusion_drive_sensitivity_level(&sensitivity);
    if (!ret && !sensitivity) ret = -2;
    if (ret) {
        // No write occurred. Never release a pre-existing tool lease here.
        if (acquired) jaka_driver::release_control(control_owner, jaka_driver::ControlOwner::kToolDrive);
    } else {
        tool_stop_required = true;
        ret = robot.enable_tool_drive(1);
        if (!ret) tool_stop_required = false;
    }
    response->success = ret == 0;
    response->message = ret == 0 ? "Tool drive enabled" :
        "Tool drive failed: " + std::to_string(ret) + "; failed writes retain control; use stop for recovery";
}

bool DriverContext::linear_move_callback(const shared_ptr<massage_msgs::srv::Move::Request> request,
    shared_ptr<massage_msgs::srv::Move::Response> response)
{
    // Retired: blocking SDK motion holds session_mutex and prevents stop.
    // All motion now uses the monitored, cancelable native Actions.
    (void)request;
    response->ret = 0;
    response->message = "Legacy linear_move retired; use /jaka_driver/execute_cartesian_move Action";
    return false;
}

bool DriverContext::joint_move_callback(const shared_ptr<massage_msgs::srv::Move::Request> request,
    shared_ptr<massage_msgs::srv::Move::Response> response)
{
    (void)request;
    response->ret = 0;
    response->message = "Legacy joint_move retired; use /jaka_driver/execute_joint_move Action";
    return false;
}

bool DriverContext::jog_callback(const shared_ptr<massage_msgs::srv::Move::Request> request,
    shared_ptr<massage_msgs::srv::Move::Response> response)
{
    if (request->coord_mode < 0 || request->coord_mode > 2)
    {
        response->ret = 0;
        response->message = "Invalid coordinate mode";
        return false;
    }
    if (request->index < 0 || request->index > 11)
    {
        response->ret = 0;
        response->message = "Invalid jog index";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!claim_legacy_control())
    {
        response->ret = 0;
        response->message = std::string("Control is owned by ") +
            jaka_driver::control_owner_name(control_owner.load());
        return false;
    }
    // 1. Initialization parameters
    double move_velocity = 0;
    CoordType coord_type = COORD_JOINT;
    
    // 2. Select index   mapping the index and velocity
    //request.index 如果是关节空间   就是  0+,0-,1+,1-,2+,2-,3+,3-,4+,4-,5+,5-
    //request.index 如果是笛卡尔空间 就是x+,x-,y+,y-,z+,z-,rx+,rx-,ry+,ry-,rz+,rz-
    float index_temp = static_cast<float>(request->index) / 2 + 0.1;
    int index = static_cast<int>(index_temp);
    
    // 3. Select coordinates
    switch (request->coord_mode)
    {
        case 0:
            //coordinate system of joints
            coord_type = COORD_JOINT; 
            //Joint Movement Velocity (rad/s)
            move_velocity = request->mvacc;       
            break;
        case 1:
            //Base coordinate system (Cartesian space)
            coord_type = COORD_BASE;
            //movement speed (mm/s)
            move_velocity = request->mvacc;  
            break;
        case 2:
            //Tool coordinate system (Cartesian space)
		    coord_type = COORD_TOOL;
            //movement speed (mm/s)
            move_velocity = request->mvacc;
            break; 
        default:
            break;
    }
    // 4. Determine the direction of velocity 
    //Determine whether robot motion (articulated or Cartesian) is in a positive or negative direction
    if(request->index & 1)
    {
        move_velocity = -move_velocity;
    }
    //5. Conducting jogging
    if (jog_index_last != request->index)
    {   
        int ret = robot.motion_abort();
        if (ret == 0)
        {
            int jog_state = robot.jog(index, CONTINUE, coord_type, move_velocity, 0);
            switch(jog_state)
            {
                case 0:
                    response->ret = 1;
                    response->message = "Position is reached";
                    break;
                default:
                    response->ret = jog_state;
                    response->message = "error occurred:" + sdk_error_text(jog_state);
                    legacy_stop_required = true;
                    break;
            }
        }
        else
        {
            response->ret = ret;
            response->message = "error occurred:" + sdk_error_text(ret);
            legacy_stop_required = true;
        }
        if (response->ret == 1)
        {
            jog_index_last = request->index;
        }
    }
    else
    {
        response->ret = 1;
        response->message = "Robot is jogging";
        RCLCPP_INFO(rclcpp::get_logger("jog_callback"), "Robot is jogging");
    }
    jog_count.fetch_add(1);
    return true;
}

bool DriverContext::servo_move_enable_callback(const shared_ptr<massage_msgs::srv::ServoMoveEnable::Request> request,
    shared_ptr<massage_msgs::srv::ServoMoveEnable::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load()) {
        response->ret = 0; response->message = "SDK is not logged in"; return false;
    }
    if (!request->enable) {
        if (control_owner.load() == jaka_driver::ControlOwner::kIdle)
            jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kLegacyMotion);
        if (control_owner.load() != jaka_driver::ControlOwner::kLegacyMotion) {
            response->ret = 0; response->message = "Control belongs to another backend"; return false;
        }
        const auto stopped = jaka_driver::stop_control_locked(robot, control_owner, manual_admittance_commanded);
        legacy_stop_required = !stopped.confirmed;
        response->ret = stopped.confirmed; response->message = stopped.detail;
        return stopped.confirmed;
    }
    if (request->enable && !claim_legacy_control())
    {
        response->ret = 0;
        response->message = std::string("Control is owned by ") +
            jaka_driver::control_owner_name(control_owner.load());
        return false;
    }
    BOOL enable = request->enable;
    int ret = sdk_compat::servo_move_enable(robot,enable);
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "servo_move_enable has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            legacy_stop_required = true;
            return false;
    }
    return true;
}

bool DriverContext::servo_p_callback(const shared_ptr<massage_msgs::srv::ServoMove::Request> request,
    shared_ptr<massage_msgs::srv::ServoMove::Response> response)
{
    if (request->pose.size() < 6)
    {
        response->ret = 0;
        response->message = "Six Cartesian pose values are required";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!claim_legacy_control())
    {
        response->ret = 0;
        response->message = std::string("Control is owned by ") +
            jaka_driver::control_owner_name(control_owner.load());
        return false;
    }
    //speed * 0.008
    CartesianPose cartesian_pose;
    cartesian_pose.tran.x = request->pose[0];
    cartesian_pose.tran.y = request->pose[1];
    cartesian_pose.tran.z = request->pose[2];
    cartesian_pose.rpy.rx = request->pose[3];
    cartesian_pose.rpy.ry = request->pose[4];
    cartesian_pose.rpy.rz = request->pose[5];
    int ret = sdk_compat::servo_p(robot,&cartesian_pose, MoveMode::INCR, 1);
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "Servo_p has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            legacy_stop_required = true;
            return false;
    }
    return true;
}

bool DriverContext::servo_j_callback(const shared_ptr<massage_msgs::srv::ServoMove::Request> request,
    shared_ptr<massage_msgs::srv::ServoMove::Response> response)
{
    if (request->pose.size() < 6)
    {
        response->ret = 0;
        response->message = "Six joint positions are required";
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!claim_legacy_control())
    {
        response->ret = 0;
        response->message = std::string("Control is owned by ") +
            jaka_driver::control_owner_name(control_owner.load());
        return false;
    }
    JointValue joint_pose;
    joint_pose.jVal[0] = request->pose[0];
    joint_pose.jVal[1] = request->pose[1];
    joint_pose.jVal[2] = request->pose[2];
    joint_pose.jVal[3] = request->pose[3];
    joint_pose.jVal[4] = request->pose[4];
    joint_pose.jVal[5] = request->pose[5];
    int ret = sdk_compat::servo_j(robot,&joint_pose, MoveMode::INCR, 1);
    switch(ret)
    {
        case 0:
            response->ret = 1;
            response->message = "Servo_j has been executed";
            break;
        default:
            response->ret = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            legacy_stop_required = true;
            return false;
    }
    return true;
}

void DriverContext::stop_move_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if(auto preparation=lifecycle_preparation.lock())preparation->cancel("stop_move_callback");
    if(compliance_operations)compliance_operations->interrupt("stop_move_callback");
    //Initialize jog related parameters
    jog_count.store(0);
    jog_count_temp.store(0);
    jog_index_last.store(-1);

    if (!sdk_logged_in.load())
    {
        RCLCPP_WARN(rclcpp::get_logger("stop_move_callback"), "SDK is not logged in");
        response->success = false;
        response->message = "SDK is not logged in";
        return;
    }

    int ret = 0;
    const auto owner = control_owner.load();
    if(owner == jaka_driver::ControlOwner::kForceDescent && force_descent_server)
    {
        const bool pending=control_owner.load()==jaka_driver::ControlOwner::kForceDescent;
        ret=force_descent_server->request_stop();
        response->success=ret==0;
        response->message=ret?"Force descent stop unconfirmed; ownership retained":
          (pending && control_owner.load()==jaka_driver::ControlOwner::kForceDescent?
           "Force descent cancellation requested; await action stop_confirmed":
           "Force descent stop confirmed and ownership released");
        return;
    }
    else if (auto server = native_force_control_server.lock();
        owner == jaka_driver::ControlOwner::kNativeForceControl && server)
    {
        ret = server->request_stop();
    }
    else if (owner == jaka_driver::ControlOwner::kGuardedPosition && guarded_position_server)
    {
        ret = guarded_position_server->request_stop();
    }
    else if (auto server = trajectory_server.lock();
        owner == jaka_driver::ControlOwner::kTrajectory && server)
    {
        ret = server->request_stop();
    }
    else if (auto server = native_joint_move_server.lock();
        owner == jaka_driver::ControlOwner::kNativeMotion && server)
    {
        ret = server->request_stop();
    }
    else if (auto server = native_cartesian_move_server.lock();
        owner == jaka_driver::ControlOwner::kNativeCartesianMotion && server)
    {
        ret = server->request_stop();
    }
    else
    {
        std::lock_guard<std::mutex> sdk_lock(session_mutex);
        if (control_owner.load() != owner || !sdk_logged_in.load()) {
            response->success = false; response->message = "Owner/session changed; retry stop for current responsibility"; return;
        }
        if (owner == jaka_driver::ControlOwner::kIdle &&
            !jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kLegacyMotion)) {
            response->success = false; response->message = "Control changed; retry stop"; return;
        }
        const auto stopped = jaka_driver::stop_control_locked(robot, control_owner, manual_admittance_commanded);
        if (owner == jaka_driver::ControlOwner::kLegacyMotion || owner == jaka_driver::ControlOwner::kIdle)
            legacy_stop_required = !stopped.confirmed;
        if (owner == jaka_driver::ControlOwner::kToolDrive) tool_stop_required = !stopped.confirmed;
        response->success = stopped.confirmed; response->message = stopped.detail;
        RCLCPP_INFO(rclcpp::get_logger("stop_move_callback"), "%s", stopped.detail.c_str());
        return;
    }

    switch(ret)
    {
        case 0:
            RCLCPP_INFO(rclcpp::get_logger("stop_move_callback"), "stop_move request submitted");
            response->success = true;
            response->message = "stop_move request submitted; await fresh stop and ownership evidence";
            break;
        default:
            RCLCPP_ERROR(rclcpp::get_logger("stop_move_callback"), "error occurred: %s", sdk_error_text(ret).c_str());
            response->success = false;
            response->message = "error occurred: " + sdk_error_text(ret);
            return;
    }
    return;
}

bool DriverContext::drag_mode_callback(const shared_ptr<std_srvs::srv::SetBool::Request> request,
    shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load()) {
        response->success = false; response->message = "SDK is not logged in"; return false;
    }
    if (!request->data) {
        if (control_owner.load() == jaka_driver::ControlOwner::kIdle)
            jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kLegacyMotion);
        if (control_owner.load() != jaka_driver::ControlOwner::kLegacyMotion) {
            response->success = 0; response->message = "Control belongs to another backend"; return false;
        }
        const auto stopped = jaka_driver::stop_control_locked(robot, control_owner, manual_admittance_commanded);
        legacy_stop_required = !stopped.confirmed;
        response->success = stopped.confirmed; response->message = stopped.detail;
        return stopped.confirmed;
    }
    if (request->data && !claim_legacy_control())
    {
        response->success = false;
        response->message = std::string("Control is owned by ") +
            jaka_driver::control_owner_name(control_owner.load());
        return false;
    }
    int ret = robot.drag_mode_enable(request->data);
    switch(ret)
    {
        case 0:
            response->success = 1;
            response->message = "drag_mode has been executed";
            break;
        default:
            response->success = 0;
            response->message = "error occurred:" + sdk_error_text(ret);
            legacy_stop_required = true;
            return false;
    }


    return true;

}

void DriverContext::stop_jog_callback()
{
    if (!sdk_logged_in.load())
    {
        jog_count.store(0);
        jog_count_temp.store(0);
        jog_index_last.store(-1);
        return;
    }
    if (jog_count >= 1 && jog_count_temp.load() == jog_count.load())
    {
        std::lock_guard<std::mutex> lock(session_mutex);
        if (control_owner.load() != jaka_driver::ControlOwner::kLegacyMotion) return;
        const auto stopped = jaka_driver::stop_control_locked(robot, control_owner, manual_admittance_commanded);
        legacy_stop_required = !stopped.confirmed;
        RCLCPP_INFO(rclcpp::get_logger("stop_jog_callback"), "%s", stopped.detail.c_str());
        jog_count.store(0);
        jog_count_temp.store(0);
        jog_index_last.store(-1);
        RCLCPP_INFO(rclcpp::get_logger("stop_jog_callback"), "jog stop");
        
    }
    jog_count_temp.store(jog_count.load());
}

void DriverContext::login_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if (!jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kPreparation)) {
        response->success = false;
        response->message = "Unresolved control responsibility; SDK session cannot be replaced";
        return;
    }

    struct LoginReservation {
        std::atomic<jaka_driver::ControlOwner> & owner;
        ~LoginReservation() {jaka_driver::release_control(owner,jaka_driver::ControlOwner::kPreparation);}
    } reservation{control_owner};
    std::lock_guard<std::mutex> lock(session_mutex);
    if (sdk_logged_in.load()) {
        const auto began=std::chrono::steady_clock::now();
        RobotStatus status{};
        const int ret=robot.get_robot_status(&status);
        const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
        response->success=!ret && status.is_socket_connect==1 &&
            seconds<=massage_msgs::FeedbackTimingPolicy::control_seconds;
        response->message=std::string(response->success ?
            "Existing SDK session freshly verified; login not repeated" :
            "Existing SDK connection unverified; no automatic login or command replay")+
            "; get_robot_status sdk_return="+std::to_string(ret)+
            "; is_socket_connect="+std::to_string(status.is_socket_connect)+
            "; read_ms="+std::to_string(seconds*1000.0);
        return;
    }

    if (robot_ip.empty())
    {
        response->success = false;
        response->message = "Robot IP was not configured";
        return;
    }

    int ret = sdk_compat::login_in(robot,robot_ip.c_str(), false);

    if (ret == 0)
    {
        sdk_logged_in.store(true);
        if (compliance_operations) compliance_operations->new_session();

        // Both supported ABI families are newer than 2.1.12. Vendor headers
        // limit these deprecated options to SDK <2.1.12; exported symbols do
        // not establish that changing the options has an effect.
        response->success = true;
        response->message = "login_in confirmed; sdk_return=0; legacy status interval/block timeout "
            "not applicable for selected SDK >=2.1.12; SDK blocking defaults unverified";
    }
    else
    {
        response->success = false;
        response->message = "error occurred:" + sdk_error_text(ret);
    }
}

void DriverContext::disable_robot_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if (auto preparation = lifecycle_preparation.lock()) preparation->cancel("disable_robot_callback");
    if (compliance_operations) compliance_operations->interrupt("disable_robot_callback");
    const auto before = control_owner.load();
    if (before == jaka_driver::ControlOwner::kForceDescent) {
        if(force_descent_server)force_descent_server->request_stop();
    } else if (before == jaka_driver::ControlOwner::kNativeForceControl) {
        if (auto server = native_force_control_server.lock()) server->request_stop();
    } else if (before == jaka_driver::ControlOwner::kGuardedPosition) {
        if (guarded_position_server) guarded_position_server->request_stop();
    } else if (before == jaka_driver::ControlOwner::kNativeMotion) {
        if (auto server = native_joint_move_server.lock()) server->request_stop();
    } else if (before == jaka_driver::ControlOwner::kNativeCartesianMotion) {
        if (auto server = native_cartesian_move_server.lock()) server->request_stop();
    } else if (before == jaka_driver::ControlOwner::kTrajectory) {
        if (auto server = trajectory_server.lock()) server->request_stop();
    }
    std::lock_guard<std::mutex> lock(session_mutex);
    if (!sdk_logged_in.load()) {
        response->success = false; response->message = "SDK is not logged in; responsibility retained"; return;
    }
    const auto held = control_owner.load();
    if (held == jaka_driver::ControlOwner::kIdle) {
        if (!jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kLegacyMotion)) {
            response->success = false; response->message = "Control changed; retry disable"; return;
        }
    } else if (held != jaka_driver::ControlOwner::kLegacyMotion &&
        held != jaka_driver::ControlOwner::kToolDrive && held != jaka_driver::ControlOwner::kCompliance) {
        response->success = false;
        response->message = std::string("Backend retains stop/recovery responsibility: ") +
            jaka_driver::control_owner_name(held) + "; complete its recovery then retry disable";
        return;
    }
    const auto stopped = jaka_driver::stop_control_locked(robot, control_owner, manual_admittance_commanded, true);
    legacy_stop_required = !stopped.confirmed && control_owner.load() == jaka_driver::ControlOwner::kLegacyMotion;
    tool_stop_required = !stopped.confirmed && control_owner.load() == jaka_driver::ControlOwner::kToolDrive;
    response->success = stopped.confirmed; response->message = stopped.detail;
    RCLCPP_INFO(rclcpp::get_logger("disable_robot_callback"), "%s", stopped.detail.c_str());
}

void DriverContext::power_off_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if(auto preparation=lifecycle_preparation.lock())preparation->cancel("power_off_callback");
    if (!jaka_driver::try_acquire_control(control_owner,jaka_driver::ControlOwner::kPreparation)) {
        response->success=false;
        response->message=std::string("Stop/reconcile active control before power off; owner=")+
            jaka_driver::control_owner_name(control_owner.load());
        return;
    }
    struct PowerOffReservation {
        std::atomic<jaka_driver::ControlOwner> & owner;
        bool uncertain{false};
        ~PowerOffReservation(){
            if(!uncertain)jaka_driver::release_control(owner,jaka_driver::ControlOwner::kPreparation);
        }
    } reservation{control_owner};
    std::lock_guard<std::mutex> lock(session_mutex);

    if (!sdk_logged_in.load())
    {
        response->success = false;
        response->message = "SDK is not logged in";
        return;
    }

    int ret = robot.power_off();

    if (ret == 0)
    {
        response->success = true;
        response->message = "power_off has been executed";
    }
    else
    {
        response->success = false;
        reservation.uncertain=true;
        response->message = "power_off outcome unknown; control responsibility retained; sdk_return="+
            std::to_string(ret)+"; "+sdk_error_text(ret);
    }
}

void DriverContext::logout_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if(auto preparation=lifecycle_preparation.lock())preparation->cancel("logout_callback");
    if (!jaka_driver::try_acquire_control(control_owner, jaka_driver::ControlOwner::kPreparation)) {
        response->success = false;
        response->message = "Stop/reconcile active control before logout; owner is reserved";
        return;
    }
    struct LogoutReservation {
        std::atomic<jaka_driver::ControlOwner> & owner;
        bool uncertain{false};
        ~LogoutReservation() {
            if(!uncertain)jaka_driver::release_control(owner,jaka_driver::ControlOwner::kPreparation);
        }
    } reservation{control_owner};
    if (!sdk_logged_in.load())
    {
        response->success = true;
        response->message = "SDK is already logged out";
        return;
    }

    sdk_logged_in.store(false);
    if(compliance_operations)compliance_operations->new_session();

    int ret;
    {
        std::lock_guard<std::mutex> lock(session_mutex);
        ret = robot.login_out();
    }

    if (ret == 0)
    {
        response->success = true;
        response->message = "login_out has been executed";
    }
    else
    {
        // A failed close does not establish that the old connection remains
        // usable. Preserve the reservation and stop feedback/new commands until
        // explicit external reconciliation; never reopen/replay automatically.
        reservation.uncertain=true;
        response->success = false;
        response->message = "login_out outcome unknown; recovery responsibility retained; sdk_return="+
            std::to_string(ret)+"; "+sdk_error_text(ret);
    }
}

void register_lifecycle_services(rclcpp::Node & node, DriverContext & context)
{
    if (!context.node) context.node = node.shared_from_this();
    if (!context.sdk_callback_group)
        context.sdk_callback_group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    if (!context.interrupt_callback_group)
        context.interrupt_callback_group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    context.service_handles.push_back(node.create_service<massage_msgs::srv::Move>("/jaka_driver/linear_move",
        std::bind(&DriverContext::linear_move_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::Move>("/jaka_driver/joint_move",
        std::bind(&DriverContext::joint_move_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::Move>("/jaka_driver/jog",
        std::bind(&DriverContext::jog_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::ServoMoveEnable>("/jaka_driver/servo_move_enable",
        std::bind(&DriverContext::servo_move_enable_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::ServoMove>("/jaka_driver/servo_p",
        std::bind(&DriverContext::servo_p_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<massage_msgs::srv::ServoMove>("/jaka_driver/servo_j",
        std::bind(&DriverContext::servo_j_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::Trigger>("/jaka_driver/stop_move",
        [&context](const std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>> service,
                   const std::shared_ptr<rmw_request_id_t> header,
                   const std::shared_ptr<std_srvs::srv::Trigger::Request> request)
        {
          const auto observer = context.native_force_control_server.lock();
          if (observer)
            observer->record_stop_move_response(false);
          auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
          context.stop_move_callback(request, response);
          service->send_response(*header, *response);
          // Publish the receipt only after the user's response has been sent.
          if (observer)
            observer->record_stop_move_response(response->success);
        },
        rmw_qos_profile_services_default, context.interrupt_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::SetBool>("/jaka_driver/drag_move",
        std::bind(&DriverContext::drag_mode_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::Trigger>("/jaka_driver/login",
        std::bind(&DriverContext::login_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::Trigger>("/jaka_driver/disable_robot",
        std::bind(&DriverContext::disable_robot_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.interrupt_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::Trigger>("/jaka_driver/power_off",
        std::bind(&DriverContext::power_off_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::Trigger>("/jaka_driver/logout",
        std::bind(&DriverContext::logout_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.sdk_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::SetBool>("/jaka_driver/enable_admittance",
        std::bind(&DriverContext::enable_admittance_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.interrupt_callback_group));
    context.service_handles.push_back(node.create_service<std_srvs::srv::SetBool>("/jaka_driver/enable_tool_drive",
        std::bind(&DriverContext::enable_tool_drive_callback, &context, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, context.interrupt_callback_group));
    context.stop_jog_timer = node.create_wall_timer(std::chrono::seconds(3),
        std::bind(&DriverContext::stop_jog_callback, &context), context.sdk_callback_group);
}
}  // namespace jaka_driver
