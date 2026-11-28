#include "jaka_driver/force_descent_server.hpp"
#include "jaka_driver/driver_context.hpp"
#include "jaka_driver/guarded_position_control_server.hpp"
#include "jaka_driver/stop_control.hpp"
#include "jaka_driver/sdk_diagnostic.hpp"
#include <cmath>
#include <functional>
#include "jaka_driver/compliance_sdk.hpp"
#include "jaka_driver/compliance_server.hpp"
#include <chrono>
#include <map>
#include <utility>

using namespace std;
namespace jaka_driver
{
DriverContext::DriverContext(std::string configured_robot_ip)
    : robot_ip(std::move(configured_robot_ip))
{}

DriverContext::~DriverContext()
{
    shutdown();
}

void DriverContext::shutdown()
{
    // Executor caches cannot retain callbacks after their dependencies go away.
    if (executor && executor_node_added) {
        executor->remove_node(node);
        executor_node_added = false;
    }
    feedback_stopping.store(true);
    if (feedback_thread.joinable()) feedback_thread.join();
    feedback_dispatcher.reset();
    feedback_dispatcher_view = nullptr;

    force_descent_server.reset();
    native_joint_action_server.reset();
    native_joint_move_server.reset();
    native_cartesian_action_server.reset();
    native_cartesian_move_server.reset();
    guarded_position_server.reset();
    native_force_server.reset();
    native_force_control_server.reset();
    trajectory_action_server.reset();
    trajectory_server.reset();
    lifecycle_preparation.reset();
    lifecycle_server.reset();
    compliance_server.reset();
    controller_diagnostic_pub.reset();
    compliance_operations.reset();
    compliance_device.reset();
    world_wrench_pub.reset();
    wrench_pub.reset();
    robot_state_pub.reset();
    joint_state_pub.reset();
    joint_position_pub.reset();
    tool_position_pub.reset();

    stop_jog_timer.reset();
    service_handles.clear();
    executor.reset();
    force_sensor_callback_group.reset();
    interrupt_callback_group.reset();
    sdk_callback_group.reset();
}

std::string DriverContext::sdk_error_text(int code) const
{
    static const map<int, string>mapErr = {
    {2,"ERR_FUCTION_CALL_ERROR"},
    {-1,"ERR_INVALID_HANDLER"},
    {-2,"ERR_INVALID_PARAMETER"},
    {-3,"ERR_COMMUNICATION_ERR"},
    {-4,"ERR_KINE_INVERSE_ERR"},
    {-5,"ERR_EMERGENCY_PRESSED"},
    {-6,"ERR_NOT_POWERED"},
    {-7,"ERR_NOT_ENABLED"},
    {-8,"ERR_DISABLE_SERVOMODE"},
    {-9,"ERR_NOT_OFF_ENABLE"},
    {-10,"ERR_PROGRAM_IS_RUNNING"},
    {-11,"ERR_CANNOT_OPEN_FILE"},
    {-12,"ERR_MOTION_ABNORMAL"}
};
    const auto iterator = mapErr.find(code);
    if (iterator != mapErr.end())
    {
        return iterator->second;
    }
    return "JAKA_SDK_ERROR(" + std::to_string(code) + ")";
}

bool DriverContext::claim_legacy_control()
{
    // Caller holds session_mutex through dispatch and conditional release.
    if (legacy_stop_required || !sdk_logged_in.load()) return false;
    if (control_owner.load() == jaka_driver::ControlOwner::kLegacyMotion)
    {
        return true;
    }
    return jaka_driver::try_acquire_control(
        control_owner, jaka_driver::ControlOwner::kLegacyMotion);
}

void DriverContext::sample_feedback(jaka_driver::FeedbackDispatcher &dispatcher){
    uint64_t sequence=0;
    rclcpp::Clock feedback_clock;

    while (rclcpp::ok() && !feedback_stopping.load())
    {
        if (!sdk_logged_in.load())
        {
            rclcpp::sleep_for(chrono::milliseconds(100));
            continue;
        }
        if (control_owner.load() == jaka_driver::ControlOwner::kTrajectory)
        {
            // FollowJointTrajectory owns the only SDK session while streaming.
            // Background state polling would otherwise delay synchronous servo_j calls.
            rclcpp::sleep_for(chrono::milliseconds(20));
            continue;
        }

        const auto ns=[](const auto &t) {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
        };
        auto envelope=std::make_shared<jaka_driver::FeedbackEnvelope>();
        envelope->cycle_ns=ns(std::chrono::steady_clock::now());
        uint64_t feedback_epoch=0;
        {
            std::lock_guard<std::mutex> lock(session_mutex);
            envelope->locked_ns=ns(std::chrono::steady_clock::now());
            // Ownership can change while this poll waits for the SDK.
            if (!sdk_logged_in.load() ||
                control_owner.load() == jaka_driver::ControlOwner::kTrajectory)
            {
                continue;
            }
            feedback_epoch=compliance_operations->feedback_epoch();
            envelope->snapshot=jaka_driver::collect_safety_feedback(robot);
        }

        envelope->sequence=++sequence;
        jaka_driver::stamp_feedback_identity(envelope->snapshot,envelope->sequence,feedback_epoch);
        // A separate immutable copy reaches only the state worker. Publication
        // and all serialization remain outside the SDK critical section.
        auto safety=std::make_shared<jaka_driver::FeedbackEnvelope>(*envelope);
        safety->safety_only=true;
        safety->collected_ns=ns(std::chrono::steady_clock::now());
        envelope->safety_handoff_ns=safety->collected_ns;
        dispatcher.submit_safety(safety);

        envelope->observation_wait_ns=ns(std::chrono::steady_clock::now());
        {
            std::lock_guard<std::mutex> lock(session_mutex);
            envelope->observation_locked_ns=ns(std::chrono::steady_clock::now());
            // Never join observations across logout/relogin or trajectory
            // ownership. The already handed-off safety sample retains its epoch.
            if (!sdk_logged_in.load()) {
                envelope->observation_skip_reason="logged_out";
            } else if (control_owner.load() == jaka_driver::ControlOwner::kTrajectory) {
                envelope->observation_skip_reason="trajectory_owned";
            } else if (compliance_operations->feedback_epoch()!=feedback_epoch) {
                envelope->observation_skip_reason="session_epoch_changed";
            }
            if (envelope->observation_skip_reason.empty()) {
                jaka_driver::collect_observation_feedback(
                    robot,feedback_clock,envelope->snapshot,ft_data_type,ft_frame_id,
                    native_world_wrench_confirmed,0.2,ft_healthy_status_codes);
            } else {
                // Preserve the earlier raw fault/diagnostic for ingestion, but
                // never claim complete coverage or read across the new owner.
                envelope->snapshot.diagnostic.valid=false;
                envelope->snapshot.world_wrench_reason=
                    "observations_skipped_"+envelope->observation_skip_reason;
            }
            envelope->collected_ns=ns(std::chrono::steady_clock::now());
        }
        dispatcher.submit(envelope);
        const auto next_poll = std::max(
            std::chrono::steady_clock::time_point(std::chrono::nanoseconds(envelope->cycle_ns)) +
                std::chrono::milliseconds(50),
            std::chrono::steady_clock::now() + std::chrono::milliseconds(20));
        std::this_thread::sleep_until(next_poll);
    }    
}

}  // namespace jaka_driver
