#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/stop_control.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include "jaka_driver/follow_joint_trajectory_server.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "jaka_driver/trajectory_utils.hpp"
#include "jaka_driver/feedback_diagnostics.hpp"

namespace jaka_driver
{

namespace
{

double duration_seconds(const builtin_interfaces::msg::Duration & duration)
{
    return static_cast<double>(duration.sec) +
        static_cast<double>(duration.nanosec) * 1e-9;
}

std::string sdk_error(int code)
{
    switch (code) {
        case -10001: return "EDG反馈含非有限关节值";
        case -10002: return "EDG反馈时间戳无效或倒退";
        case -10003: return "EDG反馈缓存超过24ms未更新";
        case -10004: return "EDG反馈读取超过发送时间预算";
        default: return "JAKA SDK error " + std::to_string(code);
    }
}

struct TrackingSample
{
    std::string phase;
    std::size_t sample_index{0U};
    double elapsed{0.0};
    double controller_segment_start{0.0};
    double call_started_time{0.0};
    double call_finished_time{0.0};
    double call_duration{0.0};
    double queue_starvation{0.0};
    unsigned int step_num{0U};
    std::vector<double> desired;
    std::vector<double> actual;
    bool actual_valid{false};
    bool powered_on{false};
    bool enabled{false};
    int error_code{0};
    bool in_servo_mode{false};
    bool status_valid{false};
    double actual_sample_period{0.0};
    std::vector<double> commanded_velocity;
    std::vector<double> estimated_actual_velocity;
    std::vector<double> sdk_inst_velocity_raw;
    bool estimated_velocity_valid{false};
    bool sdk_velocity_valid{false};
    double sdk_velocity_sample_elapsed{0.0};
    double sdk_status_call_duration{0.0};
    std::string status_error_message;
};

long long artifact_stamp()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string make_artifact_path(
    const std::string & prefix,
    long long stamp)
{
    return "/tmp/" + prefix + '_' + std::to_string(stamp) + ".csv";
}

std::string csv_string(const std::string & value)
{
    if (value.find_first_of(",\"\r\n") == std::string::npos)
    {
        return value;
    }
    std::string escaped;
    escaped.reserve(value.size() + 2U);
    escaped.push_back('"');
    for (const char character : value)
    {
        if (character == '"')
        {
            escaped.push_back('"');
        }
        escaped.push_back(character);
    }
    escaped.push_back('"');
    return escaped;
}

bool write_tracking_csv(
    const std::string & path,
    const std::vector<TrackingSample> & samples,
    const std::string & servo_filter_mode,
    double servo_filter_cutoff_hz,
    double servo_nlf_max_velocity_deg_s,
    double servo_nlf_max_acceleration_deg_s2,
    double servo_nlf_max_jerk_deg_s3,
    int servo_foresight_max_buffer,
    double servo_foresight_kp)
{
    std::ofstream stream(path);
    if (!stream)
    {
        return false;
    }
    stream << "phase,sample_index,elapsed_s,controller_segment_start_s,"
              "call_started_time_s,call_finished_time_s,call_duration_s,"
              "queue_starvation_s,step_num";
    for (std::size_t joint = 0; joint < 6U; ++joint)
    {
        stream << ",desired_joint_" << joint + 1U;
    }
    for (std::size_t joint = 0; joint < 6U; ++joint)
    {
        stream << ",actual_joint_" << joint + 1U;
    }
    for (std::size_t joint = 0; joint < 6U; ++joint)
    {
        stream << ",error_joint_" << joint + 1U;
    }
    stream << ",maximum_absolute_error,actual_valid,powered_on,enabled,"
              "error_code,in_servo_mode,status_valid,actual_sample_period_s";
    for (std::size_t joint = 0; joint < 6U; ++joint)
    {
        stream << ",commanded_velocity_joint_" << joint + 1U;
    }
    for (std::size_t joint = 0; joint < 6U; ++joint)
    {
        stream << ",estimated_actual_velocity_joint_" << joint + 1U;
    }
    for (std::size_t joint = 0; joint < 6U; ++joint)
    {
        stream << ",sdk_inst_velocity_raw_joint_" << joint + 1U;
    }
    stream << ",estimated_velocity_valid,sdk_velocity_valid,filter_type,"
              "filter_cutoff_hz,filter_nlf_max_velocity_deg_s,"
              "filter_nlf_max_acceleration_deg_s2,"
              "filter_nlf_max_jerk_deg_s3,filter_foresight_max_buffer,"
              "filter_foresight_kp,filter_configuration_explicit,"
              "sdk_velocity_sample_elapsed_s,sdk_status_call_duration_s,"
              "status_error_message\n";
    stream << std::setprecision(12);
    for (const auto & sample : samples)
    {
        stream << sample.phase
               << ',' << sample.sample_index
               << ',' << sample.elapsed
               << ',' << sample.controller_segment_start
               << ',' << sample.call_started_time
               << ',' << sample.call_finished_time
               << ',' << sample.call_duration
               << ',' << sample.queue_starvation
               << ',' << sample.step_num;
        for (std::size_t joint = 0; joint < 6U; ++joint)
        {
            if (joint < sample.desired.size())
            {
                stream << ',' << sample.desired[joint];
            }
            else
            {
                stream << ',';
            }
        }
        for (std::size_t joint = 0; joint < 6U; ++joint)
        {
            if (sample.actual_valid && joint < sample.actual.size())
            {
                stream << ',' << sample.actual[joint];
            }
            else
            {
                stream << ',';
            }
        }
        double maximum_error = 0.0;
        for (std::size_t joint = 0; joint < 6U; ++joint)
        {
            if (sample.actual_valid && joint < sample.desired.size() &&
                joint < sample.actual.size())
            {
                const double error = sample.desired[joint] - sample.actual[joint];
                maximum_error = std::max(maximum_error, std::abs(error));
                stream << ',' << error;
            }
            else
            {
                stream << ',';
            }
        }
        if (sample.actual_valid)
        {
            stream << ',' << maximum_error;
        }
        else
        {
            stream << ',';
        }
        stream << ',' << sample.actual_valid
               << ',' << sample.powered_on
               << ',' << sample.enabled
               << ',' << sample.error_code
               << ',' << sample.in_servo_mode
               << ',' << sample.status_valid
               << ',' << sample.actual_sample_period;
        const auto write_values = [&stream](const std::vector<double> & values) {
                for (std::size_t joint = 0U; joint < 6U; ++joint)
                {
                    stream << ',';
                    if (joint < values.size())
                    {
                        stream << values[joint];
                    }
                }
            };
        write_values(sample.commanded_velocity);
        write_values(sample.estimated_actual_velocity);
        write_values(sample.sdk_inst_velocity_raw);
        stream << ',' << sample.estimated_velocity_valid
               << ',' << sample.sdk_velocity_valid
               << ',' << servo_filter_mode
               << ',' << servo_filter_cutoff_hz
               << ',' << servo_nlf_max_velocity_deg_s
               << ',' << servo_nlf_max_acceleration_deg_s2
               << ',' << servo_nlf_max_jerk_deg_s3
               << ',' << servo_foresight_max_buffer
               << ',' << servo_foresight_kp
               << ",1"
               << ',' << sample.sdk_velocity_sample_elapsed
               << ',' << sample.sdk_status_call_duration
               << ',' << csv_string(sample.status_error_message) << '\n';
    }
    return stream.good();
}

}  // namespace

FollowJointTrajectoryServer::FollowJointTrajectoryServer(
    const rclcpp::Node::SharedPtr & node,
    JAKAZuRobot & robot,
    std::atomic<bool> & sdk_logged_in,
    std::atomic<ControlOwner> & control_owner,
    std::mutex & session_mutex,
    std::string action_name,
    std::shared_ptr<EdgTransport> edg_transport)
    : node_(node),
      robot_(robot),
      sdk_logged_in_(sdk_logged_in),
      control_owner_(control_owner),
      session_mutex_(session_mutex)
{
    goal_tolerance_ = node_->declare_parameter<double>(
        "trajectory_goal_tolerance", goal_tolerance_);
    start_tolerance_ = node_->declare_parameter<double>(
        "trajectory_start_tolerance", start_tolerance_);
    goal_timeout_ = node_->declare_parameter<double>(
        "trajectory_goal_timeout", goal_timeout_);
    const auto maximum_servo_step_num = node_->declare_parameter<int64_t>(
        "trajectory_maximum_servo_step_num",
        static_cast<int64_t>(maximum_servo_step_num_));
    const auto maximum_servo_samples = node_->declare_parameter<int64_t>(
        "maximum_servo_samples", static_cast<int64_t>(maximum_servo_samples_));
    maximum_trajectory_duration_ = node_->declare_parameter<double>(
        "maximum_trajectory_duration", maximum_trajectory_duration_);
    stream_feedback_ = node_->declare_parameter<bool>("trajectory_stream_feedback", false);
    host_timed_servo_ = node_->declare_parameter<bool>("trajectory_host_timed_servo", false);
    RCLCPP_INFO(node_->get_logger(), "Servo执行时间基准: %s",
        host_timed_servo_ ? "host steady clock, step_num=1" : "queued source segments");
    capture_dual_feedback_ = node_->declare_parameter<bool>("trajectory_capture_dual_feedback", false);
    use_edg_ = node_->declare_parameter<bool>("trajectory_use_edg", false);
    edg_client_ip_ = node_->declare_parameter<std::string>("trajectory_edg_client_ip", "");
    edg_transport_ = edg_transport ? edg_transport : make_edg_transport(robot_);
    if (use_edg_ && (!host_timed_servo_ || !stream_feedback_ ||
        edg_client_ip_.empty() || !edg_transport_))
        throw std::invalid_argument("EDG requires a compatible SDK, host timing, stream feedback and client IP");
    RCLCPP_INFO(node_->get_logger(), "Servo通信通道: %s", use_edg_ ? "EDG" : "TCP SDK");
    feedback_probe_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "/jaka_driver/probe_joint_feedback",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
            if (!try_acquire_control(control_owner_, ControlOwner::kFeedbackDiagnostic))
            {
                response->message = "只读采样拒绝：驱动控制权不是 idle";
                return;
            }
            struct Release {
                std::atomic<ControlOwner> & owner;
                ~Release() { release_control(owner, ControlOwner::kFeedbackDiagnostic); }
            } release{control_owner_};
            FeedbackPair pair;
            {
                std::lock_guard<std::mutex> lock(session_mutex_);
                if (!sdk_logged_in_.load())
                {
                    response->message = "只读采样拒绝：SDK 未登录";
                    return;
                }
                BOOL in_position = FALSE, in_servo = TRUE;
                const int position_ret = robot_.is_in_pos(&in_position);
                const int servo_ret = jaka_driver::sdk_compat::is_in_servomove(robot_, &in_servo);
                if (position_ret != 0 || servo_ret != 0 || !in_position || in_servo)
                {
                    response->message = "只读采样拒绝：要求到位且未处于 Servo；is_in_pos=" +
                        std::to_string(position_ret) + ", is_in_servomove=" + std::to_string(servo_ret);
                    return;
                }
                pair = read_feedback_pair_locked(robot_, [] { return FeedbackClock::now(); });
            }
            std::vector<FeedbackDiagnosticRow> rows;
            append_feedback_pair(rows, pair, "idle_probe", 0U);
            const auto path = make_artifact_path("jaka_feedback_probe", artifact_stamp());
            const bool written = write_feedback_diagnostics(path, rows);
            response->success = pair.valid() && written;
            response->message = "ordinary_ret=" + std::to_string(pair.ordinary.code) +
                ", servo_ret=" + std::to_string(pair.servo.code) +
                ", pair_valid=" + std::to_string(pair.valid()) +
                ", csv_written=" + std::to_string(written) + ", csv=" + path;
        });
    if (capture_dual_feedback_ && !stream_feedback_)
        throw std::invalid_argument("trajectory_capture_dual_feedback requires trajectory_stream_feedback");
    RCLCPP_INFO(node_->get_logger(), "双来源反馈诊断: %s", capture_dual_feedback_ ? "enabled" : "disabled");
    feedback_period_ = node_->declare_parameter<double>(
        "trajectory_feedback_period", feedback_period_);
    status_period_ = node_->declare_parameter<double>(
        "trajectory_status_period", status_period_);
    capture_sdk_joint_velocity_ = node_->declare_parameter<bool>(
        "trajectory_capture_sdk_joint_velocity",
        capture_sdk_joint_velocity_);
    sdk_joint_velocity_period_ = node_->declare_parameter<double>(
        "trajectory_sdk_joint_velocity_period",
        sdk_joint_velocity_period_);
    servo_filter_mode_ = node_->declare_parameter<std::string>(
        "trajectory_servo_filter_mode", servo_filter_mode_);
    servo_filter_cutoff_hz_ = node_->declare_parameter<double>(
        "trajectory_servo_filter_cutoff_hz", servo_filter_cutoff_hz_);
    servo_nlf_max_velocity_deg_s_ = node_->declare_parameter<double>(
        "trajectory_servo_nlf_max_velocity_deg_s",
        servo_nlf_max_velocity_deg_s_);
    servo_nlf_max_acceleration_deg_s2_ = node_->declare_parameter<double>(
        "trajectory_servo_nlf_max_acceleration_deg_s2",
        servo_nlf_max_acceleration_deg_s2_);
    servo_nlf_max_jerk_deg_s3_ = node_->declare_parameter<double>(
        "trajectory_servo_nlf_max_jerk_deg_s3",
        servo_nlf_max_jerk_deg_s3_);
    const auto servo_foresight_max_buffer = node_->declare_parameter<int64_t>(
        "trajectory_servo_foresight_max_buffer",
        static_cast<int64_t>(servo_foresight_max_buffer_));
    servo_foresight_kp_ = node_->declare_parameter<double>(
        "trajectory_servo_foresight_kp", servo_foresight_kp_);
    error_code_file_path_ = node_->declare_parameter<std::string>(
        "trajectory_error_code_file_path", error_code_file_path_);
    maximum_queue_starvation_ = node_->declare_parameter<double>(
        "trajectory_maximum_queue_starvation", maximum_queue_starvation_);
    edg_feedback_timeout_ = node_->declare_parameter<double>(
        "trajectory_edg_feedback_timeout", edg_feedback_timeout_);
    const auto maximum_consecutive_starvations =
        node_->declare_parameter<int64_t>(
        "trajectory_maximum_consecutive_starvations",
        static_cast<int64_t>(maximum_consecutive_starvations_));

    if (!std::isfinite(goal_tolerance_) || goal_tolerance_ <= 0.0 ||
        !std::isfinite(start_tolerance_) || start_tolerance_ <= 0.0 ||
        !std::isfinite(goal_timeout_) || goal_timeout_ <= 0.0 ||
        !std::isfinite(maximum_trajectory_duration_) ||
        maximum_trajectory_duration_ <= 0.0 ||
        maximum_servo_step_num <= 0 ||
        maximum_servo_step_num > static_cast<int64_t>(kMaximumServoStepNum) ||
        maximum_servo_samples <= 0 || maximum_consecutive_starvations < 0 ||
        !std::isfinite(feedback_period_) || feedback_period_ <= 0.0 ||
        !std::isfinite(status_period_) || status_period_ <= 0.0 ||
        !std::isfinite(sdk_joint_velocity_period_) ||
        sdk_joint_velocity_period_ <= 0.0 ||
        !std::isfinite(servo_filter_cutoff_hz_) ||
        servo_filter_cutoff_hz_ < 0.0 ||
        !std::isfinite(servo_nlf_max_velocity_deg_s_) ||
        !std::isfinite(servo_nlf_max_acceleration_deg_s2_) ||
        !std::isfinite(servo_nlf_max_jerk_deg_s3_) ||
        servo_foresight_max_buffer < 3 || servo_foresight_max_buffer > 100 ||
        !std::isfinite(servo_foresight_kp_) || servo_foresight_kp_ <= 0.0 ||
        !std::isfinite(maximum_queue_starvation_) ||
        maximum_queue_starvation_ < 0.0 ||
        !std::isfinite(edg_feedback_timeout_) ||
        edg_feedback_timeout_ < 3.0 * kJakaServoInterpolationCycle)
    {
        throw std::invalid_argument("轨迹 Action 的容差和周期参数必须大于零");
    }
    if (servo_filter_mode_ != "none" &&
        servo_filter_mode_ != "joint_lpf" &&
        servo_filter_mode_ != "joint_nlf" &&
        servo_filter_mode_ != "foresight")
    {
        throw std::invalid_argument(
                  "trajectory_servo_filter_mode 仅允许 none、joint_lpf、"
                  "joint_nlf 或 foresight");
    }
    if (servo_filter_mode_ == "joint_nlf" &&
        (servo_nlf_max_velocity_deg_s_ <= 0.0 ||
        servo_nlf_max_acceleration_deg_s2_ <= 0.0 ||
        servo_nlf_max_jerk_deg_s3_ <= 0.0))
    {
        throw std::invalid_argument(
                  "joint_nlf 模式必须显式提供正数速度、加速度和 jerk 上限");
    }
    if (servo_filter_mode_ == "joint_lpf" && servo_filter_cutoff_hz_ <= 0.0)
    {
        throw std::invalid_argument(
                  "joint_lpf 模式必须提供正数 cutoff frequency");
    }
    maximum_servo_step_num_ =
        static_cast<unsigned int>(maximum_servo_step_num);
    maximum_servo_samples_ = static_cast<std::size_t>(maximum_servo_samples);
    maximum_consecutive_starvations_ =
        static_cast<std::size_t>(maximum_consecutive_starvations);
    servo_foresight_max_buffer_ =
        static_cast<int>(servo_foresight_max_buffer);

    server_ = rclcpp_action::create_server<Action>(
        node_,
        action_name,
        std::bind(
            &FollowJointTrajectoryServer::handle_goal,
            this,
            std::placeholders::_1,
            std::placeholders::_2),
        std::bind(
            &FollowJointTrajectoryServer::handle_cancel,
            this,
            std::placeholders::_1),
        std::bind(
            &FollowJointTrajectoryServer::handle_accepted,
            this,
            std::placeholders::_1));

    RCLCPP_INFO(
        node_->get_logger(),
        "JAKA trajectory Action ready: %s, goal_tolerance=%.6f rad, "
        "start_tolerance=%.6f rad, "
        "endpoint_margin=%.3f s, maximum_step_num=%u, servo_filter=%s, "
        "feedback_period=%.3f s, status_period=%.3f s, "
        "maximum_queue_starvation=%.3f s, edg_feedback_timeout=%.3f s, "
        "allowed_consecutive_starvations=%zu, "
        "sdk_joint_velocity=%s, sdk_velocity_period=%.3f s",
        action_name.c_str(), goal_tolerance_, start_tolerance_, goal_timeout_,
        maximum_servo_step_num_, servo_filter_mode_.c_str(),
        feedback_period_, status_period_,
        maximum_queue_starvation_, edg_feedback_timeout_,
        maximum_consecutive_starvations_,
        capture_sdk_joint_velocity_ ? "enabled" : "disabled",
        sdk_joint_velocity_period_);
}

FollowJointTrajectoryServer::~FollowJointTrajectoryServer()
{
    shutting_down_.store(true);
    cancel_requested_.store(true);
    const int stop_ret = (goal_active_.load() ||
        control_owner_.load() == ControlOwner::kTrajectory) ? abort_motion_and_exit_servo() : 0;
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
        worker_.join();
    }
    if (control_owner_.load() == ControlOwner::kTrajectory &&
        stop_ret == 0 && confirm_stopped() == 0) {
        std::lock_guard<std::mutex> sdk_lock(session_mutex_);
        if (!cleanup_code_ && cleanup_context_.resolved())
            release_control(control_owner_, ControlOwner::kTrajectory);
    }
}

int FollowJointTrajectoryServer::request_stop()
{
    cancel_requested_.store(true);
    const int ret = abort_motion_and_exit_servo();
    return ret;
}

rclcpp_action::GoalResponse FollowJointTrajectoryServer::handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const Action::Goal> goal)
{
    bool expected = false;
    if (!goal_active_.compare_exchange_strong(expected, true))
    {
        RCLCPP_WARN(node_->get_logger(), "已有轨迹 Goal 正在执行，拒绝新 Goal");
        return rclcpp_action::GoalResponse::REJECT;
    }

    std::string error;
    if (!validate_goal(*goal, error) || !robot_ready(error))
    {
        RCLCPP_ERROR(node_->get_logger(), "拒绝轨迹 Goal: %s", error.c_str());
        goal_active_.store(false);
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (!try_acquire_control(control_owner_, ControlOwner::kTrajectory))
    {
        error = std::string("控制权正由 ") +
            control_owner_name(control_owner_.load()) + " 持有";
        RCLCPP_ERROR(node_->get_logger(), "拒绝轨迹 Goal: %s", error.c_str());
        goal_active_.store(false);
        return rclcpp_action::GoalResponse::REJECT;
    }

    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        cleanup_code_ = 0;
    }
    cancel_requested_.store(false);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FollowJointTrajectoryServer::handle_cancel(
    const std::shared_ptr<GoalHandle>)
{
    if (!goal_active_.load())
    {
        return rclcpp_action::CancelResponse::REJECT;
    }

    // 此处仅接受取消请求。回调返回后 ROS Action 才会把 Goal 转换为
    // CANCELING，执行线程检测到 is_canceling() 后再停止 SDK 并设置 CANCELED。
    // 若在回调返回前抢先调用 canceled()，rclcpp_action 会因状态转换非法而终止进程。
    RCLCPP_INFO(node_->get_logger(), "接受轨迹 Action 取消请求");
    return rclcpp_action::CancelResponse::ACCEPT;
}

void FollowJointTrajectoryServer::handle_accepted(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
        worker_.join();
    }
    worker_ = std::thread(
        &FollowJointTrajectoryServer::execute, this, goal_handle);
}

bool FollowJointTrajectoryServer::validate_goal(
    const Action::Goal & goal,
    std::string & error) const
{
    return validate_trajectory(
        goal.trajectory,
        expected_joint_names_,
        maximum_trajectory_duration_,
        error);
}

bool FollowJointTrajectoryServer::robot_ready(std::string & error)
{
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (!sdk_logged_in_.load())
    {
        error = "JAKA SDK 尚未登录";
        return false;
    }

    RobotStatus_simple status{};
    const int ret = robot_.get_robot_status_simple(&status);
    if (ret != 0)
    {
        error = "读取机器人状态失败: " + sdk_error(ret);
        return false;
    }
    if (!status.powered_on || !status.enabled)
    {
        error = "机器人尚未上电并使能";
        return false;
    }
    if (status.errcode != 0)
    {
        error = "机器人存在控制器故障: " + std::to_string(status.errcode);
        return false;
    }
    return true;
}

void FollowJointTrajectoryServer::log_sdk_state_locked(
    const std::string & context)
{
    RobotStatus_simple status{};
    BOOL in_servo = FALSE;
    const int status_ret = robot_.get_robot_status_simple(&status);
    const int servo_ret = jaka_driver::sdk_compat::is_in_servomove(robot_, &in_servo);
    if (status_ret != 0 || servo_ret != 0)
    {
        RCLCPP_WARN(
            node_->get_logger(),
            "%s: SDK 状态读取失败, robot_status=%d, servo_status=%d",
            context.c_str(), status_ret, servo_ret);
        return;
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "%s: powered=%s, enabled=%s, errcode=%d, in_servo_mode=%s",
        context.c_str(), status.powered_on ? "true" : "false",
        status.enabled ? "true" : "false", status.errcode,
        in_servo ? "true" : "false");
}

int FollowJointTrajectoryServer::confirm_stopped()
{
    const auto deadline = FeedbackClock::now() + std::chrono::seconds(2);
    unsigned stopped_samples = 0;
    do {
        {
            std::lock_guard<std::mutex> lock(session_mutex_);
            if (!sdk_logged_in_.load() || cleanup_context_.edg_pending() || cleanup_code_) return -10001;
            const auto started = FeedbackClock::now();
            BOOL servo = -1;
            const auto stopped = read_stopped_locked(robot_);
            const int mode_ret = jaka_driver::sdk_compat::is_in_servomove(robot_, &servo);
            const bool fresh = std::chrono::duration<double>(FeedbackClock::now() - started).count() <=
                massage_msgs::FeedbackTimingPolicy::control_seconds;
            if (stopped.confirmed && mode_ret == 0 && servo == FALSE && fresh) {
                if (++stopped_samples >= 3) {
                    cleanup_context_.confirm_servo_exit();
                    return 0;
                }
            } else stopped_samples = 0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while (FeedbackClock::now() < deadline);
    return -10001;
}

int FollowJointTrajectoryServer::abort_motion_and_exit_servo()
{
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (!sdk_logged_in_.load()) {cleanup_code_ = -10001; return cleanup_code_;}
        const int abort_ret = robot_.motion_abort();
        const int servo_ret = jaka_driver::sdk_compat::servo_move_enable(robot_, FALSE);
        int edg_ret = 0;
        if (cleanup_context_.edg_pending()) {
            edg_ret = edg_transport_->end();
            if (!edg_ret) cleanup_context_.confirm_edg_exit();
        }
        cleanup_code_ = abort_ret != 0 ? abort_ret : (servo_ret != 0 ? servo_ret : edg_ret);
        if (cleanup_code_) return cleanup_code_;
    }
    const int confirmed = confirm_stopped();
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (confirmed) cleanup_code_ = confirmed;
    if (!cleanup_code_ && !goal_active_.load())
        release_control(control_owner_, ControlOwner::kTrajectory);
    return cleanup_code_;
}

int FollowJointTrajectoryServer::exit_servo_mode()
{
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (!sdk_logged_in_.load()) {cleanup_code_ = -10001; return cleanup_code_;}
        const int ret = jaka_driver::sdk_compat::servo_move_enable(robot_, FALSE);
        int edg_ret = 0;
        if (cleanup_context_.edg_pending()) {
            edg_ret = edg_transport_->end();
            if (!edg_ret) cleanup_context_.confirm_edg_exit();
        }
        cleanup_code_ = ret != 0 ? ret : edg_ret;
        if (cleanup_code_) return cleanup_code_;
    }
    const int confirmed = confirm_stopped();
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (confirmed) cleanup_code_ = confirmed;
    return cleanup_code_;
}

int FollowJointTrajectoryServer::read_edg_locked(EdgFeedback & feedback)
{
    const int ret = edg_transport_->read(feedback);
    if (ret) return ret;
    for (int j = 0; j < 6; ++j)
        if (!std::isfinite(feedback.position.jVal[j]) || !std::isfinite(feedback.velocity.jVal[j]))
            return -10001;
    const auto now = FeedbackClock::now();
    if (feedback.timestamp_ns == 0 || feedback.timestamp_ns < edg_timestamp_ns_)
        return -10002;
    if (feedback.timestamp_ns > edg_timestamp_ns_) {
        edg_timestamp_ns_ = feedback.timestamp_ns;
        edg_updated_at_ = now;
    }
    // A successful cache read is not necessarily a fresh controller sample.
    if (std::chrono::duration<double>(now - edg_updated_at_).count() > edg_feedback_timeout_)
        return -10003;
    return 0;
}

int FollowJointTrajectoryServer::configure_servo_filter_locked(
    std::string & description)
{
    if (servo_filter_mode_ == "none")
    {
        description = "none";
        return jaka_driver::sdk_compat::servo_move_use_none_filter(robot_);
    }
    if (servo_filter_mode_ == "joint_lpf")
    {
        description = "joint_lpf(cutoff=" +
            std::to_string(servo_filter_cutoff_hz_) + " Hz)";
        return jaka_driver::sdk_compat::servo_move_use_joint_LPF(robot_, servo_filter_cutoff_hz_);
    }
    if (servo_filter_mode_ == "joint_nlf")
    {
        description = "joint_nlf(max_v=" +
            std::to_string(servo_nlf_max_velocity_deg_s_) +
            " deg/s,max_a=" +
            std::to_string(servo_nlf_max_acceleration_deg_s2_) +
            " deg/s^2,max_j=" +
            std::to_string(servo_nlf_max_jerk_deg_s3_) + " deg/s^3)";
        return jaka_driver::sdk_compat::servo_move_use_joint_NLF(robot_, 
            servo_nlf_max_velocity_deg_s_,
            servo_nlf_max_acceleration_deg_s2_,
            servo_nlf_max_jerk_deg_s3_);
    }

    description = "foresight(max_buf=" +
        std::to_string(servo_foresight_max_buffer_) + ",kp=" +
        std::to_string(servo_foresight_kp_) + ')';
    return jaka_driver::sdk_compat::servo_speed_foresight(robot_, 
        servo_foresight_max_buffer_, servo_foresight_kp_);
}

std::string FollowJointTrajectoryServer::last_sdk_error_locked()
{
    if (error_code_file_path_.empty())
    {
        return {};
    }
    std::vector<char> mutable_path(
        error_code_file_path_.begin(), error_code_file_path_.end());
    mutable_path.push_back('\0');
    const int path_ret = robot_.set_errorcode_file_path(mutable_path.data());
    if (path_ret != 0)
    {
        return "get_last_error path setup failed: " + sdk_error(path_ret);
    }

    ErrorCode error{};
    const int ret = robot_.get_last_error(&error);
    if (ret != 0)
    {
        return "get_last_error failed: " + sdk_error(ret);
    }
    error.message[sizeof(error.message) - 1U] = '\0';
    std::ostringstream stream;
    stream << "controller_last_error=0x" << std::hex << std::uppercase
           << error.code << std::dec << " (" << error.code << ')';
    if (error.message[0] != '\0')
    {
        stream << ", message=" << error.message;
    }
    return stream.str();
}

std::vector<double> FollowJointTrajectoryServer::reordered_positions(
    const std::vector<std::string> & names,
    const std::vector<double> & positions) const
{
    return reorder_joint_values(names, positions, expected_joint_names_);
}

void FollowJointTrajectoryServer::publish_feedback(
    const std::shared_ptr<GoalHandle> & goal_handle,
    const trajectory_msgs::msg::JointTrajectoryPoint & desired,
    const JointValue & actual,
    const std::chrono::steady_clock::duration & elapsed) const
{
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->header.stamp = node_->now();
    feedback->joint_names = expected_joint_names_;
    feedback->desired = desired;
    feedback->desired.positions = reordered_positions(
        goal_handle->get_goal()->trajectory.joint_names,
        desired.positions);
    feedback->actual.positions.resize(expected_joint_names_.size());
    feedback->error.positions.resize(expected_joint_names_.size());
    for (std::size_t index = 0; index < expected_joint_names_.size(); ++index)
    {
        feedback->actual.positions[index] = actual.jVal[index];
        feedback->error.positions[index] =
            feedback->desired.positions[index] - actual.jVal[index];
    }
    feedback->actual.time_from_start =
        static_cast<builtin_interfaces::msg::Duration>(rclcpp::Duration(
            std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed)));
    goal_handle->publish_feedback(feedback);
}

void FollowJointTrajectoryServer::execute(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    auto result = std::make_shared<Action::Result>();
    std::vector<TrackingSample> telemetry;
    std::vector<ServoCallTiming> servo_call_timings;
    const auto run_stamp = artifact_stamp();
    const std::string telemetry_path = make_artifact_path(
        "jaka_trajectory", run_stamp);
    const std::string source_goal_path = make_artifact_path(
        "jaka_source_goal", run_stamp);
    const std::string servo_schedule_path = make_artifact_path(
        "jaka_servo_schedule", run_stamp);
    const auto dual_feedback_path = make_artifact_path("jaka_dual_feedback", run_stamp);
    std::vector<FeedbackDiagnosticRow> feedback_rows;
    // Includes absolute monotonic command stamps for joining to the schedule CSV.
    const auto read_positions = [&](JointValue & value, const std::string & phase,
                                   std::size_t index, FeedbackClock::time_point & measured_at) {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (cleanup_context_.edg_pending()) {
            EdgFeedback frame;
            const auto started = FeedbackClock::now();
            const int ret = read_edg_locked(frame);
            measured_at = edg_updated_at_;
            value = frame.position;
            if (capture_dual_feedback_)
                feedback_rows.push_back({"edg_feedback", phase, index,
                    {value, started, FeedbackClock::now(), ret}, -1, frame.timestamp_ns});
            return ret;
        }
        if (!capture_dual_feedback_)
        {
            const int ret = robot_.get_joint_position(&value);
            measured_at = FeedbackClock::now();
            return ret;
        }
        const auto pair = read_feedback_pair_locked(robot_, [] { return FeedbackClock::now(); });
        append_feedback_pair(feedback_rows, pair, phase, index);
        value = pair.ordinary.joints;
        measured_at = pair.ordinary.finished;
        if (!pair.valid())
        {
            RCLCPP_ERROR(node_->get_logger(),
                "双来源反馈失败：ordinary_ret=%d, servo_ret=%d, ordinary_valid=%d, servo_valid=%d；不回退",
                pair.ordinary.code, pair.servo.code, pair.ordinary.valid(), pair.servo.valid());
            return pair.ordinary.code != 0 ? pair.ordinary.code :
                (pair.servo.code != 0 ? pair.servo.code : -1);
        }
        return 0;
    };
    bool telemetry_written = false;
    // Historical delivery latch: explicit stop may clear live debt while this
    // execution still owes its original abort/cancel command sequence.
    bool servo_requested_in_execution = false;
    std::size_t terminal_sample_index = 0U;
    double terminal_elapsed = 0.0;
    double terminal_controller_segment_start = 0.0;
    unsigned int terminal_step_num = 0U;
    std::vector<double> terminal_desired;
    std::size_t actual_velocity_samples = 0U;
    double minimum_actual_sample_period =
        std::numeric_limits<double>::infinity();
    double maximum_actual_sample_period = 0.0;
    std::size_t sdk_velocity_samples = 0U;
    std::size_t status_samples = 0U;
    double minimum_sdk_status_call_duration =
        std::numeric_limits<double>::infinity();
    double maximum_sdk_status_call_duration = 0.0;
    std::size_t estimated_joint1_positive_samples = 0U;
    std::size_t estimated_joint1_negative_samples = 0U;
    std::size_t sdk_joint1_positive_samples = 0U;
    std::size_t sdk_joint1_negative_samples = 0U;
    const auto flush_telemetry = [&]() {
        if (telemetry_written)
        {
            return;
        }
        telemetry_written = true;
        if (capture_dual_feedback_)
        {
            const bool written = write_feedback_diagnostics(dual_feedback_path, feedback_rows);
            RCLCPP_INFO(node_->get_logger(), "双来源诊断 CSV written=%d: %s", written, dual_feedback_path.c_str());
        }
        if (write_tracking_csv(
                telemetry_path, telemetry, servo_filter_mode_,
                servo_filter_cutoff_hz_, servo_nlf_max_velocity_deg_s_,
                servo_nlf_max_acceleration_deg_s2_,
                servo_nlf_max_jerk_deg_s3_, servo_foresight_max_buffer_,
                servo_foresight_kp_))
        {
            RCLCPP_INFO(
                node_->get_logger(), "轨迹跟踪遥测 CSV: %s",
                telemetry_path.c_str());
        }
        else
        {
            RCLCPP_WARN(
                node_->get_logger(), "无法写入轨迹跟踪遥测 CSV: %s",
                telemetry_path.c_str());
        }
    };
    const auto append_terminal_snapshot = [&](const std::string & phase) {
        JointValue actual{};
        RobotStatus_simple status{};
        BOOL in_servo = FALSE;
        int actual_ret;
        int status_ret;
        int mode_ret;
        FeedbackClock::time_point terminal_measured_at;
        actual_ret = read_positions(actual, phase, terminal_sample_index, terminal_measured_at);
        {
            std::lock_guard<std::mutex> lock(session_mutex_);
            status_ret = robot_.get_robot_status_simple(&status);
            mode_ret = jaka_driver::sdk_compat::is_in_servomove(robot_, &in_servo);
        }

        std::vector<double> actual_positions;
        if (actual_ret == 0)
        {
            actual_positions.resize(expected_joint_names_.size());
            for (std::size_t joint = 0; joint < actual_positions.size(); ++joint)
            {
                actual_positions[joint] = actual.jVal[joint];
            }
        }
        const bool status_valid = status_ret == 0 && mode_ret == 0;
        if (status_ret == 0)
        {
            status.errmsg[sizeof(status.errmsg) - 1U] = '\0';
        }
        TrackingSample sample;
        sample.phase = phase;
        sample.sample_index = terminal_sample_index;
        sample.elapsed = terminal_elapsed;
        sample.controller_segment_start = terminal_controller_segment_start;
        sample.step_num = terminal_step_num;
        sample.desired = terminal_desired;
        sample.actual = actual_positions;
        sample.actual_valid = actual_ret == 0;
        sample.powered_on =
            status_valid && static_cast<bool>(status.powered_on);
        sample.enabled = status_valid && static_cast<bool>(status.enabled);
        sample.error_code = status_valid ? status.errcode : 0;
        sample.in_servo_mode =
            status_valid && static_cast<bool>(in_servo);
        sample.status_valid = status_valid;
        sample.status_error_message = status_ret == 0 ? status.errmsg : "";
        telemetry.push_back(std::move(sample));
        if (actual_ret != 0 || !status_valid)
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "终态遥测读取不完整: phase=%s, joint=%d, status=%d, servo=%d",
                phase.c_str(), actual_ret, status_ret, mode_ret);
        }
    };
    bool cleanup_confirmed = true;
    const auto finish = [this, &cleanup_confirmed]() {
        const bool observed_stopped = cleanup_confirmed && confirm_stopped() == 0;
        std::lock_guard<std::mutex> lock(session_mutex_);
        const bool stopped = observed_stopped && !cleanup_code_ && cleanup_context_.resolved();
        if (stopped)
            release_control(control_owner_, ControlOwner::kTrajectory);
        else
            RCLCPP_ERROR(node_->get_logger(), "Trajectory stop UNKNOWN; owner retained; retry stop after worker exit");
        goal_active_.store(false);
        return stopped;
    };
    const auto log_velocity_summary = [&]() {
        RCLCPP_INFO(
            node_->get_logger(),
            "关节速度遥测汇总: position_samples=%zu, "
            "sample_period[min=%.6f max=%.6f] s, "
            "status_samples=%zu, sdk_velocity=%s, sdk_samples=%zu, "
            "sdk_period=%.3f s, "
            "sdk_call_ms[min=%.3f max=%.3f], "
            "joint_1_sign[estimated_positive=%zu estimated_negative=%zu "
            "sdk_raw_positive=%zu sdk_raw_negative=%zu]",
            actual_velocity_samples,
            actual_velocity_samples > 0U ? minimum_actual_sample_period : 0.0,
            maximum_actual_sample_period,
            status_samples,
            capture_sdk_joint_velocity_ ? "requested" : "disabled",
            sdk_velocity_samples, sdk_joint_velocity_period_,
            sdk_velocity_samples > 0U ?
            minimum_sdk_status_call_duration * 1000.0 : 0.0,
            maximum_sdk_status_call_duration * 1000.0,
            estimated_joint1_positive_samples,
            estimated_joint1_negative_samples,
            sdk_joint1_positive_samples,
            sdk_joint1_negative_samples);
    };
    const auto abort_goal = [&](int code, const std::string & message) {
        std::string diagnostic_message = message;
        if (servo_requested_in_execution || cleanup_context_.edg_pending())
        {
            {
                std::lock_guard<std::mutex> lock(session_mutex_);
                const auto last_error = last_sdk_error_locked();
                if (!last_error.empty())
                {
                    diagnostic_message += "; " + last_error;
                    RCLCPP_ERROR(
                        node_->get_logger(), "JAKA 控制柜末次报警: %s",
                        last_error.c_str());
                }
            }
            cleanup_confirmed = abort_motion_and_exit_servo() == 0;
        }
        if (!cleanup_confirmed) diagnostic_message += "; stop unconfirmed; ownership retained";
        append_terminal_snapshot("aborted");
        log_velocity_summary();
        flush_telemetry();
        result->error_code = code;
        result->error_string = diagnostic_message;
        if (!finish()) result->error_string += "; stop UNKNOWN; owner retained";
        goal_handle->abort(result);
    };
    const auto cancel_goal = [&](const std::string & message) {
        if (servo_requested_in_execution || cleanup_context_.edg_pending())
        {
            cleanup_confirmed = abort_motion_and_exit_servo() == 0;
        }
        append_terminal_snapshot("canceled");
        log_velocity_summary();
        flush_telemetry();
        result->error_code = Action::Result::SUCCESSFUL;
        result->error_string = message;
        if (finish()) goal_handle->canceled(result);
        else {
            result->error_code = Action::Result::PATH_TOLERANCE_VIOLATED;
            result->error_string += "; stop UNKNOWN; owner retained";
            goal_handle->abort(result);
        }
    };

    JointValue initial{};
    int initial_ret;
    FeedbackClock::time_point initial_measured_at;
    initial_ret = read_positions(initial, "initial", 0U, initial_measured_at);
    if (initial_ret != 0)
    {
        abort_goal(
            Action::Result::PATH_TOLERANCE_VIOLATED,
            "读取 servo 轨迹初始关节位置失败: " + sdk_error(initial_ret));
        return;
    }

    const auto & trajectory = goal_handle->get_goal()->trajectory;
    std::vector<double> initial_positions(expected_joint_names_.size());
    for (std::size_t joint = 0; joint < initial_positions.size(); ++joint)
    {
        initial_positions[joint] = initial.jVal[joint];
    }
    const auto schedule = build_queued_servo_schedule(
        trajectory, expected_joint_names_, initial_positions,
        kJakaServoInterpolationCycle, maximum_servo_step_num_,
        maximum_servo_samples_);
    if (!schedule.valid)
    {
        abort_goal(
            Action::Result::INVALID_GOAL,
            "构建 JAKA servo 调度失败: " + schedule.error);
        return;
    }
    std::string artifact_error;
    if (!write_joint_trajectory_csv(
            source_goal_path, trajectory, artifact_error) ||
        !write_queued_servo_schedule_csv(
            servo_schedule_path, schedule, expected_joint_names_, artifact_error))
    {
        abort_goal(
            Action::Result::INVALID_GOAL,
            "轨迹诊断落盘失败，未进入 servo mode: " + artifact_error);
        return;
    }
    const auto schedule_diagnostics = analyze_queued_servo_schedule(
        schedule, initial_positions);
    if (!schedule_diagnostics.valid)
    {
        abort_goal(
            Action::Result::INVALID_GOAL,
            "轨迹调度诊断失败，未进入 servo mode: " +
            schedule_diagnostics.error);
        return;
    }
    if (schedule_diagnostics.maximum_start_position_error > start_tolerance_)
    {
        abort_goal(
            Action::Result::INVALID_GOAL,
            "轨迹起点与实时关节位置不连续: joint=" +
            expected_joint_names_[
                schedule_diagnostics.maximum_start_error_joint] +
            ", error=" + std::to_string(
                schedule_diagnostics.maximum_start_position_error) +
            " rad, tolerance=" + std::to_string(start_tolerance_) +
            " rad；未进入 servo mode");
        return;
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "servo 转接预检: duration_error=%.9f s, start_error=%.9f rad "
        "at %s, joint_1_velocity[max=%.9f rad/s positive=%zu negative=%zu "
        "sign_changes=%zu], joint_1_acceleration[max_with_boundaries=%.9f "
        "internal=%.9f boundary=%.9f rad/s^2], "
        "joint_1_boundary_velocity_step[start=%.9f stop=%.9f rad/s], "
        "source_goal=%s, schedule=%s",
        schedule_diagnostics.duration_error,
        schedule_diagnostics.maximum_start_position_error,
        expected_joint_names_[
            schedule_diagnostics.maximum_start_error_joint].c_str(),
        schedule_diagnostics.maximum_absolute_velocity[0],
        schedule_diagnostics.positive_velocity_segments[0],
        schedule_diagnostics.negative_velocity_segments[0],
        schedule_diagnostics.velocity_sign_changes[0],
        schedule_diagnostics.maximum_absolute_acceleration[0],
        schedule_diagnostics.maximum_absolute_internal_acceleration[0],
        schedule_diagnostics.maximum_absolute_boundary_acceleration[0],
        schedule_diagnostics.start_velocity_step[0],
        schedule_diagnostics.stop_velocity_step[0],
        source_goal_path.c_str(), servo_schedule_path.c_str());

    if (use_edg_)
    {
        int init_ret;
        {
            std::lock_guard<std::mutex> lock(session_mutex_);
            edg_timestamp_ns_ = 0;
            edg_updated_at_ = FeedbackClock::now();
            cleanup_context_.mark_edg_requested(); // Cleanup even if init's reply is lost.
            init_ret = edg_transport_->begin(edg_client_ip_);
        }
        if (init_ret) {
            abort_goal(Action::Result::PATH_TOLERANCE_VIOLATED,
                "EDG初始化失败: " + sdk_error(init_ret));
            return;
        }
        const auto warm_deadline = FeedbackClock::now() + std::chrono::milliseconds(500);
        int warm_ret = -10003;
        std::uint64_t first_stamp = 0;
        bool fresh = false;
        while (FeedbackClock::now() < warm_deadline && !cancel_requested_ &&
               !shutting_down_ && !goal_handle->is_canceling()) {
            EdgFeedback frame;
            {
                std::lock_guard<std::mutex> lock(session_mutex_);
                warm_ret = read_edg_locked(frame);
            }
            if (!warm_ret) {
                if (first_stamp && frame.timestamp_ns > first_stamp) { fresh = true; break; }
                first_stamp = frame.timestamp_ns;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (goal_handle->is_canceling()) { cancel_goal("EDG预热期间已取消"); return; }
        if (!fresh || cancel_requested_ || shutting_down_) {
            abort_goal(Action::Result::PATH_TOLERANCE_VIOLATED, "EDG预热失败或取消，未开启Servo");
            return;
        }
    }

    int filter_ret;
    int enable_ret;
    std::string filter_description;
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        log_sdk_state_locked("进入 servo mode 前");
        filter_ret = configure_servo_filter_locked(filter_description);
        if (filter_ret != 0)
        {
            enable_ret = filter_ret;
        }
        else
        {
            servo_requested_in_execution = true; // The enable may apply even if its reply fails.
            cleanup_context_.mark_servo_requested();
            enable_ret = jaka_driver::sdk_compat::servo_move_enable(robot_, TRUE);
        }
        log_sdk_state_locked("进入 servo mode 后");
    }
    if (filter_ret != 0)
    {
        abort_goal(
            Action::Result::PATH_TOLERANCE_VIOLATED,
            "配置 servo 滤波器失败: " + sdk_error(filter_ret));
        return;
    }
    if (enable_ret != 0)
    {
        abort_goal(
            Action::Result::PATH_TOLERANCE_VIOLATED,
            "进入 servo mode 失败: " + sdk_error(enable_ret));
        return;
    }
    servo_requested_in_execution = true;

    RCLCPP_INFO(
        node_->get_logger(),
        "开始 JAKA servo_j 执行: source_points=%zu, segments=%zu, "
        "planned_duration=%.6f s, scheduled_duration=%.6f s, "
        "maximum_step_num=%u, filter=%s",
        trajectory.points.size(), schedule.setpoints.size(),
        schedule.planned_duration, schedule.scheduled_duration,
        maximum_servo_step_num_, filter_description.c_str());
    RCLCPP_INFO(
        node_->get_logger(),
        "servo filter 已在进入 servo mode 前显式配置: %s",
        filter_description.c_str());

    auto dispatch_started_at = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point controller_started_at;
    bool controller_started = false;
    FeedbackClock::time_point previous_sdk_started;
    std::size_t consecutive_starvations = 0U;
    auto next_stream_feedback = dispatch_started_at;

    for (std::size_t sample_index = 0;
        host_timed_servo_ || sample_index < schedule.setpoints.size(); ++sample_index)
    {
        auto setpoint = schedule.setpoints[std::min(sample_index, schedule.setpoints.size()-1U)];
        // Pace from the last actual send. An old absolute deadline must not
        // cause a burst of sub-cycle calls after a delayed SDK operation.
        const auto dispatch_deadline = host_timed_servo_ ?
            (sample_index == 0U ? dispatch_started_at : previous_sdk_started +
                std::chrono::duration_cast<FeedbackClock::duration>(
                    std::chrono::duration<double>(kJakaServoInterpolationCycle))) :
            dispatch_started_at;
        while (host_timed_servo_ && FeedbackClock::now() < dispatch_deadline &&
               !goal_handle->is_canceling() && !cancel_requested_.load() &&
               !shutting_down_.load() && rclcpp::ok())
        {
            std::this_thread::sleep_until(std::min(dispatch_deadline,
                FeedbackClock::now() + std::chrono::milliseconds(1)));
        }
        if (goal_handle->is_canceling())
        {
            cancel_goal("servo 队列填充期间已取消并停止机器人");
            return;
        }
        if (shutting_down_.load() || cancel_requested_.load() || !rclcpp::ok())
        {
            abort_goal(
                Action::Result::PATH_TOLERANCE_VIOLATED,
                "servo 队列填充期间被外部停止");
            return;
        }

        const auto lock_requested_at = FeedbackClock::now();
        auto call_started_at = lock_requested_at;
        int servo_ret = 0;
        bool command_sent = false;
        int queue_depth = -1;
        double send_gap = 0.0;
        bool missed_host_deadline = false;
        bool sampling_failed = false;
        JointValue target{};
        FeedbackClock::time_point sdk_started, sdk_finished, send_started, send_finished;
        FeedbackRead edg_reading{};
        EdgFeedback edg_frame{};
        bool edg_read_attempted = false;
        {
            // Check and sample after acquiring the SDK lock so contention is
            // included. Never send a stale/catch-up target before this check.
            std::lock_guard<std::mutex> lock(session_mutex_);
            sdk_started = FeedbackClock::now();
            if (host_timed_servo_)
            {
                // Waiting for the first SDK lock is not trajectory progress.
                if (sample_index == 0U)
                    dispatch_started_at = call_started_at = sdk_started;
                send_gap = sample_index == 0U ? 0.0 :
                    std::chrono::duration<double>(sdk_started - previous_sdk_started).count();
                missed_host_deadline = sample_index != 0U &&
                    send_gap > kJakaServoInterpolationCycle + maximum_queue_starvation_;
                const double elapsed = std::chrono::duration<double>(
                    sdk_started - dispatch_started_at).count();
                const auto positions = sample_queued_servo_schedule(schedule, initial_positions,
                    std::min(schedule.scheduled_duration, elapsed + kJakaServoInterpolationCycle));
                sampling_failed = !positions;
                if (positions) setpoint.positions = *positions;
                setpoint.step_num = 1U;
                setpoint.controller_start_time = elapsed;
                setpoint.implicit_velocities.clear();
            }
            if (!missed_host_deadline && !sampling_failed)
            {
                for (std::size_t joint = 0; joint < setpoint.positions.size(); ++joint)
                    target.jVal[joint] = setpoint.positions[joint];
                if (use_edg_) {
                    edg_read_attempted = true;
                    edg_reading.started = FeedbackClock::now();
                    servo_ret = read_edg_locked(edg_frame);
                    edg_reading.finished = FeedbackClock::now();
                    edg_reading.joints = edg_frame.position;
                    edg_reading.code = servo_ret;
                    // Include even an unexpectedly blocking cache read in the deadline check.
                    if (!servo_ret && std::chrono::duration<double>(FeedbackClock::now() - sdk_started).count()
                        > maximum_queue_starvation_) servo_ret = -10004;
                    if (!servo_ret) {
                        command_sent = true;
                        send_started = FeedbackClock::now();
                        servo_ret = edg_transport_->send(target);
                        send_finished = FeedbackClock::now();
                    }
                } else {
                    command_sent = true;
                    servo_ret = jaka_driver::sdk_compat::servo_j(robot_, &target, MoveMode::ABS, setpoint.step_num);
                }
            }
            sdk_finished = FeedbackClock::now();
        }
        // Store diagnostics after releasing the session lock. Keep the legacy
        // aggregate row below; edg_send_call measures only the transport call.
        if (capture_dual_feedback_)
        {
            feedback_rows.push_back({"session_lock_wait", "queue", sample_index + 1U,
                {target, lock_requested_at, sdk_started, 0}});
            if (edg_read_attempted)
            {
                feedback_rows.push_back({"edg_feedback", "cycle", sample_index + 1U,
                    edg_reading, -1, edg_frame.timestamp_ns});
                auto velocity_reading = edg_reading;
                velocity_reading.joints = edg_frame.velocity;
                feedback_rows.push_back({"edg_velocity", "cycle", sample_index + 1U,
                    velocity_reading, -1, edg_frame.timestamp_ns});
            }
            if (use_edg_ && command_sent)
                feedback_rows.push_back({"edg_send_call", "queue", sample_index + 1U,
                    {target, send_started, send_finished, servo_ret}});
        }
        if (missed_host_deadline)
        {
            std::ostringstream message;
            message << "主机 Servo 发送间断，禁止发送追赶目标: interval=" << send_gap
                    << " s, maximum=" << kJakaServoInterpolationCycle + maximum_queue_starvation_
                    << " s";
            abort_goal(Action::Result::PATH_TOLERANCE_VIOLATED, message.str());
            return;
        }
        if (sampling_failed)
        {
            abort_goal(Action::Result::INVALID_GOAL, "主机时间参考采样失败");
            return;
        }
        previous_sdk_started = sdk_started;
        const auto call_finished_at = std::chrono::steady_clock::now();
        if (capture_dual_feedback_)
        {
            feedback_rows.push_back({command_sent ? (use_edg_ ? "edg_servo_j" : "servo_j") :
                "edg_send_rejected", "queue", sample_index + 1U,
                {target, sdk_started, sdk_finished, servo_ret}, queue_depth});
            // Host mode starts its reference after acquiring the first SDK lock.
            if (sample_index == 0U)
                feedback_rows.push_back({"host_reference_origin", "queue", 1U,
                    {target, call_started_at, call_started_at, 0}});
        }
        if (servo_ret != 0)
        {
            abort_goal(
                Action::Result::PATH_TOLERANCE_VIOLATED,
                std::string(use_edg_ ? "EDG流执行停止: " : "servo_j 队列填充失败: ") + sdk_error(servo_ret));
            return;
        }
        if (!controller_started)
        {
            controller_started_at = call_started_at;
            controller_started = true;
        }
        const double call_started_time =
            std::chrono::duration<double>(
            call_started_at - dispatch_started_at).count();
        const double call_finished_time =
            std::chrono::duration<double>(
            call_finished_at - dispatch_started_at).count();
        const double controller_elapsed = std::max(
            0.0,
            std::chrono::duration<double>(
            call_finished_at - controller_started_at).count());
        // In host mode this measures loss of the 8ms timing contract, not
        // controller queue depth (which this SDK cannot report). Include the
        // current call, even the first/last, and the preceding feedback gap.
        const double queue_starvation = host_timed_servo_ ? std::max(0.0,
            std::max(send_gap, std::chrono::duration<double>(sdk_finished - sdk_started).count()) -
                kJakaServoInterpolationCycle) :
            (sample_index == 0U ? 0.0 : std::max(0.0,
                controller_elapsed - setpoint.controller_start_time));
        terminal_sample_index = sample_index + 1U;
        terminal_elapsed = controller_elapsed;
        terminal_controller_segment_start = setpoint.controller_start_time;
        terminal_step_num = setpoint.step_num;
        terminal_desired = setpoint.positions;
        servo_call_timings.push_back({
            call_finished_time - call_started_time, queue_starvation});
        TrackingSample queue_sample;
        queue_sample.phase = "queue";
        queue_sample.sample_index = sample_index + 1U;
        queue_sample.elapsed = controller_elapsed;
        queue_sample.controller_segment_start =
            setpoint.controller_start_time;
        queue_sample.call_started_time = call_started_time;
        queue_sample.call_finished_time = call_finished_time;
        queue_sample.call_duration = call_finished_time - call_started_time;
        queue_sample.queue_starvation = queue_starvation;
        queue_sample.step_num = setpoint.step_num;
        queue_sample.desired = setpoint.positions;
        queue_sample.commanded_velocity = setpoint.implicit_velocities;
        telemetry.push_back(std::move(queue_sample));
        // Host-time targets cannot tolerate even one over-budget gap: waiting
        // for consecutive failures would permit a compressed catch-up step.
        if ((host_timed_servo_ && queue_starvation > maximum_queue_starvation_) ||
            update_servo_starvation_state(
                queue_starvation, maximum_queue_starvation_,
                maximum_consecutive_starvations_, consecutive_starvations))
        {
            std::ostringstream message;
            message << (host_timed_servo_ ? "主机 Servo 调用超时，停止发送: segment=" :
                "servo 控制柜队列连续饥饿: segment=")
                    << sample_index + 1U << '/' << schedule.setpoints.size()
                    << ", starvation=" << queue_starvation
                    << " s, maximum=" << maximum_queue_starvation_
                    << " s, consecutive=" << consecutive_starvations
                    << ", allowed=" << maximum_consecutive_starvations_;
            abort_goal(
                Action::Result::PATH_TOLERANCE_VIOLATED,
                message.str());
            return;
        }
        if (queue_starvation > maximum_queue_starvation_)
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "servo 队列单次饥饿: segment=%zu/%zu, starvation=%.6f s, "
                "consecutive=%zu/%zu",
                sample_index + 1U, schedule.setpoints.size(), queue_starvation,
                consecutive_starvations, maximum_consecutive_starvations_);
        }
        // Optional monitoring for finite knead tests. Keep the single SDK session
        // serialized; starvation checks still include this sampling overhead.
        if (stream_feedback_ && call_finished_at >= next_stream_feedback)
        {
            JointValue actual{};
            int feedback_ret;
            FeedbackClock::time_point measured_at;
            feedback_ret = read_positions(actual, "stream", sample_index + 1U, measured_at);
            if (feedback_ret != 0)
            {
                abort_goal(Action::Result::PATH_TOLERANCE_VIOLATED,
                           "流执行读取关节反馈失败: " + sdk_error(feedback_ret));
                return;
            }
            // The first cached EDG frame may precede the first command.
            // It represents the initial pose; never sample the curve at negative time.
            const auto feedback_elapsed = std::max(FeedbackClock::duration::zero(),
                measured_at - controller_started_at);
            const double elapsed = std::chrono::duration<double>(feedback_elapsed).count();
            const auto reference = sample_queued_servo_schedule(schedule, initial_positions, elapsed);
            if (!reference)
            {
                abort_goal(Action::Result::INVALID_GOAL, "流执行参考采样失败");
                return;
            }
            trajectory_msgs::msg::JointTrajectoryPoint desired;
            desired.positions = reorder_joint_values(expected_joint_names_, *reference, trajectory.joint_names);
            desired.time_from_start = rclcpp::Duration::from_seconds(elapsed);
            publish_feedback(goal_handle, desired, actual, feedback_elapsed);
            next_stream_feedback = measured_at + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(feedback_period_));
        }
        if (host_timed_servo_ && std::chrono::duration<double>(
                call_started_at-dispatch_started_at).count() +
                kJakaServoInterpolationCycle >= schedule.scheduled_duration)
            break;

    }

    const auto send_completed_at = std::chrono::steady_clock::now();
    const auto timing_summary = summarize_servo_timing(
        servo_call_timings, maximum_queue_starvation_);
    const double dispatch_elapsed = std::chrono::duration<double>(
        send_completed_at - dispatch_started_at).count();
    const double send_completed_time = std::chrono::duration<double>(
        send_completed_at - controller_started_at).count();
    RCLCPP_INFO(
        node_->get_logger(),
        "servo 发送完成: sent=%zu, starved_segments=%zu, "
        "max_starvation=%.6f s, call_ms[p50=%.3f p95=%.3f p99=%.3f "
        "max=%.3f], dispatch_elapsed=%.6f s, controller_elapsed=%.6f s, "
        "queued_duration=%.6f s",
        timing_summary.samples, timing_summary.starved_samples,
        timing_summary.maximum_queue_starvation,
        timing_summary.call_duration_p50 * 1000.0,
        timing_summary.call_duration_p95 * 1000.0,
        timing_summary.call_duration_p99 * 1000.0,
        timing_summary.maximum_call_duration * 1000.0,
        dispatch_elapsed, send_completed_time, schedule.scheduled_duration);

    const double requested_timeout = duration_seconds(
        goal_handle->get_goal()->goal_time_tolerance);
    const auto allowed_timeout = effective_endpoint_margin(
        goal_timeout_, requested_timeout);
    if (!allowed_timeout)
    {
        abort_goal(
            Action::Result::INVALID_GOAL,
            "终点收敛余量参数无效");
        return;
    }
    const auto expected_finish = controller_started_at +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(schedule.scheduled_duration));
    const auto deadline_offset = endpoint_deadline_offset(
        schedule.scheduled_duration, send_completed_time, *allowed_timeout);
    if (!deadline_offset)
    {
        abort_goal(
            Action::Result::INVALID_GOAL,
            "终点检查超时参数无效");
        return;
    }
    const auto deadline = controller_started_at +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(*deadline_offset));
    RCLCPP_INFO(
        node_->get_logger(),
        "终点监控窗口: queue_remaining=%.6f s, configured_margin=%.6f s, "
        "requested_margin=%.6f s, effective_margin=%.6f s, "
        "deadline_from_controller_start=%.6f s",
        std::max(0.0, schedule.scheduled_duration - send_completed_time),
        goal_timeout_, requested_timeout, *allowed_timeout, *deadline_offset);
    const auto final_positions = reordered_positions(
        trajectory.joint_names, trajectory.points.back().positions);
    EndpointProgress last_progress;
    auto next_terminal_log = std::chrono::steady_clock::now();
    auto next_terminal_telemetry = std::chrono::steady_clock::now();
    auto next_status_sample = std::chrono::steady_clock::now();
    auto next_sdk_velocity_sample = controller_started_at +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(sdk_joint_velocity_period_));
    std::vector<double> previous_actual_positions;
    std::chrono::steady_clock::time_point previous_actual_time{};
    bool previous_actual_sample_valid = false;
    RobotStatus_simple latest_status{};
    BOOL latest_in_servo = FALSE;
    bool latest_status_valid = false;

    while (true)
    {
        if (goal_handle->is_canceling())
        {
            cancel_goal("终点检查期间轨迹被取消");
            return;
        }
        if (shutting_down_.load() || cancel_requested_.load() ||
            !rclcpp::ok())
        {
            abort_goal(
                Action::Result::PATH_TOLERANCE_VIOLATED,
                "轨迹执行期间被外部停止");
            return;
        }

        JointValue actual{};
        int ret;
        FeedbackClock::time_point measured_at;
        ret = read_positions(actual, "endpoint", schedule.setpoints.size(), measured_at);
        if (ret != 0)
        {
            abort_goal(
                Action::Result::GOAL_TOLERANCE_VIOLATED,
                "终点检查读取反馈失败: " + sdk_error(ret));
            return;
        }

        std::vector<double> actual_positions(expected_joint_names_.size());
        for (std::size_t joint = 0; joint < actual_positions.size(); ++joint)
        {
            actual_positions[joint] = actual.jVal[joint];
        }
        const auto now = measured_at;
        const double controller_elapsed = std::max(
            0.0,
            std::chrono::duration<double>(
            now - controller_started_at).count());
        const double actual_sample_period = previous_actual_sample_valid ?
            std::chrono::duration<double>(
            now - previous_actual_time).count() : 0.0;
        const auto estimated_velocity = previous_actual_sample_valid ?
            estimate_joint_velocity(
            previous_actual_positions, actual_positions, actual_sample_period) :
            std::nullopt;
        std::vector<double> estimated_actual_velocity;
        const bool estimated_velocity_valid = estimated_velocity.has_value();
        if (estimated_velocity_valid)
        {
            estimated_actual_velocity = *estimated_velocity;
            minimum_actual_sample_period = std::min(
                minimum_actual_sample_period, actual_sample_period);
            maximum_actual_sample_period = std::max(
                maximum_actual_sample_period, actual_sample_period);
            ++actual_velocity_samples;
        }
        previous_actual_positions = actual_positions;
        previous_actual_time = now;
        previous_actual_sample_valid = true;
        const auto desired_positions = sample_queued_servo_schedule(
            schedule, initial_positions, controller_elapsed);
        const auto commanded_velocity = sample_queued_servo_velocity(
            schedule, controller_elapsed);
        if (!desired_positions || !commanded_velocity)
        {
            abort_goal(
                Action::Result::GOAL_TOLERANCE_VIOLATED,
                "无法按控制柜时间轴计算期望关节位置");
            return;
        }
        constexpr double kVelocitySignDeadband = 1e-6;
        const bool joint1_command_active =
            !commanded_velocity->empty() &&
            std::abs(commanded_velocity->front()) > kVelocitySignDeadband;
        if (joint1_command_active && estimated_velocity_valid &&
            !estimated_actual_velocity.empty())
        {
            if (estimated_actual_velocity.front() > kVelocitySignDeadband)
            {
                ++estimated_joint1_positive_samples;
            }
            else if (estimated_actual_velocity.front() < -kVelocitySignDeadband)
            {
                ++estimated_joint1_negative_samples;
            }
        }
        const auto progress = calculate_endpoint_progress(
            initial_positions, final_positions, actual_positions);
        if (!progress.valid)
        {
            abort_goal(
                Action::Result::GOAL_TOLERANCE_VIOLATED,
                "终点进度计算输入无效");
            return;
        }
        last_progress = progress;
        terminal_sample_index = schedule.setpoints.size();
        terminal_elapsed = controller_elapsed;
        terminal_controller_segment_start = schedule.scheduled_duration;
        terminal_step_num = schedule.setpoints.back().step_num;
        terminal_desired = *desired_positions;

        trajectory_msgs::msg::JointTrajectoryPoint desired;
        desired.positions = reorder_joint_values(
            expected_joint_names_, *desired_positions, trajectory.joint_names);
        desired.time_from_start = static_cast<builtin_interfaces::msg::Duration>(
            rclcpp::Duration::from_seconds(std::min(
            controller_elapsed, schedule.scheduled_duration)));
        publish_feedback(
            goal_handle, desired, actual, now - controller_started_at);
        std::vector<double> sdk_inst_velocity_raw;
        bool sdk_velocity_valid = false;
        double sdk_velocity_sample_elapsed = 0.0;
        double sdk_status_call_duration = 0.0;
        bool status_sampled = false;
        if (now >= next_status_sample)
        {
            RobotStatus full_status{};
            if (capture_sdk_joint_velocity_ &&
                now >= next_sdk_velocity_sample)
            {
                const auto sdk_call_started_at = std::chrono::steady_clock::now();
                int sdk_status_ret;
                {
                    std::lock_guard<std::mutex> lock(session_mutex_);
                    sdk_status_ret = robot_.get_robot_status(&full_status);
                }
                const auto sdk_call_finished_at = std::chrono::steady_clock::now();
                sdk_status_call_duration = std::chrono::duration<double>(
                    sdk_call_finished_at - sdk_call_started_at).count();
                sdk_velocity_sample_elapsed = std::chrono::duration<double>(
                    sdk_call_finished_at - controller_started_at).count();
                next_sdk_velocity_sample = sdk_call_finished_at +
                    std::chrono::duration_cast<
                    std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(
                    sdk_joint_velocity_period_));
                if (sdk_status_ret == 0)
                {
                    sdk_inst_velocity_raw.resize(expected_joint_names_.size());
                    sdk_velocity_valid = true;
                    for (std::size_t joint = 0U;
                        joint < expected_joint_names_.size(); ++joint)
                    {
                        sdk_inst_velocity_raw[joint] = full_status.
                            robot_monitor_data.jointMonitorData[joint].instVel;
                        sdk_velocity_valid = sdk_velocity_valid &&
                            std::isfinite(sdk_inst_velocity_raw[joint]);
                    }
                    if (sdk_velocity_valid)
                    {
                        ++sdk_velocity_samples;
                        minimum_sdk_status_call_duration = std::min(
                            minimum_sdk_status_call_duration,
                            sdk_status_call_duration);
                        maximum_sdk_status_call_duration = std::max(
                            maximum_sdk_status_call_duration,
                            sdk_status_call_duration);
                        if (joint1_command_active &&
                            sdk_inst_velocity_raw.front() >
                            kVelocitySignDeadband)
                        {
                            ++sdk_joint1_positive_samples;
                        }
                        else if (joint1_command_active &&
                            sdk_inst_velocity_raw.front() <
                            -kVelocitySignDeadband)
                        {
                            ++sdk_joint1_negative_samples;
                        }
                    }
                }
                else
                {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "SDK instVel 辅助采样失败: %s；继续使用位置差分速度",
                        sdk_error(sdk_status_ret).c_str());
                }
            }
            int status_ret = 0;
            int mode_ret;
            {
                std::lock_guard<std::mutex> lock(session_mutex_);
                status_ret = robot_.get_robot_status_simple(&latest_status);
                mode_ret = jaka_driver::sdk_compat::is_in_servomove(robot_, &latest_in_servo);
            }
            if (status_ret != 0 || mode_ret != 0)
            {
                abort_goal(
                    Action::Result::GOAL_TOLERANCE_VIOLATED,
                    "终点检查状态读取失败: status=" +
                    std::to_string(status_ret) + ", servo_mode=" +
                    std::to_string(mode_ret));
                return;
            }
            latest_status.errmsg[sizeof(latest_status.errmsg) - 1U] = '\0';
            latest_status_valid = true;
            status_sampled = true;
            ++status_samples;
            const auto status_finished_at = std::chrono::steady_clock::now();
            next_status_sample = status_finished_at +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(status_period_));
        }

        const bool controller_fault = latest_status_valid &&
            (!static_cast<bool>(latest_status.powered_on) ||
            !static_cast<bool>(latest_status.enabled) ||
            latest_status.errcode != 0 ||
            !static_cast<bool>(latest_in_servo));
        if (now >= next_terminal_telemetry || controller_fault)
        {
            telemetry.push_back({
                controller_fault ? "controller_fault" :
                (now < expected_finish ? "tracking" : "endpoint"),
                schedule.setpoints.size(), controller_elapsed,
                schedule.scheduled_duration, 0.0, 0.0, 0.0, 0.0,
                schedule.setpoints.back().step_num,
                *desired_positions, actual_positions, true,
                latest_status_valid &&
                static_cast<bool>(latest_status.powered_on),
                latest_status_valid &&
                static_cast<bool>(latest_status.enabled),
                latest_status_valid ? latest_status.errcode : 0,
                latest_status_valid && static_cast<bool>(latest_in_servo),
                latest_status_valid,
                actual_sample_period, *commanded_velocity,
                estimated_actual_velocity, sdk_inst_velocity_raw,
                estimated_velocity_valid, sdk_velocity_valid,
                sdk_velocity_sample_elapsed, sdk_status_call_duration,
                latest_status_valid ? latest_status.errmsg : ""});
            next_terminal_telemetry = now +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(feedback_period_));
        }
        if (controller_fault)
        {
            std::ostringstream message;
            message << "轨迹执行期间检测到机器人状态异常: powered="
                    << (latest_status.powered_on ? "true" : "false")
                    << ", enabled="
                    << (latest_status.enabled ? "true" : "false")
                    << ", errcode=" << latest_status.errcode
                    << ", in_servo_mode="
                    << (latest_in_servo ? "true" : "false")
                    << ", status_sampled_now="
                    << (status_sampled ? "true" : "false");
            if (latest_status.errmsg[0] != '\0')
            {
                message << ", errmsg=" << latest_status.errmsg;
            }
            abort_goal(
                Action::Result::PATH_TOLERANCE_VIOLATED,
                message.str());
            return;
        }
        if (now >= next_terminal_log)
        {
            RCLCPP_INFO(
                node_->get_logger(),
                "%s: elapsed=%.3f s, wait=%.3f s, "
                "commanded=%.9f rad, achieved=%.9f rad, completion=%.2f%%, "
                "max_error=%.9f rad, error_joint=%s",
                now < expected_finish ? "轨迹跟踪" : "终点收敛",
                controller_elapsed,
                std::max(
                    0.0,
                    std::chrono::duration<double>(now - expected_finish).count()),
                progress.maximum_commanded_delta,
                progress.achieved_delta_on_command_joint,
                progress.completion_ratio * 100.0,
                progress.maximum_absolute_error,
                expected_joint_names_[progress.maximum_error_joint].c_str());
            next_terminal_log = now + std::chrono::seconds(1);
        }
        if (now >= expected_finish &&
            progress.maximum_absolute_error <= goal_tolerance_)
        {
            log_velocity_summary();
            const int stop_ret = exit_servo_mode();
            cleanup_confirmed = stop_ret == 0;
            terminal_desired = final_positions;
            append_terminal_snapshot(
                stop_ret == 0 ? "succeeded" : "exit_failed");
            flush_telemetry();
            const bool stopped = finish();
            if (stop_ret != 0 || !stopped)
            {
                result->error_code = Action::Result::GOAL_TOLERANCE_VIOLATED;
                result->error_string =
                    "到达终点但退出 servo mode 失败: " + sdk_error(stop_ret);
                goal_handle->abort(result);
            }
            else
            {
                result->error_code = Action::Result::SUCCESSFUL;
                std::ostringstream message;
                message << "轨迹执行成功: commanded="
                        << progress.maximum_commanded_delta
                        << " rad, achieved="
                        << progress.achieved_delta_on_command_joint
                        << " rad, completion="
                        << progress.completion_ratio * 100.0
                        << "%, max_error="
                        << progress.maximum_absolute_error << " rad";
                result->error_string = message.str();
                goal_handle->succeed(result);
            }
            return;
        }
        if (now >= deadline)
        {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    std::ostringstream error_details;
    for (std::size_t joint = 0;
        joint < last_progress.absolute_errors.size(); ++joint)
    {
        if (joint > 0U)
        {
            error_details << ", ";
        }
        error_details << expected_joint_names_[joint] << '='
                      << last_progress.absolute_errors[joint];
    }
    abort_goal(
        Action::Result::GOAL_TOLERANCE_VIOLATED,
        "最终关节误差在超时前未进入容差: " +
        expected_joint_names_[last_progress.maximum_error_joint] + " error=" +
        std::to_string(last_progress.maximum_absolute_error) +
        " rad, tolerance=" + std::to_string(goal_tolerance_) +
        " rad, commanded=" +
        std::to_string(last_progress.maximum_commanded_delta) +
        " rad, achieved=" +
        std::to_string(last_progress.achieved_delta_on_command_joint) +
        " rad, completion=" +
        std::to_string(last_progress.completion_ratio * 100.0) +
        "%, all_errors=[" +
        error_details.str() + "]");
}

}  // namespace jaka_driver
