#include "massage_msgs/action/detail/execute_joint_move__traits.hpp"
#include "jaka_driver/sdk_diagnostic.hpp"
#include "jaka_driver/native_joint_move_server.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <random>
#include "jaka_driver/stop_control.hpp"
#include <utility>
#include <vector>

#include "jaka_driver/native_joint_move_utils.hpp"

namespace jaka_driver
{

namespace
{

std::vector<double> joint_vector(const JointValue & value)
{
    return std::vector<double>(value.jVal, value.jVal + 6);
}

std::string controller_message(const RobotStatus_simple &status)
{
  const auto end = std::find(status.errmsg, status.errmsg + sizeof(status.errmsg), '\0');
  return std::string(status.errmsg, end);
}

}  // namespace

NativeJointMoveServer::NativeJointMoveServer(
    const rclcpp::Node::SharedPtr & node,
    JAKAZuRobot & robot,
    std::atomic<bool> & sdk_logged_in,
    std::atomic<ControlOwner> & control_owner,
    std::mutex & session_mutex,
    std::string action_name, std::function<uint64_t()> session_epoch)
: node_(node),
  robot_(robot),
  sdk_logged_in_(sdk_logged_in),
  control_owner_(control_owner),
  session_mutex_(session_mutex), session_epoch_(std::move(session_epoch))
{
    feedback_period_ = node_->declare_parameter<double>(
        "native_joint_move_feedback_period", 0.05);
    timeout_margin_ = node_->declare_parameter<double>(
        "native_joint_move_timeout_margin", 15.0);
    progress_timeout_ = node_->declare_parameter<double>(
        "native_joint_move_progress_timeout", 10.0);
    progress_epsilon_ = node_->declare_parameter<double>(
        "native_joint_move_progress_epsilon", 1.0e-5);
    endpoint_settle_timeout_ = node_->declare_parameter<double>(
        "native_joint_move_endpoint_settle_timeout", 2.0);
    status_log_period_ = node_->declare_parameter<double>(
        "native_joint_move_status_log_period", 1.0);
    if (!std::isfinite(feedback_period_) || feedback_period_ <= 0.0)
    {
        throw std::invalid_argument(
            "native_joint_move_feedback_period 必须为有限正数");
    }
    if (!std::isfinite(timeout_margin_) || timeout_margin_ < 0.0)
    {
        throw std::invalid_argument(
            "native_joint_move_timeout_margin 必须为有限非负数");
    }
    if (!std::isfinite(progress_timeout_) || progress_timeout_ <= 0.0 ||
        !std::isfinite(progress_epsilon_) || progress_epsilon_ <= 0.0 ||
        !std::isfinite(endpoint_settle_timeout_) ||
        endpoint_settle_timeout_ <= 0.0 ||
        !std::isfinite(status_log_period_) || status_log_period_ <= 0.0)
    {
        throw std::invalid_argument(
            "原生 joint_move 进度监控参数必须为有限正数");
    }
    rclcpp_action::GoalUUID epoch{};
    std::random_device random;
    for (auto & byte : epoch) byte = static_cast<uint8_t>(random());
    server_epoch_ = rclcpp_action::to_string(epoch);
    recovery_service_ = node_->create_service<massage_msgs::srv::RecoverJointMove>(
        action_name + "/recover_stop", std::bind(&NativeJointMoveServer::recover, this,
        std::placeholders::_1, std::placeholders::_2));
    server_ = rclcpp_action::create_server<Action>(
        node_, action_name,
        std::bind(
            &NativeJointMoveServer::handle_goal, this,
            std::placeholders::_1, std::placeholders::_2),
        std::bind(
            &NativeJointMoveServer::handle_cancel, this,
            std::placeholders::_1),
        std::bind(
            &NativeJointMoveServer::handle_accepted, this,
            std::placeholders::_1));
}

NativeJointMoveServer::~NativeJointMoveServer()
{
    shutting_down_.store(true);
    if (goal_active_.load())
    {
        request_stop();
    }
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
        worker_.join();
    }
}

bool NativeJointMoveServer::robot_ready(std::string & error)
{
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (!sdk_logged_in_.load())
    {
        error = "JAKA SDK 尚未登录";
        return false;
    }
    RobotStatus_simple status{};
    MotionStatus motion{};
    ProgramState program_state = PROGRAM_IDLE;
    BOOL drag_mode = FALSE;
    const int status_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_robot_status_simple(&status));
    const int motion_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_motion_status(&motion));
    const int program_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_program_state(&program_state));
    const int drag_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.is_in_drag_mode(&drag_mode));
    if (status_ret != 0 || motion_ret != 0 || program_ret != 0 || drag_ret != 0)
    {
        error = "读取机器人状态失败: status=" +
            std::to_string(status_ret) + ", motion=" +
            std::to_string(motion_ret) + ", program=" +
            std::to_string(program_ret) + ", drag=" +
            std::to_string(drag_ret);
        return false;
    }
    const NativeMotionReadiness readiness{
        static_cast<bool>(status.powered_on),
        static_cast<bool>(status.enabled),
        status.errcode,
        program_state == PROGRAM_IDLE,
        motion.queue,
        motion.active_queue,
        static_cast<bool>(motion.paused),
        static_cast<bool>(motion.isOnLimit),
        static_cast<bool>(motion.isInEstop),
        static_cast<bool>(motion.isInCollision),
        static_cast<bool>(drag_mode)};
    const bool ready = validate_native_motion_readiness(readiness, error);
    const std::string snapshot =
        "powered=" + std::to_string(status.powered_on) +
        ", enabled=" + std::to_string(status.enabled) +
        ", errcode=" + std::to_string(status.errcode) +
        ", program_state=" + std::to_string(static_cast<int>(program_state)) +
        ", inpos=" + std::to_string(motion.inpos) +
        ", queue=" + std::to_string(motion.queue) +
        ", active_queue=" + std::to_string(motion.active_queue) +
        ", paused=" + std::to_string(motion.paused) +
        ", on_limit=" + std::to_string(motion.isOnLimit) +
        ", estop=" + std::to_string(motion.isInEstop) +
        ", collision=" + std::to_string(motion.isInCollision) +
        ", drag=" + std::to_string(drag_mode) +
        ", errmsg=" + controller_message(status);
    if (!ready)
    {
        error += ": " + snapshot;
        return false;
    }
    RCLCPP_INFO(
        node_->get_logger(), "NATIVE PTP PREFLIGHT: PASS: %s",
        snapshot.c_str());
    return true;
}

rclcpp_action::GoalResponse NativeJointMoveServer::handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const Action::Goal> goal)
{
    if (shutting_down_.load() || control_owner_.load() != ControlOwner::kIdle)
        return rclcpp_action::GoalResponse::REJECT;
    bool expected = false;
    if (!goal_active_.compare_exchange_strong(expected, true))
    {
        return rclcpp_action::GoalResponse::REJECT;
    }

    NativeJointMoveGoal values{
        goal->target_positions, goal->speed, goal->acceleration,
        goal->endpoint_tolerance, goal->timeout};
    std::string error;
    if (!validate_native_joint_move_goal(values, error) || !robot_ready(error))
    {
        RCLCPP_ERROR(node_->get_logger(), "拒绝原生 joint_move Goal: %s", error.c_str());
        goal_active_.store(false);
        return rclcpp_action::GoalResponse::REJECT;
    }
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (!sdk_logged_in_.load() ||
        !try_acquire_control(control_owner_, ControlOwner::kNativeMotion))
    {
        RCLCPP_ERROR(
            node_->get_logger(), "拒绝原生 joint_move Goal: 控制权由 %s 持有",
            control_owner_name(control_owner_.load()));
        goal_active_.store(false);
        return rclcpp_action::GoalResponse::REJECT;
    }
    goal_uuid_ = rclcpp_action::to_string(uuid);
    goal_session_epoch_ = session_epoch_();
    ++generation_;
    worker_running_ = true;  // includes accepted-before-worker scheduling
    owner_released_ = false;
    abort_code_ = 0;
    cancel_requested_.store(false);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse NativeJointMoveServer::handle_cancel(
    const std::shared_ptr<GoalHandle>)
{
    return goal_active_.load() ? rclcpp_action::CancelResponse::ACCEPT :
           rclcpp_action::CancelResponse::REJECT;
}

void NativeJointMoveServer::handle_accepted(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (worker_.joinable())
    {
        worker_.join();
    }
    {
        std::lock_guard<std::mutex> sdk_lock(session_mutex_);
        worker_running_ = true;
    }
    try {worker_ = std::thread(&NativeJointMoveServer::execute, this, goal_handle);}
    catch (const std::exception & error) {
        {
            std::lock_guard<std::mutex> sdk_lock(session_mutex_);
            worker_running_ = false;
            goal_active_.store(false);
            abort_code_ = -10001;
        }
        auto result = std::make_shared<Action::Result>();
        result->sdk_error_code = -10001;
        result->message = std::string("Worker creation failed; original responsibility retained: ") + error.what();
        goal_handle->abort(result);
    }
}

int NativeJointMoveServer::abort_motion()
{
    const auto generation = generation_.load();
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (generation != generation_.load() || owner_released_ ||
        control_owner_.load() != ControlOwner::kNativeMotion ||
        goal_session_epoch_ != session_epoch_()) return -10001;
    cancel_requested_.store(true);
    abort_code_ = -10001;
    try {
        if (sdk_logged_in_.load()) abort_code_ =
            JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.motion_abort());
    } catch (...) {RCLCPP_ERROR(node_->get_logger(), "PTP abort exception; original responsibility retained");}
    return abort_code_;
}

int NativeJointMoveServer::request_stop()
{
    // A global stop may interrupt the active worker, but cannot reconcile a
    // terminal Goal without its explicit epoch/UUID recovery request.
    if (!goal_active_.load()) return -10001;
    const int code = abort_motion();
    if (code) return code;
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (!sdk_logged_in_.load()) return -10001;
    const auto stopped = read_stopped_locked(robot_);
    return stopped.confirmed ? 0 : stopped.code;
}

void NativeJointMoveServer::recover(
    const std::shared_ptr<massage_msgs::srv::RecoverJointMove::Request> request,
    std::shared_ptr<massage_msgs::srv::RecoverJointMove::Response> response)
{
    std::lock_guard<std::mutex> lock(session_mutex_);
    const auto epoch = session_epoch_();
    response->server_epoch = server_epoch_ + "-" + std::to_string(epoch);
    response->goal_uuid = goal_uuid_;
    response->worker_active = worker_running_ || goal_active_.load();
    response->error_code = -10001;
    const auto receipt = std::make_pair(request->goal_uuid, epoch);
    if (std::find(recovered_goals_.begin(), recovered_goals_.end(), receipt) !=
        recovered_goals_.end() && (request->query_only || request->server_epoch == response->server_epoch)) {
        response->goal_uuid = request->goal_uuid;
        response->success = response->stop_confirmed = response->owner_released = true;
        response->worker_active = false;
        response->error_code = 0;
        response->message = "Original recovery receipt; current Goal/owner unchanged; no SDK command sent";
        return;
    }
    const bool goal_matches = !goal_uuid_.empty() && request->goal_uuid == goal_uuid_;
    if (!goal_matches || goal_session_epoch_ != epoch ||
        (!request->query_only && request->server_epoch != response->server_epoch)) {
        response->message = "Recovery identity mismatch; no SDK command sent; responsibility unchanged";
        return;
    }
    response->owner_released = owner_released_;
    response->stop_confirmed = owner_released_;
    if (request->query_only || owner_released_) {
        response->success = true; response->error_code = 0;
        response->message = owner_released_ ? "Original Goal already confirmed and released; no command repeated" :
            "Original Goal responsibility retained";
        return;
    }
    if (response->worker_active || !sdk_logged_in_.load() ||
        control_owner_.load() != ControlOwner::kNativeMotion) {
        response->message = "Worker/session/owner not recoverable; no SDK command sent; control retained";
        return;
    }
    // The worker is gone; this service now owns the original Goal's cleanup.
    // A synchronous SDK call may block indefinitely. Never release on a deadline.
    abort_code_ = -10001;
    try {abort_code_ = JAKA_SDK_CALL(node_->get_logger(), "native_ptp_recovery", robot_.motion_abort());}
    catch (...) {RCLCPP_ERROR(node_->get_logger(), "PTP recovery abort exception; control retained");}
    const auto stopped = read_stopped_locked(robot_);
    response->error_code = abort_code_ ? abort_code_ : stopped.code;
    if (!abort_code_ && stopped.confirmed && sdk_logged_in_.load() && epoch == session_epoch_()) {
        release_control(control_owner_, ControlOwner::kNativeMotion);
        owner_released_ = true;
        recovered_goals_.emplace_back(goal_uuid_, epoch);
        if (recovered_goals_.size() > 32U) recovered_goals_.pop_front();
        response->success = response->stop_confirmed = response->owner_released = true;
    }
    response->message = stopped.detail + (response->success ? "; original Goal released" : "; UNKNOWN; original Goal retained");
    if (!response->success && !response->error_code) response->error_code = -10001;
    RCLCPP_INFO(node_->get_logger(), "NATIVE_PTP_RECOVERY epoch=%s uuid=%s abort=%d released=%d %s",
        response->server_epoch.c_str(), goal_uuid_.c_str(), abort_code_, response->owner_released, response->message.c_str());
}

void NativeJointMoveServer::execute(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    struct WorkerExit {
        NativeJointMoveServer & server;
        uint64_t generation;
        ~WorkerExit() {
            std::lock_guard<std::mutex> lock(server.session_mutex_);
            if (server.generation_.load() == generation) server.worker_running_ = false;
        }
    } worker_exit{*this, generation_.load()};
    try {execute_impl(goal_handle);}
    catch (...) {
        bool released = false;
        {
            std::lock_guard<std::mutex> lock(session_mutex_);
            // An exception while publishing the old result can follow a new
            // Goal's acceptance. Never mutate the new Goal's lifecycle fields.
            released = generation_.load() != worker_exit.generation || owner_released_;
            if (generation_.load() == worker_exit.generation) {
                goal_active_.store(false);
                abort_code_ = -10001;
            }
        }
        RCLCPP_ERROR(node_->get_logger(), "PTP worker exception; stop_confirmed=%d; original UUID responsibility only", released);
        auto result = std::make_shared<Action::Result>();
        result->stop_confirmed = released;
        result->sdk_error_code = -10001;
        result->message = "PTP worker exception; stop unconfirmed; original responsibility retained";
        try {if (goal_handle->is_active()) goal_handle->abort(result);}
        catch (...) {RCLCPP_ERROR(node_->get_logger(), "PTP terminal result delivery failed; responsibility unchanged");}
    }
}

void NativeJointMoveServer::execute_impl(
    const std::shared_ptr<GoalHandle> goal_handle)
{
    const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(node_->get_logger(), "JAKA_NATIVE_GOAL request=%s goal_uuid=%s ros_message_yaml=%s",
    goal->request_id.c_str(), rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(),
    massage_msgs::action::to_yaml(*goal).c_str());
    auto result = std::make_shared<Action::Result>();
  const auto terminal_result = [&](const char * terminal) {
    RCLCPP_INFO(node_->get_logger(), "JAKA_NATIVE_RESULT request=%s goal_uuid=%s terminal=%s ros_message_yaml=%s",
      goal->request_id.c_str(), rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), terminal,
      massage_msgs::action::to_yaml(*result).c_str());
    return result;
  };
    result->max_joint_error = std::numeric_limits<double>::infinity();
    const auto finish = [&]() {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        do {
            {
                std::lock_guard<std::mutex> lock(session_mutex_);
                const auto stopped = sdk_logged_in_.load() ? read_stopped_locked(robot_) :
                    StopControlResult{false, -10001, "SDK offline"};
                if (!abort_code_ && stopped.confirmed && goal_session_epoch_ == session_epoch_()) {
                    result->stop_confirmed = true;
                    release_control(control_owner_, ControlOwner::kNativeMotion);
                    owner_released_ = true;
                    // No new worker can start until handle_accepted joins this one.
                    goal_active_.store(false);
                    return true;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        } while (std::chrono::steady_clock::now() < deadline);
        {
            std::lock_guard<std::mutex> lock(session_mutex_);
            goal_active_.store(false);
            RCLCPP_ERROR(node_->get_logger(), "NATIVE_PTP_UNKNOWN epoch=%s uuid=%s abort=%d owner=%s; recover via recover_stop after worker exit",
                server_epoch_.c_str(), goal_uuid_.c_str(), abort_code_, control_owner_name(control_owner_.load()));
        }
        return false;
    };
    const auto fail = [&](int code, const std::string & message) {
        result->success = false;
        result->sdk_error_code = code;
        result->message = message;
        RCLCPP_ERROR(
            node_->get_logger(), "NATIVE PTP FAIL: request=%s, code=%d, %s",
            goal->request_id.c_str(), code, message.c_str());
        if (!finish()) result->message += "; stop unconfirmed; control retained";
        goal_handle->abort(terminal_result("abort"));
    };

    JointValue target{};
    std::copy(
        goal->target_positions.begin(), goal->target_positions.end(),
        target.jVal);
    int command_ret;
    double rapid_rate = 0.0;
    double approach_linear_speed = std::numeric_limits<double>::quiet_NaN();
    double approach_angular_speed = std::numeric_limits<double>::quiet_NaN();
    JointValue initial{};
    bool command_attempted = false;
    struct CallTiming {int64_t start{0}, end{0}; int code{0};};
    std::array<CallTiming, 4> command_timings{};
    const auto steady_ns = [] {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    };
    const auto timed_command = [&](std::size_t index, auto invoke) {
        auto & timing = command_timings[index];
        timing.start = steady_ns();
        timing.code = invoke();
        timing.end = steady_ns();
        return timing.code;
    };
    const auto command_wait_started_ns = steady_ns();
    int64_t command_lock_acquired_ns = 0;
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        command_lock_acquired_ns = steady_ns();
        const int rapid_ret = timed_command(0, [&] {return !sdk_logged_in_.load() || goal_session_epoch_ != session_epoch_() ? -10001 : JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_rapidrate(&rapid_rate));});
        const int joint_ret = timed_command(1, [&] {return !sdk_logged_in_.load() || goal_session_epoch_ != session_epoch_() ? -10001 : JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_joint_position(&initial));});
        const int approach_ret = timed_command(2, [&] {return !sdk_logged_in_.load() || goal_session_epoch_ != session_epoch_() ? -10001 : JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_approach_speed_limit(
            &approach_linear_speed, &approach_angular_speed));});
        if (approach_ret != 0)
        {
            approach_linear_speed = std::numeric_limits<double>::quiet_NaN();
            approach_angular_speed = std::numeric_limits<double>::quiet_NaN();
        }
        if (rapid_ret != 0 || joint_ret != 0 || !std::isfinite(rapid_rate) ||
            rapid_rate <= 0.0 || rapid_rate > 1.0)
        {
            command_ret = rapid_ret != 0 ? rapid_ret :
                (joint_ret != 0 ? joint_ret : -2);
        }
        else if (!sdk_logged_in_.load() || goal_session_epoch_ != session_epoch_() ||
            cancel_requested_.load() || goal_handle->is_canceling() || shutting_down_.load())
        {
            command_ret = -2;
        }
        else
        {
            command_attempted = true;
            command_ret = timed_command(3, [&] {return JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.joint_move(
                &target, MoveMode::ABS, FALSE, goal->speed,
                goal->acceleration, 0.0, nullptr));});
        }
    }
    const auto command_lock_released_ns = steady_ns();
    // Emit after releasing the SDK lock; instrumentation never adds SDK calls.
    RCLCPP_INFO(node_->get_logger(),
        "NATIVE_PTP_LOCK_TIMING request=%s wait_start_ns=%ld acquired_ns=%ld released_ns=%ld",
        goal->request_id.c_str(), command_wait_started_ns, command_lock_acquired_ns,
        command_lock_released_ns);
    constexpr std::array<const char *, 4> command_names{
        "get_rapidrate", "get_joint_position", "get_approach_speed_limit", "joint_move"};
    for (std::size_t i = 0; i < command_timings.size(); ++i) {
        const auto & timing = command_timings[i];
        RCLCPP_INFO(node_->get_logger(),
            "NATIVE_PTP_SDK_TIMING request=%s call=%s attempted=%d start_ns=%ld end_ns=%ld sdk_code=%d",
            goal->request_id.c_str(), command_names[i], timing.start != 0,
            timing.start, timing.end, timing.code);
    }
    if (command_ret != 0)
    {
        if (!command_attempted && goal_handle->is_canceling()) {
            result->message = "native PTP canceled before SDK submission";
            if (finish()) goal_handle->canceled(terminal_result("canceled"));
            else goal_handle->abort(terminal_result("abort"));
            return;
        }
        if (command_attempted) abort_motion();
        fail(command_ret, "读取速度倍率/初始关节或下发 JAKA joint_move 失败");
        return;
    }
    double maximum_delta = 0.0;
    for (std::size_t index = 0; index < 6U; ++index)
    {
        maximum_delta = std::max(
            maximum_delta, std::abs(target.jVal[index] - initial.jVal[index]));
    }
    const double estimated_duration = estimate_native_joint_move_duration(
        maximum_delta, goal->speed, goal->acceleration, rapid_rate);
    const double reference_timeout = std::max(
        goal->timeout, estimated_duration + timeout_margin_);
    RCLCPP_INFO(
        node_->get_logger(),
        "NATIVE PTP START: request=%s, programmed_speed=%.6f rad/s, rapid_rate=%.3f, nominal_effective_speed=%.6f rad/s, programmed_acceleration=%.6f rad/s^2, approach_limits=[%.3f mm/s %.6f rad/s], estimated_duration=%.3f s, reference_timeout=%.3f s, progress_timeout=%.3f s, tolerance=%.6f rad",
        goal->request_id.c_str(), goal->speed, rapid_rate,
        goal->speed * rapid_rate, goal->acceleration,
        approach_linear_speed, approach_angular_speed, estimated_duration,
        reference_timeout, progress_timeout_, goal->endpoint_tolerance);

    const auto started = std::chrono::steady_clock::now();
    auto last_progress = started;
    auto next_status_log = started +
        std::chrono::duration<double>(status_log_period_);
    double best_error = maximum_joint_error(
        goal->target_positions, joint_vector(initial));
    bool motion_observed = false;
    bool reference_timeout_reported = false;
    std::optional<std::chrono::steady_clock::time_point> stopped_since;
    const auto period = std::chrono::duration<double>(feedback_period_);
    while (rclcpp::ok() && !shutting_down_.load())
    {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed = std::chrono::duration<double>(now - started).count();
        if (goal_handle->is_canceling())
        {
            const int abort_ret = abort_motion();
            result->success = false;
            result->sdk_error_code = abort_ret;
            result->message = "原生 joint_move 已取消";
            const bool stopped = finish();
            if (abort_ret == 0 && stopped) goal_handle->canceled(terminal_result("canceled"));
            else {
                result->message = "native PTP cancel stop unconfirmed; control retained";
                goal_handle->abort(terminal_result("abort"));
            }
            return;
        }
        if (cancel_requested_.load())
        {
            result->success = false;
            result->sdk_error_code = 0;
            result->message = "原生 joint_move 被外部停止";
            finish();
            goal_handle->abort(terminal_result("abort"));
            return;
        }
        RobotStatus_simple status{};
        MotionStatus motion{};
        JointValue actual{};
        int status_ret;
        int motion_ret;
        int joint_ret;
        {
            std::lock_guard<std::mutex> lock(session_mutex_);
            status_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_robot_status_simple(&status));
            motion_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_motion_status(&motion));
            joint_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_joint_position(&actual));
        }
        if (status_ret != 0 || motion_ret != 0 || joint_ret != 0)
        {
            abort_motion();
            fail(
                status_ret != 0 ? status_ret :
                (motion_ret != 0 ? motion_ret : joint_ret),
                "原生 joint_move 状态读取失败");
            return;
        }

        result->max_joint_error = maximum_joint_error(
            goal->target_positions, joint_vector(actual));
        bool made_progress = false;
        if (best_error - result->max_joint_error >= progress_epsilon_)
        {
            best_error = result->max_joint_error;
            last_progress = now;
            motion_observed = true;
            made_progress = true;
        }
        if (!motion.inpos || motion.queue > 0 || motion.active_queue > 0)
        {
            motion_observed = true;
        }
        auto feedback = std::make_shared<Action::Feedback>();
        feedback->elapsed = elapsed;
        feedback->in_position = motion.inpos;
        feedback->queue_depth = motion.queue;
        feedback->max_joint_error = result->max_joint_error;
        feedback->powered = status.powered_on;
        feedback->enabled = status.enabled;
        feedback->controller_error_code = status.errcode;
        JAKA_CONTROLLER_ERROR(node_->get_logger(), goal->request_id.c_str(), status.errcode);
        goal_handle->publish_feedback(feedback);

        if (!status.powered_on || !status.enabled || status.errcode != 0 ||
            motion.isInCollision || motion.isInEstop)
        {
            const std::string reason =
                "原生 joint_move 期间机器人状态异常: powered=" +
                std::to_string(status.powered_on) + ", enabled=" +
                std::to_string(status.enabled) + ", errcode=" +
                std::to_string(status.errcode) + ", collision=" +
                std::to_string(motion.isInCollision) + ", estop=" +
                std::to_string(motion.isInEstop) + ", errmsg=" +
                controller_message(status);
            abort_motion();
            fail(status.errcode, reason);
            return;
        }
        if (motion.inpos && motion.queue == 0 && motion.active_queue == 0 &&
            result->max_joint_error <= goal->endpoint_tolerance)
        {
            result->success = true;
            result->sdk_error_code = 0;
            result->message = "原生 joint_move 执行成功";
            RCLCPP_INFO(
                node_->get_logger(),
                "NATIVE PTP PASS: request=%s, elapsed=%.3f s, max_error=%.9f rad",
                goal->request_id.c_str(), elapsed, result->max_joint_error);
            if (finish()) goal_handle->succeed(terminal_result("succeed"));
            else {
                result->success = false;
                result->message = "native PTP endpoint reached but stop unconfirmed";
                goal_handle->abort(terminal_result("abort"));
            }
            return;
        }
        if (motion_observed && !made_progress && motion.inpos &&
            motion.queue == 0)
        {
            if (!stopped_since.has_value())
            {
                stopped_since = now;
            }
            else if (std::chrono::duration<double>(
                now - *stopped_since).count() >= endpoint_settle_timeout_)
            {
                const int abort_ret = abort_motion();
                fail(
                    abort_ret,
                    "原生 joint_move 已停止但终点误差未进入容差: error=" +
                    std::to_string(result->max_joint_error) +
                    ", tolerance=" +
                    std::to_string(goal->endpoint_tolerance));
                return;
            }
        }
        else
        {
            stopped_since.reset();
        }

        const double no_progress_time =
            std::chrono::duration<double>(now - last_progress).count();
        if (no_progress_time >= progress_timeout_)
        {
            const int abort_ret = abort_motion();
            fail(
                abort_ret,
                "原生 joint_move 连续无有效进展: no_progress=" +
                std::to_string(no_progress_time) + " s, error=" +
                std::to_string(result->max_joint_error) +
                ", best_error=" + std::to_string(best_error));
            return;
        }
        if (!reference_timeout_reported && elapsed >= reference_timeout)
        {
            reference_timeout_reported = true;
            RCLCPP_WARN(
                node_->get_logger(),
                "NATIVE PTP REFERENCE TIME EXCEEDED: request=%s, elapsed=%.3f s, reference=%.3f s; robot healthy and progressing, continue monitoring",
                goal->request_id.c_str(), elapsed, reference_timeout);
        }
        if (now >= next_status_log)
        {
            RCLCPP_INFO(
                node_->get_logger(),
                "NATIVE PTP PROGRESS: request=%s, elapsed=%.3f s, error=%.9f rad, best_error=%.9f rad, no_progress=%.3f s, inpos=%d, queue=%d, active_queue=%d",
                goal->request_id.c_str(), elapsed, result->max_joint_error,
                best_error, no_progress_time, motion.inpos, motion.queue,
                motion.active_queue);
            next_status_log = now +
                std::chrono::duration<double>(status_log_period_);
        }
        std::this_thread::sleep_for(period);
    }

    abort_motion();
    fail(0, "原生 joint_move 因 ROS 关闭而终止");
}

}  // namespace jaka_driver
