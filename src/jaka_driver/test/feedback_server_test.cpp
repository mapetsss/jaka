// SDK simulation: this target intentionally does NOT link libjakaAPI.so.
// These method definitions have no network, login or hardware side effects.
#include <gtest/gtest.h>
#include <atomic>
#include <thread>
#include "jaka_driver/follow_joint_trajectory_server.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"
using namespace std::chrono_literals;
using namespace jaka_driver;
namespace {
std::atomic<int> servo_calls{0}, actual_calls{0}, enables{0}, aborts{0}, abort_error{0};
std::atomic<bool> servo_on{false}, fail_initial{false}, fail_stream{false}, in_position{true};
JointValue fake_position{};
std::atomic<bool> fake_edg_active{false};
std::atomic<int> tcp_reads_during_edg{0};
std::atomic<int> servo_exit_error{0}, motion_reads{0};
std::atomic<int> servo_enable_error{0}, servo_off_calls{0};
std::atomic<bool> motion_stuck{false};
bool fast_return = false;
int delayed_servo_call = 0;
int delayed_feedback_after_call = 0;
std::vector<std::chrono::steady_clock::time_point> send_stamps;
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_joint_position(JointValue * value) { if (fake_edg_active) ++tcp_reads_during_edg; *value = fake_position; return 0; }
errno_t JAKAZuRobot::get_actual_joint_position(JointValue * value) {
    ++actual_calls;
    std::this_thread::sleep_for(servo_calls == delayed_feedback_after_call &&
        delayed_feedback_after_call > 0 ? 60ms : 2ms);
    if (fail_initial || (fail_stream && servo_calls > 0)) return -17;
    *value = fake_position;
    return 0;
}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * value) {
    *value = {}; value->powered_on = TRUE; value->enabled = TRUE; return 0;
}
errno_t JAKAZuRobot::get_robot_status(RobotStatus * value) { *value = {}; return 0; }
errno_t JAKAZuRobot::is_in_pos(BOOL * value) { *value = in_position; return 0; }
errno_t JAKAZuRobot::is_in_servomove(BOOL * value) { *value = servo_on; return 0; }
errno_t JAKAZuRobot::servo_move_enable(BOOL value) {
    if (!value) ++servo_off_calls;
    if (!value && servo_exit_error) return servo_exit_error;
    servo_on = value;
    if (value) {++enables; return servo_enable_error;}
    return 0;
}
errno_t JAKAZuRobot::motion_abort() { ++aborts; return abort_error; }
errno_t JAKAZuRobot::get_motion_status(MotionStatus * value) {
    ++motion_reads;
    *value = {}; value->inpos = in_position && !motion_stuck;
    value->queue = motion_stuck ? 1 : 0; return 0;
}
errno_t JAKAZuRobot::servo_j(const JointValue * value, MoveMode, unsigned int steps) {

    ++servo_calls; send_stamps.push_back(std::chrono::steady_clock::now());
    std::this_thread::sleep_for(std::chrono::milliseconds(
        servo_calls == delayed_servo_call ? 60 : (fast_return ? 1 : steps * 8)));
    fake_position = *value; return 0;
}
errno_t JAKAZuRobot::servo_move_use_none_filter() { return 0; }
errno_t JAKAZuRobot::servo_move_use_joint_LPF(double) { return 0; }
errno_t JAKAZuRobot::servo_move_use_joint_NLF(double, double, double) { return 0; }
errno_t JAKAZuRobot::servo_speed_foresight(int, double) { return 0; }
errno_t JAKAZuRobot::set_errorcode_file_path(char *) { return 0; }
errno_t JAKAZuRobot::get_last_error(ErrorCode * value) { *value = {}; return 0; }

class FakeEdgTransport : public EdgTransport {
public:
    int begins = 0, ends = 0, sends = 0;
    int begin_error = 0, end_error = 0, read_error_after_send = 0, freeze_after_send = 0;
    bool no_initial_feedback = false;
    std::uint64_t stamp = 0;
    int begin(const std::string &) override { ++begins; fake_edg_active = true; return begin_error; }
    int end() override { ++ends; if (!end_error) fake_edg_active = false; return end_error; }
    int read(EdgFeedback & f) override {
        if (no_initial_feedback || (read_error_after_send && sends >= read_error_after_send)) return -17;
        if (!freeze_after_send || sends < freeze_after_send)
            stamp = (std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count()/8000000)*8000000;
        f.position = fake_position; f.timestamp_ns = stamp;
        return 0;
    }
    int send(const JointValue & value) override { ++sends; fake_position = value; return 0; }
};
class FeedbackServerTest : public ::testing::Test {
protected:
    using Action = control_msgs::action::FollowJointTrajectory;
    rclcpp::Node::SharedPtr node;
    std::shared_ptr<FollowJointTrajectoryServer> server;
    std::unique_ptr<JAKAZuRobot> robot;
    std::atomic<bool> logged_in{true};
    std::atomic<ControlOwner> owner{ControlOwner::kIdle};
    std::mutex mutex;
    rclcpp::executors::SingleThreadedExecutor executor;
    void SetUp() override {
        servo_calls = 0; actual_calls = 0; enables = 0; aborts = 0;
        abort_error = 0; servo_exit_error = 0; motion_stuck = false; motion_reads = 0;
        servo_enable_error = 0; servo_off_calls = 0;
        servo_on = false; fail_initial = false; fail_stream = false; in_position = true;
        fake_position = {}; fast_return = false; send_stamps.clear();
        delayed_servo_call = 0; delayed_feedback_after_call = 0;
        fake_edg_active = false; tcp_reads_during_edg = 0;
    }
    void start(bool diagnostics = true, bool host_timed = false, double starvation_budget = 0.2, std::shared_ptr<EdgTransport> edg = {}) {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            {"trajectory_stream_feedback", true},
            {"trajectory_use_edg", bool(edg)},
            {"trajectory_edg_client_ip", edg ? "127.0.0.1" : ""},
            {"trajectory_host_timed_servo", host_timed},
            {"trajectory_capture_dual_feedback", diagnostics},
            {"trajectory_feedback_period", 0.01},
            {"trajectory_servo_filter_mode", "none"},
            {"trajectory_maximum_queue_starvation", starvation_budget}});
        node = std::make_shared<rclcpp::Node>("feedback_server_test", options);
        robot = std::make_unique<JAKAZuRobot>();
        server = std::make_shared<FollowJointTrajectoryServer>(node, *robot, logged_in, owner, mutex, "/fake_fjt", edg);
        executor.add_node(node);
    }
    void TearDown() override {
        server.reset();
        if (node) executor.remove_node(node);
        node.reset(); robot.reset();
    }
    template<class Future> bool wait(Future & future) {
        return executor.spin_until_future_complete(future, 5s) == rclcpp::FutureReturnCode::SUCCESS;
    }
    rclcpp_action::ResultCode run_goal(bool cancel = false) {
        auto client = rclcpp_action::create_client<Action>(node, "/fake_fjt");
        if (!client->wait_for_action_server(2s)) return rclcpp_action::ResultCode::UNKNOWN;
        Action::Goal goal;
        goal.trajectory.joint_names = {"joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"};
        for (int point = 0; point <= 10; ++point) {
            trajectory_msgs::msg::JointTrajectoryPoint p;
            p.positions.assign(6, point * 0.00005);
            p.time_from_start = rclcpp::Duration::from_seconds(point * 0.016);
            goal.trajectory.points.push_back(p);
        }
        typename rclcpp_action::Client<Action>::SendGoalOptions options;
        std::atomic<bool> feedback_received{false};
        if (cancel) options.feedback_callback = [&feedback_received](auto, auto) {
            feedback_received = true;
        };
        auto sent = client->async_send_goal(goal, options);
        if (!wait(sent) || !sent.get()) return rclcpp_action::ResultCode::UNKNOWN;
        auto result = client->async_get_result(sent.get());
        if (cancel) {
            const auto deadline = std::chrono::steady_clock::now() + 2s;
            while (!feedback_received && std::chrono::steady_clock::now() < deadline) {
                executor.spin_some();
                std::this_thread::sleep_for(1ms);
            }
            auto canceled = client->async_cancel_goal(sent.get());
            if (!wait(canceled)) return rclcpp_action::ResultCode::UNKNOWN;
        }
        if (!wait(result)) return rclcpp_action::ResultCode::UNKNOWN;
        return result.get().code;
    }
    std_srvs::srv::Trigger::Response::SharedPtr probe() {
        auto client = node->create_client<std_srvs::srv::Trigger>("/jaka_driver/probe_joint_feedback");
        if (!client->wait_for_service(2s)) return {};
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        if (!wait(future)) return {};
        return future.get();
    }
};
TEST_F(FeedbackServerTest, ServoExitFailureRetainsOwnershipUntilExplicitStop) {
    start(); servo_exit_error = -17;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(owner.load(), ControlOwner::kTrajectory);
    servo_exit_error = 0;
    EXPECT_EQ(server->request_stop(), 0);
    EXPECT_EQ(owner.load(), ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, AbortFailureRetainsOwnershipAfterCancel) {
    start(); abort_error = -17;
    EXPECT_EQ(run_goal(true), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(owner.load(), ControlOwner::kTrajectory);
    abort_error = 0;
    EXPECT_EQ(server->request_stop(), 0);
    EXPECT_EQ(owner.load(), ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, SuccessfulStopReplyWithoutStoppedReadbackRetainsOwnership) {
    start(); motion_stuck = true;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(owner.load(), ControlOwner::kTrajectory);
    motion_stuck = false;
    EXPECT_EQ(server->request_stop(), 0);
    EXPECT_EQ(owner.load(), ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, ExplicitStopRequiresThreeStoppedReadbacks) {
    start(); owner = ControlOwner::kTrajectory;
    EXPECT_EQ(server->request_stop(), 0);
    EXPECT_GE(motion_reads.load(), 3);
    EXPECT_EQ(owner.load(), ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, CompleteFiniteTrajectoryWithDualFeedback) {
    start(); EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_GT(actual_calls, 2); EXPECT_GT(servo_calls, 0); EXPECT_EQ(aborts, 0); EXPECT_FALSE(servo_on);
}
TEST_F(FeedbackServerTest, HostClockCancellationStopsAndReleasesOwner) {
    start(true, true);
    EXPECT_EQ(run_goal(true), rclcpp_action::ResultCode::CANCELED);
    EXPECT_GT(aborts, 0); EXPECT_FALSE(servo_on);
    EXPECT_EQ(owner, ControlOwner::kIdle);
    EXPECT_LT(servo_calls, 5);
}
TEST_F(FeedbackServerTest, HostClockCompletesCurveDespiteSdkOverhead) {
    start(true, true);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_NEAR(fake_position.jVal[0], .0005, 1e-9);
    ASSERT_GT(send_stamps.size(), 10U);
    EXPECT_LT(std::chrono::duration<double>(send_stamps.back()-send_stamps.front()).count(), .18);
}
TEST_F(FeedbackServerTest, FastSdkReturnHostClockDoesNotFloodFutureTargets) {
    start(true, true); fast_return = true;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_GE(send_stamps.size(), 19U);
    EXPECT_GE(std::chrono::duration<double>(send_stamps.back()-send_stamps.front()).count(), .143);
}
TEST_F(FeedbackServerTest, DelayedFirstSendStopsWithoutCatchUp) {
    start(true, true, .008); delayed_servo_call = 1;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(servo_calls, 1); EXPECT_GT(aborts, 0); EXPECT_FALSE(servo_on);
    EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, DelayedMidCurveSendStopsWithoutNextTarget) {
    start(true, true, .008); delayed_servo_call = 3;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(servo_calls, 3); EXPECT_GT(aborts, 0); EXPECT_FALSE(servo_on);
    EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, DelayedFeedbackStopsBeforeSendingCatchUpTarget) {
    start(true, true, .008); delayed_feedback_after_call = 1;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(servo_calls, 1); EXPECT_GT(aborts, 0); EXPECT_FALSE(servo_on);
    EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, PermittedDelayDoesNotCauseSubCycleBurst) {
    start(true, true); fast_return = true; delayed_servo_call = 3;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_GT(send_stamps.size(), 5U);
    for (size_t i = 1; i < send_stamps.size(); ++i)
        EXPECT_GE(std::chrono::duration<double>(send_stamps[i] - send_stamps[i-1]).count(), .0075);
}
TEST_F(FeedbackServerTest, UnsupportedInterfaceRejectsBeforeServoEnable) {
    start(); fail_initial = true;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(enables, 0); EXPECT_EQ(servo_calls, 0); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, StreamFailureAbortsAndExitsServo) {
    start(); fail_stream = true;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_GT(aborts, 0); EXPECT_FALSE(servo_on); EXPECT_EQ(servo_calls, 1);
}
TEST_F(FeedbackServerTest, DisabledDiagnosticsDoesNotReadServoFeedback) {
    start(false); fail_initial = true;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::SUCCEEDED); EXPECT_EQ(actual_calls, 0);
}
TEST_F(FeedbackServerTest, RejectsEdgFeedbackTimeoutBelowThreeCycles) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"trajectory_edg_feedback_timeout", 0.023}});
    node = std::make_shared<rclcpp::Node>("feedback_timeout_test", options);
    robot = std::make_unique<JAKAZuRobot>();
    EXPECT_THROW(
        server = std::make_shared<FollowJointTrajectoryServer>(
            node, *robot, logged_in, owner, mutex, "/fake_fjt"),
        std::invalid_argument);
    node.reset();
    robot.reset();
}
TEST_F(FeedbackServerTest, IdleProbeIsReadOnlyAndRejectsBusyOrUnready) {
    start(); auto result = probe(); ASSERT_TRUE(result); EXPECT_TRUE(result->success);
    EXPECT_EQ(enables, 0); EXPECT_EQ(servo_calls, 0); EXPECT_EQ(aborts, 0);
    const int reads = actual_calls;
    owner = ControlOwner::kNativeMotion;
    result = probe(); ASSERT_TRUE(result); EXPECT_FALSE(result->success); EXPECT_EQ(actual_calls, reads);
    owner = ControlOwner::kIdle; logged_in = false;
    result = probe(); ASSERT_TRUE(result); EXPECT_FALSE(result->success); EXPECT_EQ(actual_calls, reads);
    logged_in = true; in_position = false;
    result = probe(); ASSERT_TRUE(result); EXPECT_FALSE(result->success); EXPECT_EQ(actual_calls, reads);
    EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, IdleProbeExposesUnsupportedInterface) {
    start(); fail_initial = true;
    auto result = probe(); ASSERT_TRUE(result); EXPECT_FALSE(result->success);
    EXPECT_NE(result->message.find("servo_ret=-17"), std::string::npos);
    EXPECT_EQ(enables, 0); EXPECT_EQ(aborts, 0);
}
TEST_F(FeedbackServerTest, EdgCompletesWithoutBlockingTcpFeedbackAndCleansUp) {
    auto edg = std::make_shared<FakeEdgTransport>(); start(true, true, .008, edg);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_GT(edg->sends, 10); EXPECT_EQ(servo_calls, 0);
    EXPECT_EQ(tcp_reads_during_edg, 0); EXPECT_EQ(edg->ends, 1);
    EXPECT_FALSE(fake_edg_active); EXPECT_FALSE(servo_on); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, EdgInitializationFailureCleansUpBeforeAnyServoSend) {
    auto edg = std::make_shared<FakeEdgTransport>(); edg->begin_error = -17; start(true, true, .008, edg);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(edg->sends, 0); EXPECT_EQ(enables, 0); EXPECT_EQ(edg->ends, 1);
    EXPECT_FALSE(fake_edg_active); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, EdgMissingInitialFeedbackRejectsBeforeServoEnable) {
    auto edg = std::make_shared<FakeEdgTransport>(); edg->no_initial_feedback = true; start(true, true, .008, edg);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(edg->sends, 0); EXPECT_EQ(enables, 0); EXPECT_EQ(edg->ends, 1);
    EXPECT_FALSE(fake_edg_active);
}
TEST_F(FeedbackServerTest, EdgReadFailureStopsWithoutTcpFallback) {
    auto edg = std::make_shared<FakeEdgTransport>(); edg->read_error_after_send = 1; start(true, true, .008, edg);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(edg->sends, 1); EXPECT_EQ(tcp_reads_during_edg, 0); EXPECT_EQ(edg->ends, 1);
    EXPECT_FALSE(servo_on); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, EdgFrozenSuccessfulCacheReadsStopMotion) {
    auto edg = std::make_shared<FakeEdgTransport>(); edg->freeze_after_send = 2; start(true, true, .008, edg);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_GE(edg->sends, 2); EXPECT_LE(edg->sends, 6); EXPECT_EQ(edg->ends, 1);
    EXPECT_EQ(tcp_reads_during_edg, 0); EXPECT_FALSE(servo_on); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, EdgCancelStopsAndDisablesTransport) {
    auto edg = std::make_shared<FakeEdgTransport>(); start(true, true, .008, edg);
    EXPECT_EQ(run_goal(true), rclcpp_action::ResultCode::CANCELED);
    EXPECT_LE(edg->sends, 3); EXPECT_GT(aborts, 0); EXPECT_EQ(edg->ends, 1);
    EXPECT_FALSE(fake_edg_active); EXPECT_FALSE(servo_on); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, EdgCleanupFailureRetainsOwnershipUntilStopSucceeds) {
    auto edg = std::make_shared<FakeEdgTransport>(); edg->end_error = -17; start(true, true, .008, edg);
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_TRUE(fake_edg_active); EXPECT_EQ(owner, ControlOwner::kTrajectory);
    edg->end_error = 0;
    EXPECT_EQ(server->request_stop(), 0);
    EXPECT_FALSE(fake_edg_active); EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, EnableReplyFailureStillRequiresExit) {
    start(); servo_enable_error = -17; servo_exit_error = -17;
    EXPECT_EQ(run_goal(), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(enables.load(), 1);
    EXPECT_EQ(servo_calls.load(), 0);
    EXPECT_EQ(aborts.load(), 1);
    EXPECT_EQ(servo_off_calls.load(), 1);
    EXPECT_TRUE(servo_on.load());
    EXPECT_EQ(owner.load(), ControlOwner::kTrajectory);
    EXPECT_FALSE(try_acquire_control(owner, ControlOwner::kNativeMotion));
    // Only an explicit retry with successful exit plus full stopped evidence
    // closes the retained responsibility; it cannot replay a trajectory.
    servo_exit_error = 0;
    EXPECT_EQ(server->request_stop(), 0);
    EXPECT_EQ(aborts.load(), 2);
    EXPECT_EQ(servo_off_calls.load(), 2);
    EXPECT_EQ(servo_calls.load(), 0);
    EXPECT_FALSE(servo_on.load());
    EXPECT_EQ(owner.load(), ControlOwner::kIdle);
}
TEST_F(FeedbackServerTest, FailedAbortRetainsTrajectoryUntilExplicitStopRetry) {
    start(true, true); abort_error = -3;
    EXPECT_EQ(run_goal(true), rclcpp_action::ResultCode::ABORTED);
    EXPECT_EQ(owner.load(), ControlOwner::kTrajectory);
    const int sent = servo_calls.load();
    EXPECT_FALSE(try_acquire_control(owner, ControlOwner::kNativeMotion));
    abort_error = 0; EXPECT_EQ(server->request_stop(), 0);
    EXPECT_EQ(owner.load(), ControlOwner::kIdle); EXPECT_EQ(servo_calls, sent);
}
int main(int argc, char ** argv) {
    rclcpp::InitOptions options;
    options.set_domain_id(jaka::test::isolated_domain());
    rclcpp::init(argc, argv, options);
    ::testing::InitGoogleTest(&argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}

// SDK stop proof added in fourth-round ownership remediation.
errno_t JAKAZuRobot::drag_mode_enable(BOOL){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::enable_tool_drive(int){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_force_control(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_robot(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::get_tool_drive_state(int *,int *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *){ADD_FAILURE();return -1;}
