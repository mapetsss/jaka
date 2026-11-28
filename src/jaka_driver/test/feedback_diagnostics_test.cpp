#include <gtest/gtest.h>
#include <cstdio>
#include <fstream>
#include <iterator>
#include "jaka_driver/feedback_diagnostics.hpp"
#include "jaka_driver/control_ownership.hpp"
using namespace jaka_driver;
namespace {
struct FakeRobot {
    int ordinary_code{0}, servo_code{0};
    std::vector<int> calls;
    int get_joint_position(JointValue * value) {
        calls.push_back(1);
        if (ordinary_code == 0) for (double & joint : value->jVal) joint = 0.5;
        return ordinary_code;
    }
    int get_actual_joint_position(JointValue * value) {
        calls.push_back(2);
        if (servo_code == 0) for (double & joint : value->jVal) joint = 0.4;
        return servo_code;
    }
};
}
TEST(FeedbackDiagnostics, SeparatesSourcesAndCallTimes) {
    FakeRobot robot;
    int tick = 0;
    auto pair = read_feedback_pair_locked(robot, [&] {
        return FeedbackClock::time_point(std::chrono::milliseconds(++tick));
    });
    EXPECT_TRUE(pair.valid());
    EXPECT_EQ(robot.calls, (std::vector<int>{1,2}));
    EXPECT_DOUBLE_EQ(pair.ordinary.joints.jVal[0], 0.5);
    EXPECT_DOUBLE_EQ(pair.servo.joints.jVal[0], 0.4);
    EXPECT_EQ(pair.ordinary.finished.time_since_epoch(), std::chrono::milliseconds(2));
    EXPECT_EQ(pair.servo.started.time_since_epoch(), std::chrono::milliseconds(3));
    EXPECT_EQ(pair.servo.finished.time_since_epoch(), std::chrono::milliseconds(4));
}
TEST(FeedbackDiagnostics, ServoFailureDoesNotFallBackToOrdinary) {
    FakeRobot robot;
    robot.servo_code = -7;
    auto pair = read_feedback_pair_locked(robot, [] { return FeedbackClock::now(); });
    EXPECT_FALSE(pair.valid());
    EXPECT_TRUE(pair.ordinary.valid());
    EXPECT_EQ(pair.servo.code, -7);
    EXPECT_TRUE(std::isnan(pair.servo.joints.jVal[0]));
}
TEST(FeedbackDiagnostics, OrdinaryFailureStillRecordsIndependentServoResult) {
    FakeRobot robot;
    robot.ordinary_code = -9;
    auto pair = read_feedback_pair_locked(robot, [] { return FeedbackClock::now(); });
    EXPECT_FALSE(pair.valid());
    EXPECT_EQ(pair.ordinary.code, -9);
    EXPECT_TRUE(pair.servo.valid());
}
TEST(FeedbackDiagnostics, SuccessCodeWithIncompleteOutputIsInvalid) {
    auto read = timed_feedback_read([](JointValue * value) {
        value->jVal[0] = 1.0;
        return 0;
    }, [] { return FeedbackClock::now(); });
    EXPECT_EQ(read.code, 0);
    EXPECT_FALSE(read.valid());
}
TEST(FeedbackDiagnostics, CsvRetainsFailedCallsAndAbsoluteTimes) {
    FakeRobot robot;
    robot.servo_code = 17;
    auto pair = read_feedback_pair_locked(robot, [] { return FeedbackClock::now(); });
    std::vector<FeedbackDiagnosticRow> rows;
    append_feedback_pair(rows, pair, "stream", 42);
    const std::string path = "/tmp/jaka_feedback_diagnostics_test.csv";
    ASSERT_TRUE(write_feedback_diagnostics(path, rows));
    std::ifstream file(path);
    std::string content((std::istreambuf_iterator<char>(file)), {});
    EXPECT_NE(content.find("started_steady_ns"), std::string::npos);
    EXPECT_NE(content.find("get_actual_joint_position,stream,42,"), std::string::npos);
    EXPECT_NE(content.find(",17,0,-1,nan,nan,nan,nan,nan,nan"), std::string::npos);
    std::remove(path.c_str());
    EXPECT_FALSE(write_feedback_diagnostics("/nonexistent_jaka_directory/result.csv", rows));
}
TEST(FeedbackDiagnostics, ProbeExcludesMotionOwners) {
    std::atomic<ControlOwner> owner{ControlOwner::kIdle};
    ASSERT_TRUE(try_acquire_control(owner, ControlOwner::kFeedbackDiagnostic));
    EXPECT_FALSE(try_acquire_control(owner, ControlOwner::kTrajectory));
    EXPECT_FALSE(try_acquire_control(owner, ControlOwner::kNativeMotion));
    release_control(owner, ControlOwner::kTrajectory);
    EXPECT_EQ(owner.load(), ControlOwner::kFeedbackDiagnostic);
    release_control(owner, ControlOwner::kFeedbackDiagnostic);
    EXPECT_TRUE(try_acquire_control(owner, ControlOwner::kTrajectory));
    EXPECT_FALSE(try_acquire_control(owner, ControlOwner::kFeedbackDiagnostic));
}
