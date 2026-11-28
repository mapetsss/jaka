#include <gtest/gtest.h>
#include <vector>
#include "jaka_driver/manual_admittance_session.hpp"

namespace {
std::vector<std::string> calls;
int abort_error = 0, close_error = 0, fallback_error = 0, open_error = 0;
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_torque_sensor_mode(int * mode) {*mode = 1; return 0;}
errno_t JAKAZuRobot::enable_admittance_ctrl(int enable) {
  calls.push_back(enable ? "open" : "close"); return enable ? open_error : close_error;
}
errno_t JAKAZuRobot::motion_abort() {calls.push_back("abort"); return abort_error;}
errno_t JAKAZuRobot::disable_force_control() {calls.push_back("fallback"); return fallback_error;}

class ManualSessionTest : public ::testing::Test
{
protected:
  JAKAZuRobot robot;
  std::mutex mutex;
  std::atomic<bool> logged{true}, commanded{false};
  std::atomic<jaka_driver::ControlOwner> owner{jaka_driver::ControlOwner::kIdle};
  void SetUp() override {calls.clear(); abort_error = close_error = fallback_error = open_error = 0;}
  jaka_driver::ManualAdmittanceResult set(bool enabled) {
    return jaka_driver::set_manual_admittance(robot, mutex, logged, owner, commanded, enabled);
  }
};
TEST_F(ManualSessionTest, DoesNotAbortAnotherBackend)
{
  owner.store(jaka_driver::ControlOwner::kNativeCartesianMotion);
  EXPECT_FALSE(set(false).success); EXPECT_FALSE(set(true).success);
  EXPECT_TRUE(calls.empty());
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kNativeCartesianMotion);
}
TEST_F(ManualSessionTest, StopsQueueThenClosesModeBeforeReleasingLease)
{
  ASSERT_TRUE(set(true).success); EXPECT_TRUE(commanded.load());
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kCompliance);
  ASSERT_TRUE(set(false).success); EXPECT_FALSE(commanded.load());
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kIdle);
  EXPECT_EQ(calls, (std::vector<std::string>{"open", "abort", "fallback"}));
}
TEST_F(ManualSessionTest, FailedCloseKeepsLeaseAndAcknowledgedState)
{
  ASSERT_TRUE(set(true).success); fallback_error = -3;
  EXPECT_FALSE(set(false).success); EXPECT_TRUE(commanded.load());
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kCompliance);
  EXPECT_EQ(calls.back(), "fallback");
}
TEST_F(ManualSessionTest, FailedAbortKeepsLeaseEvenWhenModeClosed)
{
  ASSERT_TRUE(set(true).success); abort_error = -3;
  EXPECT_FALSE(set(false).success); EXPECT_FALSE(commanded.load());
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kCompliance);
  abort_error = 0; EXPECT_TRUE(set(false).success);
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kIdle);
}
TEST_F(ManualSessionTest, FailedOpenAndOfflineRequestDoNotClaimActiveState)
{
  open_error = -3; EXPECT_FALSE(set(true).success); EXPECT_FALSE(commanded.load());
  EXPECT_EQ(owner.load(), jaka_driver::ControlOwner::kCompliance);
  EXPECT_FALSE(set(true).success);
  calls.clear(); logged.store(false); EXPECT_FALSE(set(false).success);
  EXPECT_TRUE(calls.empty());
}

errno_t JAKAZuRobot::get_motion_status(MotionStatus *s){*s={};s->inpos=TRUE;return 0;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *s){*s=FALSE;return 0;}
errno_t JAKAZuRobot::servo_move_enable(BOOL){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::drag_mode_enable(BOOL){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::enable_tool_drive(int){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_robot(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::is_in_servomove(BOOL *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::get_tool_drive_state(int *,int *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple *){ADD_FAILURE();return -1;}
