#include "jaka_driver/guarded_position_session.hpp"
#include <gtest/gtest.h>
using jaka_driver::ControlOwner;
using jaka_driver::GuardedPositionSession;
namespace
{
class GuardTest : public testing::Test
{
protected:
  std::atomic<ControlOwner> owner{ControlOwner::kIdle};
  int aborts = 0;
  int64_t now = 1000000000;
  GuardedPositionSession s{owner,
                           [&]
                           {
                             ++aborts;
                             return 0;
                           },
                           [&] { return now; }};
  GuardedPositionSession::Service::Request r;
  GuardedPositionSession::Batch b;
  std::array<double, 6> w{};
  void SetUp() override
  {
    r.contact_threshold_n = .5;
    r.target_force_n = 1;
    r.compressive_force_sign = 1;
    r.guard_id = "guard";
    r.task_id = "task";
    r.revision = 1;
    r.mode_switch_confirmed = true;
    r.sensor_frame_confirmed = true;
    r.expected_tool_id = 2;
    r.maximum_press_depth_m = .02;
    r.maximum_lateral_displacement_m = .01;
    r.maximum_linear_displacement_m = .03;
    r.maximum_joint_displacement_rad = .1;
    r.timeout_s = 5;
    r.feedback_timeout_s = .2;
    r.maximum_feedback_gap_s = .3;
    r.maximum_down_distance_m = .02;
    r.down_speed_m_s = .001;
    r.down_acceleration_m_s2 = .01;
    r.return_speed_m_s = .002;
    r.return_acceleration_m_s2 = .02;
    r.position_tolerance_m = .0001;
    r.rotation_tolerance_rad = .001;
    r.release_force_threshold = .2;
    r.release_torque_threshold = .1;
    r.release_confirmation_duration_s = .02;
    r.release_timeout_s = 1;
    r.minimum_release_clearance_m = .001;
    r.maximum_sensor_wrench.fill(3);
    r.maximum_world_wrench.fill(3);
    b.host_id = "host";
    b.boot_id = "boot";
    b.reader_instance_id = "reader";
    b.feedback_source = "state_sdk";
    b.valid = b.mode_valid = b.joints_valid = b.tool_valid = b.sensor_health_available =
        b.sensor_healthy = b.robot_state_valid = b.robot_motion_allowed = b.robot_idle = true;
    b.tool_id = 2;
    b.user_frame_id = 0;
    b.torque_reference = 1;
    b.force_frame = 1;
    b.tcp_raw_mm_rad[2] = 5;
    for (const char *n : {"mode", "get_tcp_position", "get_joint_position", "get_ft_ctrl_frame",
                          "get_torque_ref_point", "get_torque_sensor_data", "get_tool_id",
                          "get_tool_data", "get_user_frame_id", "get_robot_status_simple",
                          "get_motion_status", "get_program_state", "is_in_drag_mode"})
      b.signal_names.push_back(n);
    next();
    r.origin = b;
    next();
  }
  void next()
  {
    now += 10000000;
    ++b.batch_id;
    b.start_monotonic_ns = now - 1000;
    b.end_monotonic_ns = now;
    b.signal_start_monotonic_ns.assign(b.signal_names.size(), b.start_monotonic_ns);
    b.signal_end_monotonic_ns.assign(b.signal_names.size(), b.end_monotonic_ns);
    b.signal_error_codes.assign(b.signal_names.size(), 0);
  }
  void start()
  {
    ASSERT_TRUE(s.start(r, b, w).success);
  }
  auto down(const std::string &id = "lin1")
  {
    auto target = b.tcp_raw_mm_rad;
    target[2] -= 2;
    return s.begin_motion("guard", 0, id, target, 1, 10, 1, .1, .001);
  }
  void stop()
  {
    ASSERT_TRUE(s.stop("guard").success);
    next();
    ASSERT_TRUE(s.observe(b, w).success);
  }
};
TEST_F(GuardTest, LeaseBlocksForeignOwnerAndRejectsFTOrUnknownHealth)
{
  start();
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
  EXPECT_FALSE(jaka_driver::try_acquire_control(owner, ControlOwner::kNativeMotion));
  next();
  b.force_enabled = true;
  EXPECT_FALSE(s.observe(b, w).success);
  EXPECT_EQ(s.id(), "guard");
  EXPECT_GT(aborts, 0);
}
TEST_F(GuardTest, RawSixAxisLimitAndUnhealthySensorRetainResponsibility)
{
  start();
  next();
  b.compensated_wrench_raw[4] = 4;
  EXPECT_FALSE(s.observe(b, w).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
  next();
  b.compensated_wrench_raw[4] = 0;
  b.sensor_health_available = false;
  EXPECT_FALSE(s.observe(b, w).success);
}
TEST_F(GuardTest, EachLinRetainsOwnerAndCommandCannotReplay)
{
  start();
  ASSERT_TRUE(down().success);
  b.tcp_raw_mm_rad[2] = 3;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  ASSERT_TRUE(s.end_motion("guard").success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
  EXPECT_FALSE(down().success);
  stop();
  auto target = r.origin.tcp_raw_mm_rad;
  EXPECT_TRUE(s.begin_motion("guard", 2, "return1", target, 2, 20, 1, .1, .001).success);
}
TEST_F(GuardTest, FaultBlocksPressAndExplicitReturnOnlyUsesOriginalP0)
{
  start();
  s.invalidate("lost command receipt");
  stop();
  EXPECT_FALSE(down("replaypress").success);
  auto target = b.tcp_raw_mm_rad;
  target[2] = 6;
  EXPECT_FALSE(s.begin_motion("guard", 2, "badreturn", target, 2, 20, 1, .1, .001).success);
  b.tcp_raw_mm_rad[2] = 3;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  target = r.origin.tcp_raw_mm_rad;
  EXPECT_TRUE(s.begin_motion("guard", 2, "recovery", target, 2, 20, 1, .1, .001).success);
}
TEST_F(GuardTest, CompleteNeedsIndependentStableLowWrenchAtOriginalOrigin)
{
  start();
  stop();
  EXPECT_FALSE(s.complete("guard", b, w).success);
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  next();
  EXPECT_TRUE(s.complete("guard", b, w).success);
  GuardedPositionSession::Service::Response out;
  s.fill(out);
  EXPECT_EQ(out.completed_guard_id, "guard");
  EXPECT_TRUE(out.completion_confirmed);
  EXPECT_EQ(owner, ControlOwner::kIdle);
}
TEST_F(GuardTest, FeedbackGapOrForeignReaderStopsEvenBetweenLinCommands)
{
  start();
  now += 400000000;
  next();
  EXPECT_FALSE(s.observe(b, w).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
  next();
  b.reader_instance_id = "foreign";
  EXPECT_FALSE(s.observe(b, w).success);
}
TEST_F(GuardTest, ExplicitStopPreventsLateSDKSubmission)
{
  start();
  ASSERT_TRUE(down().success);
  ASSERT_TRUE(s.stop("guard").success);
  EXPECT_FALSE(s.check_motion("guard", 0).success);
}
TEST_F(GuardTest, NewFaultDuringRecoveryStopsReturn)
{
  start();
  s.invalidate("previous fault");
  stop();
  b.tcp_raw_mm_rad[2] = 3;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  auto target = r.origin.tcp_raw_mm_rad;
  ASSERT_TRUE(s.begin_motion("guard", 2, "recovery", target, 2, 20, 1, .1, .001).success);
  s.invalidate("new collision");
  EXPECT_FALSE(s.check_motion("guard", 2).success);
}
TEST_F(GuardTest, EndpointWitnessesUseFirstDriverCrossingsAndFreezeStrokeBounds)
{
  start();
  ASSERT_TRUE(down().success);
  b.robot_idle = false;
  b.tcp_raw_mm_rad[2] = 4;
  w[2] = .6;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  const auto first_contact = b;
  b.tcp_raw_mm_rad[2] = 3.8;
  w[2] = .8;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  ASSERT_TRUE(s.register_endpoint("guard", true, b).success);
  b.tcp_raw_mm_rad[2] = 3;
  w[2] = 1;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  const auto first_target = b;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  ASSERT_TRUE(s.register_endpoint("guard", false, b).success);
  GuardedPositionSession::Service::Response state;
  s.fill(state);
  EXPECT_EQ(state.upper_witness, first_contact);
  EXPECT_EQ(state.lower_witness, first_target);
  EXPECT_DOUBLE_EQ(state.upper_world_wrench[2], .6);
  auto modified = b;
  modified.tcp_raw_mm_rad[2] = 100;
  EXPECT_FALSE(s.register_endpoint("guard", false, modified).success);
  EXPECT_FALSE(s.end_motion("guard").success);
  GuardedPositionSession::Service::Response settling;
  s.fill(settling);
  EXPECT_FALSE(settling.faulted);
  EXPECT_TRUE(settling.motion_active);
  b.robot_idle = true;
  stop();
  ASSERT_TRUE(s.end_motion("guard").success);
  auto target = first_contact.tcp_raw_mm_rad;
  ASSERT_TRUE(s.begin_motion("guard", 1, "up", target, 2, 20, 1, .1, .001).success);
  b.tcp_raw_mm_rad = target;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  ASSERT_TRUE(s.end_motion("guard").success);
  target[2] = 2.8;
  EXPECT_FALSE(s.begin_motion("guard", 0, "wrongdown", target, 1, 10, 1, .1, .001).success);
  target = first_target.tcp_raw_mm_rad;
  EXPECT_TRUE(s.begin_motion("guard", 0, "nextdown", target, 1, 10, 1, .1, .001).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
}
TEST_F(GuardTest, StaleOrFabricatedEndpointWitnessCannotTeachPosition)
{
  start();
  ASSERT_TRUE(down().success);
  auto fabricated = b;
  fabricated.tcp_raw_mm_rad[2] = 4;
  EXPECT_FALSE(s.register_endpoint("guard", true, fabricated).success);
  b.tcp_raw_mm_rad[2] = 4;
  w[2] = .6;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  now += 300000000;
  EXPECT_FALSE(s.register_endpoint("guard", true, b).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
}
TEST_F(GuardTest, ExpiredPressKeepsReadableEvidenceAndOnlyBoundedFinalRecovery)
{
  start();
  now += 6000000000LL;
  next();
  // A long observation gap first preserves responsibility as a physical fault.
  EXPECT_FALSE(s.observe(b, w).success);
  next();
  EXPECT_TRUE(s.observe(b, w).success);
  stop();
  EXPECT_FALSE(down("latepress").success);
  auto target = r.origin.tcp_raw_mm_rad;
  ASSERT_TRUE(s.begin_motion("guard", 2, "recovery", target, 2, 20, 1, .1, .001).success);
  next();
  EXPECT_TRUE(s.observe(b, w).success);
  EXPECT_TRUE(s.check_motion("guard", 2).success);
  now += 1100000000LL;
  next();
  EXPECT_FALSE(s.observe(b, w).success);
  next();
  EXPECT_TRUE(s.observe(b, w).success);
  EXPECT_FALSE(s.check_motion("guard", 2).success);
  stop();
  s.end_motion("guard");
  EXPECT_FALSE(s.begin_motion("guard", 2, "recoveryreplay", target, 2, 20, 1, .1, .001).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
}
TEST_F(GuardTest, UnloadUsesFullForceAndTorqueVectorNorms)
{
  w[0] = .15;
  w[1] = .15;
  EXPECT_FALSE(s.start(r, b, w).success);
  w.fill(0);
  start();
  stop();
  w[3] = .08;
  w[4] = .08;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  GuardedPositionSession::Service::Response state;
  s.fill(state);
  EXPECT_FALSE(state.unloaded);
  next();
  EXPECT_FALSE(s.complete("guard", b, w).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
}
TEST_F(GuardTest, PendingFirstCrossingsRemainVisibleAfterForceFallsBeforeRegistration)
{
  start();
  ASSERT_TRUE(down().success);
  b.robot_idle = false;
  b.tcp_raw_mm_rad[2] = 4;
  w[2] = .6;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  const auto first_contact = b;
  b.tcp_raw_mm_rad[2] = 3;
  w[2] = 1.1;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  const auto first_target = b;
  b.tcp_raw_mm_rad[2] = 2.8;
  w[2] = .4;
  next();
  ASSERT_TRUE(s.observe(b, w).success);
  const auto latest = b;
  GuardedPositionSession::Service::Response pending;
  s.fill(pending);
  EXPECT_FALSE(pending.upper_registered);
  EXPECT_FALSE(pending.lower_registered);
  EXPECT_EQ(pending.upper_witness, first_contact);
  EXPECT_EQ(pending.lower_witness, first_target);
  EXPECT_DOUBLE_EQ(pending.upper_world_wrench[2], .6);
  EXPECT_DOUBLE_EQ(pending.lower_world_wrench[2], 1.1);
  EXPECT_DOUBLE_EQ(pending.world_wrench[2], .4);
  ASSERT_TRUE(s.register_endpoint("guard", true, latest).success);
  ASSERT_TRUE(s.register_endpoint("guard", false, latest).success);
  GuardedPositionSession::Service::Response registered;
  s.fill(registered);
  EXPECT_TRUE(registered.upper_registered);
  EXPECT_TRUE(registered.lower_registered);
  EXPECT_EQ(registered.upper_witness, pending.upper_witness);
  EXPECT_EQ(registered.lower_witness, pending.lower_witness);
  EXPECT_EQ(registered.upper_world_wrench, pending.upper_world_wrench);
  EXPECT_EQ(registered.lower_world_wrench, pending.lower_world_wrench);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
}
TEST_F(GuardTest, GuardBoundsUseEffectiveSpeedAndAccelerationAtNonUnitRapidRate)
{
  start();
  auto target = b.tcp_raw_mm_rad;
  target[2] -= 2;
  EXPECT_FALSE(s.begin_motion("guard", 0, "too_fast", target, 2.1, 20, .5, .1, .001).success);
  EXPECT_FALSE(s.begin_motion("guard", 0, "too_much_accel", target, 2, 21, .5, .1, .001).success);
  EXPECT_TRUE(s.begin_motion("guard", 0, "compensated", target, 2, 20, .5, .1, .001).success);
  EXPECT_EQ(owner, ControlOwner::kGuardedPosition);
}
} // namespace
