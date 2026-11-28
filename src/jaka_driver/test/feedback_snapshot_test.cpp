#include <gtest/gtest.h>
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/robot_state_evidence.hpp"
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <thread>
#include <sstream>
#include "rcutils/logging.h"
#include "rcl/time.h"
#include "jaka_driver/feedback_snapshot.hpp"
#include "jaka_driver/feedback_dispatcher.hpp"
#include <condition_variable>
#include <functional>

namespace {
int joint_reads = 0;
int joint_error = 0;
int estop_error = 0;
int drag_error = 0, status_error = 0, program_error = 0;
int wrench_error = 0, sensor_status=0, sensor_error_code=0;
int user_frame = 2, force_frame = 0, torque_reference = 1, frame_error = 0;
bool change_frame_during_wrench = false;
int tool_data_error = 0, tool_data_delay_ms = 0;
std::function<void()> tool_data_gate;
CartesianPose actual_pose{};
FTxyz source_wrench{};
BOOL estop = FALSE;
MotionStatus motion_status{};
RobotStatus_simple robot_status{};
ProgramState program_state = PROGRAM_IDLE;
BOOL drag_mode = FALSE;
std::vector<std::string> captured_logs;
rcl_clock_t * simulated_clock = nullptr;
int64_t simulated_now_ns = 1000000000, motion_advance_ns = 0, tool_advance_ns = 0;
void advance_simulated_clock(int64_t delta) {
  if (simulated_clock) {
    simulated_now_ns += delta;
    if (rcl_set_ros_time_override(simulated_clock, simulated_now_ns) != RCL_RET_OK)
      throw std::runtime_error("simulated clock update failed");
  }
}
class SimulatedClock {
public:
  rclcpp::Clock clock{RCL_ROS_TIME};
  SimulatedClock() {
    simulated_clock = clock.get_clock_handle();
    if (rcl_enable_ros_time_override(simulated_clock) != RCL_RET_OK)
      throw std::runtime_error("simulated clock enable failed");
    advance_simulated_clock(0);
  }
  ~SimulatedClock() {simulated_clock = nullptr;}
};

void capture_log(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  char buffer[4096];
  va_list copied_args;
  va_copy(copied_args, *args);
  std::vsnprintf(buffer, sizeof(buffer), format, copied_args);
  va_end(copied_args);
  captured_logs.emplace_back(buffer);
}

class ScopedLogCapture
{
public:
  ScopedLogCapture()
  {
    if (rcutils_logging_initialize() != RCUTILS_RET_OK) {
      throw std::runtime_error("logging initialization failed");
    }
    old_handler_ = rcutils_logging_get_output_handler();
    old_level_ = rcutils_logging_get_logger_level("jaka_feedback");
    if (rcutils_logging_set_logger_level("jaka_feedback", RCUTILS_LOG_SEVERITY_INFO) !=
      RCUTILS_RET_OK)
    {
      throw std::runtime_error("logging level setup failed");
    }
    captured_logs.clear();
    rcutils_logging_set_output_handler(capture_log);
  }

  ~ScopedLogCapture()
  {
    rcutils_logging_set_output_handler(old_handler_);
    const auto result = rcutils_logging_set_logger_level("jaka_feedback", old_level_);
    (void)result;
  }

private:
  rcutils_logging_output_handler_t old_handler_;
  int old_level_;
};
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_joint_position(JointValue * value) {
  ++joint_reads; *value = {}; value->jVal[0] = 0.3; return joint_error;
}
errno_t JAKAZuRobot::get_tcp_position(CartesianPose * value) {
  *value = actual_pose; return 0;
}
errno_t JAKAZuRobot::get_user_frame_id(int * value) {*value = user_frame; return 0;}
errno_t JAKAZuRobot::is_in_pos(BOOL * value) {*value = TRUE; return 0;}
errno_t JAKAZuRobot::is_in_collision(BOOL * value) {*value = FALSE; return 0;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL * value) {*value = drag_mode; return drag_error;}
errno_t JAKAZuRobot::is_in_estop(BOOL * value) {*value = estop; return estop_error;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus * value) {
  advance_simulated_clock(motion_advance_ns);
  *value = motion_status; value->isInEstop = estop; return estop_error;
}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * value) {
  *value = robot_status; return status_error;
}
errno_t JAKAZuRobot::get_program_state(ProgramState * value) {
  *value = program_state; return program_error;
}
errno_t JAKAZuRobot::get_torque_sensor_data(int, TorqSensorData * value) {
  *value = {}; value->status=sensor_status;value->errorCode=sensor_error_code;value->data = source_wrench;
  if (change_frame_during_wrench) force_frame = 1;
  return wrench_error;
}

class FeedbackSnapshotTest : public ::testing::Test
{
protected:
  void SetUp() override {
    simulated_clock = nullptr; simulated_now_ns = 1000000000;
    motion_advance_ns = tool_advance_ns = 0;
    sensor_status=sensor_error_code=0;
    joint_reads = joint_error = estop_error = wrench_error = 0; estop = FALSE;
    drag_error = status_error = program_error = 0;
    motion_status = {}; motion_status.inpos = TRUE;
    robot_status = {}; robot_status.powered_on = TRUE; robot_status.enabled = TRUE;
    program_state = PROGRAM_IDLE; drag_mode = FALSE;
    user_frame = 2; force_frame = 0; torque_reference = 1; frame_error = 0;
    change_frame_during_wrench = false;
    tool_data_error = tool_data_delay_ms = 0;
    tool_data_gate = {};
    actual_pose = {}; actual_pose.tran.x = 120;
    source_wrench = {}; source_wrench.fz = 2;
  }
  JAKAZuRobot robot;
  rclcpp::Clock clock;
};
TEST_F(FeedbackSnapshotTest, ObservationPreservesUnknownAndRawSensorFaultDomains)
{
 sensor_status=73;
 auto unknown=jaka_driver::collect_feedback(robot,clock,3,"Link_06");
 ASSERT_TRUE(unknown.wrench);EXPECT_FALSE(unknown.sensor_health.available);
 EXPECT_FALSE(unknown.sensor_health.healthy);EXPECT_EQ(unknown.sensor_health.status,73);
 sensor_error_code=812;
 auto fault=jaka_driver::collect_feedback(robot,clock,3,"Link_06",false,.2,{73});
 ASSERT_TRUE(fault.wrench);EXPECT_TRUE(fault.sensor_health.available);
 EXPECT_FALSE(fault.sensor_health.healthy);EXPECT_EQ(fault.sensor_health.error_code,812);
 EXPECT_EQ(fault.reads[static_cast<std::size_t>(jaka_driver::FeedbackRead::kWrench)]->sdk_return_code,0);
 sensor_error_code=0;
 auto healthy=jaka_driver::collect_feedback(robot,clock,3,"Link_06",false,.2,{73});
 EXPECT_TRUE(healthy.sensor_health.available);EXPECT_TRUE(healthy.sensor_health.healthy);
 wrench_error=-3;
 auto failed=jaka_driver::collect_feedback(robot,clock,3,"Link_06",false,.2,{73});
 EXPECT_FALSE(failed.wrench);EXPECT_FALSE(failed.sensor_health.available);EXPECT_FALSE(failed.sensor_health.healthy);
 EXPECT_EQ(failed.sensor_health.status,73);EXPECT_NE(failed.sensor_health.reason.find("-3"),std::string::npos);
 auto timing=jaka_driver::feedback_timing_json(fault,0,0,0,0);
 EXPECT_EQ(timing["sensor_health"]["sensor_status"].asInt(),73);
 EXPECT_EQ(timing["sensor_health"]["sensor_error_code"].asInt(),812);
}
TEST_F(FeedbackSnapshotTest, ReadsJointsOnceAndPreservesFramesAndUnits)
{
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  EXPECT_EQ(joint_reads, 1);
  ASSERT_TRUE(sample.joints); EXPECT_DOUBLE_EQ(sample.joints->position[0], 0.3);
  ASSERT_TRUE(sample.tool); EXPECT_DOUBLE_EQ(sample.tool->twist.linear.x, 120);
  EXPECT_EQ(sample.tool->header.frame_id, "jaka_user_frame_2");
  ASSERT_TRUE(sample.wrench); EXPECT_EQ(sample.wrench->header.frame_id, "Link_06");
  EXPECT_DOUBLE_EQ(sample.wrench->wrench.force.z, 2);
  ASSERT_TRUE(sample.robot_state); EXPECT_EQ(sample.robot_state->motion_state, 0);
}
TEST_F(FeedbackSnapshotTest, FailedSafetyReadCannotPublishIdleState)
{
  estop_error = -3;
  ScopedLogCapture capture;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  EXPECT_FALSE(sample.robot_state); EXPECT_TRUE(sample.joints); EXPECT_TRUE(sample.wrench);
  EXPECT_TRUE(captured_logs.empty());
  jaka_driver::log_feedback_robot_state(sample);
  ASSERT_EQ(captured_logs.size(),1U);
  EXPECT_NE(captured_logs.front().find("official_symbol=ERR_COMMUNICATION_ERR"),std::string::npos);
}
TEST_F(FeedbackSnapshotTest, FailedReadsDoNotReplayPreviousSamples)
{
  ASSERT_TRUE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").wrench);
  wrench_error = -3;
  EXPECT_FALSE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").wrench);
  joint_error = -3;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  EXPECT_EQ(sample.joint_error, -3); EXPECT_FALSE(sample.joints);
  EXPECT_FALSE(sample.robot_state); EXPECT_FALSE(sample.wrench);
}
TEST_F(FeedbackSnapshotTest, EmergencyStopRemainsVisible)
{
  estop = TRUE;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  ASSERT_TRUE(sample.robot_state); EXPECT_EQ(sample.robot_state->motion_state, 2);
}
TEST_F(FeedbackSnapshotTest, QueueAndSafetyFlagsCannotPublishIdle)
{
  motion_status.queue = 1;
  EXPECT_NE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 0);
  motion_status.queue = 0; motion_status.active_queue = 1;
  EXPECT_NE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 0);
  motion_status.active_queue = 0; motion_status.isInCollision = TRUE;
  const auto collision = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  EXPECT_EQ(collision.robot_state->collision_state, 1);
  EXPECT_NE(collision.robot_state->motion_state, 0);
  motion_status.isInCollision = FALSE; motion_status.isOnLimit = TRUE;
  EXPECT_EQ(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 4);
}

TEST_F(FeedbackSnapshotTest, UnavailableTcpPausedFieldDoesNotReplaceStoppedIdleEvidence)
{
  motion_status.paused = TRUE;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  ASSERT_TRUE(sample.robot_state);
  EXPECT_EQ(sample.robot_state->motion_state, 0);
  EXPECT_EQ(sample.robot_state->power_state, 1);
  EXPECT_EQ(sample.robot_state->servo_state, 1);
  EXPECT_EQ(sample.robot_state->collision_state, 0);
}

TEST_F(FeedbackSnapshotTest, PausedProgramAlwaysBlocksIdleWithEitherMotionPausedValue)
{
  program_state = PROGRAM_PAUSED;
  for (const auto paused : {FALSE, TRUE}) {
    motion_status.paused = paused;
    const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
    ASSERT_TRUE(sample.robot_state);
    EXPECT_EQ(sample.robot_state->motion_state, 1);
  }
}

TEST_F(FeedbackSnapshotTest, UnavailableTcpPausedFieldCannotClassifyBusyMotionAsPaused)
{
  // The deployed TCP SDK leaves this field unfilled. Include the real raw
  // value and ordinary BOOL values; none is evidence of a paused program.
  for (const auto raw_paused : {FALSE, TRUE, 24357, -1}) {
    motion_status.paused = raw_paused;
    for (const auto program : {PROGRAM_IDLE, PROGRAM_RUNNING}) {
      program_state = program;
      motion_status.inpos = FALSE;
      const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
      ASSERT_TRUE(sample.robot_state);
      EXPECT_EQ(sample.robot_state->motion_state, 3);
    }
    program_state = PROGRAM_PAUSED;
    const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
    ASSERT_TRUE(sample.robot_state);
    EXPECT_EQ(sample.robot_state->motion_state, 1);
  }
}

TEST_F(FeedbackSnapshotTest, UnavailableTcpPausedFieldCannotHideNonIdleProgram)
{
  motion_status.paused = TRUE;
  for (const auto program : {PROGRAM_RUNNING, static_cast<ProgramState>(99)}) {
    program_state = program;
    const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
    ASSERT_TRUE(sample.robot_state);
    EXPECT_NE(sample.robot_state->motion_state, 0);
  }
}

TEST_F(FeedbackSnapshotTest, UnavailableTcpPausedFieldCannotHideOutstandingQueuesOrIncompleteMotion)
{
  motion_status.paused = TRUE;
  for (const auto value : {-1, 1}) {
    motion_status.queue = value;
    EXPECT_NE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 0);
    motion_status.queue = 0;
    motion_status.active_queue = value;
    EXPECT_NE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 0);
    motion_status.active_queue = 0;
  }
  motion_status.inpos = FALSE;
  EXPECT_NE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 0);
}

TEST_F(FeedbackSnapshotTest, UnavailableTcpPausedFieldCannotHideDragOrSafetyFaults)
{
  motion_status.paused = TRUE;
  drag_mode = TRUE;
  EXPECT_NE(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 0);
  drag_mode = FALSE;
  motion_status.isInCollision = TRUE;
  const auto collision = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  ASSERT_TRUE(collision.robot_state);
  EXPECT_NE(collision.robot_state->motion_state, 0);
  EXPECT_EQ(collision.robot_state->collision_state, 1);
  motion_status.isInCollision = FALSE;
  estop = TRUE;
  EXPECT_EQ(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 2);
  estop = FALSE;
  motion_status.isOnLimit = TRUE;
  EXPECT_EQ(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 4);
  motion_status.isOnLimit = FALSE;
  robot_status.errcode = 1234;
  EXPECT_EQ(jaka_driver::collect_feedback(robot, clock, 3, "Link_06").robot_state->motion_state, 4);
}

TEST_F(FeedbackSnapshotTest, UnavailableTcpPausedFieldDoesNotHidePowerOrEnableState)
{
  motion_status.paused = TRUE;
  robot_status.powered_on = FALSE;
  const auto power_off = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  ASSERT_TRUE(power_off.robot_state);
  EXPECT_EQ(power_off.robot_state->power_state, 0);
  robot_status.powered_on = TRUE;
  robot_status.enabled = FALSE;
  const auto disabled = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  ASSERT_TRUE(disabled.robot_state);
  EXPECT_EQ(disabled.robot_state->servo_state, 0);
}

TEST_F(FeedbackSnapshotTest, EveryFailedSafetyReadSuppressesSnapshotWithUnavailableTcpPaused)
{
  motion_status.paused = TRUE;
  for (int * error : {&estop_error, &drag_error, &status_error, &program_error}) {
    *error = -3;
    const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
    EXPECT_EQ(sample.robot_state_error, -3);
    EXPECT_FALSE(sample.robot_state);
    *error = 0;
  }
}

TEST_F(FeedbackSnapshotTest, RawStateLogPreservesEverySdkFieldAndCompleteControllerMessage)
{
  motion_status.motion_line = 11; motion_status.motion_line_sdk = 12;
  motion_status.err_add_line = TRUE; motion_status.queue = 2;
  motion_status.active_queue = 3; motion_status.queue_full = TRUE;
  motion_status.paused = TRUE; motion_status.isOnLimit = TRUE;
  motion_status.isInCollision = TRUE; estop = TRUE;
  program_state = PROGRAM_PAUSED; drag_mode = TRUE;
  robot_status.errcode = 4321; robot_status.powered_on = FALSE; robot_status.enabled = FALSE;
  const std::string controller_message = "controller detail\nsecond line without truncation";
  std::memcpy(robot_status.errmsg, controller_message.data(), controller_message.size());
  ScopedLogCapture capture;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06");
  ASSERT_TRUE(sample.robot_state);
  for(const auto &text:captured_logs)EXPECT_EQ(text.find("JAKA_RAW_ROBOT_STATE"),std::string::npos);
  jaka_driver::log_feedback_robot_state(sample);
  std::string raw;
  for (const auto & text : captured_logs) {
    if (text.find("JAKA_RAW_ROBOT_STATE") != std::string::npos) raw = text;
  }
  for (const auto * field : {"motion_line=11", "motion_line_sdk=12", "inpos=1",
      "err_add_line=1", "queue=2", "active_queue=3", "queue_full=1", "paused=1",
      "paused_available=0",
      "isOnLimit=1", "isInEstop=1", "isInCollision=1", "program_state=2", "drag=1",
      "status_errcode=4321", "powered_on=0", "enabled=0", "motion_state=2"})
  {
    EXPECT_NE(raw.find(field), std::string::npos) << field << ": " << raw;
  }
  EXPECT_NE(raw.find("status_errmsg=" + controller_message), std::string::npos);
}

TEST_F(FeedbackSnapshotTest, RawStateLogBoundsUnterminatedControllerMessage)
{
  std::memset(robot_status.errmsg, 'x', sizeof(robot_status.errmsg));
  ScopedLogCapture capture;
  jaka_driver::log_feedback_robot_state(jaka_driver::collect_feedback(robot, clock, 3, "Link_06"));
  ASSERT_EQ(captured_logs.size(), 1U);
  EXPECT_NE(captured_logs[0].find("status_errmsg_length=200"), std::string::npos);
  EXPECT_NE(captured_logs[0].find("status_errmsg=" + std::string(200, 'x')), std::string::npos);
}

TEST_F(FeedbackSnapshotTest, RawStateIsNotLoggedForIncompleteSafetyRead)
{
  ScopedLogCapture capture;
  program_error = -3;
  jaka_driver::log_feedback_robot_state(jaka_driver::collect_feedback(robot, clock, 3, "Link_06"));
  for (const auto & text : captured_logs) {
    EXPECT_EQ(text.find("JAKA_RAW_ROBOT_STATE"), std::string::npos);
  }
}

TEST_F(FeedbackSnapshotTest, CabinetWorldWrenchIsNotRotatedAgain)
{
  user_frame=0; force_frame=1; actual_pose.rpy.rx=std::acos(-1.0);
  source_wrench.fz=10; source_wrench.tx=.1;
  const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  ASSERT_TRUE(sample.world_wrench);
  EXPECT_EQ(sample.wrench->header.frame_id,"massage_tool_tip_world_aligned");
  EXPECT_DOUBLE_EQ(sample.world_wrench->wrench.force.z,10);
  EXPECT_DOUBLE_EQ(sample.world_wrench->wrench.torque.x,.1);
}
TEST_F(FeedbackSnapshotTest, CabinetToolWrenchUsesActualToolOrientation)
{
  user_frame=0; actual_pose.rpy.rz=std::acos(-1.0)/2;
  source_wrench={};source_wrench.fx=2;source_wrench.tx=.1;
  const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  ASSERT_TRUE(sample.world_wrench);
  EXPECT_EQ(sample.wrench->header.frame_id,"massage_tool_tip");
  EXPECT_NEAR(sample.world_wrench->wrench.force.x,0,1e-12);
  EXPECT_NEAR(sample.world_wrench->wrench.force.y,2,1e-12);
  EXPECT_NEAR(sample.world_wrench->wrench.torque.y,.1,1e-12);
}
TEST_F(FeedbackSnapshotTest, UncalibratedSensorCentreDoesNotPublishTcpMoment)
{
  user_frame=0;torque_reference=0;
  const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_TRUE(sample.wrench);EXPECT_FALSE(sample.world_wrench);
}
TEST_F(FeedbackSnapshotTest, ChangingOrUnknownForceFrameSuppressesWorldSample)
{
  user_frame=0;change_frame_during_wrench=true;
  EXPECT_FALSE(jaka_driver::collect_feedback(robot,clock,3,"Link_06",true).world_wrench);
  change_frame_during_wrench=false;frame_error=-3;
  EXPECT_FALSE(jaka_driver::collect_feedback(robot,clock,3,"Link_06",true).world_wrench);
}
TEST_F(FeedbackSnapshotTest, ConfirmationAndCompensatedDataRemainRequired)
{
  user_frame=0;
  EXPECT_FALSE(jaka_driver::collect_feedback(robot,clock,3,"Link_06",false).world_wrench);
  EXPECT_FALSE(jaka_driver::collect_feedback(robot,clock,2,"Link_06",true).world_wrench);
}

errno_t JAKAZuRobot::get_torque_ref_point(int * value) {*value=torque_reference;return 0;}
errno_t JAKAZuRobot::get_ft_ctrl_frame(FTFrameType * value) {*value=static_cast<FTFrameType>(force_frame);return frame_error;}
errno_t JAKAZuRobot::get_tool_id(int * value) {*value=1;return 0;}
errno_t JAKAZuRobot::get_tool_data(int,CartesianPose * value) {
  if (tool_data_gate) tool_data_gate();
  advance_simulated_clock(tool_advance_ns);
  std::this_thread::sleep_for(std::chrono::milliseconds(tool_data_delay_ms));
  *value={};value->tran.z=50;return tool_data_error;
}

TEST_F(FeedbackSnapshotTest, StructuredControllerDiagnosticKeepsRawCodeAndText) {
 robot_status.errcode=983151;
 std::snprintf(robot_status.errmsg,sizeof(robot_status.errmsg),"old function called SET_COMPLIANCE_ENABLE");
 const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06");
 EXPECT_TRUE(sample.diagnostic.valid);EXPECT_EQ(sample.diagnostic.sdk_read_error,0);
 EXPECT_EQ(sample.diagnostic.controller_code,983151);
 EXPECT_EQ(sample.diagnostic.controller_text,"old function called SET_COMPLIANCE_ENABLE");
 EXPECT_GT(sample.diagnostic.read_monotonic_ns,0);EXPECT_EQ(sample.robot_state->motion_state,4);
 status_error=-8;
 const auto failed=jaka_driver::collect_feedback(robot,clock,3,"Link_06");
 EXPECT_FALSE(failed.diagnostic.valid);EXPECT_EQ(failed.diagnostic.sdk_read_error,-8);
 EXPECT_FALSE(failed.robot_state); // No raw controller code is fabricated from SDK failure.
}

TEST_F(FeedbackSnapshotTest, ProgramReadFailurePreservesPreviouslyReadControllerDiagnostic) {
 robot_status.errcode=983151;program_error=-9;
 std::snprintf(robot_status.errmsg,sizeof(robot_status.errmsg),"old function called");
 const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06");
 EXPECT_FALSE(sample.robot_state);EXPECT_FALSE(sample.diagnostic.valid);
 EXPECT_TRUE(sample.diagnostic.controller_status_valid);
 EXPECT_EQ(sample.diagnostic.controller_code,983151);EXPECT_EQ(sample.diagnostic.sdk_read_error,-9);
}

TEST_F(FeedbackSnapshotTest, TimingsCoverAllFourteenSdkCallsInActualOrder)
{
  user_frame = 0;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06", true);
  ASSERT_TRUE(sample.world_wrench);
  int64_t previous_end = 0;
  for (const auto index : {3, 4, 5, 6, 1, 2, 8, 9, 7, 10, 11, 12, 13, 0}) {
    ASSERT_TRUE(sample.reads[index]) << index;
    const auto & read = *sample.reads[index];
    EXPECT_GE(read.start_monotonic_ns, previous_end);
    EXPECT_GE(read.end_monotonic_ns, read.start_monotonic_ns);
    EXPECT_EQ(read.sdk_return_code, 0);
    previous_end = read.end_monotonic_ns;
  }
}

TEST_F(FeedbackSnapshotTest, FailedSafetyReadDoesNotInventSkippedProgramRead)
{
  user_frame=0; status_error=-3;
  const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  ASSERT_TRUE(sample.reads[5]);
  EXPECT_EQ(sample.reads[5]->sdk_return_code,-3);
  const auto timing=jaka_driver::feedback_timing_json(sample,0,0,0,0);
  const auto &skipped=timing["reads"][6];
  EXPECT_FALSE(skipped["attempted"].asBool());
  EXPECT_TRUE(skipped["sdk_return_code"].isNull());
  EXPECT_TRUE(skipped["duration_ms"].isNull());
  EXPECT_TRUE(skipped["start_monotonic_ns"].isNull());
  EXPECT_TRUE(skipped["end_monotonic_ns"].isNull());
  EXPECT_TRUE(sample.joints); EXPECT_FALSE(sample.robot_state);
}

TEST_F(FeedbackSnapshotTest, LateJointFailureSuppressesOutputsAndRetainsAttemptedReadEvidence)
{
  user_frame=0; joint_error=-3;
  const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_EQ(joint_reads,1);
  for(const auto &read:sample.reads) EXPECT_TRUE(read);
  EXPECT_EQ(sample.reads[0]->sdk_return_code,-3);
  EXPECT_FALSE(sample.joints); EXPECT_FALSE(sample.tool); EXPECT_FALSE(sample.robot_state);
  EXPECT_FALSE(sample.wrench); EXPECT_FALSE(sample.world_wrench);
  EXPECT_FALSE(sample.diagnostic.valid); EXPECT_EQ(sample.diagnostic.sdk_read_error,-3);
  EXPECT_EQ(sample.world_wrench_reason,"joint_read_failed");
}

TEST_F(FeedbackSnapshotTest, PriorStatusAndToolLatencyCannotAgeTheNewJointRead)
{
  user_frame=0; motion_advance_ns=1000000000; tool_advance_ns=75000000;
  SimulatedClock simulated;
  const auto sample=jaka_driver::collect_feedback(robot,simulated.clock,3,"Link_06",true);
  ASSERT_TRUE(sample.joints); ASSERT_TRUE(sample.world_wrench);
  EXPECT_EQ(joint_reads,1);
  EXPECT_EQ(rclcpp::Time(sample.joints->header.stamp).nanoseconds(),2075000000);
  // Source time must come from the late actual read, never a restamp of old joints.
  EXPECT_GE(sample.reads[0]->start_monotonic_ns,sample.reads[13]->end_monotonic_ns);
  EXPECT_EQ(rclcpp::Time(sample.tool->header.stamp).nanoseconds(),2000000000);
  EXPECT_DOUBLE_EQ(*sample.world_wrench_geometry_age_s,.075);
}

TEST_F(FeedbackSnapshotTest, FailedGeometryReadRetainsNativeDataAndFailureTiming)
{
  user_frame = 0;
  frame_error = -8;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06", true);
  ASSERT_TRUE(sample.reads[8]);
  EXPECT_EQ(sample.reads[8]->sdk_return_code, -8);
  EXPECT_FALSE(sample.reads[9]);
  ASSERT_TRUE(sample.reads[7]);
  EXPECT_TRUE(sample.wrench);
  EXPECT_FALSE(sample.world_wrench);
  for (const auto index : {10, 11, 12, 13}) EXPECT_FALSE(sample.reads[index]);
}

TEST_F(FeedbackSnapshotTest, SlowPostGeometryFailureIsTimedWithoutInventingLaterReads)
{
  user_frame = 0;
  tool_data_delay_ms = 5;
  tool_data_error = -9;
  const auto sample = jaka_driver::collect_feedback(robot, clock, 3, "Link_06", true);
  ASSERT_TRUE(sample.reads[11]);
  EXPECT_GE(sample.reads[11]->duration_ms(), 5.0);
  EXPECT_EQ(sample.reads[11]->sdk_return_code, -9);
  EXPECT_FALSE(sample.reads[12]);
  EXPECT_FALSE(sample.reads[13]);
  EXPECT_TRUE(sample.wrench);
  EXPECT_FALSE(sample.world_wrench);
  tool_data_error = tool_data_delay_ms = 0;
  const auto next = jaka_driver::collect_feedback(robot, clock, 3, "Link_06", false);
  for (const auto index : {8, 9, 10, 11, 12, 13}) EXPECT_FALSE(next.reads[index]);
}

TEST_F(FeedbackSnapshotTest, TimingJsonSeparatesHostLockSdkAndRemainingWork)
{
  jaka_driver::FeedbackSnapshot sample;
  sample.reads[0] = jaka_driver::FeedbackReadTiming{2000000, 5000000, 0};
  sample.reads[8] = jaka_driver::FeedbackReadTiming{6000000, 10000000, -3};
  const auto timing = jaka_driver::feedback_timing_json(sample, 1000000, 2000000, 12000000, 16000000);
  EXPECT_EQ(timing["clock"].asString(), "host_steady");
  EXPECT_FALSE(timing["hardware_sample_time_known"].asBool());
  EXPECT_DOUBLE_EQ(timing["lock_wait_ms"].asDouble(), 1.0);
  EXPECT_DOUBLE_EQ(timing["collection_ms"].asDouble(), 10.0);
  EXPECT_DOUBLE_EQ(timing["sdk_wrappers_ms"].asDouble(), 7.0);
  EXPECT_DOUBLE_EQ(timing["other_collection_ms"].asDouble(), 3.0);
  EXPECT_DOUBLE_EQ(timing["post_collection_ms"].asDouble(), 4.0);
  EXPECT_EQ(timing["reads"][8]["name"].asString(), "get_ft_ctrl_frame_before");
  EXPECT_EQ(timing["reads"][8]["sdk_return_code"].asInt(), -3);
  Json::StreamWriterBuilder writer;
  Json::Value parsed;
  Json::CharReaderBuilder reader;
  std::string error;
  const auto encoded = Json::writeString(writer, timing);
  std::istringstream stream(encoded);
  ASSERT_TRUE(Json::parseFromStream(reader, stream, &parsed, &error)) << error;
  EXPECT_EQ(parsed, timing);
}


TEST_F(FeedbackSnapshotTest, StatusLatencyDoesNotAgeTheLaterTcpForcePair)
{
  user_frame=0; motion_advance_ns=1000000000;
  SimulatedClock simulated;
  const auto sample=jaka_driver::collect_feedback(robot,simulated.clock,3,"Link_06",true);
  ASSERT_TRUE(sample.world_wrench);
  EXPECT_EQ(sample.world_wrench_reason,"available");
  ASSERT_TRUE(sample.world_wrench_geometry_age_s);
  EXPECT_DOUBLE_EQ(*sample.world_wrench_geometry_age_s,0.0);
  EXPECT_EQ(sample.tool->header.stamp.sec,2);
  EXPECT_TRUE(sample.robot_state);
  // This is a deterministic observation-order test, not a latency performance claim.
  EXPECT_LE(sample.reads[6]->end_monotonic_ns,sample.reads[1]->start_monotonic_ns);
}

TEST_F(FeedbackSnapshotTest, SlowGeometryRetainsNativeAndReportsOmission)
{
  user_frame=0; tool_advance_ns=201000000;
  SimulatedClock simulated;
  const auto sample=jaka_driver::collect_feedback(robot,simulated.clock,3,"Link_06",true);
  ASSERT_TRUE(sample.wrench); EXPECT_DOUBLE_EQ(sample.wrench->wrench.force.z,2);
  EXPECT_FALSE(sample.world_wrench);
  EXPECT_EQ(sample.world_wrench_reason,"geometry_age_exceeded");
  ASSERT_TRUE(sample.world_wrench_geometry_age_s);
  EXPECT_DOUBLE_EQ(*sample.world_wrench_geometry_age_s,.201);
  const auto j=jaka_driver::feedback_timing_json(sample,0,0,0,0)["world_wrench"];
  EXPECT_FALSE(j["available"].asBool());
  EXPECT_EQ(j["reason"].asString(),"geometry_age_exceeded");
  EXPECT_EQ(j["geometry_age_clock"].asString(),"host_ros");
  EXPECT_DOUBLE_EQ(j["geometry_age_s"].asDouble(),.201);
  EXPECT_DOUBLE_EQ(j["maximum_geometry_skew_s"].asDouble(),.2);
}

TEST_F(FeedbackSnapshotTest, GeometryAgeLimitRemainsInclusiveAtPointTwoSeconds)
{
  user_frame=0; tool_advance_ns=200000000;
  SimulatedClock simulated;
  const auto sample=jaka_driver::collect_feedback(robot,simulated.clock,3,"Link_06",true);
  EXPECT_TRUE(sample.world_wrench);
  EXPECT_EQ(sample.world_wrench_reason,"available");
  ASSERT_TRUE(sample.world_wrench_geometry_age_s);
  EXPECT_DOUBLE_EQ(*sample.world_wrench_geometry_age_s,.2);
}

TEST_F(FeedbackSnapshotTest, BackwardClockCannotMakeStaleGeometryFresh)
{
  user_frame=0; tool_advance_ns=-100000000;
  SimulatedClock simulated;
  const auto sample=jaka_driver::collect_feedback(robot,simulated.clock,3,"Link_06",true);
  EXPECT_TRUE(sample.wrench); EXPECT_FALSE(sample.world_wrench);
  EXPECT_EQ(sample.world_wrench_reason,"geometry_age_invalid");
  ASSERT_TRUE(sample.world_wrench_geometry_age_s);
  EXPECT_DOUBLE_EQ(*sample.world_wrench_geometry_age_s,-.1);
}

TEST_F(FeedbackSnapshotTest, InvalidSkewBudgetCannotEnableWorldPublication)
{
  user_frame=0;
  SimulatedClock simulated;
  const auto sample=jaka_driver::collect_feedback(robot,simulated.clock,3,"Link_06",true,
    std::numeric_limits<double>::quiet_NaN());
  EXPECT_TRUE(sample.wrench); EXPECT_FALSE(sample.world_wrench);
  EXPECT_EQ(sample.world_wrench_reason,"geometry_age_invalid");
  EXPECT_TRUE(jaka_driver::feedback_timing_json(sample,0,0,0,0)["world_wrench"]["maximum_geometry_skew_s"].isNull());
}

TEST_F(FeedbackSnapshotTest, OmissionReasonsDistinguishUnavailableDataWithoutFillingZeros)
{
  user_frame=0; frame_error=-8;
  auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_EQ(sample.world_wrench_reason,"source_geometry_read_failed");
  EXPECT_FALSE(sample.world_wrench_geometry_age_s);
  frame_error=0; tool_data_error=-9;
  sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_EQ(sample.world_wrench_reason,"tool_geometry_read_failed");
  EXPECT_FALSE(sample.world_wrench_geometry_age_s);
  tool_data_error=0; change_frame_during_wrench=true;
  sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_EQ(sample.world_wrench_reason,"source_geometry_changed");
  change_frame_during_wrench=false; torque_reference=0;
  sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_EQ(sample.world_wrench_reason,"unsupported_source_geometry");
  wrench_error=-3;
  sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_FALSE(sample.wrench);EXPECT_EQ(sample.world_wrench_reason,"native_wrench_read_failed");
}

TEST_F(FeedbackSnapshotTest, DisabledAndUnreachedGeometryHaveExplicitUnknownAge)
{
  user_frame=0;
  auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",false);
  EXPECT_EQ(sample.world_wrench_reason,"not_requested");
  EXPECT_TRUE(jaka_driver::feedback_timing_json(sample,0,0,0,0)["world_wrench"]["geometry_age_s"].isNull());
  sample=jaka_driver::collect_feedback(robot,clock,2,"Link_06",true);
  EXPECT_EQ(sample.world_wrench_reason,"requires_compensated_type3");
  joint_error=-3;
  sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_EQ(sample.world_wrench_reason,"joint_read_failed");
  EXPECT_FALSE(sample.world_wrench_geometry_age_s);
}

TEST_F(FeedbackSnapshotTest, ReorderingDoesNotReplaceFailedSafetyStatusWithHealthyState)
{
  user_frame=0; status_error=-8;
  const auto sample=jaka_driver::collect_feedback(robot,clock,3,"Link_06",true);
  EXPECT_FALSE(sample.robot_state); EXPECT_FALSE(sample.diagnostic.valid);
  EXPECT_EQ(sample.diagnostic.sdk_read_error,-8);
  EXPECT_TRUE(sample.wrench); EXPECT_TRUE(sample.world_wrench);
  EXPECT_FALSE(sample.reads[6]); // Existing status-failure short circuit remains.
  EXPECT_TRUE(sample.reads[1]); // Native observations remain independently recorded.
}

TEST(FeedbackDispatcher, SlowDiagnosticCannotBlockCriticalDeliveryAndBacklogIsLatestOnly) {
 std::mutex mutex;std::condition_variable changed;bool diagnostic_entered=false,release=false;
 uint64_t critical=0;std::vector<uint64_t> recorded;
 auto dispatcher=std::make_unique<jaka_driver::FeedbackDispatcher>(std::array<jaka_driver::FeedbackDispatcher::Work,3>{
   [&](const auto &e,uint64_t){std::lock_guard<std::mutex> lock(mutex);critical=e.sequence;changed.notify_all();},
   [](const auto &,uint64_t){},
   [&](const auto &e,uint64_t){std::unique_lock<std::mutex> lock(mutex);recorded.push_back(e.sequence);diagnostic_entered=true;changed.notify_all();changed.wait(lock,[&]{return release;});}
 });
 const auto submit=[&](uint64_t n){auto e=std::make_shared<jaka_driver::FeedbackEnvelope>();e->sequence=n;dispatcher->submit(e);};
 submit(1);
 {std::unique_lock<std::mutex> lock(mutex);EXPECT_TRUE(changed.wait_for(lock,std::chrono::seconds(1),[&]{return diagnostic_entered;}));}
 submit(2);submit(3);
 {std::unique_lock<std::mutex> lock(mutex);EXPECT_TRUE(changed.wait_for(lock,std::chrono::seconds(1),[&]{return critical==3;}));}
 EXPECT_GE(dispatcher->overwrites()[2],1u);
 {std::lock_guard<std::mutex> lock(mutex);release=true;changed.notify_all();}
 dispatcher.reset();
 ASSERT_EQ(recorded.size(),2u);EXPECT_EQ(recorded[0],1u);EXPECT_EQ(recorded[1],3u);
}

TEST_F(FeedbackSnapshotTest, SafetyProvenanceIsFromSameSnapshotAndKeepsItsReadStart)
{
  auto s=jaka_driver::collect_feedback(robot,clock,3,"Link_06");
  ASSERT_TRUE(s.robot_state);
  const auto first=s.reads[static_cast<std::size_t>(jaka_driver::FeedbackRead::kMotion)]->start_monotonic_ns;
  const auto last=s.reads[static_cast<std::size_t>(jaka_driver::FeedbackRead::kProgram)]->end_monotonic_ns;
  jaka_driver::stamp_feedback_identity(s,42,3);
  EXPECT_EQ(42U,s.robot_state->feedback_sequence);EXPECT_EQ(3U,s.robot_state->session_epoch);
  EXPECT_EQ(first,s.robot_state->read_start_monotonic_ns);EXPECT_EQ(last,s.robot_state->read_end_monotonic_ns);
  EXPECT_TRUE(s.robot_state->safety_valid);
  EXPECT_EQ(massage_msgs::host_clock::feedback_reader_id(),s.robot_state->reader_instance_id);
  EXPECT_EQ(s.diagnostic.session_epoch,s.robot_state->session_epoch);
  EXPECT_EQ(1,joint_reads); // Metadata adds no SDK call.
}

TEST_F(FeedbackSnapshotTest, StagedSafetyIsDeliveredWhileOrdinarySdkReadIsStillBlocked)
{
  user_frame=0;
  change_frame_during_wrench=true;
  std::mutex session, events;
  std::condition_variable changed;
  bool slow_read_entered=false, release_read=false, delivered=false;
  int64_t delivered_start=0, delivered_end=0;
  tool_data_gate=[&] {
    std::unique_lock<std::mutex> lock(events);
    slow_read_entered=true;
    changed.notify_all();
    changed.wait(lock,[&] {return release_read;});
  };
  auto dispatcher=std::make_unique<jaka_driver::FeedbackDispatcher>(
    std::array<jaka_driver::FeedbackDispatcher::Work,3>{
      [&](const auto &e,uint64_t) {
        std::lock_guard<std::mutex> lock(events);
        delivered=e.safety_only && e.snapshot.robot_state.has_value();
        if (delivered) {
          delivered_start=e.snapshot.robot_state->read_start_monotonic_ns;
          delivered_end=e.snapshot.robot_state->read_end_monotonic_ns;
        }
        changed.notify_all();
      },[](const auto &,uint64_t){},[](const auto &,uint64_t){}
    });
  jaka_driver::FeedbackSnapshot collected;
  {
    std::lock_guard<std::mutex> lock(session);
    collected=jaka_driver::collect_safety_feedback(robot);
  }
  jaka_driver::stamp_feedback_identity(collected,42,3);
  const auto original=*collected.robot_state;
  const auto diagnostic_time=collected.diagnostic.read_monotonic_ns;
  auto safety=std::make_shared<jaka_driver::FeedbackEnvelope>();
  safety->snapshot=collected;
  safety->safety_only=true;
  dispatcher->submit_safety(safety);
  std::thread observations([&] {
    std::lock_guard<std::mutex> lock(session);
    jaka_driver::collect_observation_feedback(robot,clock,collected,3,"Link_06",true);
  });
  {
    std::unique_lock<std::mutex> lock(events);
    EXPECT_TRUE(changed.wait_for(lock,std::chrono::seconds(2),[&] {
      return slow_read_entered && delivered;
    }));
    EXPECT_EQ(original.read_start_monotonic_ns,delivered_start);
    EXPECT_EQ(original.read_end_monotonic_ns,delivered_end);
    EXPECT_FALSE(release_read);
    release_read=true;
    changed.notify_all();
  }
  observations.join();
  dispatcher.reset();
  EXPECT_FALSE(collected.world_wrench);
  EXPECT_EQ(collected.world_wrench_reason,"source_geometry_changed");
  EXPECT_EQ(collected.diagnostic.read_monotonic_ns,diagnostic_time);
  EXPECT_EQ(collected.robot_state->read_start_monotonic_ns,original.read_start_monotonic_ns);
  // A later joint failure cannot mutate the already handed-off safety copy.
  joint_error=-3;
  auto failed=jaka_driver::collect_safety_feedback(robot);
  jaka_driver::collect_observation_feedback(robot,clock,failed,3,"Link_06",false);
  EXPECT_FALSE(failed.robot_state);
  EXPECT_TRUE(safety->snapshot.robot_state->safety_valid);
  for (int *error : {&estop_error,&drag_error,&status_error,&program_error}) {
    *error=-3;
    const auto invalid=jaka_driver::collect_safety_feedback(robot);
    EXPECT_FALSE(invalid.robot_state);
    EXPECT_FALSE(invalid.diagnostic.valid);
    *error=0;
  }
}

TEST(FeedbackDispatcher, PendingSafetyHasItsOwnSlotAndRunsBeforeOrdinaryState)
{
  std::mutex mutex;
  std::condition_variable changed;
  bool first_entered=false, release=false;
  std::vector<std::pair<uint64_t,bool>> delivered;
  auto dispatcher=std::make_unique<jaka_driver::FeedbackDispatcher>(
    std::array<jaka_driver::FeedbackDispatcher::Work,3>{
      [&](const auto &e,uint64_t) {
        std::unique_lock<std::mutex> lock(mutex);
        delivered.emplace_back(e.sequence,e.safety_only);
        if (e.sequence==1) {
          first_entered=true;
          changed.notify_all();
          changed.wait(lock,[&] {return release;});
        }
      },[](const auto &,uint64_t){},[](const auto &,uint64_t){}
    });
  auto first=std::make_shared<jaka_driver::FeedbackEnvelope>();
  first->sequence=1;
  dispatcher->submit(first);
  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_TRUE(changed.wait_for(lock,std::chrono::seconds(2),[&] {return first_entered;}));
  }
  auto safety=std::make_shared<jaka_driver::FeedbackEnvelope>();
  safety->sequence=2;
  safety->safety_only=true;
  dispatcher->submit_safety(safety);
  auto ordinary=std::make_shared<jaka_driver::FeedbackEnvelope>();
  ordinary->sequence=2;
  dispatcher->submit(ordinary);
  EXPECT_EQ(dispatcher->overwrites()[0],0U);
  {
    std::lock_guard<std::mutex> lock(mutex);
    release=true;
    changed.notify_all();
  }
  dispatcher.reset();
  ASSERT_EQ(delivered.size(),3U);
  EXPECT_EQ(delivered[1],std::make_pair(uint64_t{2},true));
  EXPECT_EQ(delivered[2],std::make_pair(uint64_t{2},false));
}

TEST_F(FeedbackSnapshotTest, InFlightCommandStillSerializesReadsAndCannotRefreshOldSafety)
{
  const auto old=jaka_driver::collect_safety_feedback(robot);
  auto stamped=old;
  jaka_driver::stamp_feedback_identity(stamped,7,2);
  const auto previous=*stamped.robot_state;
  std::mutex session, events;
  std::condition_variable changed;
  bool command_entered=false, release_command=false, read_waiting=false, read_finished=false;
  std::atomic<int> sdk_active{0};
  std::atomic<bool> overlap{false};
  int64_t command_duration_ns=0;
  std::thread command([&] {
    std::lock_guard<std::mutex> lock(session);
    if (sdk_active.fetch_add(1)!=0) overlap=true;
    const auto start=std::chrono::steady_clock::now();
    {
      std::unique_lock<std::mutex> event_lock(events);
      command_entered=true;
      changed.notify_all();
      changed.wait(event_lock,[&] {return release_command;});
    }
    command_duration_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now()-start).count();
    --sdk_active;
  });
  {
    std::unique_lock<std::mutex> lock(events);
    EXPECT_TRUE(changed.wait_for(lock,std::chrono::seconds(2),[&] {return command_entered;}));
  }
  std::thread reader([&] {
    {
      std::lock_guard<std::mutex> lock(events);
      read_waiting=true;
      changed.notify_all();
    }
    std::lock_guard<std::mutex> lock(session);
    if (sdk_active.fetch_add(1)!=0) overlap=true;
    stamped=jaka_driver::collect_safety_feedback(robot);
    jaka_driver::stamp_feedback_identity(stamped,8,2);
    --sdk_active;
    std::lock_guard<std::mutex> event_lock(events);
    read_finished=true;
    changed.notify_all();
  });
  {
    std::unique_lock<std::mutex> lock(events);
    EXPECT_TRUE(changed.wait_for(lock,std::chrono::seconds(2),[&] {return read_waiting;}));
    // Controlled 120ms in-flight hold; ordering is established by the gates.
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(120);
    changed.wait_until(lock,deadline,[&] {return read_finished;});
    EXPECT_FALSE(read_finished);
    EXPECT_EQ(stamped.robot_state->feedback_sequence,7U);
    EXPECT_EQ(stamped.robot_state->read_start_monotonic_ns,previous.read_start_monotonic_ns);
    EXPECT_FALSE(massage_msgs::robot_source_fresh(previous,
      previous.read_start_monotonic_ns+160000001,160000000));
    release_command=true;
    changed.notify_all();
  }
  command.join();
  reader.join();
  EXPECT_FALSE(overlap.load());
  EXPECT_EQ(stamped.robot_state->feedback_sequence,8U);
  EXPECT_GT(stamped.robot_state->read_start_monotonic_ns,previous.read_end_monotonic_ns);
  RecordProperty("controlled_command_hold_ns",command_duration_ns);
  std::cout << "controlled_command_hold_ns=" << command_duration_ns << '\n';
}
