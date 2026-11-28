// No SDK library or ROS node is linked. These symbols replace the actual SDK.
#include <gtest/gtest.h>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include <stdexcept>
#include <utility>
#include <sys/wait.h>
#include <unistd.h>
#include "jaka_driver/stop_control.hpp"
using namespace jaka_driver;
static_assert(noexcept(is_stopped(std::declval<const StopObservation &>())));
namespace {
std::vector<std::string> calls;
int abort_error, read_error, disable_error, mode_error, read_delay;
bool inpos, queue, active_queue, write_fields, modes_off, disabled;
bool block_abort, entered, unblock, throw_abort;
std::mutex gate_mutex;
std::condition_variable gate;
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::motion_abort() {
  calls.push_back("abort");
  if (throw_abort) throw std::runtime_error("injected SDK failure");
  if (block_abort) {std::unique_lock<std::mutex> lock(gate_mutex); entered=true; gate.notify_all(); gate.wait(lock,[]{return unblock;});}
  return abort_error;
}
errno_t JAKAZuRobot::servo_move_enable(BOOL) {calls.push_back("servo_off");return mode_error;}
errno_t JAKAZuRobot::drag_mode_enable(BOOL) {calls.push_back("drag_off");return mode_error;}
errno_t JAKAZuRobot::enable_tool_drive(int) {calls.push_back("tool_off");return mode_error;}
errno_t JAKAZuRobot::disable_force_control() {calls.push_back("force_off");return mode_error;}
errno_t JAKAZuRobot::disable_robot() {calls.push_back("disable");return disable_error;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus *s) {
  calls.push_back("motion_read");
  if (read_delay) std::this_thread::sleep_for(std::chrono::milliseconds(read_delay));
  if (write_fields) {*s={};s->inpos=inpos;s->queue=queue;s->active_queue=active_queue;}
  return read_error;
}
errno_t JAKAZuRobot::is_in_servomove(BOOL *s) {calls.push_back("servo_read");*s=!modes_off;return read_error;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL *s) {calls.push_back("drag_read");*s=!modes_off;return read_error;}
errno_t JAKAZuRobot::get_tool_drive_state(int *s,int *state) {calls.push_back("tool_read");*s=!modes_off;*state=0;return read_error;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *s) {calls.push_back("force_read");*s=!modes_off;return read_error;}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple *s) {calls.push_back("disabled_read");*s={};s->enabled=!disabled;return read_error;}
class StopControlTest: public testing::Test {
protected:
 JAKAZuRobot robot;
 std::mutex sdk_mutex;
 std::atomic<ControlOwner> owner{ControlOwner::kLegacyMotion};
 std::atomic<bool> manual{false};
 void SetUp() override {
  calls.clear();abort_error=read_error=disable_error=mode_error=read_delay=0;
  inpos=write_fields=modes_off=disabled=true;queue=active_queue=false;
  block_abort=entered=unblock=throw_abort=false;
 }
 StopControlResult stop(bool disable=false) {std::lock_guard<std::mutex> lock(sdk_mutex);return stop_control_locked(robot,owner,manual,disable);}
 void retained() {EXPECT_EQ(owner.load(),ControlOwner::kLegacyMotion);EXPECT_FALSE(try_acquire_control(owner,ControlOwner::kNativeMotion));}
};
TEST_F(StopControlTest,F01_NormalStopReleasesLegacyAndTool) {
 auto r=stop();EXPECT_TRUE(r.confirmed)<<r.detail;EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 EXPECT_EQ(calls,(std::vector<std::string>{"abort","servo_off","drag_off","motion_read","servo_read","drag_read"}));
 owner=ControlOwner::kToolDrive;calls.clear();r=stop();EXPECT_TRUE(r.confirmed)<<r.detail;EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 EXPECT_EQ(calls,(std::vector<std::string>{"abort","tool_off","motion_read","tool_read"}));
}
TEST_F(StopControlTest,F02_AbortFailureRetainsEvenWithStoppedReadback) {abort_error=-3;auto r=stop();EXPECT_FALSE(r.confirmed);EXPECT_EQ(r.code,-3);retained();}
TEST_F(StopControlTest,F03_QueryFailureRetains) {read_error=-3;EXPECT_FALSE(stop().confirmed);retained();}
TEST_F(StopControlTest,F04_NotInPositionRetains) {inpos=false;EXPECT_FALSE(stop().confirmed);retained();}
TEST_F(StopControlTest,F05_QueuedCommandRetains) {queue=true;EXPECT_FALSE(stop().confirmed);retained();}
TEST_F(StopControlTest,F06_ActiveQueueRetains) {active_queue=true;EXPECT_FALSE(stop().confirmed);retained();}
TEST_F(StopControlTest,F07_DisableFailureRetainsAndRetryCloses) {
 disable_error=-3;const auto r=stop(true);EXPECT_FALSE(r.confirmed);retained();
 EXPECT_NE(r.detail.find("disable=-3"),std::string::npos);
 disable_error=0;EXPECT_TRUE(stop(true).confirmed);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
TEST_F(StopControlTest,F08_ModeExitFailureAndReadbackMismatchRetain) {
 owner=ControlOwner::kToolDrive;mode_error=-3;EXPECT_FALSE(stop().confirmed);EXPECT_EQ(owner.load(),ControlOwner::kToolDrive);
 mode_error=0;modes_off=false;EXPECT_FALSE(stop().confirmed);EXPECT_EQ(owner.load(),ControlOwner::kToolDrive);
 modes_off=true;EXPECT_TRUE(stop().confirmed);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
TEST_F(StopControlTest,SuccessWithoutOutputOrFreshEvidenceDoesNotRelease) {
 write_fields=false;EXPECT_FALSE(stop().confirmed);retained();
 write_fields=true;read_delay=210;EXPECT_FALSE(stop().confirmed);retained();
}
TEST_F(StopControlTest,DisabledAckNeedsActualDisabledReadback) {disabled=false;EXPECT_FALSE(stop(true).confirmed);retained();}
TEST_F(StopControlTest,OtherBackendsCannotBeReleasedByGenericDisable) {
 for(auto type:{ControlOwner::kTrajectory,ControlOwner::kNativeMotion,ControlOwner::kNativeCartesianMotion,
     ControlOwner::kNativeForceControl,ControlOwner::kConfiguration,ControlOwner::kPreparation,ControlOwner::kFeedbackDiagnostic}) {
  owner=type;EXPECT_FALSE(stop(true).confirmed);EXPECT_EQ(owner.load(),type);EXPECT_TRUE(calls.empty());
 }
}
TEST_F(StopControlTest,ReturningSdkExceptionRetainsResponsibility) {throw_abort=true;EXPECT_FALSE(stop().confirmed);retained();}
TEST_F(StopControlTest,F11_BlockedSdkIsIsolatedAndNeverClaimsStopOrNewAdmission) {
 // Fork before creating any threads. The child contains only this controllable
 // stub; alarm is a test-process escape hatch, not an SDK cancellation method.
 const pid_t child=fork();ASSERT_GE(child,0);
 if(child==0) {
  alarm(5);block_abort=true;std::atomic<bool> returned{false};
  std::thread worker([&]{const auto r=stop();returned=r.confirmed;});
  bool safe=false;
  {
   std::unique_lock<std::mutex> lock(gate_mutex);
   gate.wait(lock,[]{return entered;});
   safe=!returned.load() && owner.load()==ControlOwner::kLegacyMotion &&
     !try_acquire_control(owner,ControlOwner::kNativeMotion);
   unblock=true;gate.notify_all();
  }
  worker.join();_exit(safe && returned.load() && owner.load()==ControlOwner::kIdle ? 0 : 2);
 }
 int status=0;ASSERT_EQ(waitpid(child,&status,0),child);ASSERT_TRUE(WIFEXITED(status));EXPECT_EQ(WEXITSTATUS(status),0);
}
TEST_F(StopControlTest,F16_NormalDisableDoesNotPermanentlyOwnControl) {EXPECT_TRUE(stop(true).confirmed);EXPECT_EQ(owner.load(),ControlOwner::kIdle);EXPECT_TRUE(try_acquire_control(owner,ControlOwner::kNativeMotion));}

TEST_F(StopControlTest, PureObservationDoesNotInventEvidenceOrReadTheSdk)
{
 StopObservation observation;
 EXPECT_FALSE(is_stopped(observation));
 EXPECT_TRUE(calls.empty());
 EXPECT_EQ(owner.load(),ControlOwner::kLegacyMotion);
}

TEST_F(StopControlTest, PureObservationRequiresSuccessfulReadAndExactStoppedFields)
{
 // Hand-written facts; no expected result is computed by a production helper.
 struct Row {int code,inpos,queue,active;bool stopped;};
 const Row rows[]={{0,1,0,0,true},{-17,1,0,0,false},{0,-1,0,0,false},
   {0,0,0,0,false},{0,2,0,0,false},{0,1,-1,0,false},{0,1,1,0,false},
   {0,1,0,-1,false},{0,1,0,1,false}};
 for(const auto &row:rows) {
  StopObservation observation;
  observation.motion_code=row.code;observation.inpos=row.inpos;
  observation.queue=row.queue;observation.active_queue=row.active;
  EXPECT_EQ(is_stopped(observation),row.stopped)
    << "code=" << row.code << " inpos=" << row.inpos << " queue=" << row.queue << " active=" << row.active;
 }
 // The new projection consumes already-read facts; it does not acquire fresh
 // data, clear a cleanup error or release a legacy/action/strict-force owner.
 EXPECT_TRUE(calls.empty());
 EXPECT_EQ(owner.load(),ControlOwner::kLegacyMotion);
}
