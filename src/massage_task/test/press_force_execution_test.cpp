#include <gtest/gtest.h>
#include <thread>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <optional>
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/technique_task_dispatcher.hpp"
#include "../src/press/press_force_support.hpp"
#include "../src/press/press_force_stages.hpp"
#include "../src/task_request_validation.hpp"
#include "../src/joint_trajectory_sampling.hpp"
#include "../demo/node_parameter_validation.hpp"
using namespace massage_motion;
using namespace massage_task;
using Contact=massage_msgs::msg::PressContactState;
namespace {
void read_at(ComplianceFeedback &sample, int64_t monotonic_ns, uint64_t batch_id)
{
  auto &b=sample.read_batch;
  b.host_id=massage_msgs::host_clock::host_id(); b.boot_id=massage_msgs::host_clock::boot_id();
  b.reader_instance_id="memory-fixture"; b.feedback_source="state_sdk";
  b.session_id=sample.session_id; b.batch_id=batch_id; b.valid=b.mode_valid=true;
  b.start_monotonic_ns=b.end_monotonic_ns=monotonic_ns;
  b.start_unix_ns=sample.wrench_stamp_nanoseconds;
  b.force_enabled=sample.force_enabled; sample.feedback_source="state_sdk";
  sample.used_monotonic_ns=monotonic_ns+1;
}
// 合成限值仅用于软件测试，不属于已确认的 P1 现场参数。
PressForceProfile profile() {
  PressForceProfile p;p.ready=p.scene_confirmed=p.no_contact_confirmed=p.mode_switch_confirmed=p.sensor_frame_confirmed=true;
  p.id="fixture";p.point_id="test";p.scene_object_id="fixture_box";p.revision=1;p.tool_id=1;
  p.surface={0,0,0};p.fixture_center={0,0,-.05};p.fixture_size={.2,.2,.1};
  p.point_tolerance=.001;p.margin=.001;p.clearance=.02;p.position_tolerance=.0005;p.minimum_clearance=.005;
  p.maximum_depth=.005;p.maximum_lateral=.002;p.maximum_joint_displacement=.5;
  p.maximum_total_displacement=.03;p.maximum_release_distance=.03;
  p.minimum_force=.5;p.maximum_target_force=3;p.maximum_normal_force=5;
  p.maximum_wrench={5,5,5,1,1,1};p.maximum_sensor_wrench=p.maximum_wrench;
  p.contact_threshold=.3;p.release_threshold=.1;p.release_torque_threshold=.1;
  p.contact_duration=.005;p.stable_duration=.01;p.stable_tolerance=.1;p.hold_tolerance=.2;
  p.unstable_grace=.2;p.hold_wall_margin=.5;p.release_confirmation_duration=.01;
  p.search_timeout=.5;p.build_timeout=.5;p.release_timeout=.5;p.session_timeout=10;p.feedback_timeout=.1;
  p.load_speed=p.release_speed=p.compliance_speed=.001;p.load_acceleration=p.release_acceleration=.01;
  p.angular_speed=.1;p.damping=10;p.native_force_sign=-1;p.compressive_force_sign=1;p.maximum_cycles=2;
  return p;
}
class Force:public IComplianceController {
public:
  std::string id;bool active=false,releasing=false,restored=false;mutable bool stale=false;
  mutable uint64_t reads=0;
  mutable int session_queries=0;
  int starts=0,stops=0,completes=0;double z=.02,wrench=1;
  bool fail_complete=false,fail_reset=false,throw_stop=false,bad_age=false,bad_joint=false;
  bool physical_stop_confirmed=true;
  bool fail_start_after_enable=false,throw_start_after_enable=false;
  int begins=0;std::function<void()> on_reset;
  ComplianceCapabilities capabilities() const override {return {false,true};}
  ComplianceOperationResult operation(const std::string &name, ComplianceResult result,
    std::optional<std::string> logical={}, std::optional<std::string> target={},
    CommandDelivery delivery=CommandDelivery::kReplyReceived) const
  {
    ComplianceOperationResult value;
    value.result=std::move(result);
    value.evidence.operation=name;
    value.evidence.delivery=delivery;
    value.evidence.outcome=value.result.success ? CommandOutcome::kSucceeded :
      (delivery==CommandDelivery::kNotSent ? CommandOutcome::kRejected : CommandOutcome::kFailed);
    value.evidence.reason=value.result.message;
    value.evidence.recovery_required=!id.empty();
    value.evidence.command_identity={std::move(logical),std::move(target)};
    value.snapshot=memory_snapshot();
    return value;
  }
  ComplianceOperationResult start(const ComplianceRequest &r) override
  {
    ++starts;id=fail_start_after_enable?"observed-lease":r.request_id;
    active=true;restored=false;
    if (throw_start_after_enable) throw std::runtime_error("START reply lost");
    return operation("START",{!fail_start_after_enable,ComplianceError::kNone,0,
      "START reply",status()},r.request_id,id);
  }
  ComplianceOperationResult stop() override
  {
    ++stops;
    if (throw_stop) throw std::runtime_error("stop exception");
    active=false;
    return operation("STOP",{true},{},id.empty()?std::nullopt:std::optional<std::string>(id));
  }
  ComplianceOperationResult begin_release() override
  {
    ++begins;
    if (id.empty()) return operation("BEGIN_RELEASE",{},{},{},CommandDelivery::kNotSent);
    active=false;releasing=true;
    return operation("BEGIN_RELEASE",{true},{},id);
  }
  ComplianceOperationResult complete_release() override
  {
    const auto target=id.empty()?std::nullopt:std::optional<std::string>(id);
    if (fail_complete) return operation("COMPLETE_RELEASE",{},{},target);
    id.clear();releasing=false;restored=true;++completes;
    return operation("COMPLETE_RELEASE",{true},{},target);
  }
  std::string force_session_id() const override {++session_queries;return id;}
  bool update_reference(const ComplianceReference &reference) override
  {return update_reference_with_result(reference).result.success;}
  ComplianceOperationResult update_reference_with_result(const ComplianceReference &) override
  {
    ComplianceOperationResult value;
    value.result={false,ComplianceError::kUnsupportedOperation,0,"fixture reference unsupported"};
    value.evidence.operation="UPDATE_REFERENCE";
    value.evidence.delivery=CommandDelivery::kNotSent;
    value.evidence.outcome=CommandOutcome::kRejected;
    value.evidence.reason=value.result.message;
    value.evidence.recovery_required=!id.empty();
    return value;
  }
  bool reset() override {return reset_with_result().result.success;}
  ComplianceOperationResult reset_with_result() override
  {
    if (on_reset) on_reset();
    const bool success=id.empty() && !(fail_reset && restored);
    return operation("RESET",{success,success?ComplianceError::kNone:ComplianceError::kControlFailed,0,
      success?"backend reset completed":"backend rejected reset",status()},
      {},{},CommandDelivery::kNotSent);
  }
  ComplianceStatus status() const override
  {return active?ComplianceStatus::kActive:ComplianceStatus::kStopped;}
  ComplianceFeedback memory_snapshot() const
  {
    // Actual in-memory fixture facts; no middleware/hardware read or read counter.
    ComplianceFeedback f;f.feedback_source="memory-fixture";
    f.stale=stale;f.mode_valid=true;f.status=status();f.force_enabled=active;
    f.release_active=releasing;f.session_id=id;f.tcp_position={0,0,z};
    f.age=f.tcp_age=f.mode_age=bad_age?NAN:0;
    f.joint_names={"joint_1"};f.joint_positions={bad_joint?NAN:0};
    f.wrench[2]=active?wrench:0;
    f.wrench_stamp_nanoseconds=std::chrono::steady_clock::now().time_since_epoch().count();
    f.stop_confirmed=physical_stop_confirmed;f.configuration_restored=restored;
    f.unloaded=!active;f.separated=!active && z>=.02;
    return f;
  }
  ComplianceFeedback feedback() const override
  {
    auto f=memory_snapshot();
    read_at(f,massage_msgs::host_clock::monotonic_ns(),++reads);
    if(bad_age)f.read_batch.start_monotonic_ns=f.read_batch.end_monotonic_ns=0;
    return f;
  }
};
class Planner:public IMotionPlanner {
public:
  int calls=0;
  PlanResult plan(const MotionRequest &) override {++calls;PlanResult p;p.success=true;
    p.trajectory.joint_trajectory.joint_names={"joint_1"};trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions={0};p.trajectory.joint_trajectory.points={point};return p;}
};
class Executor:public ITrajectoryExecutor {
public:
  int calls=0;
  int fail_on_call=0;
  bool failure_stop_confirmed=true;
  bool backend_pending=false; int no_op_call=0;
  int modeled_on_call=0, throw_on_call=0;
  std::optional<ExecutionResult> modeled_result;
  ExecutionResponsibility execution_responsibility() const override
  {return backend_pending ? ExecutionResponsibility::Pending : ExecutionResponsibility::None;}
  std::function<void()> on_failure;
  ExecutionResult execute(const ExecutionRequest &) override {
    ++calls;
    // Model the real executor contract: a new request cannot clear an older
    // owner by returning a clean zero-dispatch result.
    if (backend_pending) return {false,ExecutionError::kRejected,0,"older owner pending",
      ExecutionStatus::kFailed,{MotionSubmission::NotSubmitted,StopEvidence::Unobserved},
      ExecutionResponsibility::Pending};
    if (calls == throw_on_call) {backend_pending=true;throw std::runtime_error("fixture dispatch exception");}
    if (calls == modeled_on_call && modeled_result) {
      backend_pending=modeled_result->responsibility==ExecutionResponsibility::Pending;
      return *modeled_result;
    }
    if (calls == no_op_call) return {true,ExecutionError::kNone,0,"already at target; no Goal",ExecutionStatus::kSucceeded};
    if (calls==fail_on_call) {
      backend_pending=!failure_stop_confirmed;
      if (on_failure) on_failure();
      return {false,ExecutionError::kExecutionFailed,42,"backend failure 42",ExecutionStatus::kFailed,{MotionSubmission::Submitted,failure_stop_confirmed?StopEvidence::Confirmed:StopEvidence::Unconfirmed},
        failure_stop_confirmed?ExecutionResponsibility::None:ExecutionResponsibility::Pending};
    }
    return {true,ExecutionError::kNone,0,"done",ExecutionStatus::kSucceeded,{MotionSubmission::Submitted,StopEvidence::Confirmed}};
  }
  CancelRequestResult request_cancel() override {return {CancelPropagation::Requested, ExecutionError::kNone, 0, "fake cancel requested"};}ExecutionStatus status() const override {return ExecutionStatus::kIdle;}
};
class ContactExecutor:public IContactMotionExecutor {
public:
  std::shared_ptr<Force> f;int releases=0;
  explicit ContactExecutor(std::shared_ptr<Force> force):f(force){}
  ContactMotionResult execute(const PlanResult &,const std::function<ContactMotionDecision()> & monitor,
    std::shared_ptr<ContactMotionContinuation>) override {
    f->z=0;const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(1);
    while (std::chrono::steady_clock::now()<deadline) {
      const auto d=monitor();if (d!=ContactMotionDecision::kContinue) return {d==ContactMotionDecision::kStop,"gate",nullptr,true,{MotionSubmission::Submitted,StopEvidence::Confirmed}};
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }return {false,"timeout",nullptr,true,{MotionSubmission::Submitted,StopEvidence::Confirmed}};
  }
  ContactMotionResult execute_release(const PlanResult &,const std::function<ContactMotionDecision()> & m) override {
    ++releases;f->z=.02;return {m()!=ContactMotionDecision::kFault,"released",nullptr,true,{MotionSubmission::Submitted,StopEvidence::Confirmed}};
  }
  ExecutionResponsibility execution_responsibility() const override {return ExecutionResponsibility::None;}
  void cancel() override {}
};
class Ft:public IForceTorqueManager {public:int writes=0;ForceTorqueResult zero_and_validate() override {++writes;return {true,"zero",0};}};
class Scene:public IContactSceneManager {
public:
 bool fail_restore=false,fail_prepare=false;int restore_calls=0;std::function<void()> on_restore;
 bool prepare() override{return !fail_prepare;}bool allow_tool_contact(bool) override{return !fail_prepare;}
 bool restore() override {++restore_calls;if(on_restore) on_restore();return !fail_restore;}
};
class Gates:public ITechniqueTrajectoryPlanner,public IToolAlignmentValidator,public IReturnTrajectorySafetyValidator {
public:
 int alignment_calls=0,reject_alignment=0,safety_calls=0,reject_safety=0;bool reject_current=false;
 PlanResult plan(const TechniquePath &,const moveit_msgs::msg::RobotState &,bool) override {return {};}
 ToolAlignmentMetrics validate_trajectory(const moveit_msgs::msg::RobotTrajectory &,const ToolAlignmentGateConfig &) override
 {ToolAlignmentMetrics m;m.valid=true;m.accepted=++alignment_calls!=reject_alignment;return m;}
 ToolAlignmentMetrics validate_current(const std::string &,const ToolAlignmentGateConfig &) override
 {ToolAlignmentMetrics m;m.valid=true;m.accepted=!reject_current;return m;}
 ReturnTrajectorySafetyResult validate(const moveit_msgs::msg::RobotTrajectory &,const ReturnTrajectorySafetyConfig &) override {return {true,++safety_calls!=reject_safety};}
};
class Fixture:public ::testing::Test {
public:
  std::shared_ptr<Force> f=std::make_shared<Force>();std::shared_ptr<Planner> planner=std::make_shared<Planner>();
  std::shared_ptr<Executor> ex=std::make_shared<Executor>();std::shared_ptr<Ft> ft=std::make_shared<Ft>();
  std::shared_ptr<ContactExecutor> contact=std::make_shared<ContactExecutor>(f);
  std::shared_ptr<Gates> gates=std::make_shared<Gates>();
  std::shared_ptr<Scene> scene=std::make_shared<Scene>();
  MassageTaskStateMachine machine{planner,gates,gates,gates,ex,f,ft,scene,contact};
  MassageTaskRequest request() {MassageTaskRequest r;r.execution_mode=MassageExecutionMode::kCompliantContact;r.task_id="test/segment";r.root_task_id="test";r.task_revision=1;
    r.press_force={true,"fixture",1,1};r.press_force_profile=profile();r.technique=TechniquePathType::kPress;
    r.contact_pose.header.frame_id="world";r.surface_normal.z=1;r.surface_tangent.y=1;
    r.press.stroke=r.press.cycle_duration=r.press.sample_period=r.press.maximum_speed=0;r.press.cycles=1;
    r.press.hold_duration=0;r.execute=true;r.parameters_confirmed=true;r.execution_environment="real";return r;}
};
TEST_F(Fixture, PlanOnlyDoesNotZeroEnableOrMove) {
 auto r=request();r.execution_mode=MassageExecutionMode::kPlanOnly;const auto result=machine.run(r);
 EXPECT_TRUE(result.success)<<result.message;EXPECT_EQ(f->starts,0);EXPECT_EQ(ft->writes,0);EXPECT_EQ(ex->calls,0);
}
TEST_F(Fixture, InvalidProfileAndSurfaceInitialPositionCannotWrite) {
 auto r=request();r.press_force_profile.ready=false;EXPECT_FALSE(machine.run(r).success);ASSERT_TRUE(machine.reset());
 r=request();f->z=0;EXPECT_FALSE(machine.run(r).success);EXPECT_EQ(f->starts,0);EXPECT_EQ(ft->writes,0);EXPECT_EQ(ex->calls,0);
}
TEST_F(Fixture, ZeroHoldStillBuildsAndReleasesTwoWholeCycles) {
 auto r=request();r.press.cycles=2;auto result=machine.run(r);ASSERT_TRUE(result.success)<<result.message;
 EXPECT_EQ(result.completed_technique_cycles,2);EXPECT_EQ(f->completes,2);EXPECT_EQ(contact->releases,2);EXPECT_TRUE(result.contact.separated);
}
TEST_F(Fixture, CancelLatchesIdentityAndExplicitRecoveryDoesNotReplayCycle) {
 auto r=request();r.press.hold_duration=2;
 r.on_contact_feedback=[&](const Contact & c) {if (c.stage==Contact::HOLDING) machine.cancel();};
 auto result=machine.run(r);EXPECT_FALSE(result.success);EXPECT_TRUE(machine.press_recovery_required());EXPECT_FALSE(machine.reset());
 const auto id=result.contact.session_id;ASSERT_FALSE(id.empty());
 EXPECT_FALSE(machine.recover_press_contact("other",1,id,{}).success);
 EXPECT_FALSE(machine.recover_press_contact("test",2,id,{}).success);
 auto recovered=machine.recover_press_contact("test",1,id,{});ASSERT_TRUE(recovered.success)<<recovered.message;
 EXPECT_EQ(f->starts,1);EXPECT_EQ(f->completes,1);EXPECT_FALSE(machine.press_recovery_required());
 ASSERT_TRUE(machine.reset());EXPECT_TRUE(machine.run(request()).success);
}
TEST_F(Fixture, FailedReleaseRetainsRecoveryAndCompletedCountIsZero) {
 auto r=request();f->fail_complete=true;auto result=machine.run(r);EXPECT_FALSE(result.success);
 EXPECT_EQ(result.completed_technique_cycles,0);EXPECT_TRUE(machine.press_recovery_required());EXPECT_FALSE(machine.reset());
}
TEST_F(Fixture, WrongSignCannotSatisfyContact) {
 auto r=request();f->wrench=-1;auto result=machine.run(r);EXPECT_FALSE(result.success);
 EXPECT_FALSE(result.contact_detected);EXPECT_TRUE(machine.press_recovery_required());
}
TEST_F(Fixture, BriefInstabilityPausesEffectiveHold) {
 auto r=request();r.press.hold_duration=.08;std::optional<std::chrono::steady_clock::time_point> began;
 r.on_contact_feedback=[&](const Contact & c) {if (c.stage!=Contact::HOLDING) return;
   if (!began) began=std::chrono::steady_clock::now();
   const auto t=std::chrono::duration<double>(std::chrono::steady_clock::now()-*began).count();
   f->wrench=t>.02 && t<.055 ? .6 : 1;
 };
 const auto result=machine.run(r);ASSERT_TRUE(result.success)<<result.message;
 EXPECT_GE(result.contact.effective_hold_duration,.08);EXPECT_GT(result.contact.hold_wall_duration,.11);
}
TEST_F(Fixture, CombinationContactPreflightDoesNotRequireFreeSpaceTerminalOrWriteForce) {
  auto r = request();
  auto planning_machine = std::make_shared<MassageTaskStateMachine>(
    planner, gates, gates, gates, ex, f, ft, std::make_shared<Scene>(), contact);
  TechniqueTaskDispatcherConfig config;
  config.base_request = r;
  TechniqueTaskDispatcher dispatcher(planning_machine, config);
  TechniqueTaskRequest task;
  task.task_id = "contact_preflight";
  task.revision = 1;
  task.environment = TechniqueTaskEnvironment::kReal;
  task.execution_mode = TechniqueTaskExecutionMode::kCompliantContact;
  task.execute = true;
  task.parameters_confirmed = true;
  TechniqueSegment segment;
  segment.segment_id = "press";
  segment.technique = TechniquePathType::kPress;
  segment.work_point.frame_id = "world";
  segment.work_point.position = r.contact_pose.pose.position;
  segment.direction.surface_normal = r.surface_normal;
  segment.direction.tangent_direction = r.surface_tangent;
  segment.parameters = r.press;
  segment.press_force = r.press_force;
  task.segments = {segment};
  const auto result = dispatcher.preflight(task, 0U, [] {return false;});
  ASSERT_TRUE(result.accepted) << result.message;
  EXPECT_EQ(ex->calls, 0);
  EXPECT_EQ(ft->writes, 0);
  EXPECT_EQ(f->starts, 0);
  EXPECT_TRUE(dispatcher.reset_after_segment());
}

TEST(PressProfile, MissingValuesAndClearanceBudgetFailClosed) {
 EXPECT_FALSE(PressForceProfile{}.validate(1).empty());auto p=profile();EXPECT_TRUE(p.validate(1).empty());
 p.clearance=.002;p.position_tolerance=.003;EXPECT_FALSE(p.validate(1).empty());
 p=profile();EXPECT_FALSE(p.validate(NAN).empty());EXPECT_FALSE(p.validate(4).empty());
}
TEST_F(Fixture, SceneFailureAfterReleaseCanRecoverWithoutReleasingAgain) {
 scene->fail_restore=true;const auto result=machine.run(request());
 ASSERT_FALSE(result.success);ASSERT_TRUE(machine.press_recovery_required());
 ASSERT_FALSE(result.contact.session_id.empty());EXPECT_EQ(f->begins,1);EXPECT_EQ(f->completes,1);
 scene->fail_restore=false;
 EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
 EXPECT_EQ(f->begins,1);EXPECT_EQ(f->starts,1);EXPECT_TRUE(machine.reset());
}
TEST_F(Fixture, PartialScenePreparationUsesCleanupOnlyRecovery) {
 scene->fail_prepare=true;scene->fail_restore=true;
 const auto result=machine.run(request());
 ASSERT_TRUE(machine.press_recovery_required());EXPECT_EQ(result.primary_error,MassageTaskError::kSceneFailed);
 EXPECT_EQ(scene->restore_calls,1); // failed prepare must still reach the restore owner
 scene->fail_restore=false;
 EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
 EXPECT_EQ(scene->restore_calls,2);
 EXPECT_EQ(f->starts,0);EXPECT_EQ(f->begins,0);EXPECT_EQ(ft->writes,0);EXPECT_EQ(ex->calls,0);
}
TEST_F(Fixture, ThrowingPlanningCancelCallbackCannotSkipSceneCleanup) {
 auto r=request();r.planning_canceled=[]()->bool {throw std::runtime_error("planning callback exception");};
 const auto result=machine.run(r);
 EXPECT_FALSE(result.success);EXPECT_TRUE(result.recovery_succeeded);EXPECT_TRUE(machine.reset());
 EXPECT_EQ(f->starts,0);EXPECT_EQ(ft->writes,0);EXPECT_EQ(ex->calls,0);
}
TEST_F(Fixture, RecoverySceneFailurePreservesCompletedRelease) {
 auto r=request();r.press.hold_duration=.1;
 r.on_contact_feedback=[&](const Contact & c){if(c.stage==Contact::HOLDING) machine.cancel();};
 const auto first=machine.run(r);ASSERT_TRUE(machine.press_recovery_required());
 scene->fail_restore=true;
 EXPECT_FALSE(machine.recover_press_contact("test",1,first.contact.session_id,{}).success);
 EXPECT_EQ(f->completes,1);scene->fail_restore=false;
 EXPECT_TRUE(machine.recover_press_contact("test",1,first.contact.session_id,{}).success);
 EXPECT_EQ(f->begins,1);EXPECT_EQ(f->starts,1);
}
TEST_F(Fixture, BackendResetFailureDoesNotRestartReleasedLease) {
 f->fail_reset=true;const auto result=machine.run(request());
 ASSERT_FALSE(result.success);ASSERT_TRUE(machine.press_recovery_required());EXPECT_EQ(f->completes,1);
 f->fail_reset=false;
 EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
 EXPECT_EQ(f->begins,1);
}
TEST_F(Fixture, FeedbackExceptionStillStoresOriginalRecoveryIdentity) {
 auto r=request();r.on_contact_feedback=[](const Contact & c){
  if(!c.session_id.empty()) throw std::runtime_error("feedback exception");};
 const auto result=machine.run(r);EXPECT_FALSE(result.success);EXPECT_GT(f->stops,0);
 ASSERT_TRUE(machine.press_recovery_matches("test",1,result.contact.session_id));
 EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
}
TEST_F(Fixture, StopExceptionCannotDiscardBlockedRequest) {
 f->throw_stop=true;f->wrench=-1;const auto result=machine.run(request());
 EXPECT_FALSE(result.success);EXPECT_FALSE(result.last_execution_result.stop_confirmed());
 EXPECT_NE(result.message.find("stop exception"), std::string::npos);
 EXPECT_FALSE(result.contact.stop_confirmed);
 EXPECT_TRUE(machine.press_recovery_matches("test",1,result.contact.session_id));
 f->throw_stop=false;
 EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
}
TEST_F(Fixture, StaleStopFlagsCannotConfirmCleanup) {
 auto r=request();r.press.hold_duration=.1;
 r.on_contact_feedback=[&](const Contact & c){if(c.stage==Contact::HOLDING) {
  f->bad_age=true;machine.cancel();
 }};
 const auto result=machine.run(r);
 EXPECT_FALSE(result.last_execution_result.stop_confirmed());
 EXPECT_FALSE(result.contact.stop_confirmed);EXPECT_FALSE(result.contact.force_disabled);
 ASSERT_TRUE(machine.press_recovery_required());f->bad_age=false;
 EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
}
TEST_F(Fixture, CancelBeforeZeroDoesNotWriteFt) {
 auto r=request();int prepares=0;r.on_contact_feedback=[&](const Contact & c){
  if(c.stage==Contact::PREPARING && ++prepares==2) machine.cancel();};
 const auto result=machine.run(r);EXPECT_FALSE(result.success);EXPECT_EQ(ft->writes,0);EXPECT_EQ(f->starts,0);
}
TEST_F(Fixture, CancelInBackendResetDoesNotStartForce) {
 f->on_reset=[&]{machine.cancel();};const auto result=machine.run(request());
 EXPECT_FALSE(result.success);EXPECT_EQ(f->starts,0);
}
TEST_F(Fixture, CancelDuringFinalSceneRestoreCannotReportSuccess) {
 scene->on_restore=[&]{machine.cancel();};const auto result=machine.run(request());
 EXPECT_FALSE(result.success);EXPECT_EQ(result.primary_error,MassageTaskError::kCanceled);
 EXPECT_TRUE(result.recovery_succeeded);EXPECT_TRUE(machine.reset());
}
TEST_F(Fixture, ActualSearchPlanMustPassAlignmentGate) {
 gates->reject_alignment=4;const auto result=machine.run(request());
 EXPECT_FALSE(result.success);EXPECT_EQ(result.primary_error,MassageTaskError::kToolAlignmentFailed);
 EXPECT_TRUE(machine.press_recovery_required());EXPECT_EQ(contact->releases,0);
}
TEST_F(Fixture, ActualReleasePlanMustPassAlignmentGate) {
 gates->reject_alignment=5;const auto result=machine.run(request());
 EXPECT_FALSE(result.success);EXPECT_EQ(contact->releases,0);EXPECT_TRUE(machine.press_recovery_required());
}
TEST_F(Fixture, ActualReturnUsesSurfaceClearanceGate) {
 auto r=request();r.return_to_standby=true;gates->reject_safety=2;
 const auto result=machine.run(r);EXPECT_FALSE(result.success);EXPECT_EQ(ex->calls,1);
 EXPECT_EQ(gates->safety_calls,2);EXPECT_TRUE(result.contact.separated);
}
TEST_F(Fixture, InvalidEnvironmentOrIdentityNeverWrites) {
 for(int i=0;i<3;++i) {auto r=request();
  if(i==0) r.execution_environment="typo";else if(i==1) r.root_task_id.clear();else r.task_revision=0;
  EXPECT_FALSE(machine.run(r).success);ASSERT_TRUE(machine.reset());
 }
 EXPECT_EQ(ex->calls,0);EXPECT_EQ(ft->writes,0);EXPECT_EQ(f->starts,0);
}
TEST_F(Fixture, MissingExecutorIsRejectedBeforePlanning) {
 MassageTaskStateMachine no_executor{planner,gates,gates,gates,nullptr,f,ft,scene,contact};
 EXPECT_FALSE(no_executor.run(request()).success);EXPECT_EQ(planner->calls,0);
}
TEST_F(Fixture, NonFiniteFeedbackCannotReachMotionOrZero) {
 f->bad_age=true;EXPECT_FALSE(machine.run(request()).success);ASSERT_TRUE(machine.reset());
 f->bad_age=false;f->bad_joint=true;EXPECT_FALSE(machine.run(request()).success);
 EXPECT_EQ(ex->calls,0);EXPECT_EQ(ft->writes,0);
}

// 以下回归只使用内存替身，覆盖诊断传递及原有恢复阻断。
TEST(PressProfileDiagnostics, IdentifiesUnconfirmedFieldAndNonFiniteSpeed) {
  auto configuration = profile();
  configuration.mode_switch_confirmed = false;
  EXPECT_NE(configuration.validate(1).find("mode_switch_confirmed"), std::string::npos);
  configuration.mode_switch_confirmed = true;
  configuration.load_speed = NAN;
  EXPECT_NE(configuration.validate(1).find("load_speed"), std::string::npos);
}
TEST(PressProfileDiagnostics, ReportsGeometryRelationWithBothBudgets) {
  auto configuration = profile();
  configuration.maximum_release_distance = 0.001;
  const auto message = configuration.validate(1);
  EXPECT_NE(message.find("maximum_release_distance"), std::string::npos);
  EXPECT_NE(message.find("left="), std::string::npos);
  EXPECT_NE(message.find("right="), std::string::npos);
}
TEST(PressFeedbackDiagnostics, SeparatesModeAgeAndForceLimitFailures) {
  Force backend;
  auto sample = backend.feedback();
  sample.mode_age = 0.2;
  auto check = press_detail::check_protected_sample(sample, profile());
  ASSERT_FALSE(check);
  EXPECT_NE(check.message().find("mode_age"), std::string::npos);
  sample.mode_age = 0;
  sample.wrench[2] = 10;
  check = press_detail::check_protected_sample(sample, profile());
  ASSERT_FALSE(check);
  EXPECT_EQ(check.error, MassageTaskError::kForceLimitExceeded);
  EXPECT_NE(check.message().find("abs(Fz)"), std::string::npos);
}
TEST_F(Fixture, ExecutionFailureRetainsBackendReasonAndCategory) {
  ex->fail_on_call = 1;
  const auto result = machine.run(request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.primary_error, MassageTaskError::kExecutionFailed);
  EXPECT_NE(result.primary_message.find("backend failure 42"), std::string::npos);
  EXPECT_EQ(f->starts, 0);
}
TEST_F(Fixture, ReturnFailureIsExecutionFailureAfterConfirmedRelease) {
  ex->fail_on_call = 2;
  auto input = request();
  input.return_to_standby = true;
  const auto result = machine.run(input);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.primary_error, MassageTaskError::kExecutionFailed);
  EXPECT_NE(result.primary_message.find("backend failure 42"), std::string::npos);
  EXPECT_EQ(f->completes, 1);
  EXPECT_TRUE(result.recovery_succeeded);
}
TEST_F(Fixture, SearchFaultRetainsSampleReasonAndRecoveryLatch) {
  auto input = request();
  input.on_contact_feedback = [&](const Contact & state) {
    if (state.stage == Contact::SEARCHING) f->bad_age = true;
  };
  const auto result = machine.run(input);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.primary_message.find("实际决策时读取时钟/身份/区间无效"), std::string::npos);
  EXPECT_EQ(result.completed_technique_cycles, 0);
  EXPECT_TRUE(machine.press_recovery_required());
}
TEST_F(Fixture, CommonValidationNamesFieldBeforeAnyMotion) {
  auto input = request();
  input.planning_timeout = NAN;
  const auto result = machine.run(input);
  EXPECT_NE(result.message.find("planning_timeout"), std::string::npos);
  EXPECT_EQ(ex->calls, 0);
  EXPECT_EQ(f->starts, 0);
}
TEST(TrajectorySamplingDiagnostics, SeparatesTimeJumpAndInspectionFailure) {
  std::size_t budget = 100;
  std::string error;
  EXPECT_FALSE(massage_task::detail::inspect_joint_interval({0}, {0.1}, 0, [](const auto &) {return true;}, budget, &error));
  EXPECT_NE(error.find("同一时刻"), std::string::npos);
  error.clear();
  EXPECT_FALSE(massage_task::detail::inspect_joint_interval({0}, {0.1}, 1, [](const auto &) {return false;}, budget, &error));
  EXPECT_NE(error.find("sample="), std::string::npos);
}
TEST(NodeParameterDiagnostics, RejectsNaNAndIdentifiesParameter) {
  const auto error = massage_task::detail::validate_node_parameters(1, {{"native_ptp_max_speed", NAN, "rad/s", 1.0}});
  EXPECT_NE(error.find("native_ptp_max_speed"), std::string::npos);
}

TEST_F(Fixture, CancelDuringRejectedPrecontactPreservesCanceledCategory) {
  ex->fail_on_call = 1;
  ex->on_failure = [&] {machine.cancel();};
  const auto result = machine.run(request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.primary_error, MassageTaskError::kCanceled);
  EXPECT_EQ(f->starts, 0);
}

}

TEST_F(Fixture, CleanupStopConfirmationSurvivesLaterSceneFailure)
{
  ex->fail_on_call = 1;
  ex->failure_stop_confirmed = false;
  scene->fail_restore = true;
  f->physical_stop_confirmed = false;
  const auto first = machine.run(request());
  ASSERT_TRUE(machine.press_recovery_required());
  ASSERT_FALSE(first.last_execution_result.stop_confirmed());
  f->physical_stop_confirmed = true;
  const auto second = machine.recover_press_contact("test", 1, first.contact.session_id, {});
  ASSERT_FALSE(second.success);
  EXPECT_TRUE(second.last_execution_result.stop_confirmed());
  EXPECT_TRUE(second.contact.stop_confirmed);
  // A completed cleanup checkpoint submits no new motion and cannot authorize
  // motion using the historical confirmation when live feedback is stale.
  scene->fail_restore = false;
  // Separate modeled same-identity backend reconciliation; physical feedback
  // alone cannot clear the trajectory gate.
  ex->backend_pending = false;
  f->bad_age = true;
  EXPECT_TRUE(machine.recover_press_contact("test", 1, first.contact.session_id, {}).success);
  EXPECT_EQ(ex->calls, 1);
  EXPECT_EQ(f->starts, 0);
  EXPECT_EQ(f->begins, 0);
}

TEST_F(Fixture, CancelDuringRecoverySceneRestoreKeepsCompletedSteps)
{
  auto input = request();
  input.press.hold_duration = .1;
  input.on_contact_feedback = [&](const Contact &state) {
    if (state.stage == Contact::HOLDING) machine.cancel();
  };
  const auto first = machine.run(input);
  ASSERT_TRUE(machine.press_recovery_required());
  scene->on_restore = [&] {machine.cancel();};
  EXPECT_FALSE(machine.recover_press_contact("test", 1, first.contact.session_id, {}).success);
  const int restored = scene->restore_calls;
  scene->on_restore = {};
  EXPECT_TRUE(machine.recover_press_contact("test", 1, first.contact.session_id, {}).success);
  EXPECT_EQ(scene->restore_calls, restored);
  EXPECT_EQ(f->starts, 1);
  EXPECT_EQ(f->begins, 1);
  EXPECT_EQ(f->completes, 1);
}

TEST_F(Fixture, FailedOrUnknownStartRetainsRecoverableIdentityWithoutReplay)
{
  f->fail_start_after_enable = true;
  const auto failed = machine.run(request());
  ASSERT_TRUE(machine.press_recovery_required());
  EXPECT_EQ(failed.contact.session_id, "observed-lease");
  EXPECT_EQ(failed.completed_technique_cycles, 0);
  ASSERT_TRUE(machine.recover_press_contact("test", 1, failed.contact.session_id, {}).success);
  EXPECT_EQ(f->starts, 1);
  ASSERT_TRUE(machine.reset());
  f->fail_start_after_enable = false;
  f->throw_start_after_enable = true;
  const auto unknown = machine.run(request());
  ASSERT_TRUE(machine.press_recovery_required());
  EXPECT_EQ(unknown.contact.session_id, request().task_id + "/force/1");
  EXPECT_NE(unknown.primary_message.find("START reply lost"), std::string::npos);
  EXPECT_EQ(unknown.completed_technique_cycles, 0);
  ASSERT_TRUE(machine.recover_press_contact("test", 1, unknown.contact.session_id, {}).success);
  EXPECT_EQ(f->starts, 2);
  EXPECT_EQ(f->completes, 2);
}

TEST(PressStages, SearchNeedsContinuousNewSamplesAndReportsDeadlineAndIdentity)
{
  using namespace massage_task::press_detail;
  const auto configuration = profile();
  Force backend;
  backend.active = true;
  backend.id = "lease";
  auto sample = backend.feedback();
  auto now = StageClock::time_point{} + std::chrono::seconds(1);
  SearchBuildProgress progress(now);
  sample.wrench_stamp_nanoseconds = 1;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  EXPECT_EQ(evaluate_search_build(progress, sample, configuration, 1, "lease", now).action,
            PressStageDecision::Action::kContinue);
  EXPECT_FALSE(progress.contact_detected);
  now += std::chrono::milliseconds(20);
  EXPECT_EQ(evaluate_search_build(progress, sample, configuration, 1, "lease", now).action,
            PressStageDecision::Action::kContinue);
  EXPECT_FALSE(progress.contact_detected); // a repeated stamp never completes contact
  sample.wrench[2] = 0;
  sample.wrench_stamp_nanoseconds = 2;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  evaluate_search_build(progress, sample, configuration, 1, "lease", now);
  sample.wrench[2] = 1;
  now += std::chrono::nanoseconds(1);
  sample.wrench_stamp_nanoseconds = 3;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  evaluate_search_build(progress, sample, configuration, 1, "lease", now);
  now += std::chrono::milliseconds(6);
  sample.wrench_stamp_nanoseconds = 4;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  evaluate_search_build(progress, sample, configuration, 1, "lease", now);
  EXPECT_TRUE(progress.contact_detected);
  now += std::chrono::milliseconds(11);
  sample.wrench_stamp_nanoseconds = 5;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  EXPECT_EQ(evaluate_search_build(progress, sample, configuration, 1, "lease", now).action,
            PressStageDecision::Action::kComplete);
  EXPECT_EQ(evaluate_search_build(progress, sample, configuration, 1, "other", now).error,
            MassageTaskError::kComplianceFailed);
  sample.stale = true;
  EXPECT_NE(evaluate_search_build(progress, sample, configuration, 1, "lease", now, true).error,
            MassageTaskError::kCanceled); // protection keeps precedence over post-sample cancel
  sample.stale = false;
  EXPECT_EQ(evaluate_search_build(progress, sample, configuration, 1, "lease", now, true).error,
            MassageTaskError::kCanceled);
  SearchBuildProgress timeout(now);
  sample.wrench[2] = 0;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>((now+std::chrono::seconds(1)).time_since_epoch()).count(),6);
  EXPECT_EQ(evaluate_search_build(timeout, sample, configuration, 1, "lease",
                                 now + std::chrono::seconds(1)).error,
            MassageTaskError::kContactNotDetected);
}

TEST(PressStages, HoldPausesResumesAndDoesNotCountDuplicateSamples)
{
  using namespace massage_task::press_detail;
  const auto configuration = profile();
  Force backend;
  backend.active = true;
  backend.id = "lease";
  auto sample = backend.feedback();
  auto now = StageClock::time_point{} + std::chrono::seconds(1);
  HoldProgress progress(now);
  sample.wrench_stamp_nanoseconds = 1;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  evaluate_hold(progress, sample, configuration, 1, .1, "lease", now);
  now += std::chrono::milliseconds(10);
  evaluate_hold(progress, sample, configuration, 1, .1, "lease", now);
  EXPECT_EQ(progress.effective_duration, 0);
  sample.wrench_stamp_nanoseconds = 2;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  sample.wrench[2] = .6;
  evaluate_hold(progress, sample, configuration, 1, .1, "lease", now);
  EXPECT_FALSE(progress.counting);
  now += std::chrono::milliseconds(10);
  sample.wrench_stamp_nanoseconds = 3;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  sample.wrench[2] = 1;
  evaluate_hold(progress, sample, configuration, 1, .1, "lease", now);
  now += std::chrono::milliseconds(11);
  sample.wrench_stamp_nanoseconds = 4;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  evaluate_hold(progress, sample, configuration, 1, .1, "lease", now);
  EXPECT_TRUE(progress.counting);
  EXPECT_EQ(progress.effective_duration, 0);
  now += std::chrono::milliseconds(10);
  sample.wrench_stamp_nanoseconds = 5;
  read_at(sample,std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count(),sample.wrench_stamp_nanoseconds);
  evaluate_hold(progress, sample, configuration, 1, .1, "lease", now);
  EXPECT_NEAR(progress.effective_duration, .01, 1e-9);
  EXPECT_EQ(evaluate_hold(progress, sample, configuration, 1, .1, "lease",
                         now + std::chrono::seconds(1)).action,
            PressStageDecision::Action::kFail);
  sample.stale = true;
  EXPECT_EQ(evaluate_hold(progress, sample, configuration, 1, .1, "lease", now).action,
            PressStageDecision::Action::kFail);
}

TEST_F(Fixture, OverDepthFaultKeepsIdentityAndCannotIssueReleaseGoal)
{
  auto r=request(); r.press.hold_duration=.02;
  r.on_contact_feedback=[&](const Contact &c) {
    if (c.stage==Contact::HOLDING) f->z=-r.press_force_profile.maximum_depth-.001;
  };
  const auto result=machine.run(r);
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(machine.press_recovery_required());
  EXPECT_EQ(result.completed_technique_cycles,0U);
  EXPECT_EQ(contact->releases,0);
  EXPECT_EQ(f->completes,0);
  EXPECT_FALSE(machine.reset());
  EXPECT_TRUE(machine.press_recovery_matches(r.root_task_id,r.task_revision,result.contact.session_id));
  const auto recovered=machine.recover_press_contact(r.root_task_id,r.task_revision,result.contact.session_id,{});
  EXPECT_FALSE(recovered.success);
  EXPECT_FALSE(recovered.contact.separated);
  EXPECT_FALSE(recovered.contact.configuration_restored);
  EXPECT_EQ(contact->releases,0);
  EXPECT_EQ(f->completes,0);
}

TEST(PressStages, ReadCursorRejectsRollbackClockAndSourceChanges)
{
  using namespace massage_task::press_detail;
  Force backend; backend.active=true; backend.id="lease";
  auto sample=backend.feedback(); read_at(sample,1000000000,1);
  PressReadCursor cursor;
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kFirst);
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kDuplicate);
  sample.read_batch.end_monotonic_ns=sample.used_monotonic_ns+1;
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kInvalid);
  sample.read_batch.end_monotonic_ns=sample.read_batch.start_monotonic_ns;
  sample.read_batch.start_monotonic_ns-=1;
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kInvalid);
  sample.read_batch.start_monotonic_ns+=1;
  sample.wrench_stamp_nanoseconds-=9000000000; // Unix jump does not change this host interval.
  read_at(sample,1020000000,2);
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kContinuous);
  read_at(sample,1030000000,1);
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kInvalid);
  read_at(sample,1200000000,3);
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kGap);
  sample.read_batch.boot_id="foreign-boot";
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kInvalid);
  sample.read_batch.boot_id=massage_msgs::host_clock::boot_id();
  sample.read_batch.reader_instance_id="restarted-reader";
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kInvalid);
  sample.read_batch.reader_instance_id="memory-fixture";
  sample.feedback_source="topic";
  EXPECT_EQ(cursor.accept(sample,.1).continuity,ReadContinuity::kInvalid);
}

TEST(PressStages, LongGapCannotCompleteStableOrEffectiveHold)
{
  using namespace massage_task::press_detail;
  const auto p=profile(); Force backend; backend.active=true; backend.id="lease";
  auto sample=backend.feedback(); auto now=StageClock::time_point{}+std::chrono::seconds(1);
  const auto put=[&](int ms,uint64_t id) {
    now=StageClock::time_point{}+std::chrono::milliseconds(1000+ms);
    read_at(sample,(1000LL+ms)*1000000,id);
  };
  SearchBuildProgress search(now); put(0,1); evaluate_search_build(search,sample,p,1,"lease",now);
  put(200,2); evaluate_search_build(search,sample,p,1,"lease",now);
  EXPECT_FALSE(search.contact_detected); EXPECT_FALSE(search.stable);
  HoldProgress hold(now); evaluate_hold(hold,sample,p,1,.1,"lease",now);
  put(400,3); evaluate_hold(hold,sample,p,1,.1,"lease",now);
  EXPECT_EQ(hold.effective_duration,0); EXPECT_FALSE(hold.counting);
  put(405,4); evaluate_hold(hold,sample,p,1,.1,"lease",now);
  EXPECT_EQ(hold.effective_duration,0);
  put(411,5); evaluate_hold(hold,sample,p,1,.1,"lease",now);
  EXPECT_TRUE(hold.counting); EXPECT_EQ(hold.effective_duration,0);
  put(421,6); evaluate_hold(hold,sample,p,1,.1,"lease",now);
  EXPECT_NEAR(hold.effective_duration,.01,1e-9);
}

TEST(PressStages, LateStableReadCannotEraseExpiredInstabilityGrace)
{
  using namespace massage_task::press_detail;
  auto p=profile(); p.feedback_timeout=1;
  Force backend; backend.active=true; backend.id="lease";
  auto sample=backend.feedback(); auto now=StageClock::time_point{}+std::chrono::seconds(1);
  HoldProgress hold(now); sample.wrench[2]=.6; read_at(sample,1000000000,1);
  evaluate_hold(hold,sample,p,1,.1,"lease",now);
  now+=std::chrono::milliseconds(1); sample.wrench[2]=1; read_at(sample,1001000000,2);
  evaluate_hold(hold,sample,p,1,.1,"lease",now);
  now+=std::chrono::milliseconds(210); read_at(sample,1211000000,3);
  EXPECT_EQ(evaluate_hold(hold,sample,p,1,.1,"lease",now).action,PressStageDecision::Action::kFail);
  EXPECT_FALSE(hold.counting);
}

TEST(PressStages, CachedSearchReadCannotCreditTimeBeforeHoldingStarted)
{
  using namespace massage_task::press_detail;
  const auto p=profile(); Force backend; backend.active=true; backend.id="lease";
  auto sample=backend.feedback(); const auto started=StageClock::time_point{}+std::chrono::milliseconds(1000);
  HoldProgress hold(started); read_at(sample,980000000,1);
  evaluate_hold(hold,sample,p,1,.1,"lease",started);
  read_at(sample,1020000000,2);
  evaluate_hold(hold,sample,p,1,.1,"lease",started+std::chrono::milliseconds(20));
  EXPECT_NEAR(hold.effective_duration,.02,1e-9);
  EXPECT_LE(hold.effective_duration,hold.wall_duration);
}

TEST(PressStages, UnifiedProfileUsesOriginalBatchAgeAndNeverCreditsDuplicates)
{
  using namespace massage_task::press_detail;
  auto p=profile();p.feedback_timeout=massage_msgs::FeedbackTimingPolicy::control_seconds;
  Force backend;backend.active=true;backend.id="lease";
  auto sample=backend.feedback();read_at(sample,1000000000,1);
  const auto started=StageClock::time_point{}+std::chrono::seconds(1);
  for(const auto age:{180000000LL,200000000LL,200000001LL}) {
    const auto now=started+std::chrono::nanoseconds(age);
    SearchBuildProgress search(started);HoldProgress hold(started);
    EXPECT_EQ(evaluate_search_build(search,sample,p,1,"lease",now).action==PressStageDecision::Action::kFail,
              age>200000000LL);
    EXPECT_EQ(evaluate_hold(hold,sample,p,1,.1,"lease",now).action==PressStageDecision::Action::kFail,
              age>200000000LL);
    EXPECT_EQ(hold.effective_duration,0);
    if(age<=200000000LL) {
      evaluate_hold(hold,sample,p,1,.1,"lease",now);
      EXPECT_EQ(hold.effective_duration,0);
      EXPECT_EQ(evaluate_search_build(search,sample,p,1,"lease",now,true).error,MassageTaskError::kCanceled);
    }
  }
  EXPECT_EQ(sample.read_batch.start_monotonic_ns,1000000000);
}

TEST(PressStages, DecisionDelayRejectsBatchThatWasFreshAtFeedbackUse)
{
  using namespace massage_task::press_detail;
  const auto p=profile();Force backend;backend.active=true;backend.id="lease";
  auto sample=backend.feedback();read_at(sample,1000000000,1);
  const auto started=StageClock::time_point{}+std::chrono::seconds(1);
  SearchBuildProgress search(started);HoldProgress hold(started);
  const auto late=started+std::chrono::duration_cast<StageClock::duration>(std::chrono::duration<double>(p.feedback_timeout+.01));
  EXPECT_EQ(evaluate_search_build(search,sample,p,1,"lease",late).action,PressStageDecision::Action::kFail);
  EXPECT_EQ(evaluate_hold(hold,sample,p,1,.1,"lease",late).action,PressStageDecision::Action::kFail);
  EXPECT_EQ(hold.effective_duration,0);
}

TEST_F(Fixture, ReleaseCallbackDelayCannotContinueWithExpiredBatch)
{
  auto r=request();r.press.hold_duration=0;bool delayed=false;
  r.on_contact_feedback=[&](const Contact &c) {
    if(!delayed && c.stage==Contact::RELEASING && c.force_disabled) {
      delayed=true;std::this_thread::sleep_for(std::chrono::duration<double>(r.press_force_profile.feedback_timeout+.01));
    }
  };
  const auto result=machine.run(r);EXPECT_TRUE(delayed);EXPECT_FALSE(result.success);
  EXPECT_TRUE(machine.press_recovery_required());EXPECT_EQ(f->completes,0);
}

TEST_F(Fixture, ReleaseCallbackExpiredForceCannotRaiseObservedPeak)
{
  // Exercise the actual release monitor: only its first post-motion sample has
  // the high force, so no earlier fresh observation can legitimately count it.
  struct ReleaseForce : Force {
    mutable bool injected{false};
    ComplianceFeedback feedback() const override {
      auto sample=Force::feedback();
      if (releasing && z==.02 && !injected) {
        injected=true;sample.wrench[2]=9.0;
      }
      return sample;
    }
  };
  auto release_force=std::make_shared<ReleaseForce>();
  auto release_executor=std::make_shared<ContactExecutor>(release_force);
  MassageTaskStateMachine release_machine{planner,gates,gates,gates,ex,release_force,ft,scene,release_executor};
  auto r=request();bool delayed=false;
  r.on_contact_feedback=[&](const Contact &c) {
    if (!delayed && c.stage==Contact::RELEASING && c.force_disabled && c.normal_force==9.0) {
      delayed=true;
      std::this_thread::sleep_for(std::chrono::duration<double>(r.press_force_profile.feedback_timeout+.01));
    }
  };
  const auto result=release_machine.run(r);
  ASSERT_TRUE(release_force->injected);ASSERT_TRUE(delayed);
  EXPECT_FALSE(result.success);EXPECT_TRUE(release_machine.press_recovery_required());
  EXPECT_EQ(release_force->completes,0);
  EXPECT_DOUBLE_EQ(result.peak_normal_force,1.0);
}

TEST(PressObservedPeak, DecisionTimeExpiredForceCannotRaisePeak)
{
  using namespace massage_task::press_detail;
  const auto p=profile();Force backend;backend.active=true;backend.id="lease";
  auto sample=backend.feedback();sample.wrench[2]=9.0;read_at(sample,1000000000,1);
  const auto decision_time=Clock::time_point{}+std::chrono::seconds(1)+
    std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(p.feedback_timeout+.01));
  sample=decision_sample(sample,decision_time);
  ASSERT_FALSE(sample.stale);ASSERT_GT(sample.age,p.feedback_timeout);
  MassageTaskResult result;result.peak_normal_force=1.0;
  observe_peak(result,sample,p);
  EXPECT_DOUBLE_EQ(result.peak_normal_force,1.0);
}

TEST(PressObservedPeak, FreshForceCountsDespiteUnrelatedFeedbackGuardFailure)
{
  using namespace massage_task::press_detail;
  const auto p=profile();Force backend;backend.active=true;backend.id="lease";
  const auto fresh_force=backend.feedback();
  for (int guard=0;guard<4;++guard) {
    SCOPED_TRACE(guard);
    auto sample=fresh_force;sample.wrench[2]=9.0;
    if (guard==0) sample.mode_valid=false;
    if (guard==1) sample.tcp_age=NAN;
    if (guard==2) sample.mode_age=p.feedback_timeout+.01;
    if (guard==3) sample.tcp_position[0]=NAN;
    ASSERT_FALSE(check_fresh(sample,p));
    ASSERT_FALSE(sample.stale);ASSERT_GE(sample.age,0);ASSERT_LE(sample.age,p.feedback_timeout);
    MassageTaskResult result;result.peak_normal_force=1.0;
    observe_peak(result,sample,p);
    EXPECT_DOUBLE_EQ(result.peak_normal_force,9.0);
  }
}

TEST(PressObservedPeak, InvalidForceAgesCannotRaisePeakAndLifetimeBoundaryCounts)
{
  using namespace massage_task::press_detail;
  const auto p=profile();ComplianceFeedback sample;sample.stale=false;sample.wrench[2]=9.0;
  for (double age:{-1.0,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),p.feedback_timeout+.01}) {
    SCOPED_TRACE(age);sample.age=age;
    MassageTaskResult result;result.peak_normal_force=1.0;
    observe_peak(result,sample,p);
    EXPECT_DOUBLE_EQ(result.peak_normal_force,1.0);
  }
  sample.age=p.feedback_timeout;
  MassageTaskResult result;observe_peak(result,sample,p);
  EXPECT_DOUBLE_EQ(result.peak_normal_force,9.0);
}

TEST_F(Fixture, PreparationFailurePrecedesInitialContactGateAndDoesNotZeroOrMove) {
 struct Preparation: IForceControlPreparation {
   int calls=0;ComplianceRequest observed;
   ComplianceResult prepare(const ComplianceRequest &r,const std::shared_ptr<ExecutionCancellation> &,
     const ConfigurationObserver & = {}) override {
     ++calls;observed=r;return {false,ComplianceError::kFeedbackUnavailable,0,"discovery deadline"};
   }
 };
 auto preparation=std::make_shared<Preparation>();
 MassageTaskStateMachine prepared{planner,gates,gates,gates,ex,f,ft,scene,contact,preparation};
 const auto result=prepared.run(request());
 EXPECT_FALSE(result.success);EXPECT_EQ(preparation->calls,1);
 EXPECT_EQ(preparation->observed.target_wrench[2],-1);EXPECT_TRUE(preparation->observed.require_release_confirmation);
 EXPECT_EQ(f->reads,0u);EXPECT_EQ(f->starts,0);EXPECT_EQ(ft->writes,0);EXPECT_EQ(ex->calls,0);
 EXPECT_NE(result.message.find("discovery deadline"),std::string::npos);
}
TEST_F(Fixture, PeakIncludesHoldProtectionFailureBeforeGuardReturns)
{
  auto r=request(); r.press.hold_duration=.05;
  r.on_contact_feedback=[&](const Contact &c) {if(c.stage==Contact::HOLDING)f->wrench=9.0;};
  const auto result=machine.run(r);
  EXPECT_FALSE(result.success);
  EXPECT_DOUBLE_EQ(result.peak_normal_force,9.0);
}
TEST(PressObservedPeak, IncludesNumericProtectionFailureButRejectsInvalidAndStale)
{
  MassageTaskResult result; ComplianceFeedback sample; auto p=profile();
  sample.stale=false; sample.wrench[2]=8;
  massage_task::press_detail::observe_peak(result,sample,p);
  sample.wrench[2]=NAN; massage_task::press_detail::observe_peak(result,sample,p);
  sample.stale=true;sample.wrench[2]=100;
  massage_task::press_detail::observe_peak(result,sample,p);
  EXPECT_DOUBLE_EQ(result.peak_normal_force,8);
}

// Intentional business-regression probe: root must observe whether the retained
// journal now blocks a clean native no-op. No fake physical stop is permitted.
TEST_F(Fixture, CleanNativeNoopDoesNotCreateRecoveryResponsibility)
{
  ex->no_op_call = 1; gates->reject_current = true;
  const auto result = machine.run(request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.last_execution_result.evidence.submission, MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.last_execution_result.evidence.stop, StopEvidence::Unobserved);
  EXPECT_EQ(result.last_execution_result.responsibility, ExecutionResponsibility::None);
  EXPECT_EQ(ex->calls, 1); EXPECT_EQ(f->starts, 0);
  EXPECT_TRUE(result.recovery_succeeded) << "clean prior context must not acquire motion responsibility";
  EXPECT_FALSE(machine.press_recovery_required());
  const auto reads_before_recovery = f->reads;
  (void)machine.recover_press_contact("test", 1, result.contact.session_id, {});
  EXPECT_EQ(f->reads, reads_before_recovery) << "no fresh stop read is due for a zero-Goal attempt";
  EXPECT_EQ(ex->calls, 1); EXPECT_EQ(f->starts, 0);
}

// Mutation: success-only NoSubmission settlement falsely creates a recovery
// checkpoint for a clean failed validation, despite no delegate ownership.
TEST_F(Fixture, FailedCleanUnsentApproachKeepsOriginalFailureWithoutRecoveryDebt)
{
  ex->modeled_on_call=1;
  ex->modeled_result=ExecutionResult{false,ExecutionError::kRejected,17,
    "fixture validation rejected before send",ExecutionStatus::kFailed};
  const auto result=machine.run(request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.primary_error,MassageTaskError::kExecutionFailed);
  EXPECT_EQ(result.last_execution_result.error,ExecutionError::kRejected);
  EXPECT_EQ(result.last_execution_result.backend_error_code,17);
  EXPECT_EQ(result.last_execution_result.evidence.submission,MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.last_execution_result.evidence.stop,StopEvidence::Unobserved);
  EXPECT_EQ(result.last_execution_result.responsibility,ExecutionResponsibility::None);
  EXPECT_TRUE(result.recovery_succeeded);
  EXPECT_FALSE(machine.press_recovery_required());
  EXPECT_EQ(ex->calls,1); EXPECT_EQ(f->starts,0); EXPECT_EQ(ft->writes,0);
  const auto reads=f->reads;
  (void)machine.recover_press_contact("test",1,result.contact.session_id,{});
  EXPECT_EQ(f->reads,reads); EXPECT_EQ(ex->calls,1);
}

// Mutation: treating NotSubmitted as clear without its Pending dimension would
// erase an actual older owner when the new request is rejected before send.
TEST_F(Fixture, UnsentApproachCannotClearAnOlderPendingDelegate)
{
  ex->backend_pending=true;
  const auto result=machine.run(request());
  EXPECT_FALSE(result.success); EXPECT_FALSE(result.recovery_succeeded);
  EXPECT_EQ(result.last_execution_result.evidence.submission,MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.last_execution_result.evidence.stop,StopEvidence::Unobserved);
  EXPECT_EQ(result.last_execution_result.responsibility,ExecutionResponsibility::Pending);
  ASSERT_TRUE(machine.press_recovery_required()); EXPECT_FALSE(machine.reset());
  const auto recovery=machine.recover_press_contact("test",1,result.contact.session_id,{});
  EXPECT_FALSE(recovery.success);
  EXPECT_EQ(recovery.last_execution_result.responsibility,ExecutionResponsibility::Pending);
  EXPECT_EQ(ex->calls,1); EXPECT_EQ(f->starts,0); EXPECT_EQ(contact->releases,0);
}

// Mutation: broadly settling a failed attempt as unsent would erase an
// ambiguous send whose actual backend still owns recovery responsibility.
TEST_F(Fixture, UnknownApproachCannotBeSettledAsNoSubmission)
{
  ex->modeled_on_call=1;
  ex->modeled_result=ExecutionResult{false,ExecutionError::kExecutionFailed,0,
    "fixture ambiguous send",ExecutionStatus::kFailed,
    {MotionSubmission::Unknown,StopEvidence::Unconfirmed},ExecutionResponsibility::Pending};
  const auto result=machine.run(request());
  EXPECT_FALSE(result.success); EXPECT_FALSE(result.recovery_succeeded);
  EXPECT_EQ(result.last_execution_result.evidence.submission,MotionSubmission::Unknown);
  EXPECT_EQ(result.last_execution_result.evidence.stop,StopEvidence::Unconfirmed);
  EXPECT_EQ(result.last_execution_result.responsibility,ExecutionResponsibility::Pending);
  EXPECT_TRUE(machine.press_recovery_required()); EXPECT_FALSE(machine.reset());
  EXPECT_EQ(ex->calls,1); EXPECT_EQ(f->starts,0); EXPECT_EQ(ft->writes,0);
}

// Mutation: a scope cleanup that restores prior clear on every exit also
// restores it after a dispatched invocation throws without a trustworthy result.
TEST_F(Fixture, ThrowingApproachRetainsTheConservativePremark)
{
  ex->throw_on_call=1;
  const auto result=machine.run(request());
  EXPECT_FALSE(result.success); EXPECT_FALSE(result.recovery_succeeded);
  EXPECT_EQ(result.last_execution_result.responsibility,ExecutionResponsibility::Pending);
  EXPECT_TRUE(machine.press_recovery_required()); EXPECT_FALSE(machine.reset());
  const auto recovery=machine.recover_press_contact("test",1,result.contact.session_id,{});
  EXPECT_FALSE(recovery.success);
  EXPECT_EQ(recovery.last_execution_result.responsibility,ExecutionResponsibility::Pending);
  EXPECT_EQ(ex->calls,1); EXPECT_EQ(f->starts,0); EXPECT_EQ(contact->releases,0);
}

// Mutation: clearing all journal debt on NoSubmission instead of preserving
// independent scene responsibility incorrectly finishes cleanup.
TEST_F(Fixture, CleanNoopDoesNotEraseIndependentSceneRestorationDebt)
{
  ex->no_op_call=1; gates->reject_current=true; scene->fail_restore=true;
  const auto result=machine.run(request());
  EXPECT_FALSE(result.success); EXPECT_FALSE(result.recovery_succeeded);
  EXPECT_EQ(result.last_execution_result.evidence.submission,MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.last_execution_result.evidence.stop,StopEvidence::Unobserved);
  EXPECT_EQ(result.last_execution_result.responsibility,ExecutionResponsibility::None);
  ASSERT_TRUE(machine.press_recovery_required()); EXPECT_FALSE(machine.reset());
  EXPECT_GE(scene->restore_calls,1); EXPECT_EQ(f->starts,0);
  scene->fail_restore=false;
  EXPECT_TRUE(machine.recover_press_contact("test",1,result.contact.session_id,{}).success);
  EXPECT_EQ(ex->calls,1); EXPECT_EQ(f->starts,0); EXPECT_EQ(contact->releases,0);
}

// Mutation: replacing cumulative evidence with the final raw no-op erases
// the earlier real submitted contact motion.
TEST_F(Fixture, NoopReturnPreservesEarlierSubmittedMotionEvidence)
{
  ex->no_op_call=2;
  auto input=request(); input.return_to_standby=true;
  const auto result=machine.run(input);
  EXPECT_TRUE(result.success)<<result.message;
  EXPECT_TRUE(result.recovery_succeeded); EXPECT_FALSE(machine.press_recovery_required());
  EXPECT_EQ(result.last_execution_result.evidence.submission,MotionSubmission::Submitted);
  EXPECT_EQ(result.last_execution_result.evidence.stop,StopEvidence::Confirmed);
  EXPECT_EQ(result.last_execution_result.responsibility,ExecutionResponsibility::None);
  EXPECT_EQ(ex->calls,2); EXPECT_EQ(f->completes,1); EXPECT_EQ(contact->releases,1);
}

namespace {
std::vector<YAML::Node> recorded_events(const std::string &directory)
{
  std::ifstream input(directory+"/events.jsonl");
  std::vector<YAML::Node> rows;
  std::string line;
  while (std::getline(input,line)) rows.push_back(YAML::Load(line));
  return rows;
}
class ObservedPreparation:public IForceControlPreparation
{
public:
  enum class Finish {Failure, Canceled, Exception, NoReceipt};
  std::shared_ptr<Force> force;
  Finish finish;
  ComplianceRequest observed;
  int calls=0;
  std::function<void()> after_configuration;
  ObservedPreparation(std::shared_ptr<Force> f,Finish value):force(std::move(f)),finish(value){}
  ComplianceResult prepare(const ComplianceRequest &r,
    const std::shared_ptr<ExecutionCancellation> &,
    const ConfigurationObserver &observer={}) override
  {
    ++calls;observed=r;
    if (finish!=Finish::NoReceipt)
    {
      auto configured=force->operation("CONFIGURE",
        {true,ComplianceError::kNone,0,"fixture CONFIGURE returned",ComplianceStatus::kIdle},
        r.request_id,r.request_id);
      if (observer) observer(configured);
      // The observer must own a value, not retain this temporary by reference.
      configured.evidence.command_identity.target_session_id="changed-after-callback";
      configured.result.message="changed-after-callback";
      if (after_configuration) after_configuration();
    }
    if (finish==Finish::Exception) throw std::runtime_error("exception after CONFIGURE");
    return {false,ComplianceError::kFeedbackUnavailable,0,
      finish==Finish::NoReceipt ? "preparation before CONFIGURE" : "post-CONFIGURE wait failed",
      ComplianceStatus::kFault};
  }
};
void check_preparation_recording(Fixture &fixture,ObservedPreparation::Finish finish)
{
  auto preparation=std::make_shared<ObservedPreparation>(fixture.f,finish);
  MassageTaskStateMachine prepared{fixture.planner,fixture.gates,fixture.gates,fixture.gates,
    fixture.ex,fixture.f,fixture.ft,fixture.scene,fixture.contact,preparation};
  if (finish==ObservedPreparation::Finish::Canceled)
    preparation->after_configuration=[&prepared]{prepared.cancel();};
  auto r=fixture.request();
  PressRecordingConfig config;
  config.root="/tmp/a2-press-preparation-"+std::to_string(::getpid())+"-"+
    std::to_string(massage_msgs::host_clock::monotonic_ns());
  r.press_recorder=std::make_shared<PressTrialRecorder>(config);
  ASSERT_TRUE(r.press_recorder->begin(r));
  const auto result=prepared.run(r);
  const auto saved=r.press_recorder->finalize(result);
  ASSERT_TRUE(saved.complete)<<saved.error;
  EXPECT_FALSE(result.success);EXPECT_EQ(preparation->calls,1);
  EXPECT_EQ(fixture.f->reads,0U);EXPECT_EQ(fixture.f->starts,0);
  EXPECT_EQ(fixture.ft->writes,0);EXPECT_EQ(fixture.ex->calls,0);
  if (finish==ObservedPreparation::Finish::Canceled)
    EXPECT_EQ(result.primary_error,MassageTaskError::kCanceled);
  int configurations=0,summaries=0;
  for (const auto &row:recorded_events(saved.directory))
  {
    const auto event=row["event"].as<std::string>("");
    if (event=="CONFIGURE")
    {
      ++configurations;EXPECT_TRUE(row["success"].as<bool>());
      EXPECT_EQ(row["command_identity"]["target_session_id"].as<std::string>(),preparation->observed.request_id);
      EXPECT_EQ(row["message"].as<std::string>(),"fixture CONFIGURE returned");
    }
    if (event=="PREPARE_FORCE")
    {
      ++summaries;EXPECT_EQ(row["record_kind"].as<std::string>(),"preparation_summary");
      const bool returned=finish!=ObservedPreparation::Finish::Exception;
      EXPECT_EQ(row["returned"].as<bool>(),returned);
      EXPECT_EQ(row["configuration_receipt"]["available"].as<bool>(),finish!=ObservedPreparation::Finish::NoReceipt);
      EXPECT_FALSE(row["command_delivery"]);EXPECT_FALSE(row["command_outcome"]);
      EXPECT_FALSE(row["sdk_error"]);EXPECT_FALSE(row["owner_after"]);EXPECT_FALSE(row["force_session_id"]);
      if (returned) EXPECT_FALSE(row["result"]["success"].as<bool>());
      else {
        EXPECT_TRUE(row["result"].IsNull());
        EXPECT_EQ(row["exception"].as<std::string>(),"exception after CONFIGURE");
      }
    }
  }
  EXPECT_EQ(configurations,finish==ObservedPreparation::Finish::NoReceipt ? 0 : 1);
  EXPECT_EQ(summaries,1);
  std::filesystem::remove_all(config.root);
}
}  // namespace

TEST_F(Fixture, ConfigurationReceiptSurvivesLaterPreparationFailure)
{check_preparation_recording(*this,ObservedPreparation::Finish::Failure);}
TEST_F(Fixture, ConfigurationReceiptSurvivesLaterPreparationCancel)
{check_preparation_recording(*this,ObservedPreparation::Finish::Canceled);}
TEST_F(Fixture, PreparationWithoutConfigurationReceiptRemainsUnavailable)
{check_preparation_recording(*this,ObservedPreparation::Finish::NoReceipt);}
TEST_F(Fixture, ConfigurationReceiptSurvivesPreparationExceptionWithoutFakeSummary)
{check_preparation_recording(*this,ObservedPreparation::Finish::Exception);}
TEST_F(Fixture, AtomicCommandRecordingKeepsReleasedTargetWithoutLoggingQueries)
{
  auto r=request();
  PressRecordingConfig config;
  config.root="/tmp/a2-press-command-"+std::to_string(::getpid())+"-"+
    std::to_string(massage_msgs::host_clock::monotonic_ns());
  r.press_recorder=std::make_shared<PressTrialRecorder>(config);
  ASSERT_TRUE(r.press_recorder->begin(r));
  const auto result=machine.run(r);
  const auto saved=r.press_recorder->finalize(result);
  ASSERT_TRUE(result.success)<<result.message;ASSERT_TRUE(saved.complete)<<saved.error;
  // The initial no-contact lease check remains a real control-purpose read.
  EXPECT_EQ(f->session_queries,1);
  int released=0;
  for (const auto &row:recorded_events(saved.directory))
    if (row["event"].as<std::string>("")=="COMPLETE_RELEASE")
    {
      ++released;
      EXPECT_EQ(row["command_identity"]["target_session_id"].as<std::string>(),r.task_id+"/force/1");
      EXPECT_EQ(row["snapshot"]["session_id"].as<std::string>(),"");
      EXPECT_EQ(row["owner_after"].as<std::string>(),"");
      EXPECT_EQ(row["owner_after_source"].as<std::string>(),"receipt.snapshot.session_id_cached_observation_not_control_owner");
    }
  EXPECT_EQ(released,1);std::filesystem::remove_all(config.root);
}
