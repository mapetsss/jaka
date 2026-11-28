#include <gtest/gtest.h>
#include <thread>
#include "massage_task/force_approach.hpp"
#include "motion_flow_test_support.hpp"
#include "massage_msgs/host_read_clock.hpp"
using namespace massage_task;
namespace {
struct Rig {
 flow_test::Rig base;
 std::shared_ptr<MotionFlow> flow=base.flow();
 ForceApproachConfig config;
 ForceApproachRequest request;
 massage_motion::ComplianceFeedback sample;
 uint64_t batch=0;int64_t fixed_ns=0;
 bool duplicate=false, bad_health=false, stale=false, failed_sdk=false, stop=true, complete_without_target=false;
 bool health_available=true, disconnected=false, overtravel=false, synthesize_no_receipt=false;
 bool release_mode=false, release_stays_loaded=false;double contact_offset_mm=0;
 double force=0;int force_component=2;std::array<double,3> rpy{};
 int executions=0;
 struct Contact : IContactMotionExecutor {
  Rig& rig; explicit Contact(Rig& r):rig(r){}
  ContactMotionResult execute(const massage_motion::PlanResult&, const std::function<ContactMotionDecision()>& monitor,
      std::shared_ptr<ContactMotionContinuation>) override {
   ++rig.executions;
   ContactMotionDecision decision=ContactMotionDecision::kContinue;
   for(int i=0;i<20 && decision==ContactMotionDecision::kContinue;++i) {
    if(!rig.complete_without_target) rig.force=(rig.release_mode&&!rig.release_stays_loaded)?0:1.1;
    decision=monitor();
   }
   ContactMotionResult r; r.success=decision!=ContactMotionDecision::kFault;
   r.stop_confirmed=rig.stop;
   r.execution_evidence.submission=massage_motion::MotionSubmission::Submitted;
   r.execution_evidence.stop=rig.stop?massage_motion::StopEvidence::Confirmed:massage_motion::StopEvidence::Unconfirmed;
   if(rig.synthesize_no_receipt)r.execution_evidence={};
   return r;
  }
  void cancel() override {}
  massage_motion::ExecutionResponsibility execution_responsibility() const override {return massage_motion::ExecutionResponsibility::None;}
 };
 std::shared_ptr<Contact> contact=std::make_shared<Contact>(*this);
 Rig() {
  base.config.joint_names={"j1","j2","j3","j4","j5","j6"};
  base.actual.state.joint_state.name=base.config.joint_names;base.actual.state.joint_state.position={0.7,0.8,0,0,0,0};
  flow=base.flow();
  config.profile_id="offline-profile";config.profile_revision=1;
  config.release_speed_mm_s=1;config.release_acceleration_mm_s2=1;config.release_timeout_s=1;
  config.release_clearance_mm=1;config.release_maximum_distance_mm=10;config.release_force_threshold_n=0.2;
  config.release_torque_threshold_nm=0.2;config.release_confirmation_duration_s=0.002;
  config.release_pose_tolerance_mm=0.1;config.rotation_tolerance_rad=0.01;
  config.target_force_n=1.0;config.maximum_target_force_n=2;config.maximum_speed_mm_s=2;config.maximum_distance_mm=10;config.maximum_timeout_s=2;
  config.tool_transform_confirmed=true;config.initial_no_contact_confirmed=true;config.setup_confirmed=true;
  config.zero_bias_confirmed=config.compensation_confirmed=config.sensor_frame_confirmed=config.reference_point_confirmed=true;
  config.expected_tool_id=0;config.expected_user_frame_id=0;
  config.maximum_world_wrench.fill(10);config.maximum_sensor_wrench.fill(10);
  config.maximum_feedback_age_s=1;config.maximum_batch_gap_s=0.2;
  config.maximum_lateral_displacement_mm=2;
  config.velocity_scale=0.1;config.acceleration_scale=0.1;config.acceleration_mm_s2=1;config.planning_timeout_s=1;
  request.task_id="offline-z";request.revision=1;request.motion_frame="world";request.z_direction=-1;
  request.force_sign=1;request.speed_mm_s=1;request.maximum_distance_mm=5;request.timeout_s=1;
  request.tolerance_n=0.5;request.stable_duration_s=0.001;
 }
 massage_motion::ComplianceFeedback observe() {
  auto s=sample;auto& b=s.read_batch;
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  const auto now=massage_msgs::host_clock::monotonic_ns();
  b.valid=true;b.host_id=massage_msgs::host_clock::host_id();b.boot_id=massage_msgs::host_clock::boot_id();
  b.reader_instance_id="offline-reader";b.feedback_source=s.feedback_source="state_sdk";
  if (!duplicate || !batch) {
    ++batch;
  }
  b.batch_id = batch;
  if(!fixed_ns||!duplicate)fixed_ns=now-1000;
  b.start_monotonic_ns=stale?now-2000000000:fixed_ns;
  b.end_monotonic_ns=b.start_monotonic_ns+1000;s.used_monotonic_ns=now;
  b.mode_valid=s.mode_valid=true;b.force_enabled=s.force_enabled=false;
  b.sensor_health_available=health_available;b.sensor_healthy=!bad_health;
  b.robot_idle=true;b.robot_state_valid=b.robot_powered=b.robot_enabled=b.robot_motion_allowed=!disconnected;
  b.tool_valid=true;b.tool_id=0;b.user_frame_id=0;b.torque_reference=1;b.force_frame=0;
  b.joints_valid=true;b.joint_position_rad={0.7,0.8,0,0,0,0};
  const double z_mm=(overtravel&&executions)?-10.0:(executions==1?-contact_offset_mm:0);
  b.tcp_raw_mm_rad={0.7e3,0.8e3,z_mm,rpy[0],rpy[1],rpy[2]};
  b.signal_names={"mode","get_tcp_position","get_torque_sensor_data","get_ft_ctrl_frame","get_torque_ref_point","get_tool_id","get_user_frame_id","get_robot_status_simple","get_motion_status","get_program_state","is_in_drag_mode"};
  b.signal_error_codes.assign(b.signal_names.size(),0);if(failed_sdk)b.signal_error_codes[0]=-1;
  s.stale=stale;s.age=s.tcp_age=s.mode_age=stale?2:0;
  s.wrench[force_component]=force;s.tcp_position={0.7,0.8,z_mm*0.001};
  return s;
 }
 ForceApproachResult run() {
  ForceApproachRunner runner(config,flow,base.planner,contact,[this]{return observe();});
  return runner.run(request);
 }
};
TEST(ForceApproach, ReachesForceWithNewBatchesAndKeepsRecoveryBlock) {
 Rig r;auto result=r.run();EXPECT_TRUE(result.success)<<result.message;
 EXPECT_TRUE(result.target_reached);EXPECT_TRUE(result.stop_confirmed);EXPECT_TRUE(result.recovery_required);EXPECT_TRUE(r.flow->blocked());
 ASSERT_EQ(r.base.plans.size(),1U);
 auto target=std::get<massage_motion::PoseTarget>(r.base.plans[0].target);
 EXPECT_NEAR(target.pose.pose.position.z,-0.005,1e-9);
}
TEST(ForceApproach, DuplicateBatchCannotAccumulateStableTime) {Rig r;r.duplicate=true;auto result=r.run();EXPECT_FALSE(result.success);EXPECT_FALSE(result.target_reached);}
TEST(ForceApproach, CompletionWithoutMeasuredForceFails) {Rig r;r.complete_without_target=true;auto result=r.run();EXPECT_FALSE(result.success);EXPECT_FALSE(result.target_reached);}
TEST(ForceApproach, UnknownHealthBlocksBeforeMotion) {Rig r;r.config.sensor_frame_confirmed=false;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, BadHealthBlocksBeforeMotion) {Rig r;r.bad_health=true;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, StaleBlocksBeforeMotion) {Rig r;r.stale=true;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, FailedSdkBlocksBeforeMotion) {Rig r;r.failed_sdk=true;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, StopUnconfirmedCannotSucceed) {Rig r;r.stop=false;auto result=r.run();EXPECT_FALSE(result.success);EXPECT_TRUE(result.recovery_required);}
TEST(ForceApproach, UnknownFrameDoesNotBecomeWorld) {Rig r;r.request.motion_frame="not-resolved";EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, OverLimitIsFailure) {Rig r;r.config.maximum_world_wrench[2]=0.5;auto result=r.run();EXPECT_FALSE(result.success);EXPECT_FALSE(result.target_reached);}
TEST(ForceApproach, UnknownInternalHealthBlocks) {Rig r;r.health_available=false;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, DisconnectedBlocks) {Rig r;r.disconnected=true;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, MaximumTravelExceededIsFailure) {Rig r;r.overtravel=true;auto x=r.run();EXPECT_FALSE(x.success);EXPECT_FALSE(x.target_reached);EXPECT_TRUE(x.recovery_required);}
TEST(ForceApproach, SyntheticStopWithoutReceiptCannotSucceed) {Rig r;r.synthesize_no_receipt=true;auto x=r.run();EXPECT_FALSE(x.success);EXPECT_FALSE(x.stop_confirmed);}
TEST(ForceApproach, CancelBeforeMotionDoesNotCancelForeignOwner) {Rig r;auto token=std::make_shared<massage_motion::ExecutionCancellation>();token->cancel();ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});auto x=runner.run(r.request,{},token);EXPECT_FALSE(x.success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, TinyTimeoutCannotSubmitAfterPlanningBudget) {Rig r;r.request.timeout_s=0.003;r.request.stable_duration_s=0.001;auto x=r.run();EXPECT_FALSE(x.success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, ProfileBudgetsCannotBeExpandedByAction) {Rig r;r.request.maximum_distance_mm=100;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, ExistingContactRequiresExplicitRecovery) {Rig r;r.force=1.1;auto x=r.run();EXPECT_FALSE(x.success);EXPECT_TRUE(x.contact_possible);EXPECT_TRUE(x.recovery_required);EXPECT_TRUE(r.flow->blocked());EXPECT_EQ(r.executions,0);}
TEST(ForceApproach, ToolAxisUsesMeasuredOrientation) {Rig r;r.request.motion_frame="tool";r.rpy[1]=1.5707963267948966;r.force_component=0;auto x=r.run();EXPECT_TRUE(x.success)<<x.message;ASSERT_EQ(r.base.plans.size(),1U);auto p=std::get<massage_motion::PoseTarget>(r.base.plans[0].target).pose;EXPECT_NEAR(p.pose.position.x,0.695,1e-9);EXPECT_NEAR(p.pose.position.z,0,1e-9);}
TEST(ForceApproach, InjectedTransformIsUsedForOtherFrame) {Rig r;r.request.motion_frame="fixture";r.force_component=0;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();},[](const auto&,const auto&){return std::optional<std::array<double,3>>{{1,0,0}};});auto x=runner.run(r.request);EXPECT_TRUE(x.success)<<x.message;auto p=std::get<massage_motion::PoseTarget>(r.base.plans[0].target).pose;EXPECT_NEAR(p.pose.position.x,0.695,1e-9);}
TEST(ForceApproach, ForceSignIsIndependentOfMotionSign) {Rig r;r.request.force_sign=-1;auto x=r.run();EXPECT_FALSE(x.success);EXPECT_FALSE(x.target_reached);}
TEST(ForceApproach, InvalidBudgetCannotMove) {Rig r;r.request.maximum_distance_mm=0;EXPECT_FALSE(r.run().success);EXPECT_EQ(r.executions,0);}

TEST(ForceApproachRecovery, ReverseMeasuredPathUnloadsAndUnblocks) {
 Rig r;r.contact_offset_mm=2;
 ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);
 ASSERT_TRUE(runner.pending_contact());r.release_mode=true;
 const auto result=runner.recover({r.request.task_id,r.request.revision,"offline-recovery-1"});
 EXPECT_TRUE(result.success)<<result.message;EXPECT_TRUE(result.stop_confirmed);EXPECT_TRUE(result.unloaded);EXPECT_TRUE(result.separated);
 EXPECT_FALSE(result.blocked);EXPECT_FALSE(r.flow->blocked());EXPECT_FALSE(runner.pending_contact());
 ASSERT_EQ(r.base.plans.size(),2U);
 EXPECT_NEAR(std::get<massage_motion::PoseTarget>(r.base.plans[1].target).pose.pose.position.z,0,1e-9);
}
TEST(ForceApproachRecovery, WrongOriginalIdentityCannotMove) {
 Rig r;r.contact_offset_mm=2;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);r.release_mode=true;
 EXPECT_FALSE(runner.recover({"other",1,"recovery"}).success);EXPECT_EQ(r.executions,1);EXPECT_TRUE(runner.pending_contact());
}
TEST(ForceApproachRecovery, NoMeasuredClearanceCannotBeInvented) {
 Rig r;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);r.release_mode=true;
 EXPECT_FALSE(runner.recover({r.request.task_id,1,"recovery"}).success);EXPECT_EQ(r.executions,1);EXPECT_TRUE(r.flow->blocked());
}
TEST(ForceApproachRecovery, StillLoadedNeverClearsResponsibility) {
 Rig r;r.contact_offset_mm=2;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);r.release_mode=true;r.release_stays_loaded=true;
 auto result=runner.recover({r.request.task_id,1,"loaded-recovery"});EXPECT_FALSE(result.success);EXPECT_FALSE(result.unloaded);EXPECT_TRUE(r.flow->blocked());EXPECT_TRUE(runner.pending_contact());
}
TEST(ForceApproachRecovery, CancelDoesNotErasePendingContact) {
 Rig r;r.contact_offset_mm=2;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);auto token=std::make_shared<massage_motion::ExecutionCancellation>();token->cancel();
 EXPECT_FALSE(runner.recover({r.request.task_id,1,"canceled-recovery"},{},token).success);EXPECT_EQ(r.executions,1);EXPECT_TRUE(runner.pending_contact());
}
TEST(ForceApproachRecovery, BadSensorCannotRelease) {
 Rig r;r.contact_offset_mm=2;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);r.release_mode=true;r.bad_health=true;
 EXPECT_FALSE(runner.recover({r.request.task_id,1,"unhealthy-recovery"}).success);EXPECT_EQ(r.executions,1);EXPECT_TRUE(r.flow->blocked());
}
TEST(ForceApproachRecovery, NewApproachCannotSkipPendingContact) {
 Rig r;r.contact_offset_mm=2;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);++r.request.revision;EXPECT_FALSE(runner.run(r.request).success);EXPECT_EQ(r.executions,1);
}

TEST(ForceApproachRecovery, LaterExplicitConfirmationUsesPriorRealReverseReceipt) {
 Rig r;r.contact_offset_mm=2;ForceApproachRunner runner(r.config,r.flow,r.base.planner,r.contact,[&]{return r.observe();});
 ASSERT_TRUE(runner.run(r.request).success);r.release_mode=true;r.release_stays_loaded=true;
 ASSERT_FALSE(runner.recover({r.request.task_id,1,"first-loaded"}).success);
 ASSERT_EQ(r.executions,2);r.release_stays_loaded=false;r.force=0;
 auto result=runner.recover({r.request.task_id,1,"fresh-confirmation"});
 EXPECT_TRUE(result.success)<<result.message;EXPECT_EQ(r.executions,2);EXPECT_FALSE(runner.pending_contact());
}
}
