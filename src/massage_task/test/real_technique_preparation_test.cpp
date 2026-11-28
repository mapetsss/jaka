#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include "massage_task/real_technique_preparation.hpp"
using namespace massage_task;
using namespace massage_task::realtech;
namespace
{
struct Planner:massage_motion::IMotionPlanner
{
  bool fail{false};
  massage_motion::PlanResult plan(const massage_motion::MotionRequest &q)override
  {
    massage_motion::PlanResult p;p.success=!fail;p.message="checked test path";
    p.trajectory.joint_trajectory.joint_names={"joint_1"};
    trajectory_msgs::msg::JointTrajectoryPoint a,b;
    a.positions=q.start_state->joint_state.position;b.positions=a.positions;b.time_from_start.nanosec=1000000;
    p.trajectory.joint_trajectory.points={a,b};return p;
  }
};
struct Motion:IContactMotionExecutor
{
  FlowObservation &state;int calls{0};bool stopped{true};
  std::vector<Vec3> targets;
  explicit Motion(FlowObservation &s):state(s){}
  ContactMotionResult execute(const massage_motion::PlanResult &plan,
    const std::function<ContactMotionDecision()> &gate,std::shared_ptr<ContactMotionContinuation>)override
  {
    ContactMotionResult r;r.stop_confirmed=stopped;
    if(gate()!=ContactMotionDecision::kContinue)return r;
    ++calls;
    const auto &target=plan.execution_segments.front().target;
    if(const auto pose=std::get_if<massage_motion::PoseTarget>(&target))state.tcp=pose->pose;
    else if(const auto circle=std::get_if<massage_motion::CircularTarget>(&target))
      if(!circle->circle_count)state.tcp=circle->goal_pose;
    targets.push_back({state.tcp->pose.position.x, state.tcp->pose.position.y,
                       state.tcp->pose.position.z});
    r.success=true;r.execution_evidence={massage_motion::MotionSubmission::Submitted,
      stopped?massage_motion::StopEvidence::Confirmed:massage_motion::StopEvidence::Unconfirmed};return r;
  }
  void cancel()override{}
  massage_motion::ExecutionResponsibility execution_responsibility()const override
  {return massage_motion::ExecutionResponsibility::None;}
};
class ForcePreparationTest:public testing::Test
{
protected:
  FlowObservation state;
  std::shared_ptr<Planner> planner=std::make_shared<Planner>();
  std::shared_ptr<Motion> motion;
  std::shared_ptr<PositionBackend> backend;
  std::unique_ptr<TechniquePreparation> prepare;
  std::shared_ptr<massage_motion::ExecutionCancellation> token=std::make_shared<massage_motion::ExecutionCancellation>();
  std::vector<double> forces;
  std::function<void(TechniquePreparation::DescentResult &)> alter;
  bool fail_descent{false};
  void SetUp()override
  {
    state.valid=state.powered=state.enabled=state.motion_allowed=state.idle=state.mode_valid=state.force_disabled=state.tool_valid=true;
    state.recovery_required=false;state.source="host/boot/reader/robot";
    state.tool_id=1;state.user_frame_id=0;state.force_frame=1;state.torque_reference=1;
    state.tcp.emplace();state.tcp->header.frame_id="world";state.tcp->pose.orientation.w=1;state.tcp->pose.position.z=.1;
    state.state.joint_state.name={"joint_1"};state.state.joint_state.position={0};
    motion=std::make_shared<Motion>(state);
    PositionBackendConfig config;config.base_frame_confirmed=true;
    config.device_limits={3,2,"test device velocity","test programmed acceleration"};
    config.model_context_check=[](const FlowObservation &){return std::string{};};
    backend=std::make_shared<PositionBackend>(planner,motion,[this] {
      state.sampled_at=std::chrono::steady_clock::now();++state.sequence;return state;
    },config);
    prepare=std::make_unique<TechniquePreparation>(backend,[this](double force,auto) {
      forces.push_back(force);TechniquePreparation::DescentResult r;
      r.success=r.target_reached=r.stop_confirmed=r.actual_pose_valid=r.initial_pose_valid=true;
      r.initial_pose=*state.tcp;r.initial_batch_id=++state.sequence;
      // Test-only soft fixture: zero force at z=.1, 4 N at .096,
      // 5 N at .095 and 10 N at .09. Free-space travel contributes no force.
      r.initial_force_n=std::max(0.,(.1-state.tcp->pose.position.z)*1000.);
      state.tcp->pose.position.z=.1-force*.001;
      r.actual_pose=*state.tcp;r.actual_batch_id=++state.sequence;
      r.observed_force_n=force;r.peak_force_n=std::max(r.initial_force_n,force);
      r.observation_source="host/boot/reader";r.tool_id=state.tool_id;r.user_frame_id=state.user_frame_id;
      r.tool_tcp_mm_rad=state.tool_tcp_mm_rad;r.force_frame=state.force_frame;r.torque_reference=state.torque_reference;
      if(fail_descent){r.success=false;r.stop_confirmed=false;r.recovery_required=true;r.error_code="STOP_UNCONFIRMED";}
      if(alter)alter(r);
      return r;
    });
  }
};
TEST_F(ForcePreparationTest, PressUsesMeasuredUpperAndLowerAndRunsRoundTrip)
{
  const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  ASSERT_TRUE(p.success)<<p.message;ASSERT_EQ(forces,(std::vector<double>{4,10}));
  EXPECT_TRUE(p.force_applied);
  EXPECT_FALSE(p.motion_not_started);
  const auto context = backend->context();
  ASSERT_TRUE(context.depth);
  EXPECT_DOUBLE_EQ(context.depth->maximum_force_n, 10.0);
  EXPECT_NEAR(context.depth->upper_m[2], .096, 1e-12);
  EXPECT_NEAR(context.depth->deepest_m[2], .09, 1e-12);
  EXPECT_NEAR(context.depth->upper_m[2] - context.depth->deepest_m[2], .006, 1e-12);
  EXPECT_NE(context.depth->provenance.find("press approach=4 N"), std::string::npos);
  EXPECT_NE(p.message.find("approach_force_n=4;"), std::string::npos);
  EXPECT_NEAR(state.tcp->pose.position.z,.096,1e-12);EXPECT_EQ(motion->calls,1);
  const auto r=run_single(PressInput{10,.02,3000},*backend,[]{return false;});
  EXPECT_TRUE(r.success)<<r.message;EXPECT_EQ(r.completed_cycles,1u);EXPECT_EQ(motion->calls,3);
  EXPECT_NEAR(state.tcp->pose.position.z,.096,1e-12);
}
TEST_F(ForcePreparationTest, MeasuredEndpointsDriveReturnAndCyclicPress)
{
  alter = [this](auto &r)
  {
    r.actual_pose.pose.position.z += .0002;
    state.tcp = r.actual_pose;
    if (forces.back() == 10.0)
    {
      EXPECT_NEAR(r.initial_pose.pose.position.z, .0962, 1e-12);
    }
  };
  const auto p = prepare->prepare(PressInput{10, .02, 3000}, token);
  ASSERT_TRUE(p.success) << p.message;
  EXPECT_EQ(forces, (std::vector<double>{4, 10}));
  const auto context = backend->context();
  ASSERT_TRUE(context.depth);
  EXPECT_NEAR(context.depth->upper_m[2], .0962, 1e-12);
  EXPECT_NEAR(context.depth->deepest_m[2], .0902, 1e-12);
  const auto r = run_single(PressInput{10, .02, 3000}, *backend, [] { return false; });
  ASSERT_TRUE(r.success) << r.message;
  ASSERT_EQ(motion->targets.size(), 3u);
  EXPECT_NEAR(motion->targets[0][2], .0962, 1e-12);
  EXPECT_NEAR(motion->targets[1][2], .0902, 1e-12);
  EXPECT_NEAR(motion->targets[2][2], .0962, 1e-12);
}
TEST_F(ForcePreparationTest, LegalMaximumForcesAreNotRewrittenToTen)
{
  for (const double force : {5.0, 8.0, 12.5})
  {
    forces.clear();
    const auto p = prepare->prepare(PressInput{force, .02, 3000}, token);
    ASSERT_TRUE(p.success) << p.message;
    EXPECT_EQ(forces, (std::vector<double>{4, force}));
    const auto context = backend->context();
    ASSERT_TRUE(context.depth);
    EXPECT_DOUBLE_EQ(context.depth->maximum_force_n, force);
    EXPECT_NEAR(context.depth->deepest_m[2], .1 - force * .001, 1e-12);
  }
}
TEST_F(ForcePreparationTest, InitiallySatisfiedPressRemeasuresFourNewtonUpper)
{
  state.tcp->pose.position.z=.09;
  const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  ASSERT_TRUE(p.success)<<p.message;EXPECT_EQ(forces,(std::vector<double>{4,10}));
  EXPECT_NEAR(state.tcp->pose.position.z,.096,1e-12);
  const auto r=run_single(PressInput{10,.02,3000},*backend,[]{return false;});
  EXPECT_TRUE(r.success)<<r.message;EXPECT_EQ(r.completed_cycles,1u);
}
TEST_F(ForcePreparationTest, RepeatedPreparationRemeasuresApproachInsteadOfReusingAirStart)
{
  auto first=prepare->prepare(PressInput{10,.02,3000},token);ASSERT_TRUE(first.success)<<first.message;
  state.tcp->pose.position.z=.09;
  auto second=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_TRUE(second.success)<<second.message;EXPECT_EQ(forces,(std::vector<double>{4,10,4,10}));
  EXPECT_NEAR(state.tcp->pose.position.z,.096,1e-12);
}
TEST_F(ForcePreparationTest, AirApproachCannotBecomePressReturnTarget)
{
  state.tcp->pose.position.z=.25;
  const auto p=prepare->prepare(PressInput{5,30,80},token);
  ASSERT_TRUE(p.success)<<p.message;
  const auto context=backend->context();ASSERT_TRUE(context.depth);
  EXPECT_NEAR(context.depth->upper_m[2],.096,1e-12);
  EXPECT_NEAR(context.depth->deepest_m[2],.095,1e-12);
  const auto r=run_single(PressInput{5,30,80},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;
  EXPECT_EQ(r.completed_cycles,1u);EXPECT_NEAR(state.tcp->pose.position.z,.096,1e-12);
}
TEST_F(ForcePreparationTest, ForceAtOrBelowApproachRejectsBeforeAnyDescent)
{
  for(const double force:{-1.,0.,.25,.5,2.5,3.,3.99999,4.})
  {
    const auto p=prepare->prepare(PressInput{force,30,80},token);
    EXPECT_FALSE(p.success);
    EXPECT_EQ(p.error_code, force > 0 ? "PRESS_FORCE_CONFLICT" : "INVALID_MAXIMUM_FORCE");
    EXPECT_TRUE(p.motion_not_started);
  }
  EXPECT_TRUE(forces.empty());EXPECT_EQ(motion->calls,0);
}
TEST_F(ForcePreparationTest, InvalidEntryFeedbackProvesNoMotionWithoutInventingStop)
{
  state.valid = false;
  const auto p = prepare->prepare(PressInput{5, 60, 50}, token);
  EXPECT_FALSE(p.success);
  EXPECT_EQ(p.error_code, "POSITION_FEEDBACK_INVALID");
  EXPECT_TRUE(p.motion_not_started);
  EXPECT_FALSE(p.evidence.stop_confirmed);
  EXPECT_FALSE(p.evidence.recovery_required);
  EXPECT_TRUE(forces.empty());
  EXPECT_EQ(motion->calls, 0);
}
TEST_F(ForcePreparationTest, MissingApproachStopPoseCannotStartFullForceOrPress)
{
  alter=[](auto &r){if(r.observed_force_n==4.)r.actual_pose_valid=false;};
  const auto p=prepare->prepare(PressInput{5,30,80},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_WITNESS_INVALID");
  EXPECT_FALSE(p.force_applied);
  EXPECT_FALSE(p.motion_not_started);
  EXPECT_EQ(forces,(std::vector<double>{4}));EXPECT_EQ(motion->calls,0);
}
TEST_F(ForcePreparationTest, UnconfirmedUpperStopCannotStartMaximumForceDescent)
{
  alter = [](auto &r) { r.stop_confirmed = false; };
  const auto p = prepare->prepare(PressInput{10, .02, 3000}, token);
  EXPECT_FALSE(p.success);
  EXPECT_FALSE(p.evidence.stop_confirmed);
  EXPECT_EQ(forces, (std::vector<double>{4}));
  EXPECT_EQ(motion->calls, 0);
}
TEST_F(ForcePreparationTest, StoppedUpperAndLowerForceBandsIncludeBothBoundaries)
{
  for (const auto &pair : {std::array<double, 2>{3.8, 9.5}, {5.0, 11.0}})
  {
    forces.clear();
    alter = [this, pair](auto &r)
    {
      r.observed_force_n = forces.back() == 4.0 ? pair[0] : pair[1];
      r.peak_force_n = r.observed_force_n;
    };
    const auto p = prepare->prepare(PressInput{10, .02, 3000}, token);
    ASSERT_TRUE(p.success) << p.message;
    EXPECT_EQ(forces, (std::vector<double>{4, 10}));
    const auto context = backend->context();
    ASSERT_TRUE(context.depth);
    EXPECT_GT(context.depth->upper_m[2], context.depth->deepest_m[2]);
  }
}
TEST_F(ForcePreparationTest, ForceOutsideEitherStoppedBandCannotAdoptDepth)
{
  for (const auto &pair : {std::array<double, 2>{4.0, 3.79999}, {4.0, 5.00001},
                           {10.0, 9.49999}, {10.0, 11.00001}})
  {
    forces.clear();
    alter = [this, pair](auto &r)
    {
      if (forces.back() == pair[0])
        r.observed_force_n = pair[1];
    };
    const auto p = prepare->prepare(PressInput{10, .02, 3000}, token);
    EXPECT_FALSE(p.success);
    EXPECT_EQ(p.error_code, "FORCE_PREPARATION_WITNESS_INVALID");
    EXPECT_EQ(forces.size(), pair[0] == 4.0 ? 1u : 2u);
    EXPECT_EQ(motion->calls, 0);
  }
}
TEST_F(ForcePreparationTest, CoincidentOrReversedEndpointsCannotStartPress)
{
  for (const double lower_z : {.096, .097})
  {
    forces.clear();
    alter = [this, lower_z](auto &r)
    {
      if (forces.back() == 10.0)
      {
        r.actual_pose.pose.position.z = lower_z;
        state.tcp = r.actual_pose;
      }
    };
    const auto p = prepare->prepare(PressInput{10, .02, 3000}, token);
    EXPECT_FALSE(p.success);
    EXPECT_EQ(p.error_code, "PRESS_STROKE_UNAVAILABLE");
    EXPECT_EQ(forces, (std::vector<double>{4, 10}));
    EXPECT_EQ(motion->calls, 0);
    EXPECT_FALSE(backend->context().depth);
  }
}
TEST_F(ForcePreparationTest, CancelAfterUpperPointPreventsLowerDescentAndReturn)
{
  alter = [this](auto &) { token->cancel(); };
  const auto p = prepare->prepare(PressInput{10, .02, 3000}, token);
  EXPECT_FALSE(p.success);
  EXPECT_EQ(p.error_code, "CANCELED");
  EXPECT_EQ(forces, (std::vector<double>{4}));
  EXPECT_EQ(motion->calls, 0);
}
TEST_F(ForcePreparationTest, PressCannotPairApproachAndDepthFromDifferentTools)
{
  alter=[this](auto &r) {
    if(r.observed_force_n==5.){state.tool_id=2;r.tool_id=2;}
  };
  const auto p=prepare->prepare(PressInput{5,30,80},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_CONTEXT_CHANGED");
  EXPECT_TRUE(p.evidence.recovery_required);EXPECT_EQ(motion->calls,0);
}
TEST_F(ForcePreparationTest, InterphasePositionChangeCannotTriggerAnOuterCorrection)
{
  alter=[this](auto &r) {
    if(r.observed_force_n==5.)
    {
      r.initial_pose.pose.position.x+=.01;r.actual_pose.pose.position.x+=.01;
      state.tcp->pose.position.x+=.01;
    }
  };
  const auto p=prepare->prepare(PressInput{5,30,80},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_CONTEXT_CHANGED");
  EXPECT_TRUE(p.evidence.recovery_required);EXPECT_EQ(motion->calls,0);
}
TEST_F(ForcePreparationTest, KneadAtAlreadySatisfiedDepthDoesNotRequireZStroke)
{
  state.tcp->pose.position.z=.09;
  auto p=prepare->prepare(KneadInput{10,.02,3000,1},token);ASSERT_TRUE(p.success)<<p.message;
  EXPECT_EQ(forces,(std::vector<double>{10}));EXPECT_EQ(motion->calls,0);
  const auto r=run_single(KneadInput{10,.02,3000,1},*backend,[]{return false;});
  EXPECT_TRUE(r.success)<<r.message;EXPECT_EQ(r.completed_cycles,1u);EXPECT_NEAR(state.tcp->pose.position.z,.09,1e-12);
}
TEST_F(ForcePreparationTest, PushResetsOutsideSingleModuleAndPreservesCheckedForwardPath)
{
  auto p=prepare->prepare(PushInput{10,.02,3000,20,90},token);ASSERT_TRUE(p.success)<<p.message;
  const auto c=backend->context();auto plan=make_plan(PushInput{10,.02,3000,20,90},c,backend->limits());
  ASSERT_TRUE(backend->preflight(plan,c,[]{return false;}).empty());
  ASSERT_TRUE(backend->execute_once(plan,[]{return false;},{}).success);
  ASSERT_TRUE(backend->reset_push(plan,[]{return false;}).success);
  ASSERT_TRUE(backend->execute_once(plan,[]{return false;},{}).success);
  EXPECT_EQ(motion->calls,3);EXPECT_NEAR(state.tcp->pose.position.y,.02,1e-12);
  EXPECT_NEAR(state.tcp->pose.position.z,.09,1e-12);EXPECT_EQ(forces.size(),1u);
}
TEST_F(ForcePreparationTest, FailedStopNeverAdoptsDepthOrStartsTechnique)
{
  fail_descent=true;auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"STOP_UNCONFIRMED");EXPECT_TRUE(p.evidence.recovery_required);
  EXPECT_FALSE(p.evidence.actual_position_valid);EXPECT_EQ(motion->calls,0);
  const auto r=run_single(PressInput{10,.02,3000},*backend,[]{return false;});
  EXPECT_EQ(r.error_code,"DEPTH_EVIDENCE_MISSING");
}
TEST_F(ForcePreparationTest, DriverSourceMismatchNeverAdoptsDepth)
{
  alter=[](auto &r){r.observation_source="other/boot/reader";};
  const auto p=prepare->prepare(KneadInput{10,.02,3000,1},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_CONTEXT_CHANGED");EXPECT_EQ(motion->calls,0);
  EXPECT_TRUE(p.evidence.recovery_required);EXPECT_FALSE(p.evidence.stop_confirmed);
}
TEST_F(ForcePreparationTest, ForceFrameMismatchNeverAdoptsDepth)
{
  alter=[](auto &r){r.force_frame=2;};auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_CONTEXT_CHANGED");
}
TEST_F(ForcePreparationTest, MissingInitialPoseCannotFabricateUpperPoint)
{
  alter=[](auto &r){r.initial_pose_valid=false;};const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_WITNESS_INVALID");
}
TEST_F(ForcePreparationTest, OutOfBandFinalForceIsNotDepthEvidence)
{
  alter=[](auto &r){r.observed_force_n=9.;};const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_WITNESS_INVALID");
}
TEST_F(ForcePreparationTest, OneNewtonOvershootUsesTheDriversNewAcceptanceBand)
{
  alter=[](auto &r){r.observed_force_n+=1.;r.peak_force_n=r.observed_force_n;};
  const auto p=prepare->prepare(PressInput{5,.02,3000},token);
  EXPECT_TRUE(p.success)<<p.message;
  EXPECT_EQ(forces,(std::vector<double>{4,5}));
}
TEST_F(ForcePreparationTest, OvershootBeyondOneNewtonCannotAdoptDepth)
{
  alter=[](auto &r){r.observed_force_n+=1.001;r.peak_force_n=r.observed_force_n;};
  const auto p=prepare->prepare(PushInput{5,.02,3000,20,0},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_WITNESS_INVALID");
}
TEST_F(ForcePreparationTest, ExistingDriverBoundRejectsBeforeAnyDescent)
{
  const auto p=prepare->prepare(PushInput{13,.02,3000,20,0},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"INVALID_TARGET");EXPECT_TRUE(forces.empty());EXPECT_EQ(motion->calls,0);
}
TEST_F(ForcePreparationTest, InvalidCadenceRejectedBeforeDescent)
{
  const auto p=prepare->prepare(PressInput{10,.02,0},token);
  EXPECT_FALSE(p.success);EXPECT_TRUE(forces.empty());
}
TEST_F(ForcePreparationTest, CancelBeforePreparationNeverMoves)
{
  token->cancel();const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"CANCELED");EXPECT_TRUE(forces.empty());
  EXPECT_TRUE(p.motion_not_started);
}
TEST_F(ForcePreparationTest, DepthOwnershipExpiresWithOuterSeriesScope)
{
  {auto p=prepare->prepare(PressInput{10,.02,3000},token);ASSERT_TRUE(p.success)<<p.message;}
  const auto r=run_single(PressInput{10,.02,3000},*backend,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"PREPARATION_CONTEXT_MISMATCH");EXPECT_EQ(motion->calls,1);
}
TEST_F(ForcePreparationTest, UpperReturnFailureDoesNotStartPress)
{
  planner->fail=true;const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"PRESS_UPPER_RETURN_FAILED");EXPECT_EQ(motion->calls,0);
}

TEST_F(ForcePreparationTest, DriverUnavailableDoesNotInventMeasuredZeroPeak)
{
  alter=[](auto &r) {r=TechniquePreparation::DescentResult{};r.error_code="DRIVER_UNAVAILABLE";};
  const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_FALSE(p.force_applied);EXPECT_FALSE(p.evidence.observed_peak_force_n);
  EXPECT_FALSE(p.evidence.actual_position_valid);EXPECT_EQ(motion->calls,0);
}
TEST_F(ForcePreparationTest, NonstandardPreparationExceptionRetainsUnknownResponsibility)
{
  alter=[](auto &){throw 17;};const auto p=prepare->prepare(PressInput{10,.02,3000},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_EXCEPTION");
  EXPECT_TRUE(p.evidence.recovery_required);EXPECT_FALSE(p.evidence.stop_confirmed);EXPECT_FALSE(p.evidence.actual_position_valid);
  EXPECT_FALSE(p.motion_not_started);
  EXPECT_EQ(motion->calls,0);
}

TEST_F(ForcePreparationTest, SameSourceOldBatchCannotReplayPreparation)
{
  alter=[](auto &r){r.initial_batch_id=1;r.actual_batch_id=2;};
  const auto p=prepare->prepare(KneadInput{10,.02,3000,1},token);
  EXPECT_FALSE(p.success);EXPECT_EQ(p.error_code,"FORCE_PREPARATION_WITNESS_INVALID");
  EXPECT_FALSE(p.force_applied);EXPECT_FALSE(p.evidence.observed_peak_force_n);
  EXPECT_TRUE(p.evidence.recovery_required);EXPECT_FALSE(p.evidence.actual_position_valid);EXPECT_EQ(motion->calls,0);
}
struct ScheduledBackend:IModuleBackend
{
  double clock{0};int executed{0},reset{0};
  Context context()override{Context c;c.origin_m={0,0,.1};c.translation_tolerance_m=.001;c.maximum_points=20000;return c;}
  Limits limits()const override{return {3,2,"test","test"};}
  std::string preflight(Plan &,const Context &,Cancel)override{return {};}
  Receipt okay(){Receipt r;r.success=r.stop_confirmed=r.actual_position_valid=true;r.actual_position_m={0,0,.1};return r;}
  Receipt execute_once(const Plan &,Cancel,StageProgress)override{++executed;clock+=2;return okay();}
  bool has_push_reset()const override{return true;}
  Receipt reset_push(const Plan &,Cancel)override{++reset;clock+=.5;return okay();}
  Receipt wait(double s,Cancel)override{clock+=s;return okay();}
  double now_s()const override{return clock;}
  Receipt confirm()override{return okay();}
};
TEST(PreparedSeries, PreparationAndReturnsExtendTimeWithoutChangingCyclesOrInputs)
{
  ScheduledBackend b;auto token=std::make_shared<massage_motion::ExecutionCancellation>();
  const auto r=run_prepared_series(PushInput{10,2,60,20,0},b,token,[&](const auto &,auto) {
    PreparationResult p;p.success=p.force_applied=true;p.elapsed_s=3;b.clock+=3;p.evidence=b.okay();
    p.evidence.observed_peak_force_n=10.2;return p;
  });
  EXPECT_TRUE(r.success)<<r.message;EXPECT_EQ(r.requested_cycles,2u);EXPECT_EQ(r.completed_cycles,2u);
  EXPECT_EQ(b.executed,2);EXPECT_EQ(b.reset,1);EXPECT_DOUBLE_EQ(r.requested_period_s,1);
  EXPECT_DOUBLE_EQ(r.actual_duration_s,7.5);EXPECT_DOUBLE_EQ(r.preparation_duration_s,3);
  EXPECT_TRUE(r.preparation_succeeded);EXPECT_TRUE(r.preparation_force_applied);EXPECT_TRUE(r.extended);
  ASSERT_TRUE(r.evidence.observed_peak_force_n);EXPECT_DOUBLE_EQ(*r.evidence.observed_peak_force_n,10.2);
}
TEST(PreparedSeries, FailedPreparationCannotEnterModuleOrCountCycles)
{
  ScheduledBackend b;auto token=std::make_shared<massage_motion::ExecutionCancellation>();
  const auto r=run_prepared_series(PushInput{10,2,60,20,0},b,token,[&](const auto &,auto) {
    PreparationResult p;p.error_code="SENSOR_HEALTH_UNKNOWN";p.evidence.recovery_required=true;return p;
  });
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"SENSOR_HEALTH_UNKNOWN");EXPECT_TRUE(r.evidence.recovery_required);
  EXPECT_EQ(r.requested_cycles,2u);EXPECT_EQ(r.completed_cycles,0u);EXPECT_EQ(b.executed,0);EXPECT_EQ(b.reset,0);
}
TEST(PreparedSeries, ContradictorySuccessCannotClearUnknownPreparationResponsibility)
{
  for(int invalid=0;invalid<3;++invalid)
  {
    ScheduledBackend b;auto token=std::make_shared<massage_motion::ExecutionCancellation>();
    const auto r=run_prepared_series(PushInput{10,2,60,20,0},b,token,[&](const auto &,auto) {
      PreparationResult p;p.success=true;p.evidence=b.okay();
      if(invalid==0)p.evidence.stop_confirmed=false;
      if(invalid==1)p.evidence.recovery_required=true;
      if(invalid==2)p.evidence.actual_position_valid=false;
      return p;
    });
    EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"PREPARATION_RECEIPT_INVALID");
    EXPECT_TRUE(r.evidence.recovery_required);EXPECT_EQ(b.executed,0);EXPECT_EQ(r.completed_cycles,0u);
  }
}

}
