#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include "massage_task/real_technique_position_backend.hpp"
using namespace massage_task;
using namespace massage_task::realtech;
namespace
{
struct Planner : massage_motion::IMotionPlanner
{
  bool cartesian_test_model = false;
  int fail_at=0;
  double duration_s=1;
  std::function<void()> after_plan;
  std::vector<massage_motion::MotionRequest> requests;
  massage_motion::PlanResult plan(const massage_motion::MotionRequest &q) override
  {
    requests.push_back(q);massage_motion::PlanResult p;
    p.success=int(requests.size())!=fail_at;p.message="test planner";
    // Production CircPlanner accepts checked arcs only. Full-circle execution
    // must carry a trajectory assembled from a complete set of checked arcs.
    if(const auto *circle=std::get_if<massage_motion::CircularTarget>(&q.target))
      if(circle->circle_count!=0U){p.success=false;p.message="full circle requires complete arc checking";}
    auto &t=p.trajectory.joint_trajectory;t.joint_names={"joint_1"};
    trajectory_msgs::msg::JointTrajectoryPoint a,b;
    a.positions=q.start_state ? q.start_state->joint_state.position : std::vector<double>{0};b.positions=a.positions;
    b.time_from_start.sec=static_cast<int>(duration_s);
    b.time_from_start.nanosec=static_cast<unsigned>((duration_s-b.time_from_start.sec)*1e9);
    if (cartesian_test_model)
    {
      t.joint_names = {"joint_1", "joint_2", "joint_3"};
      if (const auto *target = std::get_if<massage_motion::PoseTarget>(&q.target))
        b.positions = {target->pose.pose.position.x, target->pose.pose.position.y, target->pose.pose.position.z};
    }
    t.points={a,b};
    if (cartesian_test_model)
      if (const auto *circle = std::get_if<massage_motion::CircularTarget>(&q.target))
      {
        auto middle = a;
        middle.positions = {circle->interim_pose.pose.position.x, circle->interim_pose.pose.position.y,
                            circle->interim_pose.pose.position.z};
        middle.time_from_start.sec = 0;
        middle.time_from_start.nanosec = static_cast<unsigned>(duration_s * .5 * 1e9);
        b.positions = {circle->goal_pose.pose.position.x, circle->goal_pose.pose.position.y, circle->goal_pose.pose.position.z};
        t.points = {a, middle, b};
      }
    if (after_plan)
      after_plan();
    return p;
  }
};
struct Motion : IContactMotionExecutor
{
  FlowObservation &state;int calls=0;
  bool stopped=true,submitted=true,throw_execution=false;
  massage_motion::ExecutionResponsibility responsibility=massage_motion::ExecutionResponsibility::None;
  massage_motion::ExecutionResponsibility reported_responsibility=massage_motion::ExecutionResponsibility::None;
  std::function<void()> before_gate;
  std::function<void()> after_execute;
  std::vector<std::string> limiting_reasons;
  std::vector<massage_motion::PlanResult> executed;
  explicit Motion(FlowObservation &s):state(s){}
  ContactMotionResult execute(const massage_motion::PlanResult &p,const std::function<ContactMotionDecision()> &gate,
      std::shared_ptr<ContactMotionContinuation>) override
  {
    if(throw_execution)throw std::runtime_error("executor lost completion evidence");
    ContactMotionResult r;r.stop_confirmed=stopped;r.execution_responsibility=reported_responsibility;
    r.limiting_reasons=limiting_reasons;if(before_gate)before_gate();
    if(gate()!=ContactMotionDecision::kContinue)return r;
    ++calls;executed.push_back(p);
    const auto &segment=p.execution_segments.front();
    if(auto pose=std::get_if<massage_motion::PoseTarget>(&segment.target))state.tcp=pose->pose;
    r.success=true;r.execution_evidence={submitted ? massage_motion::MotionSubmission::Submitted :
      massage_motion::MotionSubmission::NotSubmitted,stopped ? massage_motion::StopEvidence::Confirmed :
      massage_motion::StopEvidence::Unconfirmed};
    if (after_execute)
      after_execute();
    return r;
  }
  void cancel() override{}
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return responsibility;}
};
struct Fixture : testing::Test
{
  FlowObservation state;
  std::shared_ptr<Planner> planner=std::make_shared<Planner>();
  std::shared_ptr<Motion> motion;
  std::shared_ptr<PositionBackend> backend;
  std::string model_error;
  void SetUp() override
  {
    state.valid=state.powered=state.enabled=state.motion_allowed=state.idle=state.mode_valid=state.force_disabled=state.tool_valid=true;
    state.recovery_required=false;state.source="same-driver-reader";state.tool_id=1;state.user_frame_id=0;
    state.tcp.emplace();state.tcp->header.frame_id="world";state.tcp->pose.orientation.w=1;state.tcp->pose.position.z=.1;
    state.state.joint_state.name={"joint_1"};state.state.joint_state.position={0};
    motion=std::make_shared<Motion>(state);
    PositionBackendConfig config;config.device_limits={3,.5,"test speed evidence","test acceleration evidence"};config.base_frame_confirmed=true;
    config.model_context_check=[this](const FlowObservation &){return model_error;};
    backend=std::make_shared<PositionBackend>(planner,motion,[this]{state.sampled_at=std::chrono::steady_clock::now();++state.sequence;return state;},config);
  }
  PreparedPositionContext measured()
  {
    PreparedPositionContext p;p.depth={10,{0,0,.1},{0,0,.09},"measured force-depth witness"};
    p.observation_source=state.source;p.tool_id=1;p.user_frame_id=0;p.tool_tcp_mm_rad=state.tool_tcp_mm_rad;
    p.control_identity="external-position-owner";p.ownership_valid=[](const FlowObservation &){return true;};return p;
  }
};
double native_duration(const massage_motion::PlannedMotionSegment &segment)
{
  const double length = segment.cartesian_path_length_m;
  const double speed = segment.desired_cartesian_speed_m_s;
  const double acceleration = segment.desired_cartesian_acceleration_m_s2;
  return length <= speed * speed / acceleration ? 2 * std::sqrt(length / acceleration) :
                                                 length / speed + speed / acceleration;
}
}
TEST_F(Fixture, MissingPreparationCannotMovePress)
{
  const auto r=run_single(PressInput{10,2,30},*backend,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"DEPTH_EVIDENCE_MISSING");EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, ReadinessNeverPlansMovesOrChangesTaskObservationAndPreparation)
{
  backend->adopt_preparation(measured());
  backend->context();
  const auto before = backend->last_observation();
  ASSERT_TRUE(backend->readiness().success);
  EXPECT_EQ(backend->last_observation().sequence, before.sequence);
  EXPECT_EQ(backend->last_observation().sampled_at, before.sampled_at);
  EXPECT_TRUE(planner->requests.empty());
  EXPECT_EQ(motion->calls, 0);
  // Existing measured preparation is still consumed by the next actual task.
  EXPECT_TRUE(run_single(PressInput{10,2,30}, *backend, [] { return false; }).success);
}
TEST_F(Fixture, ReadinessFailureDoesNotReuseSuccessOrSubmitMotion)
{
  ASSERT_TRUE(backend->readiness().success);
  const auto good = state;
  const auto rejected = [&](const std::string &reason)
  {
    const auto result = backend->readiness();
    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find(reason), std::string::npos) << result.message;
    EXPECT_TRUE(planner->requests.empty());
    EXPECT_EQ(motion->calls, 0);
    state = good;
  };
  state.valid = false;
  state.diagnostic = "ROBOT_FEEDBACK_MISSING";
  rejected("ROBOT_FEEDBACK_MISSING");
  state.tool_valid = false;
  rejected("tool_valid=0");
  state.user_frame_id = 1;
  rejected("user_frame_id=1");
  state.mode_valid = false;
  rejected("mode_valid=0");
  state.force_disabled = false;
  rejected("force_disabled=0");
  state.recovery_required = true;
  rejected("recovery_required=1");
  model_error = "model/tool mismatch";
  rejected("MODEL_CONTEXT_INVALID");
  model_error.clear();
  ASSERT_TRUE(backend->readiness().success);
  state.valid = false;
  EXPECT_THROW(backend->context(), ContractError);
  EXPECT_EQ(motion->calls, 0);
}
TEST_F(Fixture, ReadinessRejectsStaleSnapshotEvenAfterAValidRead)
{
  backend->readiness();
  state.sampled_at = std::chrono::steady_clock::now() - std::chrono::seconds(1);
  PositionBackendConfig config;
  config.base_frame_confirmed = true;
  config.model_context_check = [](const FlowObservation &) { return std::string{}; };
  PositionBackend frozen(planner, motion, [this] { return state; }, config);
  const auto result = frozen.readiness();
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("age_s="), std::string::npos);
  EXPECT_TRUE(planner->requests.empty());
  EXPECT_EQ(motion->calls, 0);
}
TEST_F(Fixture, PreparedPressExecutesOnlyDownAndReturnWithoutRelease)
{
  backend->adopt_preparation(measured());
  const auto r=run_single(PressInput{10,2,30},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;EXPECT_EQ(motion->calls,2);
  EXPECT_EQ(r.completed_cycles,1U);EXPECT_EQ(r.evidence.control_identity,"external-position-owner");
  EXPECT_NEAR(state.tcp->pose.position.z,.1,1e-12);
}
TEST_F(Fixture, PushDoesNotConsumeUnrelatedForceDepthContext)
{
  auto p=measured();p.depth.maximum_force_n=999;p.tool_id=99;p.ownership_valid=[](const FlowObservation &){return false;};
  backend->adopt_preparation(p);
  const auto r=run_single(PushInput{.01,2,30,20,90},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;EXPECT_EQ(motion->calls,1);EXPECT_NEAR(state.tcp->pose.position.y,.02,1e-12);
}
TEST_F(Fixture, MismatchedToolCannotMovePress)
{
  auto p=measured();p.tool_id=2;backend->adopt_preparation(p);
  const auto r=run_single(PressInput{10,2,30},*backend,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, KneadIncludesTrueOuterCircleAndKeepsDepth)
{
  state.tcp->pose.position.z=.09;backend->adopt_preparation(measured());
  const auto r=run_single(KneadInput{10,2,30,10},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;
  int circles=0;
  for(const auto &q:planner->requests)
  {
    if(q.motion_type==massage_motion::MotionType::kCirc)
    {++circles;EXPECT_EQ(std::get<massage_motion::CircularTarget>(q.target).circle_count,0U);}
    else EXPECT_NEAR(std::get<massage_motion::PoseTarget>(q.target).pose.pose.position.z,.09,1e-12);
  }
  EXPECT_EQ(circles,3);EXPECT_NEAR(state.tcp->pose.position.z,.09,1e-12);
  int executed_circles=0;
  for(const auto &p:motion->executed)
    if(p.execution_segments.front().motion_type==massage_motion::MotionType::kCirc)
    {
      ++executed_circles;
      EXPECT_EQ(std::get<massage_motion::CircularTarget>(p.execution_segments.front().target).circle_count,1U);
      const auto &points=p.trajectory.joint_trajectory.points;
      ASSERT_GE(points.size(),4U);
      EXPECT_EQ(points.back().time_from_start.sec,3);
    }
  EXPECT_EQ(executed_circles,1);
}
TEST_F(Fixture, TinyRadiusKeepsClockwiseWindingInActualLinReferences)
{
  state.tcp->pose.position.z=.09;backend->adopt_preparation(measured());
  const auto r=run_single(KneadInput{10,2,30,.01},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;
  std::vector<double> outward,inward;bool after_circle=false;
  for(const auto &p:motion->executed)
  {
    const auto &s=p.execution_segments.front();
    if(s.motion_type==massage_motion::MotionType::kCirc){after_circle=true;inward.push_back(0);continue;}
    const auto &x=std::get<massage_motion::PoseTarget>(s.target).pose.pose.position;
    if(std::hypot(x.x,x.y)>1e-15)(after_circle?inward:outward).push_back(std::atan2(x.y,x.x));
  }
  for(const auto *angles:{&outward,&inward})
  {
    ASSERT_GE(angles->size(),7U);
    double winding=0;
    for(std::size_t i=1;i<angles->size();++i)
    {const double delta=std::remainder((*angles)[i]-(*angles)[i-1],2*M_PI);EXPECT_LT(delta,0);winding+=delta;}
    EXPECT_LT(winding,-3*M_PI);
  }
}
TEST_F(Fixture, FailedWaitInvalidatesExitAndRetainsExternalIdentity)
{
  backend->adopt_preparation(measured());
  const auto first=run_single(PressInput{10,2,30},*backend,[]{return false;});
  ASSERT_TRUE(first.success)<<first.message;
  state.recovery_required=true;
  const auto waited=backend->wait(.001,[]{return false;});
  EXPECT_FALSE(waited.success);EXPECT_TRUE(waited.recovery_required);EXPECT_FALSE(waited.actual_position_valid);
  const auto final=backend->confirm();
  EXPECT_FALSE(final.success);EXPECT_FALSE(final.stop_confirmed);
  EXPECT_TRUE(final.recovery_required);EXPECT_FALSE(final.actual_position_valid);
  EXPECT_EQ(final.control_identity,"external-position-owner");
  EXPECT_FALSE(backend->last_observation().valid);
}
TEST_F(Fixture, ExternalOwnerChangeDuringWaitDoesNotReuseLastGoodObservation)
{
  bool owns=true;auto p=measured();p.ownership_valid=[&](const FlowObservation &){return owns;};
  backend->adopt_preparation(p);
  ASSERT_TRUE(run_single(PressInput{10,2,30},*backend,[]{return false;}).success);
  owns=false;
  const auto waited=backend->wait(.001,[]{return false;});
  EXPECT_FALSE(waited.success);EXPECT_TRUE(waited.recovery_required);EXPECT_FALSE(waited.stop_confirmed);
  EXPECT_FALSE(waited.actual_position_valid);EXPECT_EQ(waited.control_identity,"external-position-owner");
  EXPECT_NE(waited.message.find("PREPARATION_CONTEXT_MISMATCH"),std::string::npos);
}
TEST_F(Fixture, FeedbackLossDuringWaitCannotKeepAnOldValidExit)
{
  ASSERT_TRUE(run_single(PushInput{10,2,30,20,0},*backend,[]{return false;}).success);
  state.valid=false;
  const auto waited=backend->wait(.001,[]{return false;});
  EXPECT_FALSE(waited.success);EXPECT_TRUE(waited.recovery_required);EXPECT_FALSE(waited.stop_confirmed);
  EXPECT_FALSE(waited.actual_position_valid);EXPECT_FALSE(backend->last_observation().valid);
}
TEST_F(Fixture, WholePathPlanningFailurePrecedesAllMotion)
{
  planner->fail_at=2;backend->adopt_preparation(measured());
  const auto r=run_single(PressInput{10,2,30},*backend,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, ExistingForceModeIsNotDisabledOrBypassed)
{
  state.force_disabled=false;
  const auto r=run_single(PushInput{10,2,30,20,0},*backend,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, ModelAndControllerTcpMismatchCannotMove)
{
  model_error="measured controller TCP does not match robot model";
  const auto r=run_single(PushInput{10,2,30,20,0},*backend,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"MODEL_CONTEXT_INVALID");EXPECT_EQ(motion->calls,0);
}

TEST_F(Fixture, OuterLinUsesMeasuredJointsAndPreservesCurrentOrientation)
{
  state.state.joint_state.position={.4};
  state.tcp->pose.orientation.z=std::sin(.2);state.tcp->pose.orientation.w=std::cos(.2);
  motion->limiting_reasons={"native effective speed evidence"};
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;ASSERT_EQ(motion->calls,1);
  ASSERT_EQ(planner->requests.size(),1U);const auto &q=planner->requests.front();
  EXPECT_EQ(q.motion_type,massage_motion::MotionType::kLin);EXPECT_TRUE(q.avoid_collisions);
  ASSERT_TRUE(q.start_state);EXPECT_EQ(q.start_state->joint_state.position,std::vector<double>{.4});
  const auto &target=std::get<massage_motion::PoseTarget>(q.target).pose;
  EXPECT_DOUBLE_EQ(target.pose.orientation.z,std::sin(.2));EXPECT_DOUBLE_EQ(target.pose.orientation.w,std::cos(.2));
  const auto &segment=motion->executed.front().execution_segments.front();
  EXPECT_TRUE(segment.allow_motion_time_scaling);EXPECT_NEAR(segment.cartesian_path_length_m,.02,1e-12);
  EXPECT_NEAR(segment.desired_cartesian_speed_m_s,.01875,1e-12);
  EXPECT_NEAR(segment.desired_cartesian_acceleration_m_s2,.0288675134594813,1e-12);
  EXPECT_NEAR(segment.execution_timeout_s,17,1e-12);
  EXPECT_TRUE(r.stop_confirmed);EXPECT_FALSE(r.recovery_required);EXPECT_TRUE(r.actual_position_valid);
  EXPECT_NEAR(r.actual_position_m[0],.02,1e-12);
  EXPECT_EQ(r.limiting_reasons,std::vector<std::string>{"native effective speed evidence"});
}
TEST_F(Fixture, OuterLinExtendsToCompletePlannerTiming)
{
  planner->duration_s=4;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;
  const auto &segment=motion->executed.front().execution_segments.front();
  EXPECT_NEAR(segment.desired_cartesian_speed_m_s,.009375,1e-12);
  EXPECT_NEAR(segment.desired_cartesian_acceleration_m_s2,.00721687836487032,1e-12);
  EXPECT_NEAR(segment.execution_timeout_s,19,1e-12);
  EXPECT_FALSE(r.limiting_reasons.empty());
}
TEST_F(Fixture, OuterLinExtendsForVerifiedDeviceAcceleration)
{
  const auto r=backend->move_outer({1,0,.1},.01,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;
  const auto &segment=motion->executed.front().execution_segments.front();
  EXPECT_NEAR(segment.desired_cartesian_acceleration_m_s2,.5,1e-12);
  EXPECT_NEAR(segment.execution_timeout_s,18.3980884896942,1e-12);
  EXPECT_GE(r.limiting_reasons.size(),2U);
}
TEST_F(Fixture, OuterLinFailureBeforeSubmissionClearsOldActualPosition)
{
  ASSERT_TRUE(backend->confirm().success);planner->fail_at=1;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);
  EXPECT_FALSE(r.actual_position_valid);EXPECT_FALSE(backend->last_observation().valid);
}
TEST_F(Fixture, OuterLinRejectsChangedMeasuredStartAfterPlanning)
{
  planner->after_plan=[this]{state.state.joint_state.position[0]=.1;};
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);EXPECT_FALSE(r.actual_position_valid);
}
TEST_F(Fixture, OuterLinRejectsChangedPoseAfterPlanning)
{
  planner->after_plan=[this]{state.tcp->pose.position.y=.01;};
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);EXPECT_FALSE(r.actual_position_valid);
}
TEST_F(Fixture, OuterLinCancellationDuringPlanningSubmitsNothing)
{
  bool cancel=false;planner->after_plan=[&]{cancel=true;};
  const auto r=backend->move_outer({.02,0,.1},2,[&]{return cancel;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, OuterLinCancellationIsMonitoredBeforeExecution)
{
  bool cancel=false;motion->before_gate=[&]{cancel=true;};
  const auto r=backend->move_outer({.02,0,.1},2,[&]{return cancel;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, OuterLinUnknownStopRetainsRecoveryResponsibility)
{
  motion->stopped=false;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_FALSE(r.stop_confirmed);EXPECT_TRUE(r.recovery_required);
}
TEST_F(Fixture, OuterLinReturnedPendingResponsibilityCannotBeDiscarded)
{
  motion->reported_responsibility=massage_motion::ExecutionResponsibility::Pending;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_TRUE(r.recovery_required);
}
TEST_F(Fixture, OuterLinRejectsPreexistingExecutorResponsibility)
{
  motion->responsibility=massage_motion::ExecutionResponsibility::Pending;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);EXPECT_TRUE(r.recovery_required);
}
TEST_F(Fixture, OuterLinExecutorExceptionDoesNotReturnAnOldActualPose)
{
  ASSERT_TRUE(backend->confirm().success);motion->throw_execution=true;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_FALSE(r.stop_confirmed);EXPECT_TRUE(r.recovery_required);
  EXPECT_FALSE(r.actual_position_valid);EXPECT_FALSE(backend->last_observation().valid);
}
TEST_F(Fixture, OuterLinCannotClaimExecutedMotionWithoutSubmissionEvidence)
{
  motion->submitted=false;
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_TRUE(r.actual_position_valid);
}
TEST_F(Fixture, ZeroDisplacementOuterTargetOnlyConfirmsFreshPosition)
{
  const auto r=backend->move_outer({0,0,.1},2,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;EXPECT_EQ(motion->calls,0);EXPECT_TRUE(planner->requests.empty());
  EXPECT_TRUE(r.actual_position_valid);EXPECT_DOUBLE_EQ(r.actual_position_m[0],0);
  EXPECT_NE(r.message.find("no motion submitted"),std::string::npos);
}
TEST_F(Fixture, NonzeroOuterStrokeBelowExistingToleranceMustActuallyMove)
{
  const auto r=backend->move_outer({.0001,0,.1},2,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;ASSERT_EQ(motion->calls,1);
  ASSERT_EQ(planner->requests.size(),1U);EXPECT_NEAR(r.actual_position_m[0],.0001,1e-15);
  const auto tolerance=motion->executed.front().execution_segments.front().translation_tolerance_m;
  EXPECT_GT(tolerance,0);EXPECT_LT(tolerance,.00005);
}
TEST_F(Fixture, OuterLinRejectsNonfiniteTargetAndInvalidNominalPeriod)
{
  EXPECT_FALSE(backend->move_outer({std::numeric_limits<double>::quiet_NaN(),0,.1},2,[]{return false;}).success);
  EXPECT_FALSE(backend->move_outer({.02,0,.1},0,[]{return false;}).success);
  EXPECT_EQ(motion->calls,0);
}
TEST_F(Fixture, ClearPreparationKeepsOuterPushResetAndAllowsReusableForwardPlan)
{
  backend->adopt_preparation(measured());
  const auto c=backend->context();auto p=make_plan(PushInput{10,2,30,20,0},c,backend->limits());
  ASSERT_TRUE(backend->preflight(p,c,[]{return false;}).empty());
  const auto first=backend->execute_once(p,[]{return false;},{});ASSERT_TRUE(first.success)<<first.message;
  backend->set_push_reset([this](const Plan &plan,Cancel cancel){return backend->move_outer(plan.origin_m,plan.schedule.period_s,cancel);});
  backend->clear_preparation();EXPECT_TRUE(backend->has_push_reset());
  const auto reset=backend->reset_push(p,[]{return false;});ASSERT_TRUE(reset.success)<<reset.message;
  const auto next=backend->execute_once(p,[]{return false;},{});ASSERT_TRUE(next.success)<<next.message;
  EXPECT_EQ(planner->requests.size(),2U);EXPECT_EQ(motion->calls,3);
  EXPECT_NEAR(state.tcp->pose.position.x,.02,1e-12);
  const auto after=backend->context();EXPECT_FALSE(after.depth.has_value());
}
TEST_F(Fixture, ClearPreparationReleasesOldDepthBindingBeforeOuterReturn)
{
  bool owner=true;auto prep=measured();prep.ownership_valid=[&](const FlowObservation &){return owner;};
  backend->adopt_preparation(prep);
  ASSERT_TRUE(run_single(PressInput{10,2,30},*backend,[]{return false;}).success);
  owner=false;backend->clear_preparation();
  const auto r=backend->move_outer({0,0,.11},2,[]{return false;});
  EXPECT_TRUE(r.success)<<r.message;EXPECT_TRUE(r.control_identity.empty());
}
TEST_F(Fixture, SameDepthPreparationAllowsKneadAtCurrentDepth)
{
  auto prep=measured();prep.depth.upper_m=prep.depth.deepest_m;state.tcp->pose.position.z=.09;
  backend->adopt_preparation(prep);
  const auto r=run_single(KneadInput{10,2,30,10},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;EXPECT_GT(motion->calls,0);EXPECT_NEAR(state.tcp->pose.position.z,.09,1e-12);
}

TEST_F(Fixture, OuterLinRejectsForceReferenceIdentityChangeAfterPlanning)
{
  state.force_frame=2;state.torque_reference=1;
  planner->after_plan=[this]{state.force_frame=0;};
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);EXPECT_FALSE(r.actual_position_valid);
}
TEST_F(Fixture, OuterLinFeedbackLossDuringMonitorCannotReturnOldActualPosition)
{
  motion->before_gate=[this]{state.valid=false;};
  const auto r=backend->move_outer({.02,0,.1},2,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(motion->calls,0);EXPECT_FALSE(r.actual_position_valid);
  EXPECT_FALSE(r.stop_confirmed);EXPECT_TRUE(r.recovery_required);
}

TEST_F(Fixture, ShortPressDownAndReturnKeepGeometricallyDistinctEndpointTolerance)
{
  state.tcp->pose.position.z=.125;
  auto prep=measured();prep.depth.upper_m={0,0,.125};prep.depth.deepest_m={0,0,.125-1./8192};
  backend->adopt_preparation(prep);
  const auto r=run_single(PressInput{10,2,30},*backend,[]{return false;});
  ASSERT_TRUE(r.success)<<r.message;ASSERT_EQ(motion->executed.size(),2U);
  for(const auto &plan:motion->executed)
  {
    const auto &segment=plan.execution_segments.front();
    EXPECT_GT(segment.translation_tolerance_m,0);EXPECT_LT(segment.translation_tolerance_m,1./16384);
  }
}

TEST_F(Fixture, PressCompensationOnlyChangesReturnAndKeepsNativeAccelerationRamps)
{
  planner->duration_s = .05;
  backend->adopt_preparation(measured());
  const auto c = backend->context();
  auto p = make_plan(PressInput{10, 1.2, 50}, c, backend->limits());
  ASSERT_TRUE(backend->preflight(p, c, [] { return false; }).empty());
  for (double budget : {2.0, .4, .35, 2.0})
  {
    p.press_deadline_s = backend->now_s() + budget;
    const auto r = backend->execute_once(p, [] { return false; }, {});
    ASSERT_TRUE(r.success) << r.message;
  }
  ASSERT_EQ(motion->executed.size(), 8U);
  const auto &down = motion->executed[0].execution_segments.front();
  const auto &nominal = motion->executed[1].execution_segments.front();
  for (std::size_t i = 0; i < 8; i += 2)
  {
    const auto &segment = motion->executed[i].execution_segments.front();
    EXPECT_DOUBLE_EQ(segment.desired_cartesian_speed_m_s, down.desired_cartesian_speed_m_s);
    EXPECT_DOUBLE_EQ(segment.desired_cartesian_acceleration_m_s2,
                     down.desired_cartesian_acceleration_m_s2);
    EXPECT_DOUBLE_EQ(segment.execution_timeout_s, down.execution_timeout_s);
  }
  const auto &fast = motion->executed[3].execution_segments.front();
  EXPECT_GT(fast.desired_cartesian_speed_m_s, nominal.desired_cartesian_speed_m_s);
  EXPECT_GT(fast.desired_cartesian_acceleration_m_s2, nominal.desired_cartesian_acceleration_m_s2);
  EXPECT_NEAR(native_duration(fast), .4, .005);
  EXPECT_GT(native_duration(fast), fast.cartesian_path_length_m / fast.desired_cartesian_speed_m_s);
  const auto &recovered = motion->executed[7].execution_segments.front();
  EXPECT_DOUBLE_EQ(recovered.desired_cartesian_speed_m_s, nominal.desired_cartesian_speed_m_s);
  EXPECT_DOUBLE_EQ(recovered.desired_cartesian_acceleration_m_s2,
                   nominal.desired_cartesian_acceleration_m_s2);
}

TEST_F(Fixture, ExhaustedPressBudgetUsesSameFeasibleReturnWithoutExceedingDeviceLimits)
{
  planner->duration_s = .05;
  backend->adopt_preparation(measured());
  const auto c = backend->context();
  auto p = make_plan(PressInput{10, 1.2, 50}, c, backend->limits());
  ASSERT_TRUE(backend->preflight(p, c, [] { return false; }).empty());
  for (double budget : {0.0, -5.0})
  {
    p.press_deadline_s = backend->now_s() + budget;
    const auto r = backend->execute_once(p, [] { return false; }, {});
    ASSERT_TRUE(r.success) << r.message;
  }
  ASSERT_EQ(motion->executed.size(), 4U);
  const auto &zero = motion->executed[1].execution_segments.front();
  const auto &late = motion->executed[3].execution_segments.front();
  EXPECT_DOUBLE_EQ(zero.desired_cartesian_speed_m_s, late.desired_cartesian_speed_m_s);
  EXPECT_DOUBLE_EQ(zero.desired_cartesian_acceleration_m_s2,
                   late.desired_cartesian_acceleration_m_s2);
  EXPECT_LE(zero.desired_cartesian_speed_m_s, backend->limits().velocity_m_s + 1e-12);
  EXPECT_LE(zero.desired_cartesian_acceleration_m_s2,
            backend->limits().acceleration_m_s2 + 1e-12);
  EXPECT_GE(native_duration(zero), planner->duration_s);
  EXPECT_GT(zero.execution_timeout_s, native_duration(zero));
}

TEST_F(Fixture, PressReturnCannotOutrunItsOwnAsymmetricCheckedPlanningTime)
{
  planner->duration_s = .1;
  planner->after_plan = [this] { planner->duration_s = 2.0; };
  backend->adopt_preparation(measured());
  const auto c = backend->context();
  auto p = make_plan(PressInput{10, 1.2, 50}, c, backend->limits());
  ASSERT_TRUE(backend->preflight(p, c, [] { return false; }).empty());
  p.press_deadline_s = backend->now_s() - 1;
  ASSERT_TRUE(backend->execute_once(p, [] { return false; }, {}).success);
  ASSERT_EQ(motion->executed.size(), 2U);
  EXPECT_GE(native_duration(motion->executed[1].execution_segments.front()), 2.0 - 1e-12);
}

TEST_F(Fixture, PressCancellationAfterDownDoesNotStartReturnOrCountACycle)
{
  bool canceled = false;
  motion->after_execute = [&] { canceled = true; };
  backend->adopt_preparation(measured());
  const auto r = run_series(PressInput{10, 1.2, 50}, *backend, [&] { return canceled; });
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.error_code, "CANCELED");
  EXPECT_EQ(r.completed_cycles, 0U);
  EXPECT_EQ(motion->calls, 1);
}

TEST_F(Fixture, PressReturnEndpointFailureCannotCountACompletedCycle)
{
  motion->after_execute = [this]
  {
    if (motion->calls == 2)
      state.tcp->pose.position.z -= .01;
  };
  backend->adopt_preparation(measured());
  const auto r = run_series(PressInput{10, 1.2, 50}, *backend, [] { return false; });
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.completed_cycles, 0U);
  EXPECT_EQ(motion->calls, 2);
}

TEST_F(Fixture, ActualDownDelayReducesOnlyTheFollowingReturnBudget)
{
  planner->duration_s = .05;
  backend->adopt_preparation(measured());
  const auto c = backend->context();
  auto p = make_plan(PressInput{10, 1.2, 50}, c, backend->limits());
  ASSERT_TRUE(backend->preflight(p, c, [] { return false; }).empty());
  p.press_deadline_s = backend->now_s() + 2;
  ASSERT_TRUE(backend->execute_once(p, [] { return false; }, {}).success);
  motion->after_execute = [this]
  {
    if (motion->calls == 3)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
  };
  p.press_deadline_s = backend->now_s() + .55;
  ASSERT_TRUE(backend->execute_once(p, [] { return false; }, {}).success);
  ASSERT_EQ(motion->executed.size(), 4U);
  const auto &first_down = motion->executed[0].execution_segments.front();
  const auto &late_down = motion->executed[2].execution_segments.front();
  EXPECT_DOUBLE_EQ(first_down.desired_cartesian_speed_m_s, late_down.desired_cartesian_speed_m_s);
  EXPECT_DOUBLE_EQ(first_down.desired_cartesian_acceleration_m_s2,
                   late_down.desired_cartesian_acceleration_m_s2);
  EXPECT_LT(native_duration(motion->executed[3].execution_segments.front()),
            native_duration(motion->executed[1].execution_segments.front()));
}

TEST_F(Fixture, PressCatchUpRespectsTheExistingCartesianSpeedBound)
{
  PositionBackendConfig config;
  config.device_limits = {.02, .5, "test speed evidence", "test acceleration evidence"};
  config.base_frame_confirmed = true;
  config.model_context_check = [](const FlowObservation &) { return std::string{}; };
  backend = std::make_shared<PositionBackend>(planner, motion,
      [this]
      {
        state.sampled_at = std::chrono::steady_clock::now();
        ++state.sequence;
        return state;
      }, config);
  planner->duration_s = .05;
  backend->adopt_preparation(measured());
  const auto c = backend->context();
  auto p = make_plan(PressInput{10, 4, 15}, c, backend->limits());
  ASSERT_TRUE(backend->preflight(p, c, [] { return false; }).empty());
  p.press_deadline_s = backend->now_s();
  ASSERT_TRUE(backend->execute_once(p, [] { return false; }, {}).success);
  ASSERT_EQ(motion->executed.size(), 2U);
  const auto &segment = motion->executed[1].execution_segments.front();
  EXPECT_NEAR(segment.desired_cartesian_speed_m_s, .02, 1e-12);
  EXPECT_LE(segment.desired_cartesian_acceleration_m_s2, .5);
}

TEST_F(Fixture, CabinetWholeSeriesIsComputedBeforeSubmissionAndNeverUsesNativeSegments)
{
  planner->duration_s = .05;
  planner->cartesian_test_model = true;
  state.state.joint_state.name = {"joint_1", "joint_2", "joint_3"};
  state.state.joint_state.position = {0, 0, .1};
  backend->adopt_preparation(measured());
  backend->set_goal_identity("cabinet-test-goal");
  int forward_calls = 0;
  int submissions = 0;
  backend->set_table_executor(
    [&](const PositionBackend::TableAction::Goal &goal, Cancel, Progress)
    {
      ++submissions;
      EXPECT_EQ(goal.task_id, "cabinet-test-goal");
      EXPECT_EQ(goal.technique, "press");
      EXPECT_FALSE(goal.points.empty());
      const auto before = planner->requests.size();
      const auto fk_before = forward_calls;
      std::uint64_t completed = 0;
      for (const auto &point : goal.points)
        if (point.cycle_end) ++completed;
      EXPECT_EQ(completed, 2U);
      double deepest = 100;
      std::array<double, 3> last_velocity{};
      for (std::size_t i = 1; i < goal.points.size(); ++i)
      {
        deepest = std::min(deepest, goal.points[i].pose_mm_rad[2]);
        std::array<double, 3> velocity{};
        for (unsigned axis = 0; axis < 3; ++axis)
        {
          velocity[axis] = (goal.points[i].pose_mm_rad[axis] - goal.points[i-1].pose_mm_rad[axis]) / 8.;
          EXPECT_LE(std::abs(velocity[axis] - last_velocity[axis]) / .008, .5 + 1e-8);
        }
        last_velocity = velocity;
      }
      EXPECT_LT(deepest, 100);
      EXPECT_DOUBLE_EQ(goal.points.back().pose_mm_rad[2], 100);
      EXPECT_EQ(planner->requests.size(), before);
      EXPECT_EQ(forward_calls, fk_before);
      Result r; r.success = true; r.completed_cycles = completed;
      r.evidence.success = r.evidence.stop_confirmed = true;
      return r;
    },
    [&](const auto &, const auto &joints) {
      ++forward_calls;
      return std::array<double, 6>{joints[0]*1000,joints[1]*1000,joints[2]*1000,0,0,0};
    });
  const auto result = run_series(PressInput{10,5.5,30}, *backend, [] { return false; });
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(submissions, 1); EXPECT_GT(forward_calls, 0);
  EXPECT_EQ(motion->calls, 0); EXPECT_EQ(result.completed_cycles, 2U);
  EXPECT_GE(result.planned_duration_s, 5.5);
}

TEST_F(Fixture, CabinetPushHasPrecomputedReturnExceptAfterLastCycle)
{
  planner->duration_s = .05;
  planner->cartesian_test_model = true;
  state.state.joint_state.name = {"joint_1", "joint_2", "joint_3"};
  state.state.joint_state.position = {0, 0, .1};
  backend->set_push_reset([](const Plan &, Cancel) { return Receipt{}; });
  backend->set_goal_identity("push-test-goal");
  backend->set_table_executor(
    [&](const PositionBackend::TableAction::Goal &goal, Cancel, Progress)
    {
      std::uint64_t cycles = 0;
      bool return_seen = false;
      for (const auto &point : goal.points)
      {
        if (point.cycle_end) ++cycles;
        if (point.stage == "PUSH_RETURN") { return_seen = true; EXPECT_EQ(point.cycle, 1U); }
      }
      EXPECT_TRUE(return_seen); EXPECT_EQ(cycles, 2U);
      EXPECT_EQ(goal.points.back().stage, "PUSH");
      EXPECT_NEAR(goal.points.back().pose_mm_rad[0], 20, 1e-9);
      state.tcp->pose.position.x = .02;
      state.state.joint_state.position[0] = .02;
      Result r; r.success = true; r.completed_cycles = cycles;
      r.evidence.success = r.evidence.stop_confirmed = true; return r;
    }, [](const auto &, const auto &joints) {
      return std::array<double, 6>{joints[0]*1000,joints[1]*1000,joints[2]*1000,0,0,0};
    });
  const auto result = run_series(PushInput{5,4,30,20,0}, *backend, [] { return false; });
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(motion->calls, 0);
}

TEST_F(Fixture, CabinetKneadPrecomputesEveryStageForAllCycles)
{
  planner->duration_s = .05;
  planner->cartesian_test_model = true;
  state.tcp->pose.position.z = .09;
  state.state.joint_state.name = {"joint_1", "joint_2", "joint_3"};
  state.state.joint_state.position = {0, 0, .09};
  backend->adopt_preparation(measured());
  backend->set_goal_identity("knead-test-goal");
  backend->set_table_executor(
    [&](const PositionBackend::TableAction::Goal &goal, Cancel, Progress)
    {
      EXPECT_EQ(goal.technique, "knead");
      for (std::uint64_t cycle = 1; cycle <= 2; ++cycle)
      {
        std::vector<std::string> stages;
        unsigned outer_checkpoints = 0;
        for (const auto &point : goal.points)
          if (point.cycle == cycle)
          {
            if (stages.empty() || stages.back() != point.stage) stages.push_back(point.stage);
            EXPECT_NEAR(point.pose_mm_rad[2], 90, 1e-9);
            if (point.stage == "KNEAD_OUTER" && point.stage_end) ++outer_checkpoints;
          }
        EXPECT_EQ(stages, (std::vector<std::string>{"KNEAD_EXPAND", "KNEAD_OUTER", "KNEAD_CONTRACT"}));
        EXPECT_EQ(outer_checkpoints, 3U);
      }
      EXPECT_NEAR(goal.points.back().pose_mm_rad[0], 0, 1e-8);
      EXPECT_NEAR(goal.points.back().pose_mm_rad[1], 0, 1e-8);
      Result r; r.success = true; r.completed_cycles = 2;
      r.evidence.success = r.evidence.stop_confirmed = true; return r;
    }, [](const auto &, const auto &joints) {
      return std::array<double, 6>{joints[0]*1000,joints[1]*1000,joints[2]*1000,0,0,0};
    });
  const auto result = run_series(KneadInput{10,4,30,10}, *backend, [] { return false; });
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles, 2U); EXPECT_EQ(motion->calls, 0);
}
