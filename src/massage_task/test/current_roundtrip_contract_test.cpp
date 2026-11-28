#include "gtest/gtest.h"
#include "current_technique_test_support.hpp"

using namespace massage_task;
using Type = massage_motion::TechniquePathType;

namespace {
CurrentTechniquePlan primitive_plan()
{
  CurrentTechniquePlan plan;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.orientation.w = 1;
  pose.pose.position.z = .02;
  plan.origin.tcp = pose;
  return plan;
}
}

TEST(CurrentRoundTripContract, LegacyPressRequestCannotSilentlyBecomeRoundTrip)
{
  CurrentTechniqueRequest request{"legacy", 1, Type::kPress, 1, 1, 5, .01, 0};
  EXPECT_NE(validate_current_request(request).find("press_mode"), std::string::npos);
}

TEST(CurrentRoundTripContract, PressPrimitiveContainsOneRoundTripAndNoLifecycle)
{
  auto plan = primitive_plan();
  auto request = current_test::request(Type::kPress);
  auto config = current_test::config();
  ASSERT_TRUE(prepare_press(request, config, plan).empty());
  ASSERT_EQ(plan.cycle.size(), 1U);
  EXPECT_STREQ(current_stage_name(plan.cycle.front().stage), "press_force_round_trip");
}

TEST(CurrentRoundTripContract, PushPrimitiveContainsOnlyOneOutwardReference)
{
  auto plan = primitive_plan();
  ASSERT_TRUE(prepare_push(current_test::request(Type::kPush), current_test::config(), plan).empty());
  ASSERT_EQ(plan.cycle.size(), 1U);
  EXPECT_EQ(plan.cycle.front().stage, CurrentTechniqueStage::kPush);
  EXPECT_GT(plan.cycle.front().references.back().pose.pose.position.x,
            plan.origin.tcp->pose.position.x);
}

TEST(CurrentRoundTripContract, SpiralPrimitiveContainsOneOuterInnerReference)
{
  auto plan = primitive_plan();
  ASSERT_TRUE(prepare_spiral(current_test::request(Type::kKnead), current_test::config(), plan).empty());
  ASSERT_EQ(plan.cycle.size(), 1U);
  EXPECT_EQ(plan.cycle.front().stage, CurrentTechniqueStage::kSpiral);
  EXPECT_NEAR(plan.cycle.front().references.back().pose.pose.position.x, 0, 1e-12);
  EXPECT_NEAR(plan.cycle.front().references.back().pose.pose.position.y, 0, 1e-12);
}

#include "massage_task/current_native_backend.hpp"
#include "massage_task/guarded_press_cycle.hpp"

namespace {
class GuardCycle final : public IGuardedPressCycle
{
public:
  explicit GuardCycle(flow_test::Rig &rig) : backend(rig) {}
  std::string preflight(const CurrentTechniqueRequest &, const CurrentTechniqueConfig &,
      const CurrentTechniquePlan &) const override { return {}; }
  CurrentStageReceipt execute_cycle(const CurrentTechniqueRequest &r, const CurrentTechniqueConfig &c,
      const CurrentTechniquePlan &p, const std::shared_ptr<massage_motion::ExecutionCancellation> &t,
      std::chrono::steady_clock::time_point d) override
  {
    ++cycles; request = r; config = c; plan = p; token = t; deadline = d;
    pending = true;
    CurrentStagePlan s; s.stage = CurrentTechniqueStage::kPressRoundTrip;
    return backend.execute(r, c, p, s, t, d);
  }
  CurrentStageReceipt wait_until(std::chrono::steady_clock::time_point boundary,
      const std::shared_ptr<massage_motion::ExecutionCancellation> &t,
      std::chrono::steady_clock::time_point d) override
  {
    CurrentStagePlan stage;
    stage.stage = CurrentTechniqueStage::kCadenceWait;
    stage.cadence_until = boundary;
    return backend.execute(request, config, plan, stage, t, d);
  }
  CurrentStageReceipt finish(std::chrono::steady_clock::time_point d =
      std::chrono::steady_clock::time_point::max()) override
  {
    if (d != std::chrono::steady_clock::time_point::max()) deadline = d;
    ++finishes;
    CurrentStagePlan s; s.stage = CurrentTechniqueStage::kFinalRelease;
    auto out = backend.execute(request, config, plan, s, token, deadline);
    if (fail_finish) { out.success = false; out.recovery_required = true; }
    else pending = false;
    return out;
  }
  CurrentStageReceipt abort() override { ++aborts; return {}; }
  CurrentStageReceipt recover(const std::string &id, std::uint64_t rev,
      const std::shared_ptr<massage_motion::ExecutionCancellation> &,
      std::chrono::steady_clock::time_point) override
  {
    ++recovers;
    if (id != request.task_id || rev != request.revision) return {};
    fail_finish = false;
    return finish();
  }
  GuardedPressIdentity pending_identity() const override
  { return {pending, request.task_id, request.revision, "offline_position_guard"}; }
  void retain_recovery_identity() override { pending = true; }
  current_test::Backend backend;
  int cycles=0, finishes=0, aborts=0, recovers=0;
  bool pending=false, fail_finish=false;
  CurrentTechniqueRequest request;
  CurrentTechniqueConfig config;
  CurrentTechniquePlan plan;
  std::shared_ptr<massage_motion::ExecutionCancellation> token;
  std::chrono::steady_clock::time_point deadline;
};
}

TEST(CurrentRoundTripContract, ProductionNativeBackendDelegatesPositionPressWithoutNativeForce)
{
  flow_test::Rig rig; current_test::identify(rig);
  auto guard = std::make_shared<GuardCycle>(rig);
  auto native = std::make_shared<NativeCurrentTechniqueBackend>(nullptr,nullptr,nullptr,nullptr,nullptr,
      NativeCurrentTechniqueBackend::Observe{});
  auto request = current_test::request(Type::kPress);
  EXPECT_FALSE(native->preflight(request,current_test::config(),{}).empty());
  native->set_guarded_press(guard);
  CurrentTechniqueRunner runner(rig.flow(),current_test::config(),native);
  auto result = runner.run(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.completed_cycles,2U);
  EXPECT_EQ(guard->cycles,2); EXPECT_EQ(guard->finishes,1); EXPECT_EQ(guard->aborts,0);
  EXPECT_EQ(result.position_guard_id,"offline_position_guard");
  EXPECT_TRUE(result.evidence.actual.force_disabled);
  EXPECT_TRUE(result.press_positions_learned);
  EXPECT_TRUE(result.force_trigger_valid);
  ASSERT_TRUE(result.force_trigger_feedback);
  EXPECT_FALSE(result.force_trigger_feedback->force_enabled);
  EXPECT_TRUE(result.force_trigger_feedback->session_id.empty());
  EXPECT_EQ(result.effective_duration_s,0.0);
}

TEST(CurrentRoundTripContract, CompletedCyclesSurviveFinalReleaseFailureAndRecoveryKeepsOriginalIdentity)
{
  flow_test::Rig rig; current_test::identify(rig);
  auto flow = rig.flow();
  auto guard = std::make_shared<GuardCycle>(rig); guard->fail_finish=true;
  auto native = std::make_shared<NativeCurrentTechniqueBackend>(nullptr,nullptr,nullptr,nullptr,nullptr,
      NativeCurrentTechniqueBackend::Observe{});
  native->set_guarded_press(guard);
  CurrentTechniqueRunner runner(flow,current_test::config(),native);
  auto request=current_test::request(Type::kPress);
  auto result=runner.run(request);
  EXPECT_FALSE(result.success); EXPECT_EQ(result.completed_cycles,2U);
  EXPECT_TRUE(result.recovery_required); EXPECT_TRUE(flow->blocked());
  EXPECT_EQ(guard->aborts,1);
  auto identity=native->pending_identity();
  EXPECT_TRUE(identity.pending); EXPECT_EQ(identity.control_kind,1U);
  EXPECT_TRUE(identity.force_session_id.empty());
  EXPECT_EQ(identity.position_guard_id,"offline_position_guard");
  auto recovered=native->recover(request.task_id,request.revision,{},std::chrono::steady_clock::now()+std::chrono::seconds(1));
  EXPECT_TRUE(recovered.success); EXPECT_EQ(guard->recovers,1);
  EXPECT_EQ(guard->cycles,2); // recovery never replays a press cycle
}

TEST(CurrentRoundTripContract, MissingOrForeignCycleEvidenceCannotCount)
{
  for(int missing=0;missing<8;++missing)
  {
    flow_test::Rig rig; current_test::identify(rig);
    auto fake=std::make_shared<current_test::Backend>(rig);
    fake->amend=[missing](auto stage,auto &r){
      if(stage!=CurrentTechniqueStage::kPressRoundTrip)return;
      if(missing==0)r.press_lower_feedback.reset();
      if(missing==1)r.force_trigger_feedback->wrench[2]=0;
      if(missing==2)r.force_feedback->force_enabled=true;
      if(missing==3)r.force_feedback->read_batch.sensor_healthy=false;
      if(missing==4)r.press_lower_feedback->read_batch.batch_id=r.force_feedback->read_batch.batch_id;
      if(missing==5)r.press_upper_pose.pose.position.x+=.01;
      if(missing==6)r.position_guard_id.clear();
      if(missing==7){
        r.press_lower_feedback->read_batch.batch_id=1;
        r.force_trigger_feedback->read_batch.batch_id=1;
        r.press_lower_feedback->read_batch.start_monotonic_ns=r.press_lower_feedback->read_batch.end_monotonic_ns=1;
        r.force_trigger_feedback->read_batch.start_monotonic_ns=r.force_trigger_feedback->read_batch.end_monotonic_ns=1;
      }
    };
    auto flow=rig.flow(); CurrentTechniqueRunner runner(flow,current_test::config(),fake);
    auto result=runner.run(current_test::request(Type::kPress));
    EXPECT_FALSE(result.success)<<missing; EXPECT_EQ(result.completed_cycles,0U)<<missing;
    EXPECT_FALSE(result.force_trigger_valid)<<missing;
    EXPECT_TRUE(flow->blocked())<<missing;
  }
}

TEST(CurrentRoundTripContract, KneadLoadsOnceAndReleasesOnceAroundRepeatedPureCycles)
{
  flow_test::Rig rig; current_test::identify(rig);
  auto fake=std::make_shared<current_test::Backend>(rig);
  CurrentTechniqueRunner runner(rig.flow(),current_test::config(),fake);
  auto request=current_test::request(Type::kKnead); request.cycles=3;
  auto result=runner.run(request); ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.completed_cycles,3U);
  EXPECT_EQ(fake->stages,(std::vector<CurrentTechniqueStage>{CurrentTechniqueStage::kLoad,
      CurrentTechniqueStage::kSpiral,CurrentTechniqueStage::kSpiral,CurrentTechniqueStage::kSpiral,
      CurrentTechniqueStage::kFinalRelease}));
}

#include "massage_task/current_native_recovery_ros.hpp"
TEST(CurrentRoundTripContract, RecoveryUsesTypedOriginalGuardAndNeverAcceptsNativeSessionAlias)
{
  NativeCurrentTechniqueBackend::PendingIdentity p{true,"task",9,"",1,"guard-original"};
  massage_msgs::action::RecoverPressContact::Goal g;
  g.recovery_id="attempt";g.task_id="task";g.expected_revision=9;
  g.execute=g.parameters_confirmed=true;g.control_kind=1;g.position_guard_id="guard-original";
  EXPECT_TRUE(validate_current_recovery_goal(g,p).empty());
  g.control_kind=0;EXPECT_FALSE(validate_current_recovery_goal(g,p).empty());
  g.control_kind=1;g.position_guard_id="foreign";EXPECT_FALSE(validate_current_recovery_goal(g,p).empty());
  g.position_guard_id="guard-original";g.force_session_id="guard-original";
  EXPECT_FALSE(validate_current_recovery_goal(g,p).empty());
  const auto json=current_recovery_identity_json(p);
  EXPECT_NE(json.find("\"control_kind\":1"),std::string::npos);
  EXPECT_NE(json.find("\"position_guard_id\":\"guard-original\""),std::string::npos);
  EXPECT_NE(json.find("\"force_session_id\":\"\""),std::string::npos);
}

TEST(CurrentRoundTripContract, ExplicitModeSurvivesMessageConversionAndZeroEvidenceStaysFailClosed)
{
  massage_msgs::msg::CurrentTechniqueParameters p;
  p.cycles=1;p.force_n=1;p.duration_s=5;p.speed_mm_s=10;p.press_mode=1;
  const auto r=current_request("wire",3,Type::kPress,p);
  EXPECT_EQ(r.press_mode,1U); EXPECT_DOUBLE_EQ(r.speed_m_s,.01);
  flow_test::Rig rig;current_test::identify(rig);
  auto config=current_test::config();config.press_zero_bias_confirmed=false;
  auto backend=std::make_shared<current_test::Backend>(rig);
  CurrentTechniqueRunner runner(rig.flow(),config,backend);
  EXPECT_FALSE(runner.preflight(r).empty());
  EXPECT_TRUE(backend->stages.empty());
}
