#include <gtest/gtest.h>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include "jaka_driver/force_descent_runner.hpp"

namespace {
using Obs = jaka_driver::ForceDescentObservation;
Obs sample(double force, std::uint64_t seq, bool idle = false, double z = 100.0) {
  Obs o;
  o.valid = true; o.idle = idle; o.source = "sensor"; o.sequence = seq;
  o.force_n = force; o.pose_mm_rad = {11, 22, z, 0.1, 0.2, 0.3};
  return o;
}
class ScriptIO : public jaka_driver::ForceDescentIO {
public:
  std::deque<Obs> frames;
  std::vector<std::string> events;
  std::vector<double> velocities;
  std::vector<Obs> origins;
  bool stop_ok = true, move_ok = true, throw_move = false, throw_stop = false;
  Obs observe() override {
    events.push_back("observe");
    if (frames.empty()) throw std::runtime_error("script exhausted");
    auto o = frames.front(); frames.pop_front(); return o;
  }
  bool move_reference(double v, const Obs & origin, const Obs &,
      std::optional<double> = std::nullopt) override {
    events.push_back(v < 0 ? "down" : "up"); velocities.push_back(v); origins.push_back(origin);
    if (throw_move) throw std::runtime_error("uncertain send");
    return move_ok;
  }
  bool stop() override {
    events.push_back("stop");
    if (throw_stop) throw std::runtime_error("stop exception");
    return stop_ok;
  }
};
TEST(ForceDescentRunner, FrozenOriginAndFreshStoppedPoseOnSuccess) {
  ScriptIO io;
  io.frames = {sample(0,1,true), sample(5,2,false,98), sample(10,3,false,97), sample(10.2,4,true,96.8)};
  const auto r = jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_TRUE(r.success); EXPECT_TRUE(r.target_reached); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_EQ(r.error_code,"SUCCESS"); ASSERT_TRUE(r.actual_pose_valid);
  EXPECT_DOUBLE_EQ(r.pose_mm_rad[2],96.8); EXPECT_NEAR(r.travel_mm,3.2,1e-10);
  EXPECT_DOUBLE_EQ(r.initial_force_n,0); EXPECT_DOUBLE_EQ(r.observed_force_n,10.2);
  EXPECT_DOUBLE_EQ(r.peak_force_n,10.2); EXPECT_GE(r.elapsed_s,0);
  ASSERT_EQ(io.velocities.size(),2u);
  EXPECT_DOUBLE_EQ(io.velocities[0],-15); EXPECT_DOUBLE_EQ(io.velocities[1],-5);
  for (const auto & origin : io.origins) EXPECT_EQ(origin.pose_mm_rad,sample(0,1,true).pose_mm_rad);
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe","down","observe","down","observe","stop","observe"}));
}
TEST(ForceDescentRunner, LowTargetsUseSlowDescentAndRequireFreshStoppedEvidence)
{
  for (const double target : {0.5, 2.5, 3.0})
  {
    ScriptIO io;
    io.frames = {sample(0, 1, true), sample(target / 2, 2), sample(target, 3),
                 sample(target, 4, false), sample(0.95 * target, 5, true, 99.0)};
    const auto r = jaka_driver::ForceDescentRunner(io).run(target);
    ASSERT_TRUE(r.success) << r.message;
    EXPECT_TRUE(r.stop_confirmed);
    EXPECT_TRUE(r.actual_pose_valid);
    EXPECT_DOUBLE_EQ(r.pose_mm_rad[2], 99.0);
    ASSERT_EQ(io.velocities.size(), 2u);
    EXPECT_DOUBLE_EQ(io.velocities[0], -5.0);
    EXPECT_DOUBLE_EQ(io.velocities[1], -4.0);
    EXPECT_EQ(io.events, (std::vector<std::string>{"observe", "down", "observe", "down",
                                                  "observe", "stop", "observe", "observe"}));
  }
}
TEST(ForceDescentRunner, FourNewtonTargetCrossingSkipsFurtherDescentAndWaitsForRest)
{
  ScriptIO io;
  io.frames = {sample(0, 1, true), sample(3, 2), sample(4, 3),
               sample(4.5, 4, false), sample(3.8, 5, true, 98.0)};
  const auto r = jaka_driver::ForceDescentRunner(io).run(4.0);
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_TRUE(r.stop_confirmed);
  EXPECT_TRUE(r.actual_pose_valid);
  EXPECT_DOUBLE_EQ(r.pose_mm_rad[2], 98.0);
  EXPECT_EQ(io.velocities, (std::vector<double>{-15.0, -15.0}));
  EXPECT_EQ(io.events, (std::vector<std::string>{"observe", "down", "observe", "down",
                                                "observe", "stop", "observe", "observe"}));
}
TEST(ForceDescentRunner, InitiallySatisfiedReturnsCurrentIdlePoseWithoutMovement) {
  ScriptIO io; io.frames = {sample(10,1,true,88)};
  auto r = jaka_driver::ForceDescentRunner(io).run(10);
  ASSERT_TRUE(r.success); EXPECT_TRUE(r.actual_pose_valid); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_DOUBLE_EQ(r.pose_mm_rad[2],88); EXPECT_TRUE(io.velocities.empty());
}
TEST(ForceDescentRunner, BusyInitialStateNeverStopsOtherMotion) {
  ScriptIO io; io.frames = {sample(0,1,false)};
  auto r = jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"ROBOT_NOT_IDLE");
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe"}));
}
TEST(ForceDescentRunner, InitialPoseWitnessSurvivesMovementAndFreshStoppedPose) {
  ScriptIO io;io.frames={sample(0,1,true,88),sample(10,2,false,87),sample(10,3,true,86.9)};
  const auto r=jaka_driver::ForceDescentRunner(io).run(10);
  ASSERT_TRUE(r.success);ASSERT_TRUE(r.initial_pose_valid);ASSERT_TRUE(r.actual_pose_valid);
  EXPECT_EQ(r.initial_pose_mm_rad,sample(0,1,true,88).pose_mm_rad);
  EXPECT_EQ(r.pose_mm_rad,sample(10,3,true,86.9).pose_mm_rad);
}
TEST(ForceDescentRunner, InitialPoseWitnessRequiresValidIdleOrigin) {
  for(int issue=0;issue<3;++issue){
    ScriptIO io;auto first=sample(0,1,true,88);
    if(issue==0)first.valid=false;
    if(issue==1)first.idle=false;
    if(issue==2)first.pose_mm_rad[2]=std::numeric_limits<double>::quiet_NaN();
    io.frames={first};const auto r=jaka_driver::ForceDescentRunner(io).run(10);
    EXPECT_FALSE(r.success);EXPECT_FALSE(r.initial_pose_valid);EXPECT_FALSE(r.actual_pose_valid);
  }
}
TEST(ForceDescentRunner, InvalidStoppedFrameRetainsOnlyInitialPoseWitness) {
  ScriptIO io;auto invalid=sample(10,3,true,86);invalid.valid=false;
  io.frames={sample(0,1,true,88),sample(10,2,false,87),invalid};
  const auto r=jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_FALSE(r.success);ASSERT_TRUE(r.initial_pose_valid);EXPECT_FALSE(r.actual_pose_valid);
  EXPECT_EQ(r.initial_pose_mm_rad,sample(0,1,true,88).pose_mm_rad);
}
TEST(ForceDescentRunner, CancelBeforeMovementRetainsMeasuredInitialWitness) {
  ScriptIO io;io.frames={sample(0,1,true,88)};
  const auto r=jaka_driver::ForceDescentRunner(io).run(10,[]{return true;});
  EXPECT_FALSE(r.success);ASSERT_TRUE(r.initial_pose_valid);ASSERT_TRUE(r.actual_pose_valid);
  EXPECT_EQ(r.initial_pose_mm_rad,r.pose_mm_rad);
}
TEST(ForceDescentRunner, ReversesOnlyAfterFreshIdleObservation) {
  ScriptIO io;
  io.frames = {sample(0,1,true), sample(11.1,2), sample(11.1,3,false), sample(11.1,4,true), sample(10,5,false,110), sample(10,6,true,110)};
  auto r = jaka_driver::ForceDescentRunner(io).run(10);
  ASSERT_TRUE(r.success); ASSERT_EQ(io.velocities.size(),2u);
  EXPECT_LT(io.velocities[0],0); EXPECT_DOUBLE_EQ(io.velocities[1],5);
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe","down","observe","stop","observe","observe","up","observe","stop","observe"}));
}
TEST(ForceDescentRunner, OverforceRetreatsFullTenMillimetersBeforeReapproach) {
  ScriptIO io;
  io.frames={sample(6.1,1,true,100),sample(0,2,false,101),sample(0,3,false,110),
    sample(0,4,true,110),sample(5,5,false,109.9),sample(5,6,true,109.9)};
  const auto r=jaka_driver::ForceDescentRunner(io).run(5);
  ASSERT_TRUE(r.success)<<r.message;
  EXPECT_EQ(io.velocities,(std::vector<double>{5,5,-3}));
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe","up","observe","up","observe",
    "stop","observe","down","observe","stop","observe"}));
}
TEST(ForceDescentRunner, FailedMoveStopsAndRemainsFailedDespiteLateTargetForce) {
  ScriptIO io; io.move_ok=false;
  io.frames = {sample(0,1,true),sample(10,2,true,99)};
  auto r = jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_FALSE(r.success); EXPECT_FALSE(r.target_reached); EXPECT_EQ(r.error_code,"MOVE_FAILED");
  EXPECT_TRUE(r.stop_confirmed); EXPECT_TRUE(r.actual_pose_valid); EXPECT_DOUBLE_EQ(r.pose_mm_rad[2],99);
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe","down","stop","observe"}));
}
TEST(ForceDescentRunner, UncertainMoveExceptionRetainsStopResponsibility) {
  ScriptIO io; io.throw_move=true; io.frames={sample(0,1,true),sample(1,2,true)};
  auto r=jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"EXCEPTION"); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe","down","stop","observe"}));
}
TEST(ForceDescentRunner, StopFailureRequiresRecoveryAndCannotSucceed) {
  for (bool throws : {false,true}) {
    ScriptIO io; io.stop_ok=false; io.throw_stop=throws;
    io.frames={sample(0,1,true),sample(10,2),sample(10,3,true)};
    auto r=jaka_driver::ForceDescentRunner(io).run(10);
    EXPECT_FALSE(r.success); EXPECT_FALSE(r.target_reached); EXPECT_TRUE(r.recovery_required);
    EXPECT_FALSE(r.stop_confirmed); EXPECT_EQ(r.error_code,"STOP_UNCONFIRMED");
  }
}
TEST(ForceDescentRunner, InvalidPostStopFrameCannotReuseEarlierPose) {
  ScriptIO io; auto invalid=sample(10,3,true); invalid.valid=false; invalid.error="stale";
  io.frames={sample(0,1,true),sample(10,2),invalid};
  auto r=jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"FEEDBACK_INVALID"); EXPECT_FALSE(r.actual_pose_valid);
}
TEST(ForceDescentRunner, InvalidOrDiscontinuousObservationStopsOwnedMotion) {
  for (int issue=0;issue<5;++issue) {
    ScriptIO io; auto bad=sample(5,2);
    if(issue==0) bad.source="replacement";
    if(issue==1) bad.sequence=1;
    if(issue==2) bad.force_n=std::numeric_limits<double>::quiet_NaN();
    if(issue==3) bad.pose_mm_rad[0]=std::numeric_limits<double>::infinity();
    if(issue==4) bad.valid=false;
    io.frames={sample(0,1,true),bad,sample(1,3,true)};
    auto r=jaka_driver::ForceDescentRunner(io).run(10);
    EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"FEEDBACK_INVALID");
    EXPECT_TRUE(r.stop_confirmed); EXPECT_TRUE(r.actual_pose_valid);
    EXPECT_EQ(io.events,(std::vector<std::string>{"observe","down","observe","stop","observe"}));
  }
}
TEST(ForceDescentRunner, CancellationAfterMovementStopsAndNeverBecomesSuccess) {
  ScriptIO io; io.frames={sample(0,1,true),sample(10,2,true)};
  auto r=jaka_driver::ForceDescentRunner(io).run(10,[&] {return !io.velocities.empty();});
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"CANCELED"); EXPECT_FALSE(r.target_reached);
  EXPECT_TRUE(r.stop_confirmed); EXPECT_TRUE(r.actual_pose_valid);
}
TEST(ForceDescentRunner, InvalidTargetNeverIssuesMotion) {
  for(double target : {0.,13.,-1.,std::numeric_limits<double>::quiet_NaN()}) {
    ScriptIO io; io.frames={sample(0,1,true)};
    auto r=jaka_driver::ForceDescentRunner(io).run(target);
    EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"INVALID_TARGET"); EXPECT_TRUE(io.velocities.empty());
  }
}
TEST(ForceDescentRunner, ProgressReportsPolicySpeedAndCurrentObservation) {
  ScriptIO io; io.frames={sample(0,1,true),sample(10,2),sample(10,3,true)};
  std::vector<double> speeds; std::vector<std::uint64_t> sequences;
  auto r=jaka_driver::ForceDescentRunner(io).run(10,{},[&](double v,const Obs&o){speeds.push_back(v);sequences.push_back(o.sequence);});
  ASSERT_TRUE(r.success); ASSERT_FALSE(speeds.empty()); EXPECT_DOUBLE_EQ(speeds[0],-15); EXPECT_EQ(sequences[0],1u);
}
TEST(ForceDescentRunner, CanceledCleanupInvalidFrameCannotReturnPreStopIdlePose) {
  ScriptIO io; auto invalid=sample(10,3,true); invalid.valid=false;
  io.frames={sample(0,1,true),sample(5,2,true),invalid};
  int polls=0;
  auto r=jaka_driver::ForceDescentRunner(io).run(10,[&]{return ++polls==3;});
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"CANCELED");
  EXPECT_TRUE(r.stop_confirmed); EXPECT_FALSE(r.actual_pose_valid);
}
TEST(ForceDescentRunner, CancelBeforeMovementReturnsFreshPoseWithoutStop) {
  ScriptIO io; io.frames={sample(0,1,true,88)};
  auto r=jaka_driver::ForceDescentRunner(io).run(10,[]{return true;});
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"CANCELED"); EXPECT_TRUE(r.actual_pose_valid);
  EXPECT_DOUBLE_EQ(r.pose_mm_rad[2],88); EXPECT_EQ(io.events,(std::vector<std::string>{"observe"}));
}
TEST(ForceDescentRunner, ProgressExceptionDuringOwnedMotionStops) {
  ScriptIO io; io.frames={sample(0,1,true),sample(1,2),sample(2,3,true)};
  int progress_calls=0;
  auto r=jaka_driver::ForceDescentRunner(io).run(10,{},[&](double,const Obs&){
    if(++progress_calls==2) throw std::runtime_error("feedback callback");
  });
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"EXCEPTION"); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_TRUE(r.actual_pose_valid);
}
TEST(ForceDescentRunner, ObservationExceptionDuringOwnedMotionStops) {
  ScriptIO io; io.frames={sample(0,1,true)};
  auto r=jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error_code,"EXCEPTION"); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_FALSE(r.actual_pose_valid);
  EXPECT_EQ(io.events,(std::vector<std::string>{"observe","down","observe","stop","observe"}));
}
TEST(ForceDescentRunner, DoesNotIntroduceIterationOrTravelBudget) {
  ScriptIO io; io.frames.push_back(sample(0,1,true));
  for(std::uint64_t i=2;i<1002;++i) io.frames.push_back(sample(1,i,false,100.0-static_cast<double>(i)));
  io.frames.push_back(sample(10,1002,false,-1000));
  io.frames.push_back(sample(10,1003,true,-1001));
  auto r=jaka_driver::ForceDescentRunner(io).run(10);
  EXPECT_TRUE(r.success); EXPECT_EQ(io.velocities.size(),1001u); EXPECT_DOUBLE_EQ(r.travel_mm,1101);
}
} // namespace
