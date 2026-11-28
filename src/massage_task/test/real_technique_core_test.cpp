#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "massage_task/real_technique_core.hpp"

using namespace massage_task::realtech;
namespace
{
Context prepared(double force = 10.0)
{
  Context c;
  c.origin_m = {0.1, 0.2, 0.3};
  c.translation_tolerance_m = 0.001;
  c.maximum_points = 20000;
  c.depth = DepthEvidence{force, c.origin_m, {0.1, 0.2, 0.29}, "measured-fixture/tool/batch"};
  return c;
}
Limits limits() {return {3.0, 0.5, "test device speed", "test device acceleration"};}
Context knead_prepared() {auto c=prepared();c.origin_m[2]=.29;return c;}
}

TEST(RealTechniqueCore, ExactIntegerAndFractionalCycleCounts)
{
  const auto a = cadence(PressInput{10, 60, 30});
  EXPECT_EQ(a.requested_cycles, 30U);
  EXPECT_DOUBLE_EQ(a.period_s, 2);
  const auto b = cadence(PushInput{10, 5.5, 30, 20, 0});
  EXPECT_EQ(b.requested_cycles, 2U);
  EXPECT_DOUBLE_EQ(b.remainder_s, 1.5);
  EXPECT_THROW(cadence(PressInput{10, 1, 30}), ContractError);
}
TEST(RealTechniqueCore, RejectsNonfiniteMissingAndOutOfRangeInputs)
{
  EXPECT_THROW(cadence(PressInput{0, 60, 30}), ContractError);
  EXPECT_THROW(cadence(PressInput{10, 60, std::numeric_limits<double>::infinity()}), ContractError);
  EXPECT_THROW(cadence(PushInput{10, 60, 30, 20, 360}), ContractError);
  EXPECT_THROW(cadence(PushInput{10, 60, 30, 20, -1}), ContractError);
  EXPECT_NO_THROW(cadence(PushInput{10, 60, 30, 20, 0.5}));
  EXPECT_THROW(cadence(KneadInput{10, 60, 30, 0}), ContractError);
}
TEST(RealTechniqueCore, PressUsesDurationOverRoundedCountWithoutAnotherRemainder)
{
  const auto schedule = cadence(PressInput{10, 5.5, 30});
  const auto p = make_plan(PressInput{10, 5.5, 30}, prepared(), limits());
  EXPECT_EQ(p.schedule.requested_cycles, schedule.requested_cycles);
  EXPECT_DOUBLE_EQ(schedule.period_s, 2);
  EXPECT_DOUBLE_EQ(schedule.remainder_s, 1.5);
  EXPECT_DOUBLE_EQ(p.schedule.period_s, 2.75);
  EXPECT_DOUBLE_EQ(p.schedule.remainder_s, 0);
  EXPECT_DOUBLE_EQ(p.duration_s, 2.75);
}
TEST(RealTechniqueCore, PushUsesRobotQuadrantsAndOnlyOneOutwardStroke)
{
  for (auto angle : {0.0, 90.0, 180.0, 270.0, 359.0})
  {
    const auto p = make_plan(PushInput{10, 60, 30, 20, angle}, prepared(), limits());
    const auto end = position_at(p, 1.0);
    EXPECT_NEAR(end[0], .1 + .02*std::cos(angle*std::acos(-1)/180), 1e-12);
    EXPECT_NEAR(end[1], .2 + .02*std::sin(angle*std::acos(-1)/180), 1e-12);
    EXPECT_DOUBLE_EQ(end[2], .3);
    ASSERT_EQ(p.stages.size(), 1U);
    EXPECT_EQ(p.stages[0].kind, StageKind::Push);
  }
}
TEST(RealTechniqueCore, ReservedPushForceDoesNotChangeTimingOrGeometryOrNeedDepth)
{
  auto c = prepared(); c.depth.reset();
  const auto a = make_plan(PushInput{.01, 60, 300, 20, 45}, c, limits());
  const auto b = make_plan(PushInput{1000000, 60, 300, 20, 45}, c, limits());
  EXPECT_EQ(a.force_role, ForceRole::ReservedUnused);
  EXPECT_DOUBLE_EQ(a.duration_s, b.duration_s);
  for (double t : {0., .2, .5, 1.}) EXPECT_EQ(position_at(a,t), position_at(b,t));
}
TEST(RealTechniqueCore, PressRequiresMatchingMeasuredDepthAndDoesOneDownReturn)
{
  auto c = prepared();
  const auto p = make_plan(PressInput{10, 60, 30}, c, limits());
  ASSERT_EQ(p.stages.size(), 2U);
  EXPECT_EQ(p.stages[0].kind, StageKind::PressDown);
  EXPECT_EQ(p.stages[1].kind, StageKind::PressReturn);
  EXPECT_EQ(position_at(p,0), c.origin_m);
  EXPECT_NEAR(position_at(p,.5)[2], .29, 1e-12);
  EXPECT_EQ(position_at(p,1), c.origin_m);
  EXPECT_EQ(p.force_role, ForceRole::DepthReference);
  c.depth.reset();
  EXPECT_THROW(make_plan(PressInput{10,60,30},c,limits()),ContractError);
  c=prepared(9);
  EXPECT_THROW(make_plan(PressInput{10,60,30},c,limits()),ContractError);
}
TEST(RealTechniqueCore, KneadIsTwoTurnsOutOneOuterTwoInAtCurrentDepth)
{
  auto c=prepared(); c.origin_m[2]=.29;
  const auto p=make_plan(KneadInput{10,60,30,10},c,limits());
  ASSERT_EQ(p.stages.size(),3U);
  EXPECT_EQ(p.stages[0].kind,StageKind::Expand);
  EXPECT_EQ(p.stages[1].kind,StageKind::Outer);
  EXPECT_EQ(p.stages[2].kind,StageKind::Contract);
  EXPECT_EQ(position_at(p,0),c.origin_m);
  const auto end=position_at(p,1);
  for (int j=0;j<3;++j) EXPECT_NEAR(end[j],c.origin_m[j],1e-12);
  double previous=0;
  for(int i=1;i<=2000;++i)
  {
    const double u=double(i)/2000;
    const auto x=position_at(p,u);
    const double radius=std::hypot(x[0]-.1,x[1]-.2);
    EXPECT_DOUBLE_EQ(x[2],.29);
    EXPECT_LE(radius,.010000000001);
    const double phase=path_progress(u);
    if(phase>=.4 && phase<=.6) {EXPECT_NEAR(radius,.01,1e-12);}
    const double theta=unwrapped_angle(p,u);
    EXPECT_LT(theta,previous);
    previous=theta;
  }
  EXPECT_NEAR(unwrapped_angle(p,1),-10*std::acos(-1),1e-12);
}
TEST(RealTechniqueCore, HighFrequencyExtendsTimeWithoutChangingCountOrGeometry)
{
  const auto a=make_plan(KneadInput{10,60,3000,10},knead_prepared(),limits());
  const auto b=make_plan(KneadInput{10,60,10,10},knead_prepared(),limits());
  EXPECT_EQ(a.schedule.requested_cycles,3000U);
  EXPECT_GT(a.duration_s,a.schedule.period_s);
  EXPECT_FALSE(a.extension_reasons.empty());
  EXPECT_EQ(position_at(a,.17),position_at(b,.17));
}
TEST(RealTechniqueCore, MissingDeviceEvidenceIsReportedInsteadOfGuessed)
{
  auto l=limits(); l.acceleration_m_s2=0;
  EXPECT_THROW(make_plan(PushInput{10,60,30,20,0},prepared(),l),ContractError);
  l=limits(); l.acceleration_source.clear();
  EXPECT_THROW(make_plan(PushInput{10,60,30,20,0},prepared(),l),ContractError);
}
TEST(RealTechniqueCore, SamplingIncludesAllPhaseBoundariesAndFixedEndpoints)
{
  auto c=knead_prepared(); const auto p=make_plan(KneadInput{10,60,30,10},c,limits());
  const auto knots=references(p,c);
  ASSERT_GT(knots.size(),5U);
  EXPECT_EQ(knots.front().position_m,c.origin_m);
  EXPECT_NEAR(knots.back().time_s,p.duration_s,1e-12);
  bool outer=false,contract=false;
  for(const auto &k:knots){outer|=std::abs(k.progress-.4)<1e-12;contract|=std::abs(k.progress-.6)<1e-12;}
  EXPECT_TRUE(outer);EXPECT_TRUE(contract);
}
TEST(RealTechniqueCore, RejectsOnlyClockRepresentationOverflowNotAnExperienceTimeCap)
{
  EXPECT_THROW(make_plan(PushInput{10,1e100,6e-99,20,0},prepared(),limits()),ContractError);
}
TEST(RealTechniqueCore, TinyRadiusSamplingRetainsEveryClockwiseTurn)
{
  auto c=knead_prepared();const auto p=make_plan(KneadInput{10,2,30,.01},c,limits());
  const auto knots=references(p,c);
  ASSERT_GE(knots.size(),21U); // five turns, at least four directions per turn
  for(std::size_t i=1;i<knots.size();++i)
    EXPECT_LE(10*M_PI*(knots[i].progress-knots[i-1].progress),M_PI/2+1e-12);
}

TEST(RealTechniqueCore, KneadAcceptsEqualMeasuredUpperAndDeepestAtCurrentDepth)
{
  auto c=knead_prepared();c.depth->upper_m=c.depth->deepest_m;
  const auto p=make_plan(KneadInput{10,2,30,10},c,limits());
  EXPECT_EQ(p.technique,Technique::Knead);
  for(double u:{0.,.25,.5,.75,1.})EXPECT_DOUBLE_EQ(position_at(p,u)[2],.29);
}
TEST(RealTechniqueCore, PressRejectsEqualMeasuredUpperAndDeepest)
{
  auto c=prepared();c.depth->deepest_m=c.depth->upper_m;
  EXPECT_THROW(make_plan(PressInput{10,2,30},c,limits()),ContractError);
}
TEST(RealTechniqueCore, SameDepthKneadStillRequiresMatchingForceAndCenter)
{
  auto c=knead_prepared();c.depth->upper_m=c.depth->deepest_m;c.depth->maximum_force_n=9;
  EXPECT_THROW(make_plan(KneadInput{10,2,30,10},c,limits()),ContractError);
  c.depth->maximum_force_n=10;c.origin_m[0]+=.01;
  EXPECT_THROW(make_plan(KneadInput{10,2,30,10},c,limits()),ContractError);
}

TEST(RealTechniqueCore, PressRejectsAnActualEntryAlreadyAtOrBelowItsMeasuredDeepestPoint)
{
  auto c=prepared();c.depth->deepest_m[2]=.3-1./8192;
  c.origin_m=c.depth->deepest_m;
  EXPECT_THROW(make_plan(PressInput{10,2,30},c,limits()),ContractError);
  c.origin_m[2]-=1./8192;
  EXPECT_THROW(make_plan(PressInput{10,2,30},c,limits()),ContractError);
}
