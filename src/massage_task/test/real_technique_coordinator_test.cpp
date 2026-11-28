#include <gtest/gtest.h>
#include "massage_task/real_technique_coordinator.hpp"
using namespace massage_task::realtech;
namespace
{
class Backend : public IModuleBackend
{
public:
  double clock=0, elapsed=0;int calls=0,resets=0,fail_at=0;
  bool reset_available=false,cancel=false,fail_wait=false;
  double preflight_delay{0.0};
  std::vector<double> elapsed_cycles, deadlines, waits;
  Context context() override
  {
    Context c;c.origin_m={0,0,.1};c.translation_tolerance_m=.001;c.maximum_points=20000;
    c.depth=DepthEvidence{10,{0,0,.1},{0,0,.09},"measured"};return c;
  }
  Limits limits() const override {return {3,.5,"test speed","test acceleration"};}
  std::string preflight(Plan &, const Context &, Cancel) override
  {
    clock += preflight_delay;
    return {};
  }
  Receipt execute_once(const Plan &p,Cancel,StageProgress progress) override
  {
    ++calls;
    if (p.press_deadline_s)
      deadlines.push_back(*p.press_deadline_s);
    clock += elapsed_cycles.empty() ? (elapsed ? elapsed : p.duration_s) :
                                    elapsed_cycles.at(calls - 1);
    for(const auto &s:p.stages)if(progress)progress(s.kind);
    Receipt r;r.success=calls!=fail_at;r.stop_confirmed=true;r.actual_position_valid=true;r.actual_position_m=position_at(p,1);
    r.message=r.success?"complete":"FAULT";return r;
  }
  bool has_push_reset() const override {return reset_available;}
  Receipt reset_push(const Plan &p,Cancel) override
  {++resets;clock+=1;Receipt r;r.success=true;r.stop_confirmed=true;r.actual_position_valid=true;r.actual_position_m=p.origin_m;return r;}
  Receipt wait(double seconds,Cancel token) override
  {
    waits.push_back(seconds);
    auto r=confirm();if(token && token()){r.success=false;r.message="canceled wait";}
    if (r.success)
      clock += seconds;
    return r;
  }
  double now_s() const override{return clock;}
  Receipt confirm() override {Receipt r;r.success=!fail_wait;r.stop_confirmed=!fail_wait;r.recovery_required=fail_wait;return r;}
};
std::string timing_reason(const Result &result)
{
  for (const auto &text : result.reasons)
    if (text.find("PRESS_SERIES_TIMING: ") == 0)
      return text;
  return {};
}
}
TEST(RealCoordinator, UnrecoverableDelayKeepsAllCountsAndReportsRemainingOverrun)
{
  Backend b;b.elapsed=3;
  const auto r=run_series(PressInput{10,6,30},b,[]{return false;});
  EXPECT_TRUE(r.success);EXPECT_EQ(r.completed_cycles,3U);EXPECT_EQ(b.calls,3);
  EXPECT_GE(r.actual_duration_s,9);EXPECT_TRUE(r.extended);
  EXPECT_EQ(r.requested_cycles,3U);
  ASSERT_EQ(b.deadlines.size(),3U);
  EXPECT_DOUBLE_EQ(b.deadlines.back(),6);
  EXPECT_TRUE(b.waits.empty());
  EXPECT_NE(timing_reason(r).find("remaining_overrun_s=3.000000000"), std::string::npos);
}
TEST(RealCoordinator, PushResetMustBeProvidedBeforeAnyMovement)
{
  Backend b;
  const auto r=run_series(PushInput{10,6,30,20,0},b,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"PUSH_RESET_REQUIRED");
  EXPECT_EQ(b.calls,0);EXPECT_EQ(b.resets,0);
}
TEST(RealCoordinator, ExternalPushResetDoesNotCountAsEffectivePush)
{
  Backend b;b.reset_available=true;
  const auto r=run_series(PushInput{10,6,30,20,90},b,[]{return false;});
  EXPECT_TRUE(r.success);EXPECT_EQ(r.completed_cycles,3U);
  EXPECT_EQ(b.calls,3);EXPECT_EQ(b.resets,2);
}
TEST(RealCoordinator, FailureDoesNotReplayOrInventCompletedCycles)
{
  Backend b;b.fail_at=2;
  const auto r=run_series(PressInput{10,6,30},b,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.completed_cycles,1U);EXPECT_EQ(b.calls,2);
}
TEST(RealCoordinator, EarlyMotionFaultIsNotReportedAsTargetDurationOverrun)
{
  Backend b;
  b.fail_at = 1;
  b.elapsed = .6;
  const auto r = run_series(PressInput{10, 3.6, 50}, b, [] { return false; });
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.error_code, "POSITION_EXECUTION_FAILED");
  EXPECT_EQ(r.completed_cycles, 0U);
  EXPECT_NE(timing_reason(r).find("remaining_overrun_s=0.000000000"), std::string::npos);
  EXPECT_FALSE(r.extended);
}
TEST(RealCoordinator, CancellationBetweenModulesKeepsActualCompletedCount)
{
  Backend b;
  const auto r=run_series(PressInput{10,6,30},b,[&]{return b.calls>=1;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"CANCELED");EXPECT_EQ(r.completed_cycles,1U);
}
TEST(RealCoordinator, SingleModuleIgnoresSeriesCountAndRunsExactlyOnce)
{
  Backend b;
  const auto r=run_single(PressInput{10,60,30},b,[]{return false;});
  EXPECT_TRUE(r.success);EXPECT_EQ(b.calls,1);EXPECT_EQ(r.completed_cycles,1U);
  EXPECT_EQ(r.requested_cycles,30U);
}
TEST(RealCoordinator, CadenceWaitFaultPreservesCountAndClearsOldSuccessEvidence)
{
  Backend b;b.elapsed=.01;b.fail_wait=true;
  const auto r=run_series(PressInput{10,6,30},b,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.completed_cycles,1U);EXPECT_EQ(b.calls,1);
  EXPECT_EQ(r.error_code,"FEEDBACK_FAULT");EXPECT_TRUE(r.evidence.recovery_required);
  EXPECT_FALSE(r.evidence.stop_confirmed);EXPECT_FALSE(r.evidence.actual_position_valid);
}
TEST(RealCoordinator, FractionalPressBoundaryWaitFaultDoesNotPublishOldEndpoint)
{
  Backend b;b.fail_wait=true;
  const auto r=run_series(PressInput{10,2.1,30},b,[]{return false;});
  EXPECT_FALSE(r.success);EXPECT_EQ(r.completed_cycles,1U);EXPECT_EQ(b.calls,1);
  EXPECT_TRUE(r.evidence.recovery_required);EXPECT_FALSE(r.evidence.actual_position_valid);
}

TEST(RealCoordinator, FractionalPressDistributesRemainderOnceAcrossOriginalCount)
{
  Backend b;
  const auto r = run_series(PressInput{10, 5.5, 30}, b, [] { return false; });
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(r.completed_cycles, 2U);
  EXPECT_DOUBLE_EQ(r.requested_period_s, 2.75);
  EXPECT_DOUBLE_EQ(r.planned_duration_s, 5.5);
  EXPECT_DOUBLE_EQ(r.actual_duration_s, 5.5);
  EXPECT_EQ(b.deadlines, (std::vector<double>{2.75, 5.5}));
  EXPECT_TRUE(b.waits.empty());
}

TEST(RealCoordinator, RecoveredDelayIsNotAddedToTheNextBoundaryOrWait)
{
  Backend b;
  b.elapsed_cycles = {1.5, .9, 1.2};
  const auto r = run_series(PressInput{10, 3.6, 50}, b, [] { return false; });
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(r.completed_cycles, 3U);
  ASSERT_EQ(b.deadlines.size(), 3U);
  for (std::size_t i = 0; i < b.deadlines.size(); ++i)
    EXPECT_NEAR(b.deadlines[i], double(i + 1) * 1.2, 1e-12);
  EXPECT_NEAR(r.actual_duration_s, 3.6, 1e-12);
  EXPECT_NE(timing_reason(r).find("remaining_overrun_s=0.000000000"), std::string::npos);
}

TEST(RealCoordinator, ContinuousDelayDoesNotResetCumulativeTargets)
{
  Backend b;
  b.elapsed_cycles = {1.5, 1.5, .6, 1.2};
  const auto r = run_series(PressInput{10, 4.8, 50}, b, [] { return false; });
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(r.completed_cycles, 4U);
  ASSERT_EQ(b.deadlines.size(), 4U);
  EXPECT_NEAR(b.deadlines.back(), 4.8, 1e-12);
  EXPECT_NEAR(r.actual_duration_s, 4.8, 1e-12);
}

TEST(RealCoordinator, FormalPressClockStartsAfterPreflightAndPublishesConfirmedCounts)
{
  Backend b;
  b.preflight_delay = 7;
  std::vector<std::uint64_t> completed;
  const auto r = run_series(PressInput{10, 3.6, 50}, b, [] { return false; },
      [&](const Result &result, StageKind) { completed.push_back(result.completed_cycles); });
  ASSERT_TRUE(r.success) << r.message;
  ASSERT_EQ(b.deadlines.size(), 3U);
  EXPECT_NEAR(b.deadlines.front(), 8.2, 1e-12);
  EXPECT_NEAR(r.actual_duration_s, 10.6, 1e-12);
  EXPECT_EQ(completed.back(), 3U);
  EXPECT_NE(timing_reason(r).find("actual_duration_s=3.600000000"), std::string::npos);
}

TEST(RealCoordinator, PushKeepsItsIndependentRemainderWaitAndHasNoPressDeadline)
{
  Backend b;
  b.reset_available = true;
  const auto r = run_series(PushInput{10, 5.5, 30, 20, 0}, b, [] { return false; });
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(r.completed_cycles, 2U);
  EXPECT_TRUE(b.deadlines.empty());
  EXPECT_EQ(b.waits, (std::vector<double>{1.5}));
  EXPECT_DOUBLE_EQ(r.actual_duration_s, 6.5);
}

TEST(RealCoordinator, SixtySecondPressFinishesExactlyFiftyConfirmedCycles)
{
  for (double duration : {1.2, 1.3})
  {
    Backend b;
    b.elapsed = duration;
    const auto r = run_series(PressInput{10, 60, 50}, b, [] { return false; });
    ASSERT_TRUE(r.success) << r.message;
    EXPECT_EQ(r.requested_cycles, 50U);
    EXPECT_EQ(r.completed_cycles, 50U);
    EXPECT_EQ(b.calls, 50);
    EXPECT_DOUBLE_EQ(r.requested_period_s, 1.2);
    ASSERT_EQ(b.deadlines.size(), 50U);
    EXPECT_DOUBLE_EQ(b.deadlines.back(), 60);
    EXPECT_NEAR(r.actual_duration_s, duration * 50, 1e-10);
    const std::string expected = duration == 1.2 ? "remaining_overrun_s=0.000000000" :
                                                 "remaining_overrun_s=5.000000000";
    EXPECT_NE(timing_reason(r).find(expected), std::string::npos);
  }
}
