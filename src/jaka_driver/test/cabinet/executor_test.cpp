#include "executor.hpp"
#include <gtest/gtest.h>
namespace jc = jaka_driver::cabinet;
namespace
{
class Mock final : public jc::IO
{
public:
  std::int64_t time{1000000000}, call_ns{0}, read_ns{0}, wakeup_extra_ns{0};
  std::uint64_t sequence{0};
  bool active{false}, force{false}, cleanup_ok{true}, follow{true};
  bool change_source{false}, invalid{false};
  double wrench{1};
  int begins{0}, sends{0}, finishes{0};
  std::array<double, 6> actual{};
  std::int64_t now_ns() const override { return time; }
  void wait_until(std::int64_t at) override
  {
    if (at > time) { time = at + wakeup_extra_ns; wakeup_extra_ns = 0; }
  }
  jc::Sample observe() override
  {
    jc::Sample s;
    s.start_ns = time; time += read_ns; s.end_ns = time;
    s.valid = !invalid; s.idle = !active; s.powered = s.enabled = s.motion_allowed = s.mode_valid = true;
    s.force_enabled = force; s.servo_enabled = active;
    s.force_frame = force ? 1 : 0; s.torque_reference = 1; s.tool_id = 1; s.user_frame_id = 0;
    s.source = change_source && sends ? "other" : "mock"; s.sequence = ++sequence;
    s.pose = actual; s.wrench[2] = wrench;
    return s;
  }
  void begin(const jc::Profile &p) override { ++begins; active = true; force = p.force_enabled; }
  void send(const std::array<double, 6> &p) override
  { ++sends; time += call_ns; if (follow) actual = p; }
  jc::Outcome finish() override
  {
    ++finishes; active = false; force = false;
    jc::Outcome r;
    r.stop_confirmed = r.force_disabled = r.configuration_restored = r.control_released = cleanup_ok;
    r.recovery_required = !cleanup_ok; r.actual = observe(); return r;
  }
};
jc::Table table()
{
  jc::Table t;
  t.task_id = "uuid"; t.technique = "press"; t.tool_id = 1;
  t.translation_tolerance_mm = .1; t.rotation_tolerance_rad = .01;
  t.points = {{{}, "down", 1, false, false}, {{0,0,-.01,0,0,0}, "up", 1, false, false},
              {{}, "up", 1, true, true}};
  return t;
}
jc::Profile profile()
{
  jc::Profile p;
  p.maximum_wrench = p.maximum_sensor_wrench = {5,5,13,1,1,1}; p.maximum_displacement_mm = 20;
  p.maximum_reference_lead_mm = 1;
  return p;
}
TEST(CabinetExecutor, EntireTableAndAbsoluteEightMsSchedule)
{
  Mock io; io.call_ns = 1000000;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(r.completed_cycles, 1U); EXPECT_EQ(io.sends, 3);
  EXPECT_EQ(trace[1].call_start_ns - trace[0].call_start_ns, jc::kPeriodNs);
  EXPECT_EQ(trace[2].call_start_ns - trace[1].call_start_ns, jc::kPeriodNs);
}
TEST(CabinetExecutor, ThirtyThreeMsStopsWithoutSkippingOrCatchup)
{
  Mock io; io.call_ns = 33000000;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error, "PERIOD_OVERRUN");
  EXPECT_EQ(io.sends, 1); EXPECT_TRUE(r.stop_confirmed); EXPECT_EQ(r.completed_cycles, 0U);
}
TEST(CabinetExecutor, CancellationBeforeStartCannotEnterServo)
{
  Mock io; std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return true; }, trace);
  EXPECT_FALSE(r.success); EXPECT_EQ(io.begins, 0); EXPECT_EQ(io.sends, 0);
}
TEST(CabinetExecutor, CancelDuringExecutionPreservesActualCompletion)
{
  Mock io; std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [&] { return io.sends == 1; }, trace);
  EXPECT_FALSE(r.success); EXPECT_EQ(io.sends, 1); EXPECT_EQ(r.completed_cycles, 0U);
  EXPECT_TRUE(r.control_released);
}
TEST(CabinetExecutor, CleanupFailureCannotBecomeSuccess)
{
  Mock io; io.cleanup_ok = false; std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
  EXPECT_FALSE(r.success); EXPECT_TRUE(r.recovery_required);
}
TEST(CabinetExecutor, SourceChangeAndOverforceStop)
{
  for (bool source : {true, false})
  {
    Mock io; io.change_source = source; if (!source) io.wrench = 14;
    std::vector<jc::Trace> trace;
    const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
    EXPECT_FALSE(r.success); EXPECT_LE(io.sends, 1);
  }
}
TEST(CabinetExecutor, FixedDelayDoesNotChangeReferencesOrSendTimes)
{
  Mock a, b; std::vector<jc::Trace> ta, tb;
  auto p = profile(); p.fixed_delay_ns = 16000000;
  EXPECT_TRUE(jc::execute(table(), profile(), a, [] { return false; }, ta).success);
  EXPECT_TRUE(jc::execute(table(), p, b, [] { return false; }, tb).success);
  ASSERT_EQ(ta.size(), tb.size());
  for (std::size_t i = 0; i < ta.size(); ++i)
    EXPECT_EQ(ta[i].call_start_ns, tb[i].call_start_ns);
}
TEST(CabinetExecutor, ForceModeAllowsNormalCorrectionOnly)
{
  Mock io; auto t = table(); auto p = profile(); p.force_enabled = true;
  t.technique = "push";
  std::vector<jc::Trace> trace;
  EXPECT_TRUE(jc::execute(t, p, io, [] { return false; }, trace).success);
}
TEST(CabinetExecutor, FullUploadRoundTripAndMalformedRejection)
{
  auto v = jc::table_json(table());
  EXPECT_EQ(jc::parse_table(v).points.size(), 3U);
  v["points"][1]["pose"][0] = "missing";
  EXPECT_THROW(jc::parse_table(v), std::runtime_error);
}
TEST(CabinetExecutor, NoExecutionCountFromSdkAcceptanceAlone)
{
  Mock io; io.follow = false; auto t = table();
  t.points.back().pose[0] = .5;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(t, profile(), io, [] { return false; }, trace);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.completed_cycles, 0U);
}
}
TEST(CabinetExecutor, EightMsBlockingSdkCallDoesNotGetAnExtraEightMsSleep)
{
  Mock io; io.call_ns = jc::kPeriodNs;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(trace[1].call_start_ns - trace[0].call_start_ns, jc::kPeriodNs);
}
TEST(CabinetExecutor, SlowObservationCountsAgainstThePeriod)
{
  Mock io; io.read_ns = 9000000;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.error, "PERIOD_OVERRUN"); EXPECT_EQ(io.sends, 0);
}
TEST(CabinetExecutor, TemporaryJitterDoesNotShiftTheAbsoluteTimeline)
{
  Mock io; io.wakeup_extra_ns = 3000000;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(table(), profile(), io, [] { return false; }, trace);
  ASSERT_TRUE(r.success) << r.message;
  EXPECT_EQ(trace[1].call_start_ns - trace[1].planned_ns, 3000000);
  EXPECT_EQ(trace[2].call_start_ns, trace[2].planned_ns);
  EXPECT_EQ(trace.size(), table().points.size());
}
TEST(CabinetExecutor, MissingCycleBoundaryCannotLoad)
{
  auto v = jc::table_json(table());
  v["points"][2]["cycle_end"] = false;
  EXPECT_THROW(jc::parse_table(v), std::runtime_error);
}
TEST(CabinetExecutor, ForceProfileRequiresExplicitSignedTargetAndIndependentLimits)
{
  Json::Value v;
  v["maximum_wrench"] = jc::array({5,5,13,1,1,1});
  v["maximum_sensor_wrench"] = jc::array({6,6,12,1,1,1});
  v["maximum_displacement_mm"] = 10.; v["maximum_reference_lead_mm"] = 1.;
  v["endpoint_timeout_s"] = 2.; v["feedback_timeout_s"] = .15;
  v["target_force_n"] = 5.; v["damping"] = 50.;
  v["compliance_speed_mm_s"] = 1.; v["approach_speed_mm_s"] = 10.;
  EXPECT_THROW(jc::parse_profile(v, true), std::runtime_error);
  v["native_force_sign"] = -1.;
  const auto p = jc::parse_profile(v, true);
  EXPECT_DOUBLE_EQ(p.native_force_sign, -1);
  EXPECT_DOUBLE_EQ(p.target_force_n, 5);
  EXPECT_DOUBLE_EQ(p.maximum_wrench[2], 13);
  EXPECT_DOUBLE_EQ(p.maximum_sensor_wrench[2], 12);
}
TEST(CabinetExecutor, StationaryFeedbackCannotCompleteAClosedCircle)
{
  Mock io; io.follow = false; io.actual[0] = 1;
  auto t = table();
  t.technique = "knead";
  t.points = {{{1,0,0,0,0,0}, "outer", 1, false, false},
              {{-.5,-.866,0,0,0,0}, "outer", 1, true, false},
              {{-.5,.866,0,0,0,0}, "outer", 1, true, false},
              {{1,0,0,0,0,0}, "outer", 1, true, true}};
  auto p = profile(); p.maximum_reference_lead_mm = 100;
  std::vector<jc::Trace> trace;
  const auto r = jc::execute(t, p, io, [] { return false; }, trace);
  EXPECT_FALSE(r.success); EXPECT_EQ(r.completed_cycles, 0U);
  EXPECT_EQ(r.error, "STAGE_ENDPOINT_NOT_CONFIRMED");
}
