#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <vector>
#include "jaka_driver/damping_window_context.hpp"
#include "jaka_driver/native_force_session.hpp"
#include "jaka_driver/native_force_geometry.hpp"

using namespace jaka_driver;

class NativeForceTest : public ::testing::Test
{
protected:
  std::atomic<ControlOwner> owner{ControlOwner::kIdle};
  NativeForceConfig cfg, actual;
  bool enabled{false}, stopped{true}, mismatch{false}, ignored_disable{false};
  int config_error{0}, mode_error{0}, read_error{0}, abort_error{0}, stop_read_error{0};
  int restore_error{0};
  NativeForceSession::Clock::time_point now{std::chrono::seconds(10)};
  std::chrono::milliseconds read_config_delay{0}, damping_delay{0};
  bool drop_mode_on_write{false};
  int config_reads{0}, mismatch_after_read{0}, config_read_error{0};
  std::vector<std::string> events;
  NativeForceSession session{owner, {
    [&](bool & value) {events.push_back("read_mode"); value = enabled; return read_error;},
    [&](const NativeForceConfig & value) {events.push_back("config"); actual = value; return config_error;},
    [&](NativeForceConfig & value) {events.push_back("read_config"); value = actual;
      now += read_config_delay;
      ++config_reads;
      if (mismatch || (mismatch_after_read && config_reads >= mismatch_after_read)) value.target[2] += 1;
      return config_read_error;},
    [&](bool value) {events.push_back(value ? "enable" : "disable");
      if (!ignored_disable || value) enabled = value;
      return mode_error;},
    [&]() {events.push_back("abort"); return abort_error;},
    [&](bool & value) {events.push_back("read_stop"); value = stopped; return stop_read_error;},
    [&]() {events.push_back("restore"); return restore_error;},
    [&](int axis, double value) {events.push_back("damping"); actual.damping[axis]=value;
      now += damping_delay;
      if (drop_mode_on_write) enabled = false;
      return config_error;}}, [&] {return now;}};
  NativeDampingBounds bounds{8, 12, .5, 2, .1, 5, .2};
  std::string arm() {
    EXPECT_TRUE(session.start("run", cfg).success);
    EXPECT_TRUE(session.arm_damping("run", 2, bounds).success);
    now += std::chrono::milliseconds(100);
    events.clear();
    return session.damping_window();
  }
  void SetUp() override {cfg.axes[2] = true; cfg.damping[2] = 10; cfg.target[2] = -2;}
};

TEST_F(NativeForceTest, ReferenceEndKeepsForceAndLeaseUntilOrderedShutdown)
{
  ASSERT_TRUE(session.start("run", cfg).success);
  ASSERT_TRUE(session.begin_motion("run").success);
  EXPECT_FALSE(session.begin_motion("other").success);
  ASSERT_TRUE(session.end_motion("run").success);
  EXPECT_TRUE(enabled); EXPECT_TRUE(session.owns("run"));
  ASSERT_TRUE(session.begin_motion("run").success);
  ASSERT_TRUE(session.end_motion("run").success);
  events.clear();
  ASSERT_TRUE(session.stop("run").success);
  EXPECT_EQ(events, (std::vector<std::string>{"abort", "read_stop", "disable", "read_mode", "restore"}));
  EXPECT_EQ(owner, ControlOwner::kIdle); EXPECT_FALSE(enabled);
}

TEST_F(NativeForceTest, ConfigureOnlyReadsBackRestoresAndNeverEnables)
{
  const auto result = session.configure_only("preflight", cfg);
  ASSERT_TRUE(result.success);
  EXPECT_EQ(events, (std::vector<std::string>{
    "read_mode", "read_stop", "config", "read_config", "restore", "read_mode"}));
  EXPECT_FALSE(enabled);
  EXPECT_EQ(owner, ControlOwner::kIdle);
  EXPECT_TRUE(session.id().empty());
}

TEST_F(NativeForceTest, ConfigureOnlyFailureRetainsLeaseForCleanup)
{
  mismatch = true;
  const auto result = session.configure_only("preflight", cfg);
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(session.faulted());
  EXPECT_TRUE(session.owns("preflight"));
  mismatch = false;
  ASSERT_TRUE(session.stop("preflight").success);
  EXPECT_EQ(owner, ControlOwner::kIdle);
}

TEST_F(NativeForceTest, ForeignOwnerCannotBeStoppedOrReconfigured)
{
  owner = ControlOwner::kTrajectory;
  EXPECT_FALSE(session.start("run", cfg).success);
  EXPECT_FALSE(session.configure_only("preflight", cfg).success);
  EXPECT_FALSE(session.stop("run").success);
  EXPECT_TRUE(events.empty()); EXPECT_EQ(owner, ControlOwner::kTrajectory);
}

TEST_F(NativeForceTest, InvalidConfigNeverCallsSdk)
{
  cfg.damping[2] = 0; EXPECT_FALSE(session.start("run", cfg).success);
  cfg.damping[2] = 10; cfg.target[0] = 1; EXPECT_FALSE(session.start("run", cfg).success);
  cfg.target[0] = 0; cfg.target[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(session.start("run", cfg).success); EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, PartialConfigurationFailureRequiresCleanup)
{
  config_error = -31;
  auto r = session.start("run", cfg); EXPECT_FALSE(r.success); EXPECT_EQ(r.code, -31);
  EXPECT_FALSE(enabled); EXPECT_TRUE(session.owns("run"));
  EXPECT_FALSE(session.begin_motion("run").success);
  ASSERT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, ReadbackMismatchPreventsEnable)
{
  mismatch = true;
  EXPECT_FALSE(session.start("run", cfg).success); EXPECT_FALSE(enabled);
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, FailedEnableCanHaveTakenEffectAndRetainsLease)
{
  mode_error = -32;
  EXPECT_FALSE(session.start("run", cfg).success); EXPECT_TRUE(enabled);
  EXPECT_TRUE(session.owns("run"));
  mode_error = 0; EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, AbortFailureDoesNotDisableOrRelease)
{
  ASSERT_TRUE(session.start("run", cfg).success); events.clear(); abort_error = -33;
  EXPECT_FALSE(session.stop("run").success);
  EXPECT_EQ(events, (std::vector<std::string>{"abort"}));
  EXPECT_TRUE(enabled); EXPECT_TRUE(session.owns("run"));
}

TEST_F(NativeForceTest, AbortAcknowledgmentDoesNotProveMotionStopped)
{
  ASSERT_TRUE(session.start("run", cfg).success); stopped = false; events.clear();
  EXPECT_FALSE(session.stop("run").success);
  EXPECT_EQ(events, (std::vector<std::string>{"abort", "read_stop"}));
  EXPECT_TRUE(enabled); EXPECT_TRUE(session.owns("run"));
  stopped = true; EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, FailedStopReadDoesNotDisable)
{
  ASSERT_TRUE(session.start("run", cfg).success); stop_read_error = -34;
  EXPECT_FALSE(session.stop("run").success); EXPECT_TRUE(enabled);
  EXPECT_TRUE(session.owns("run"));
}

TEST_F(NativeForceTest, DisableFailureAndIgnoredDisableRetainLease)
{
  ASSERT_TRUE(session.start("run", cfg).success); mode_error = -35;
  EXPECT_FALSE(session.stop("run").success); EXPECT_TRUE(session.owns("run"));
  mode_error = 0; enabled = true; ignored_disable = true;
  EXPECT_FALSE(session.stop("run").success); EXPECT_TRUE(session.owns("run"));
  ignored_disable = false; EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, LossOfModePreventsNextMotion)
{
  ASSERT_TRUE(session.start("run", cfg).success); enabled = false;
  EXPECT_FALSE(session.begin_motion("run").success); EXPECT_TRUE(session.faulted());
  EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, ActiveMotionCannotBeReportedStopped)
{
  ASSERT_TRUE(session.start("run", cfg).success);
  ASSERT_TRUE(session.begin_motion("run").success); stopped = false;
  EXPECT_FALSE(session.end_motion("run").success);
  EXPECT_FALSE(session.motion_active()); EXPECT_TRUE(session.owns("run"));
}

TEST_F(NativeForceTest, ShutdownWaitsForMotionWorkerBeforeRelease)
{
  ASSERT_TRUE(session.start("run", cfg).success);
  ASSERT_TRUE(session.begin_motion("run").success);
  EXPECT_FALSE(session.stop("run").success);
  EXPECT_TRUE(enabled); EXPECT_FALSE(session.can_continue("run"));
  ASSERT_TRUE(session.end_motion("run").success);
  EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, RestoreFailureKeepsLeaseEvenWhenForceIsDisabled)
{
  ASSERT_TRUE(session.start("run", cfg).success); restore_error = -36;
  const auto result = session.stop("run");
  EXPECT_FALSE(result.success); EXPECT_EQ(result.code, -36); EXPECT_FALSE(enabled);
  EXPECT_TRUE(session.owns("run")); EXPECT_FALSE(session.begin_motion("run").success);
  restore_error = 0; EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, ExistingExternalForceIsRejectedWithoutTakingOver)
{
  enabled = true;
  EXPECT_FALSE(session.start("run", cfg).success);
  EXPECT_EQ(owner, ControlOwner::kIdle); EXPECT_TRUE(enabled);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode"}));
}

TEST_F(NativeForceTest, DampingProbeDoesNotToggleForceOrInterruptActiveReference)
{
  cfg.target[2]=0;
  ASSERT_TRUE(session.start("run",cfg).success);
  ASSERT_TRUE(session.begin_motion("run").success);
  events.clear();
  ASSERT_TRUE(session.update_damping("run",2,11).success);
  EXPECT_DOUBLE_EQ(session.config().damping[2],11);
  EXPECT_TRUE(enabled); EXPECT_TRUE(session.motion_active());
  EXPECT_EQ(events,(std::vector<std::string>{"read_mode","damping","read_config","read_mode"}));
  ASSERT_TRUE(session.update_damping("run",2,10).success);
}

TEST_F(NativeForceTest, DampingProbeRejectsForeignAxesNonzeroTargetsAndCumulativeDrift)
{
  ASSERT_TRUE(session.start("run",cfg).success);events.clear();
  EXPECT_FALSE(session.update_damping("run",2,11).success);
  EXPECT_TRUE(events.empty()); ASSERT_TRUE(session.stop("run").success);
  cfg.target[2]=0; ASSERT_TRUE(session.start("run",cfg).success);events.clear();
  EXPECT_FALSE(session.update_damping("other",2,11).success);
  EXPECT_FALSE(session.update_damping("run",0,11).success);
  EXPECT_FALSE(session.update_damping("run",6,11).success);
  EXPECT_FALSE(session.update_damping("run",2,std::numeric_limits<double>::quiet_NaN()).success);
  EXPECT_TRUE(events.empty());
  ASSERT_TRUE(session.update_damping("run",2,12).success);events.clear();
  EXPECT_FALSE(session.update_damping("run",2,13).success);EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, FailedDampingWriteRetainsLeaseUntilCleanup)
{
  cfg.target[2]=0; ASSERT_TRUE(session.start("run",cfg).success);
  config_error=-31;
  EXPECT_FALSE(session.update_damping("run",2,11).success);
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.owns("run"));
  EXPECT_FALSE(session.begin_motion("run").success);
  EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, DampingReadbackMismatchRequiresCleanup)
{
  cfg.target[2]=0; ASSERT_TRUE(session.start("run",cfg).success);mismatch=true;
  EXPECT_FALSE(session.update_damping("run",2,11).success);
  EXPECT_TRUE(session.faulted());EXPECT_TRUE(session.owns("run"));
  EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, ContactDampingChangesOnlyDampingAndKeepsActiveReference)
{
  const auto window = arm();
  ASSERT_TRUE(session.begin_motion("run").success); events.clear();
  ASSERT_TRUE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_DOUBLE_EQ(session.config().target[2], -2);
  EXPECT_DOUBLE_EQ(session.config().damping[2], 10.1);
  EXPECT_TRUE(enabled); EXPECT_TRUE(session.motion_active());
  EXPECT_EQ(session.damping_revision(), 1U);
  EXPECT_EQ(events, (std::vector<std::string>{
    "read_mode", "read_config", "damping", "read_config", "read_mode"}));
  EXPECT_TRUE(session.disarm_damping("run", window).success);
  EXPECT_TRUE(enabled); EXPECT_TRUE(session.motion_active());
  EXPECT_DOUBLE_EQ(session.config().damping[2], 10.1);
}

TEST_F(NativeForceTest, ContactDampingRequiresExplicitWindowAndNonzeroTarget)
{
  EXPECT_FALSE(session.arm_damping("run", 2, bounds).success);
  cfg.target[2] = 0; ASSERT_TRUE(session.start("run", cfg).success);
  EXPECT_FALSE(session.arm_damping("run", 2, bounds).success);
  EXPECT_FALSE(session.update_contact_damping("run", "", 0, 10.1).success);
  ASSERT_TRUE(session.stop("run").success); cfg.target[2] = -2;
  ASSERT_TRUE(session.start("run", cfg).success);
  EXPECT_FALSE(session.arm_damping("other", 2, bounds).success);
  EXPECT_FALSE(session.arm_damping("run", -1, bounds).success);
  EXPECT_FALSE(session.arm_damping("run", 0, bounds).success);
  EXPECT_FALSE(session.arm_damping("run", 6, bounds).success);
  EXPECT_FALSE(session.update_damping("run", 2, 10.1).success);
}

TEST_F(NativeForceTest, ContactDampingRejectsInvalidLimitsWithoutSdkAccess)
{
  ASSERT_TRUE(session.start("run", cfg).success); events.clear();
  for (int which = 0; which < 10; ++which) {
    auto b = bounds;
    if (which == 0) b.minimum = 0;
    if (which == 1) b.maximum = std::numeric_limits<double>::infinity();
    if (which == 2) b.maximum_step = std::numeric_limits<double>::quiet_NaN();
    if (which == 3) b.maximum_rate = -1;
    if (which == 4) b.minimum_interval_s = 0;
    if (which == 5) b.window_duration_s = .05;
    if (which == 6) b.minimum = 7;
    if (which == 7) b.maximum = 13;
    if (which == 8) b.minimum = 10.5;
    if (which == 9) b.operation_timeout_s = 0;
    EXPECT_FALSE(session.arm_damping("run", 2, b).success) << which;
  }
  EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, ContactDampingRejectsReplayForeignWindowAndCompetingArm)
{
  const auto window = arm();
  EXPECT_FALSE(session.arm_damping("run", 2, bounds).success);
  EXPECT_FALSE(session.update_contact_damping("foreign", window, 0, 10.1).success);
  EXPECT_FALSE(session.update_contact_damping("run", "old", 0, 10.1).success);
  EXPECT_FALSE(session.update_contact_damping("run", window, 1, 10.1).success);
  EXPECT_TRUE(events.empty());
  ASSERT_TRUE(session.update_contact_damping("run", window, 0, 10.1).success);
  events.clear(); now += std::chrono::seconds(1);
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.2).success);
  EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, ContactDampingEnforcesValueStepRateAndInterval)
{
  const auto window = arm();
  for (double value : {7.9, 12.1, 10.6, 10.4,
    std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    EXPECT_FALSE(session.update_contact_damping("run", window, 0, value).success);
  EXPECT_TRUE(events.empty());
  ASSERT_TRUE(session.update_contact_damping("run", window, 0, 10.1).success);
  events.clear(); now += std::chrono::milliseconds(50);
  EXPECT_FALSE(session.update_contact_damping("run", window, 1, 10.15).success);
  EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, ExpiredDisarmedAndStoppedWindowsCannotWrite)
{
  const auto window = arm(); now += std::chrono::seconds(5);
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_TRUE(events.empty()); EXPECT_TRUE(enabled);
  ASSERT_TRUE(session.arm_damping("run", 2, bounds).success);
  const auto next = session.damping_window(); EXPECT_NE(next, window);
  EXPECT_FALSE(session.disarm_damping("other", next).success);
  ASSERT_TRUE(session.disarm_damping("run", next).success);
  EXPECT_FALSE(session.update_contact_damping("run", next, 0, 10.1).success);
  ASSERT_TRUE(session.arm_damping("run", 2, bounds).success);
  const auto before_stop = session.damping_window();
  ASSERT_TRUE(session.begin_motion("run").success);
  EXPECT_FALSE(session.stop("run").success); events.clear();
  EXPECT_FALSE(session.update_contact_damping("run", before_stop, 0, 10.1).success);
  EXPECT_TRUE(events.empty()); EXPECT_TRUE(session.owns("run"));
}

TEST_F(NativeForceTest, ContactDampingPreexistingConfigMismatchNeverWrites)
{
  const auto window = arm(); actual.target[2] = -3;
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode", "read_config"}));
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.owns("run"));
}

TEST_F(NativeForceTest, ContactDampingWriteFailureMayApplyAndBlocksFurtherUpdates)
{
  const auto window = arm(); config_error = -31;
  const auto result = session.update_contact_damping("run", window, 0, 10.1);
  EXPECT_FALSE(result.success); EXPECT_EQ(result.code, -31);
  EXPECT_DOUBLE_EQ(actual.damping[2], 10.1); EXPECT_DOUBLE_EQ(session.config().damping[2], 10);
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.owns("run")); events.clear();
  now += std::chrono::seconds(1);
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_FALSE(session.begin_motion("run").success); EXPECT_TRUE(events.empty());
  restore_error = -36; EXPECT_FALSE(session.stop("run").success);
  EXPECT_TRUE(session.owns("run")); restore_error = 0;
  EXPECT_TRUE(session.stop("run").success);
}

TEST_F(NativeForceTest, ContactDampingReadbackMismatchAndModeLossRequireCleanup)
{
  const auto window = arm(); mismatch_after_read = config_reads+2;
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.stop("run").success);
  mismatch_after_read = 0;
  const auto next = arm(); drop_mode_on_write = true;
  EXPECT_FALSE(session.update_contact_damping("run", next, 0, 10.1).success);
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.owns("run"));
}

TEST_F(NativeForceTest, ContactDampingTimeoutBeforeWriteDoesNotSubmitIt)
{
  const auto window = arm(); read_config_delay = std::chrono::milliseconds(250);
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode", "read_config"}));
  EXPECT_TRUE(session.faulted()); EXPECT_DOUBLE_EQ(actual.damping[2], 10);
}

TEST_F(NativeForceTest, ContactDampingSdkReadFailureNeverWrites)
{
  auto window = arm(); read_error = -42;
  EXPECT_EQ(session.update_contact_damping("run", window, 0, 10.1).code, -42);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode"}));
  EXPECT_TRUE(session.faulted()); read_error = 0;
  ASSERT_TRUE(session.stop("run").success);
  window = arm(); config_read_error = -43;
  EXPECT_EQ(session.update_contact_damping("run", window, 0, 10.1).code, -43);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode", "read_config"}));
  EXPECT_TRUE(session.faulted()); EXPECT_DOUBLE_EQ(actual.damping[2], 10);
}

TEST_F(NativeForceTest, ContactDampingCannotRatchetPastInitialEnvelope)
{
  auto window = arm();
  for (uint64_t revision = 0; revision < 4; ++revision) {
    now += std::chrono::milliseconds(300);
    ASSERT_TRUE(session.update_contact_damping("run", window, revision,
      10.5 + .5*revision).success);
  }
  ASSERT_TRUE(session.disarm_damping("run", window).success);
  auto shifted = bounds; shifted.minimum = 10; shifted.maximum = 14;
  EXPECT_FALSE(session.arm_damping("run", 2, shifted).success);
  ASSERT_TRUE(session.arm_damping("run", 2, bounds).success);
  window = session.damping_window(); now += std::chrono::seconds(1); events.clear();
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 12.1).success);
  EXPECT_TRUE(events.empty()); EXPECT_DOUBLE_EQ(actual.damping[2], 12);
}

TEST_F(NativeForceTest, ContactDampingWriteTimeoutIsNotReportedAsSuccess)
{
  const auto window = arm(); damping_delay = std::chrono::milliseconds(250);
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1).success);
  EXPECT_DOUBLE_EQ(actual.damping[2], 10.1);
  EXPECT_TRUE(session.faulted()); EXPECT_TRUE(session.owns("run"));
  EXPECT_EQ(session.damping_revision(), 0U);
}

TEST_F(NativeForceTest, ContactDampingHonorsRequestDeadlineAndWindowExpiryDuringReads)
{
  const auto window = arm();
  EXPECT_FALSE(session.update_contact_damping("run", window, 0, 10.1, now).success);
  EXPECT_TRUE(events.empty());
  read_config_delay = std::chrono::milliseconds(60);
  EXPECT_FALSE(session.update_contact_damping(
    "run", window, 0, 10.1, now+std::chrono::milliseconds(50)).success);
  EXPECT_TRUE(session.faulted()); EXPECT_DOUBLE_EQ(actual.damping[2], 10);
  ASSERT_TRUE(session.stop("run").success);
  read_config_delay = std::chrono::milliseconds(0);
  const auto next = arm(); now += std::chrono::milliseconds(4850);
  read_config_delay = std::chrono::milliseconds(60);
  EXPECT_FALSE(session.update_contact_damping("run", next, 0, 10.1).success);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode", "read_config"}));
  EXPECT_TRUE(session.faulted()); EXPECT_DOUBLE_EQ(actual.damping[2], 10);
}

TEST_F(NativeForceTest, StrictStopRetainsLeaseUntilBothUnloadingAndSeparation)
{
  cfg.frame = 1;
  cfg.require_release_confirmation = true;
  cfg.release = {{0, 0, 0}, 0, 5, 3, 2, 10, 1, 10, .1, .1, .1, 1, .2, 1, {5, 5, 5, 1, 1, 1}};
  ASSERT_TRUE(session.start("strict", cfg).success);
  session.observe_release({0, 0, 0}, {0, 0, 1, 0, 0, 0}, true);
  ASSERT_TRUE(session.stop("strict").success);
  EXPECT_TRUE(session.owns("strict"));
  EXPECT_FALSE(session.can_continue("strict"));
  session.observe_release({0, 0, 0}, {0, 0, 1, 0, 0, 0}, true);
  ASSERT_TRUE(session.begin_release("strict").success);
  EXPECT_FALSE(session.begin_motion("other", NativeForceMotionPurpose::kOutwardRelease).success);
  EXPECT_FALSE(session.begin_motion("strict", NativeForceMotionPurpose::kContactReference).success);
  session.observe_release({0, 0, 0}, {}, true);
  now += std::chrono::milliseconds(100);
  EXPECT_FALSE(session.complete_release("strict").success);
  session.observe_release({0, 0, 5}, {0, 0, 1, 0, 0, 0}, true);
  EXPECT_FALSE(session.complete_release("strict").success);
  session.observe_release({0, 0, 5}, {}, true);
  now += std::chrono::milliseconds(100);
  session.observe_release({0, 0, 5}, {}, true);
  ASSERT_TRUE(session.complete_release("strict").success);
  EXPECT_EQ(owner, ControlOwner::kIdle);
  EXPECT_TRUE(session.configuration_restored());
}
TEST_F(NativeForceTest, StrictReleaseRequiresFreshContinuousPhysicalSamples)
{
  cfg.frame = 1;
  cfg.require_release_confirmation = true;
  cfg.release = {{0, 0, 0}, 0, 5, 3, 2, 10, 1, 10, .1, .1, .1, 1, .2, 1, {5, 5, 5, 1, 1, 1}};
  ASSERT_TRUE(session.start("strict", cfg).success);
  EXPECT_FALSE(session.begin_release("strict").success);
  session.observe_release({0, 0, 0}, {}, true);
  ASSERT_TRUE(session.begin_release("strict").success);
  session.observe_release({0, 0, 5}, {}, true);
  now += std::chrono::milliseconds(300);
  session.observe_release({0, 0, 5}, {}, true);
  EXPECT_FALSE(session.complete_release("strict").success);
  now += std::chrono::milliseconds(100);
  session.observe_release({0, 0, 5}, {}, true);
  restore_error = -9;
  EXPECT_FALSE(session.complete_release("strict").success);
  EXPECT_TRUE(session.owns("strict"));
}

TEST_F(NativeForceTest, OutwardReleaseUsesDisabledForceAndRetainsRecoveryOwnership)
{
  cfg.frame = 1;
  cfg.require_release_confirmation = true;
  cfg.release = {{0, 0, 0}, 0, 5, 3, 2, 10, 1, 10, .1, .1, .1, 1, .2, 1, {5, 5, 5, 1, 1, 1}};
  ASSERT_TRUE(session.start("strict", cfg).success);
  session.observe_release({0, 0, 0}, {0, 0, 1, 0, 0, 0}, true);
  ASSERT_TRUE(session.begin_release("strict").success);
  events.clear();
  EXPECT_FALSE(session.begin_motion("strict", NativeForceMotionPurpose::kContactReference).success);
  EXPECT_TRUE(events.empty());
  ASSERT_TRUE(session.begin_motion("strict", NativeForceMotionPurpose::kOutwardRelease).success);
  EXPECT_EQ(events, (std::vector<std::string>{"read_mode"}));
  ASSERT_TRUE(session.end_motion("strict").success);
  EXPECT_TRUE(session.release_active());
  EXPECT_TRUE(session.force_disabled());
  EXPECT_TRUE(session.stop_confirmed());
  EXPECT_TRUE(session.owns("strict"));
  EXPECT_FALSE(session.complete_release("strict").success);
}

TEST_F(NativeForceTest, FailedReleaseStopPreservesIndependentProgressAndConfirmations)
{
  cfg.frame = 1;
  cfg.require_release_confirmation = true;
  cfg.release = {{0, 0, 0}, 0, 5, 3, 2, 10, 1, 10, .1, .1, .1, 1, .2, 1, {5, 5, 5, 1, 1, 1}};
  ASSERT_TRUE(session.start("strict", cfg).success);
  session.observe_release({0, 0, 0}, {}, true);
  ASSERT_TRUE(session.begin_release("strict").success);
  ASSERT_TRUE(session.begin_motion("strict", NativeForceMotionPurpose::kOutwardRelease).success);
  abort_error = -31;
  EXPECT_FALSE(session.stop("strict").success);
  EXPECT_TRUE(session.motion_active());
  EXPECT_TRUE(session.release_active());
  EXPECT_TRUE(session.stopping());
  EXPECT_TRUE(session.faulted());
  EXPECT_TRUE(session.force_disabled());
  EXPECT_FALSE(session.can_release("strict"));
  EXPECT_TRUE(session.owns("strict"));
}

TEST(NativeForceGeometry, ToolAxesRotateAndTcpMomentIsNotShiftedAgain)
{
  CartesianPose actual{};
  actual.rpy.rz = std::acos(-1.0) / 2;
  const auto value = configured_wrench_at_tcp(actual, {2, 0, 0, .1, 0, 0}, 0, 1);
  ASSERT_TRUE(value);
  EXPECT_NEAR((*value)[0], 0, 1e-12);
  EXPECT_NEAR((*value)[1], 2, 1e-12);
  EXPECT_NEAR((*value)[3], 0, 1e-12);
  EXPECT_NEAR((*value)[4], .1, 1e-12);
}
TEST(NativeForceGeometry, WorldAxesAreIndependentOfTcpOrientation)
{
  CartesianPose actual{};
  actual.rpy.rx = std::acos(-1.0);
  const std::array<double, 6> source{1, 2, 10, .1, .2, .3};
  const auto value = configured_wrench_at_tcp(actual, source, 1, 1);
  ASSERT_TRUE(value);
  EXPECT_EQ(*value, source);
}
TEST(NativeForceGeometry, UnknownSensorLeverArmAndInvalidFramesFailClosed)
{
  CartesianPose actual{};
  EXPECT_FALSE(configured_wrench_at_tcp(actual, {2, 0, 0, 0, 0, 0}, 0, 0));
  EXPECT_FALSE(configured_wrench_at_tcp(actual, {2, 0, 0, 0, 0, 0}, 2, 1));
  EXPECT_FALSE(configured_wrench_at_tcp(actual, {NAN, 0, 0, 0, 0, 0}, 1, 1));
}

TEST_F(NativeForceTest, ClosedWindowRejectsReplayedGeneration)
{
  using Context = DampingWindowContext;
  using Clock = NativeForceSession::Clock;
  Context context;
  EXPECT_EQ(context.generation, 0U);
  EXPECT_FALSE(context.window.has_value());
  EXPECT_FALSE(context.accepts(0, 0, now));
  static_assert(noexcept(context.close()));
  const auto &read_only = context;
  static_assert(noexcept(read_only.accepts(0, 0, now)));

  ++context.generation;
  context.window.emplace(Context::Window{2, bounds, 0, now, now});
  const auto first_generation = context.generation;
  const auto at_expiry = now + std::chrono::seconds(5);
  const auto tick = Clock::duration{1};
  ASSERT_TRUE(read_only.accepts(first_generation, 0, at_expiry - tick));
  EXPECT_FALSE(read_only.accepts(first_generation, 0, at_expiry));
  EXPECT_FALSE(read_only.accepts(first_generation, 0, at_expiry + tick));
  EXPECT_FALSE(read_only.accepts(first_generation, 1, now));
  // Rejection is a pure query: even expiry cannot close or advance the window.
  ASSERT_TRUE(context.window.has_value());
  EXPECT_EQ(context.generation, first_generation);
  EXPECT_EQ(context.window->axis, 2);
  EXPECT_EQ(context.window->revision, 0U);
  EXPECT_EQ(context.window->opened_at, now);
  EXPECT_EQ(context.window->last_updated_at, now);
  EXPECT_DOUBLE_EQ(context.window->bounds.minimum, bounds.minimum);
  EXPECT_DOUBLE_EQ(context.window->bounds.maximum, bounds.maximum);
  EXPECT_DOUBLE_EQ(context.window->bounds.maximum_step, bounds.maximum_step);
  EXPECT_DOUBLE_EQ(context.window->bounds.maximum_rate, bounds.maximum_rate);
  EXPECT_DOUBLE_EQ(context.window->bounds.minimum_interval_s, bounds.minimum_interval_s);
  EXPECT_DOUBLE_EQ(context.window->bounds.window_duration_s, bounds.window_duration_s);
  EXPECT_DOUBLE_EQ(context.window->bounds.operation_timeout_s, bounds.operation_timeout_s);

  context.close();
  EXPECT_FALSE(context.window.has_value());
  EXPECT_EQ(context.generation, first_generation);
  EXPECT_FALSE(read_only.accepts(first_generation, 0, now));
  context.close();
  EXPECT_EQ(context.generation, first_generation);
  EXPECT_FALSE(context.window.has_value());

  ++context.generation;
  context.window.emplace(Context::Window{2, bounds, 0, now, now});
  EXPECT_GT(context.generation, first_generation);
  EXPECT_FALSE(read_only.accepts(first_generation, 0, now));
  EXPECT_TRUE(read_only.accepts(context.generation, 0, now));
  ++context.window->revision;
  EXPECT_FALSE(read_only.accepts(context.generation, 0, now));
  EXPECT_TRUE(read_only.accepts(context.generation, 1, now));

  // Software-only boundaries derived from the existing 5s fixture. Rounding
  // the above-5s duration down to a clock tick would reject exactly 5s early.
  context.window->bounds.window_duration_s =
    std::nextafter(bounds.window_duration_s, std::numeric_limits<double>::infinity());
  EXPECT_TRUE(read_only.accepts(context.generation, 1, at_expiry));
  EXPECT_FALSE(read_only.accepts(context.generation, 1, at_expiry + tick));
  context.window->bounds.window_duration_s = std::nextafter(bounds.window_duration_s, 0.0);
  EXPECT_TRUE(read_only.accepts(context.generation, 1, at_expiry - tick));
  EXPECT_FALSE(read_only.accepts(context.generation, 1, at_expiry));
  ASSERT_TRUE(context.window.has_value());
  EXPECT_EQ(context.window->revision, 1U);
  EXPECT_EQ(context.window->opened_at, now);

  // Manual context generation above proves only close/query semantics. Exercise
  // actual ARM/rearm and same-label lease reuse through the real session too.
  const auto first_token = arm();
  const auto &stable_wire_storage = session.damping_window();
  const auto first_colon = first_token.rfind(':');
  ASSERT_NE(first_colon, std::string::npos);
  const auto first_wire_generation = std::stoull(first_token.substr(first_colon + 1));
  ASSERT_TRUE(session.update_contact_damping("run", first_token, 0, 10.1).success);
  ASSERT_TRUE(session.disarm_damping("run", first_token).success);
  EXPECT_TRUE(stable_wire_storage.empty());
  EXPECT_EQ(&stable_wire_storage, &session.damping_window());
  EXPECT_EQ(session.damping_axis(), 2);
  EXPECT_EQ(session.damping_revision(), 1U);
  ASSERT_TRUE(session.arm_damping("run", 2, bounds).success);
  const auto second_token = session.damping_window();
  const auto second_colon = second_token.rfind(':');
  ASSERT_NE(second_colon, std::string::npos);
  const auto second_wire_generation = std::stoull(second_token.substr(second_colon + 1));
  EXPECT_EQ(second_wire_generation, first_wire_generation + 1);
  EXPECT_EQ(session.damping_revision(), 0U);
  EXPECT_EQ(&stable_wire_storage, &session.damping_window());
  events.clear();
  EXPECT_FALSE(session.update_contact_damping("run", first_token, 1, 10.2).success);
  EXPECT_TRUE(events.empty());
  ASSERT_TRUE(session.stop("run").success);
  const auto third_token = arm();
  const auto third_colon = third_token.rfind(':');
  ASSERT_NE(third_colon, std::string::npos);
  EXPECT_EQ(std::stoull(third_token.substr(third_colon + 1)), second_wire_generation + 1);
  EXPECT_FALSE(session.update_contact_damping("run", second_token, 0, 10.1).success);
  EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, StopDoesNotEraseSeparationDebt)
{
  cfg.frame = 1;
  cfg.require_release_confirmation = true;
  cfg.release = {{0, 0, 0}, 0, 5, 3, 2, 10, 1, 10, .1, .1, .1, 1, .2, 1, {5, 5, 5, 1, 1, 1}};
  ASSERT_TRUE(session.start("strict", cfg).success);
  ASSERT_TRUE(session.arm_damping("strict", 2, bounds).success);
  const auto window = session.damping_window();
  session.observe_release({0, 0, 0}, {0, 0, 1, 0, 0, 0}, true);
  events.clear();
  ASSERT_TRUE(session.stop("strict").success);
  EXPECT_EQ(events, (std::vector<std::string>{"abort", "read_stop", "disable", "read_mode"}));
  EXPECT_TRUE(session.stop_confirmed());
  EXPECT_TRUE(session.force_disabled());
  EXPECT_FALSE(session.configuration_restored());
  EXPECT_FALSE(session.unloaded());
  EXPECT_FALSE(session.separated());
  EXPECT_FALSE(session.release_active());
  EXPECT_FALSE(session.motion_active());
  EXPECT_TRUE(session.stopping());
  EXPECT_FALSE(session.faulted());
  EXPECT_EQ(session.id(), "strict");
  EXPECT_TRUE(session.owns("strict"));
  EXPECT_EQ(owner.load(), ControlOwner::kNativeForceControl);
  EXPECT_FALSE(session.can_continue("strict"));
  EXPECT_FALSE(session.can_release("strict"));
  EXPECT_TRUE(session.damping_window().empty());
  events.clear();
  EXPECT_FALSE(session.update_contact_damping("strict", window, 0, 10.1).success);
  EXPECT_TRUE(events.empty());

  session.observe_release({0, 0, 0}, {}, true);
  EXPECT_TRUE(session.unloaded());
  EXPECT_FALSE(session.separated());
  EXPECT_FALSE(session.complete_release("strict").success);
  EXPECT_FALSE(session.configuration_restored());
  EXPECT_EQ(session.id(), "strict");
  EXPECT_TRUE(session.owns("strict"));
  EXPECT_EQ(owner.load(), ControlOwner::kNativeForceControl);
  EXPECT_TRUE(events.empty());
}

TEST_F(NativeForceTest, FailedReleaseKeepsIndependentEvidence)
{
  cfg.frame = 1;
  cfg.require_release_confirmation = true;
  cfg.release = {{0, 0, 0}, 0, 5, 3, 2, 10, 1, 10, .1, .1, .1, 1, .2, 1, {5, 5, 5, 1, 1, 1}};
  ASSERT_TRUE(session.start("strict", cfg).success);
  session.observe_release({0, 0, 0}, {}, true);
  ASSERT_TRUE(session.begin_release("strict").success);
  ASSERT_TRUE(session.begin_motion("strict", NativeForceMotionPurpose::kOutwardRelease).success);
  abort_error = -31;
  events.clear();
  const auto failed_stop = session.stop("strict");
  EXPECT_FALSE(failed_stop.success);
  EXPECT_EQ(failed_stop.code, -31);
  EXPECT_EQ(events, (std::vector<std::string>{"abort"}));
  EXPECT_TRUE(session.motion_active());
  EXPECT_TRUE(session.release_active());
  EXPECT_TRUE(session.stopping());
  EXPECT_TRUE(session.faulted());
  EXPECT_FALSE(session.stop_confirmed());
  EXPECT_TRUE(session.force_disabled());
  EXPECT_FALSE(session.configuration_restored());
  EXPECT_FALSE(session.unloaded());
  EXPECT_FALSE(session.separated());
  EXPECT_FALSE(session.can_release("strict"));
  EXPECT_FALSE(session.can_continue("strict"));
  EXPECT_EQ(session.id(), "strict");
  EXPECT_TRUE(session.owns("strict"));
  EXPECT_EQ(owner.load(), ControlOwner::kNativeForceControl);
  EXPECT_EQ(session.config().damping, cfg.damping);
  EXPECT_EQ(session.config().target, cfg.target);

  // Independent fresh callback fixture: an unsuccessful restore must retain
  // already observed physical facts, unlike the unsuccessful abort above.
  std::atomic<ControlOwner> restore_owner{ControlOwner::kIdle};
  NativeForceConfig restored_actual;
  bool restore_enabled = false;
  std::vector<std::string> restore_events;
  NativeForceSession restore_session{restore_owner, {
    [&](bool &value) {restore_events.push_back("read_mode"); value = restore_enabled; return 0;},
    [&](const NativeForceConfig &value) {restore_events.push_back("config"); restored_actual = value; return 0;},
    [&](NativeForceConfig &value) {restore_events.push_back("read_config"); value = restored_actual; return 0;},
    [&](bool value) {restore_events.push_back(value ? "enable" : "disable"); restore_enabled = value; return 0;},
    [&]() {restore_events.push_back("abort"); return 0;},
    [&](bool &value) {restore_events.push_back("read_stop"); value = true; return 0;},
    [&]() {restore_events.push_back("restore"); return -9;},
    {}}, [&] {return now;}};
  ASSERT_TRUE(restore_session.start("strict", cfg).success);
  restore_session.observe_release({0, 0, 0}, {}, true);
  ASSERT_TRUE(restore_session.begin_release("strict").success);
  ASSERT_TRUE(restore_session.begin_motion("strict", NativeForceMotionPurpose::kOutwardRelease).success);
  ASSERT_TRUE(restore_session.end_motion("strict").success);
  restore_session.observe_release({0, 0, 5}, {}, true);
  now += std::chrono::milliseconds(100);
  restore_session.observe_release({0, 0, 5}, {}, true);
  ASSERT_TRUE(restore_session.unloaded());
  ASSERT_TRUE(restore_session.separated());
  restore_events.clear();
  const auto failed_restore = restore_session.complete_release("strict");
  EXPECT_FALSE(failed_restore.success);
  EXPECT_EQ(failed_restore.code, -9);
  EXPECT_EQ(restore_events, (std::vector<std::string>{"read_mode", "read_stop", "restore"}));
  EXPECT_FALSE(restore_session.motion_active());
  EXPECT_TRUE(restore_session.release_active());
  EXPECT_FALSE(restore_session.stopping());
  EXPECT_TRUE(restore_session.faulted());
  EXPECT_TRUE(restore_session.stop_confirmed());
  EXPECT_TRUE(restore_session.force_disabled());
  EXPECT_FALSE(restore_session.configuration_restored());
  EXPECT_TRUE(restore_session.unloaded());
  EXPECT_TRUE(restore_session.separated());
  EXPECT_FALSE(restore_session.can_release("strict"));
  EXPECT_FALSE(restore_session.can_continue("strict"));
  EXPECT_EQ(restore_session.id(), "strict");
  EXPECT_TRUE(restore_session.owns("strict"));
  EXPECT_EQ(restore_owner.load(), ControlOwner::kNativeForceControl);
  EXPECT_EQ(restore_session.config().frame, cfg.frame);
  EXPECT_EQ(restore_session.config().axes, cfg.axes);
  EXPECT_EQ(restore_session.config().damping, cfg.damping);
  EXPECT_EQ(restore_session.config().rebound, cfg.rebound);
  EXPECT_EQ(restore_session.config().target, cfg.target);
  EXPECT_TRUE(restore_session.strict());
}
