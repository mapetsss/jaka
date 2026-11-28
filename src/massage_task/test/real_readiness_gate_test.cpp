#include <chrono>
#include <thread>

#include "gtest/gtest.h"

#include "real_readiness_gate.hpp"

namespace
{
using namespace std::chrono_literals;

massage_msgs::msg::RobotMsg state(int motion)
{
  massage_msgs::msg::RobotMsg value;
  value.power_state = 1;
  value.servo_state = 1;
  value.collision_state = 0;
  value.motion_state = motion;
  value.host_id=massage_msgs::host_clock::host_id();value.boot_id=massage_msgs::host_clock::boot_id();
  value.reader_instance_id="fixture";value.session_epoch=1;value.feedback_sequence=1;
  value.read_start_monotonic_ns=value.read_end_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
  value.safety_valid=true;
  return value;
}

TEST(RealReadinessGateState, WaitsForNewIdleFeedbackAfterMotion)
{
  RealReadinessGateState gate(0.3, 0.1);
  gate.update(state(3));
  std::thread publisher([&gate]() {
    std::this_thread::sleep_for(20ms);
    gate.update(state(3));
    std::this_thread::sleep_for(20ms);
    gate.update(state(0));
  });
  const auto result = gate.check();
  publisher.join();
  EXPECT_TRUE(result.validation.valid) << result.validation.message;
  EXPECT_GE(result.waited_seconds, 0.02);
  EXPECT_NE(result.snapshot.find("motion=0"), std::string::npos);
}

TEST(RealReadinessGateState, ExistingIdleSampleDoesNotAuthorizeNewExecution)
{
  RealReadinessGateState gate(0.05, 0.1);
  gate.update(state(0));
  const auto result = gate.check();
  EXPECT_FALSE(result.validation.valid);
  EXPECT_NE(result.validation.message.find("timed out"), std::string::npos);
}

TEST(RealReadinessGateState, PersistentBusyFeedbackTimesOut)
{
  RealReadinessGateState gate(0.07, 0.1);
  gate.update(state(3));
  std::thread publisher([&gate]() {
    std::this_thread::sleep_for(20ms);
    gate.update(state(3));
  });
  const auto result = gate.check();
  publisher.join();
  EXPECT_FALSE(result.validation.valid);
  EXPECT_NE(result.validation.message.find("motion=3"), std::string::npos);
}

TEST(RealReadinessGateState, SafetyFaultRejectsWithoutWaiting)
{
  RealReadinessGateState gate(0.3, 0.1);
  auto feedback = state(3);
  feedback.collision_state = 1;
  gate.update(feedback);
  const auto result = gate.check();
  EXPECT_FALSE(result.validation.valid);
  EXPECT_LT(result.waited_seconds, 0.1);
  EXPECT_NE(result.validation.message.find("collision=1"), std::string::npos);
}

TEST(RealReadinessGateState, CancellationDoesNotWaitForMissingFeedbackOrFiveSecondDeadline)
{
  RealReadinessGateState gate(5.0, 0.1);
  auto cancellation = std::make_shared<massage_motion::ExecutionCancellation>();
  std::thread canceler([cancellation]() {
    std::this_thread::sleep_for(20ms);
    cancellation->cancel();
  });
  const auto result = gate.check(cancellation);
  canceler.join();
  EXPECT_FALSE(result.validation.valid);
  EXPECT_EQ(result.validation.error, massage_motion::ExecutionError::kCanceled);
  EXPECT_LT(result.waited_seconds, 0.3);
}

TEST(RealReadinessGateState, AlreadyCanceledIdleStateNeverAuthorizesExecution)
{
  RealReadinessGateState gate(5.0, 0.1);
  gate.update(state(0));
  auto cancellation = std::make_shared<massage_motion::ExecutionCancellation>();
  cancellation->cancel();
  const auto result = gate.check(cancellation);
  EXPECT_FALSE(result.validation.valid);
  EXPECT_EQ(result.validation.error, massage_motion::ExecutionError::kCanceled);
}
}  // 匿名命名空间

TEST(FeedbackTimingPolicy, InclusiveNanosecondBoundariesAndSourceIdentity)
{
  using P=massage_msgs::FeedbackTimingPolicy;
  for(int ms:{160,180,199,200,201})EXPECT_EQ(ms<=200,P::accepts(ms*1000000LL,P::control_ns));
  for(int ms:{199,200,201})EXPECT_EQ(ms<=200,P::accepts(ms*1000000LL,P::observation_ns));
  EXPECT_FALSE(P::accepts(-1,P::control_ns));
  EXPECT_FALSE(P::accepts(P::control_ns+1,P::control_ns));
  EXPECT_FALSE(P::accepts(P::observation_ns+1,P::observation_ns));
  const int64_t now=massage_msgs::host_clock::monotonic_ns();
  auto r=state(0);r.read_start_monotonic_ns=r.read_end_monotonic_ns=now-P::control_ns;
  EXPECT_TRUE(massage_msgs::robot_source_fresh(r,now,P::control_ns));
  --r.read_start_monotonic_ns;
  EXPECT_FALSE(massage_msgs::robot_source_fresh(r,now,P::control_ns));
  r.read_start_monotonic_ns=now;r.boot_id="other-boot";
  EXPECT_FALSE(massage_msgs::robot_source_fresh(r,now,P::control_ns));
}

TEST(RealReadinessGateState, StartupPowerOffDoesNotPoisonSubsequentEnabledEvidence)
{
  RealReadinessGateState gate(.3,massage_msgs::FeedbackTimingPolicy::control_seconds);
  auto before=state(0);before.power_state=before.servo_state=0;gate.update(before);
  gate.update(state(0));
  std::thread publisher([&]{std::this_thread::sleep_for(10ms);gate.update(state(0));});
  const auto result=gate.check();publisher.join();
  EXPECT_TRUE(result.validation.valid) << result.validation.message;
}
