#include <gtest/gtest.h>
#include "../demo/commissioning_startup.hpp"
using namespace massage_task;
using namespace massage_task::press_detail;
namespace {
constexpr int64_t start=1000000000,deadline=start+5000000000,now=start+100000000;
const std::string prefix=massage_msgs::host_clock::boot_id()+"/bound-driver/";
PressForceProfile profile() {
  PressForceProfile p;p.feedback_timeout=.200;p.surface={0,0,0};
  p.maximum_depth=.002;p.maximum_lateral=.001;p.maximum_normal_force=5;
  p.maximum_wrench={5,5,5,1,1,1};p.release_threshold=1;p.release_torque_threshold=.1;
  return p;
}
massage_msgs::msg::RobotMsg safety(int64_t t=now) {
  massage_msgs::msg::RobotMsg s;s.safety_valid=true;s.host_id=massage_msgs::host_clock::host_id();
  s.boot_id=massage_msgs::host_clock::boot_id();s.reader_instance_id=prefix+"safety";
  s.session_epoch=2;s.feedback_sequence=10;s.read_start_monotonic_ns=t;s.read_end_monotonic_ns=t;
  s.power_state=s.servo_state=1;return s;
}
CommissioningObservation observation() {
  CommissioningObservation o;o.use_ns=now;o.sources.confirmed=true;o.sources.confirmed_ns=now;
  auto &f=o.force;f.stale=false;f.mode_valid=true;f.age=f.tcp_age=f.mode_age=0;
  f.feedback_source="state_sdk";f.receive_monotonic_ns=now;f.wrench_stamp_nanoseconds=100;
  f.tcp_position={0,0,.005};f.joint_names={"joint_1"};f.joint_positions={0};
  auto &b=f.read_batch;b.host_id=massage_msgs::host_clock::host_id();b.boot_id=massage_msgs::host_clock::boot_id();
  b.reader_instance_id=prefix+"state";b.batch_id=1;b.feedback_source="state_sdk";
  b.valid=b.mode_valid=b.joints_valid=true;b.start_monotonic_ns=b.end_monotonic_ns=now;
  return o;
}
void accepted(CommissioningObservation &o) {
  CommissioningSafetyCache cache;cache.receive(safety(),true,now,"bound-gid","");o.safety=cache.snapshot();
}
auto check(const CommissioningObservation &o,bool startup=true,bool canceled=false) {
  return check_commissioning(o,profile(),prefix,startup,deadline,canceled);
}
}

TEST(CommissioningStartup, StateBeforeAcceptedSafetyDeterministicallyReproducesOldGap) {
  auto o=observation();o.sources.confirmed=false;CommissioningSafetyCache cache;
  cache.receive(safety(),false,now,"bound-gid","source_pending");o.safety=cache.snapshot();
  EXPECT_EQ(check(o).state,CommissioningDecision::kWait);EXPECT_EQ(o.safety.accepted,0u);
  o.sources.confirmed=true;
  // Exact old startup predicate, using its existing production fresh() check.
  EXPECT_TRUE(o.sources.confirmed && fresh(o.force,profile()));
  auto d=check(o);EXPECT_EQ(d.state,CommissioningDecision::kWait);EXPECT_EQ(d.reason,"safety_missing");
  std::cout<<"Legacy predicate ready with accepted=0; fixed predicate waits: "<<d.reason<<'\n';
  cache.receive(safety(),true,now,"bound-gid","");o.safety=cache.snapshot();
  d=check(o);EXPECT_EQ(d.state,CommissioningDecision::kReady);
  EXPECT_EQ(o.safety.rejected,1u);EXPECT_EQ(o.safety.accepted,1u);
  const auto recorded=YAML::Load(commissioning_diagnostic("startup",o,d,deadline));
  EXPECT_EQ(recorded["safety_sequence"].as<uint64_t>(),10u);
  EXPECT_EQ(recorded["safety_read_start_ns"].as<int64_t>(),now);
  EXPECT_NE(recorded["state_reader"].as<std::string>(),recorded["safety_reader"].as<std::string>());
}
TEST(CommissioningStartup, OneDeadlineAndCancellationNeverFallThroughToRead) {
  auto o=observation();o.use_ns=deadline;
  auto d=check(o);EXPECT_EQ(d.state,CommissioningDecision::kTimeout);EXPECT_EQ(d.reason,"safety_missing");
  d=check(o,true,true);EXPECT_EQ(d.state,CommissioningDecision::kReject);EXPECT_EQ(d.reason,"canceled");
  accepted(o);o.safety.message.read_start_monotonic_ns=o.safety.message.read_end_monotonic_ns=deadline;
  o.safety.receive_ns=deadline;o.force.receive_monotonic_ns=deadline;
  o.force.read_batch.start_monotonic_ns=o.force.read_batch.end_monotonic_ns=deadline;
  d=check(o);EXPECT_EQ(d.state,CommissioningDecision::kTimeout);EXPECT_EQ(d.reason,"startup_deadline");
}
TEST(CommissioningStartup, BoundaryAndActualUseKeepSourceAndReceiveAgesSeparate) {
  auto o=observation();accepted(o);o.use_ns=now+200000000;
  EXPECT_EQ(check(o).state,CommissioningDecision::kReady);
  ++o.use_ns;auto d=check(o);EXPECT_EQ(d.state,CommissioningDecision::kWait);
  EXPECT_EQ(d.reason,"safety_source_age_exceeded");
  d=check(o,false);EXPECT_EQ(d.state,CommissioningDecision::kReject);
  // Fresh arrival must not refresh the source time of this exact safety frame.
  o.safety.receive_ns=o.use_ns;EXPECT_EQ(check(o,false).reason,"safety_source_age_exceeded");
  o=observation();accepted(o);o.use_ns=now+200000001;
  o.safety.message.read_start_monotonic_ns=o.safety.message.read_end_monotonic_ns=o.use_ns;
  o.safety.receive_ns=o.use_ns;
  EXPECT_EQ(check(o,false).reason,"strict_source_age_exceeded");
  o.force.read_batch.start_monotonic_ns=o.force.read_batch.end_monotonic_ns=o.use_ns;
  EXPECT_EQ(check(o,false).reason,"strict_receive_age_exceeded");
}
TEST(CommissioningStartup, DistinguishesMissingClockIdentityAndLatchedFault) {
  auto o=observation();accepted(o);o.safety.message.host_id="foreign";
  auto d=check(o);EXPECT_EQ(d.state,CommissioningDecision::kReject);EXPECT_EQ(d.reason,"safety_host_mismatch");
  EXPECT_FALSE(d.safety_source.source_age_ns);
  o=observation();accepted(o);o.safety.message.read_end_monotonic_ns=now+1;
  d=check(o);EXPECT_EQ(d.reason,"safety_source_time_future");EXPECT_FALSE(d.safety_source.source_age_ns);
  o=observation();accepted(o);o.sources.fault=true;o.sources.reason="BOUND_SOURCE_CHANGED";
  EXPECT_EQ(check(o).state,CommissioningDecision::kReject);
  CommissioningSafetyCache cache;auto s=safety();cache.receive(s,true,now,"gid","");
  --s.feedback_sequence;cache.receive(s,true,now,"gid","");s.feedback_sequence=20;
  cache.receive(s,true,now,"gid","");o=observation();o.safety=cache.snapshot();
  EXPECT_EQ(check(o).reason,"safety_sequence_regressed");
  CommissioningSafetyCache fault;s=safety();s.servo_state=0;fault.receive(s,true,now,"gid","");
  s.servo_state=1;fault.receive(s,true,now,"gid","");o.safety=fault.snapshot();
  EXPECT_EQ(check(o).reason,"safety_fault_power_servo_or_sdk");
}
TEST(CommissioningStartup, StrictBatchFaultAndForeignLeaseCannotBecomeStartupReady) {
  auto o=observation();accepted(o);o.force.read_batch.batch_id=0;
  EXPECT_EQ(check(o).reason,"strict_batch_missing");
  o=observation();accepted(o);o.force.read_batch.joints_valid=false;
  EXPECT_EQ(check(o).reason,"strict_batch_invalid");
  o.force.read_batch.signal_error_codes={-1};EXPECT_EQ(check(o).state,CommissioningDecision::kReject);
  EXPECT_EQ(check(o).reason,"strict_sdk_read_error");
  o=observation();accepted(o);o.force.status=ComplianceStatus::kFault;
  EXPECT_EQ(check(o).reason,"strict_backend_fault");
  o=observation();accepted(o);o.force.session_id="retained";
  EXPECT_EQ(check(o).reason,"startup_force_or_lease_active");
  EXPECT_EQ(check(o,false).state,CommissioningDecision::kReady); // runtime release keeps its lease
}
