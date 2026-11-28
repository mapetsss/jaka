#include <gtest/gtest.h>
#include "massage_task/press_trial_recorder.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include <yaml-cpp/yaml.h>
#include "massage_msgs/host_read_clock.hpp"
#include <filesystem>
#include <fstream>
#include <atomic>
#include <condition_variable>
#include <thread>
#include <limits>
#include <fcntl.h>
#include <unistd.h>
using namespace massage_task;
namespace {
PressRecordingConfig config()
{
  PressRecordingConfig c;c.root="/tmp/t1-recorder-"+std::to_string(::getpid())+"-"+std::to_string(massage_msgs::host_clock::monotonic_ns());
  c.required=true;c.finalize_timeout_s=2;return c;
}
MassageTaskRequest request()
{MassageTaskRequest r;r.root_task_id="isolated-test";r.task_id="isolated-test/segment";r.task_revision=1;return r;}
class FaultIo:public PressRecordingIo
{
public:
  enum Kind {Full,InvalidSync,BlockedWrite,BlockedSync};
  explicit FaultIo(Kind k):kind(k){}
  Kind kind;std::atomic<int> writes{0};std::mutex mutex;std::condition_variable changed;bool released{false},blocked{false};
  void wait_gate(){std::unique_lock<std::mutex> l(mutex);blocked=true;changed.notify_all();changed.wait(l,[&]{return released;});}
  void unblock(){std::lock_guard<std::mutex> l(mutex);released=true;changed.notify_all();}
  void await_block(){std::unique_lock<std::mutex> l(mutex);ASSERT_TRUE(changed.wait_for(l,std::chrono::seconds(2),[&]{return blocked;}));}
  ssize_t write(int fd,const void *data,std::size_t size) override
  {
    if(++writes>1) {
      if(kind==Full){int full=::open("/dev/full",O_WRONLY);auto n=::write(full,data,size);int error=errno;::close(full);errno=error;return n;}
      if(kind==BlockedWrite)wait_gate();
    }
    return PressRecordingIo::write(fd,data,size);
  }
  int sync(int fd) override
  {
    if(kind==InvalidSync){int null=::open("/dev/null",O_WRONLY);auto n=::fsync(null);int error=errno;::close(null);errno=error;return n;}
    if(kind==BlockedSync)wait_gate();
    return PressRecordingIo::sync(fd);
  }
};
}
TEST(PressRecorder, WritesReferencesDurabilityAndPhysicalOutcome)
{
  auto c=config();PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(request()));
  massage_motion::ComplianceFeedback f;f.read_batch.reader_instance_id="isolated-memory";f.read_batch.batch_id=1;
  recorder.observe(f,{},"guard","accepted");recorder.event("cancel","same-identity");
  MassageTaskResult physical;physical.contact.unloaded=physical.contact.separated=true;
  physical.contact.stop_confirmed=physical.contact.configuration_restored=true;physical.success=true;
  const auto result=recorder.finalize(physical);ASSERT_TRUE(result.complete)<<result.error;
  auto index=YAML::LoadFile(result.directory+"/evidence_index.json");EXPECT_EQ(index["files"].size(),7U);
  auto outcome=YAML::LoadFile(result.directory+"/outcome.json");EXPECT_TRUE(outcome["physical_success"].as<bool>());
  EXPECT_TRUE(outcome["contact"]["separated"].as<bool>());
  EXPECT_FALSE(outcome["trial_started"].as<bool>());
  auto quality=YAML::LoadFile(result.directory+"/quality.json");EXPECT_GT(quality["persist_time_ns"].as<int64_t>(),0);
  EXPECT_FALSE(std::filesystem::exists(result.directory+"/INCOMPLETE"));
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, RealDiskWriteAndFsyncFailuresStayIncomplete)
{
  for(auto kind:{FaultIo::Full,FaultIo::InvalidSync}) {
    auto c=config();auto io=std::make_shared<FaultIo>(kind);PressTrialRecorder recorder(c,io);
    ASSERT_TRUE(recorder.begin(request()));recorder.event("event","actual syscall failure");
    MassageTaskResult physical;physical.success=true;physical.contact.separated=true;
    const auto result=recorder.finalize(physical);EXPECT_FALSE(result.complete);EXPECT_FALSE(result.error.empty());
    EXPECT_TRUE(physical.success);EXPECT_TRUE(physical.contact.separated);
    EXPECT_TRUE(std::filesystem::exists(result.directory+"/INCOMPLETE"));std::filesystem::remove_all(c.root);
  }
}
TEST(PressRecorder, BoundedQueueOverflowRetainsTerminalPhysicalFacts)
{
  auto c=config();c.queue_capacity=1;auto io=std::make_shared<FaultIo>(FaultIo::BlockedWrite);
  PressTrialRecorder recorder(c,io);ASSERT_TRUE(recorder.begin(request()));recorder.event("first","block writer");io->await_block();
  recorder.event("second","one reserved slot");recorder.event("third","overflow");EXPECT_FALSE(recorder.healthy());
  io->unblock();MassageTaskResult physical;physical.contact.separated=true;
  const auto result=recorder.finalize(physical);EXPECT_FALSE(result.complete);
  auto outcome=YAML::LoadFile(result.directory+"/outcome.json");EXPECT_TRUE(outcome["contact"]["separated"].as<bool>());
  auto quality=YAML::LoadFile(result.directory+"/quality.json");EXPECT_EQ(quality["overflow_count"].as<int>(),1);
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, FinalizeTimeoutIsBoundedAndNeverPromotesToComplete)
{
  auto c=config();c.finalize_timeout_s=.04;auto io=std::make_shared<FaultIo>(FaultIo::BlockedSync);
  PressTrialRecorder recorder(c,io);ASSERT_TRUE(recorder.begin(request()));
  const auto started=std::chrono::steady_clock::now();const auto result=recorder.finalize({});
  EXPECT_FALSE(result.complete);EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count(),.5);
  io->unblock();
  for(int i=0;i<200 && !std::filesystem::exists(result.directory+"/INCOMPLETE");++i)std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_TRUE(std::filesystem::exists(result.directory+"/INCOMPLETE"));std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, RealContextExcludesInstitutionalDocumentsAndGeneratesIdentity)
{
  auto c=config();std::filesystem::create_directories(c.root);c.context_file=c.root+"/input.yaml";
  {std::ofstream out(c.context_file);out<<"approval_id: private-must-not-copy\napproval_file: /does-not-exist/private\nconditions_file: /does-not-exist/conditions\noperator_id: must-not-copy\n";}
  PressTrialRecorder recorder(c);auto r=request();r.execution_environment="real";
  ASSERT_TRUE(recorder.begin(r))<<recorder.error();const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  const auto m=YAML::LoadFile(result.directory+"/manifest.json");
  EXPECT_FALSE(m["session_id"].as<std::string>().empty());EXPECT_EQ(m["recording_contract"].as<std::string>(),"t1_back_press_2");
  EXPECT_FALSE(m["context"]["approval_id"]);EXPECT_FALSE(m["context"]["approval_file"]);
  EXPECT_FALSE(m["context"]["operator_id"]);EXPECT_FALSE(m["context"]["person_id"]);
  EXPECT_FALSE(m["context"]["institutional_review_performed"].as<bool>());
  EXPECT_TRUE(m["context"]["software_privacy_contract_verified"].as<bool>());
  EXPECT_EQ(m["frozen_references"].size(),0U);std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, IndependentWrenchesKeepOutOfRangeValuesTimesAndCounters)
{
  auto c=config();c.wrench_topics={"source"};PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(request()));
  massage_msgs::msg::PressContactState contact;contact.stage=contact.HOLDING;contact.current_cycle=1;
  recorder.phase(contact);geometry_msgs::msg::WrenchStamped message;
  message.header.frame_id="world";message.header.stamp.sec=7;
  message.wrench.force.z=-123.5;message.wrench.torque.x=45.25;
  auto mono=massage_msgs::host_clock::monotonic_ns();
  recorder.observe_wrench("source","sdk_selected_output","",message,mono,1234);
  recorder.observe_wrench("source","sdk_selected_output","",message,mono+200000000,1235);
  const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  std::ifstream input(result.directory+"/observations.jsonl");std::string line;int count=0;
  while(std::getline(input,line)) {
    const auto row=YAML::Load(line);EXPECT_DOUBLE_EQ(row["values"][2].as<double>(),-123.5);
    EXPECT_DOUBLE_EQ(row["values"][3].as<double>(),45.25);EXPECT_EQ(row["phase"].as<int>(),4);
    EXPECT_TRUE(row["sensor_time_ns"].IsNull());EXPECT_TRUE(row["sensor_sequence"].IsNull());
    EXPECT_EQ(row["source_header_stamp_ns"].as<int64_t>(),7000000000LL);++count;
  }
  EXPECT_EQ(count,2);auto q=YAML::LoadFile(result.directory+"/quality.json");
  EXPECT_EQ(q["stream_counts"]["source"]["received"].as<int>(),2);
  EXPECT_EQ(q["stream_counts"]["source"]["written"].as<int>(),2);
  EXPECT_TRUE(q["stream_counts"]["source"]["hardware_samples"].IsNull());
  std::ifstream event_input(result.directory+"/events.jsonl");int range_events=0;
  while(std::getline(event_input,line))
    if(YAML::Load(line)["event"].as<std::string>("")=="selected_force_measurement_outside_experiment_interval")++range_events;
  EXPECT_EQ(range_events,2);
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, RepeatedControlBatchDoesNotBecomeNewNativeRead)
{
  auto c=config();PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(request()));
  massage_motion::ComplianceFeedback f;f.read_batch.batch_id=1;f.read_batch.reader_instance_id="reader";
  recorder.observe(f,{},"guard","one");recorder.observe(f,{},"guard","repeat");
  const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  auto q=YAML::LoadFile(result.directory+"/quality.json");
  EXPECT_EQ(q["stream_counts"]["state_sdk/type3"]["written"].as<int>(),1);
  std::ifstream input(result.directory+"/samples.jsonl");std::string line;int count=0;
  while(std::getline(input,line))++count;EXPECT_EQ(count,2);std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, RejectsUnadoptedCorrectionAndSelectedTargetOutsideInterval)
{
  auto c=config();std::filesystem::create_directories(c.root);c.context_file=c.root+"/input.yaml";
  {std::ofstream out(c.context_file);out<<"requested_configuration:\n  position_m: [1, 2, 3]\n";}
  PressTrialRecorder mismatch(c);EXPECT_FALSE(mismatch.begin(request()));
  EXPECT_NE(mismatch.error().find("correction"),std::string::npos);
  c.context_file.clear();auto r=request();r.press_force.enabled=true;r.press_force.target_normal_force=31;
  r.press_force_profile.native_force_sign=-1;PressTrialRecorder outside(c);EXPECT_FALSE(outside.begin(r));
  EXPECT_NE(outside.error().find("interval"),std::string::npos);
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, RecordsMatchingVariableInputAndManualCorrectionWithoutPhysicalAcceptance)
{
  auto c=config();std::filesystem::create_directories(c.root);c.context_file=c.root+"/input.json";
  auto r=request();r.press_force.enabled=true;r.press_force.target_normal_force=2;
  r.press_force_profile.id="input_test";r.press_force_profile.revision=4;r.press_force_profile.native_force_sign=-1;
  r.press_force_profile.feedback_timeout=.15;r.press_force_profile.contact_threshold=.5;
  r.contact_pose.header.frame_id="world";r.contact_pose.pose.position.x=.001;r.press.cycles=2;r.press.hold_duration=1.5;
  {std::ofstream out(c.context_file);out<<R"({"requested_configuration":{"profile_id":"input_test","profile_revision":4,"frame_id":"world","position_m":[0.001,0,0],"target_selected_force_N":-2,"cycles":2,"hold_s":1.5},"manual_correction":{"before_position_m":[0,0,0],"requested_mode":"delta","requested_value":[1,0,0],"requested_unit":"mm","adopted_position_m":[0.001,0,0],"restarts_trial":true,"physical_application_confirmed":false}})";}
  PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(r))<<recorder.error();
  geometry_msgs::msg::WrenchStamped message;message.header.frame_id="world";message.wrench.force.z=40;
  recorder.observe_wrench("source","test_source","",message,massage_msgs::host_clock::monotonic_ns(),massage_msgs::host_clock::unix_ns());
  massage_msgs::msg::PressContactState contact;contact.stage=contact.HOLDING;contact.current_cycle=1;recorder.phase(contact);
  MassageTaskResult physical;physical.primary_message="synthetic interrupted request; no robot";physical.contact=contact;
  const auto result=recorder.finalize(physical);ASSERT_TRUE(result.complete)<<result.error;
  const auto m=YAML::LoadFile(result.directory+"/manifest.json");
  EXPECT_DOUBLE_EQ(m["adopted_configuration"]["position_m"][0].as<double>(),.001);
  EXPECT_DOUBLE_EQ(m["adopted_configuration"]["target_selected_force_N"].as<double>(),-2);
  EXPECT_FALSE(YAML::LoadFile(result.directory+"/outcome.json")["trial_started"].as<bool>());
  if(const auto *root=std::getenv("JAKA_RECORDING_ARTIFACT_ROOT")) {
    std::filesystem::create_directories(root);
    const auto target=std::filesystem::path(root)/std::filesystem::path(result.directory).filename();
    std::filesystem::copy(result.directory,target,std::filesystem::copy_options::recursive);
  }
  std::filesystem::remove_all(c.root);
}

namespace {
std::vector<YAML::Node> recorder_events(const std::string &directory)
{
  std::ifstream input(directory+"/events.jsonl");
  std::vector<YAML::Node> rows;std::string line;
  while(std::getline(input,line)) rows.push_back(YAML::Load(line));
  return rows;
}
YAML::Node event_named(const std::vector<YAML::Node> &rows,const std::string &name)
{
  for(const auto &row:rows) if(row["event"].as<std::string>("")==name) return row;
  // yaml-cpp's default Null node is defined and converts to true.
  return YAML::Node(YAML::NodeType::Undefined);
}
massage_motion::ComplianceOperationResult command_value()
{
  massage_motion::ComplianceOperationResult receipt;
  receipt.result={true,massage_motion::ComplianceError::kNone,17,"original receipt",
    massage_motion::ComplianceStatus::kStopped};
  receipt.evidence.operation="COMPLETE_RELEASE";
  receipt.evidence.delivery=massage_motion::CommandDelivery::kReplyReceived;
  receipt.evidence.outcome=massage_motion::CommandOutcome::kSucceeded;
  receipt.evidence.reason="original reason";
  receipt.evidence.command_identity.logical_request_id="logical-original";
  receipt.evidence.command_identity.target_session_id="lease-original";
  receipt.snapshot.feedback_source="native_mode_cache";
  receipt.snapshot.mode_valid=true; // The cached bit is not freshness evidence.
  receipt.snapshot.stale=true;
  receipt.snapshot.age=receipt.snapshot.mode_age=std::numeric_limits<double>::infinity();
  receipt.snapshot.session_id="";
  return receipt;
}
}
TEST(PressRecorder, AtomicCommandIdentityAndCachedSnapshotAreImmutableInWriterQueue)
{
  auto c=config();auto io=std::make_shared<FaultIo>(FaultIo::BlockedWrite);
  PressTrialRecorder recorder(c,io);ASSERT_TRUE(recorder.begin(request()));io->await_block();
  auto receipt=command_value();
  recorder.command("COMPLETE_RELEASE",receipt);
  receipt.result.message="later operation";
  receipt.evidence.command_identity.logical_request_id="later-logical";
  receipt.evidence.command_identity.target_session_id.reset();
  receipt.snapshot.session_id="later-lease";receipt.snapshot.stale=false;
  io->unblock();const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  const auto row=event_named(recorder_events(result.directory),"COMPLETE_RELEASE");ASSERT_TRUE(row);
  EXPECT_EQ(row["message"].as<std::string>(),"original receipt");
  EXPECT_EQ(row["command_identity"]["logical_request_id"].as<std::string>(),"logical-original");
  EXPECT_EQ(row["command_identity"]["target_session_id"].as<std::string>(),"lease-original");
  EXPECT_EQ(row["force_session_id"].as<std::string>(),"lease-original");
  EXPECT_EQ(row["owner_after"].as<std::string>(),"");
  EXPECT_EQ(row["owner_after_source"].as<std::string>(),"receipt.snapshot.session_id_cached_observation_not_control_owner");
  EXPECT_EQ(row["snapshot"]["feedback_source"].as<std::string>(),"native_mode_cache");
  EXPECT_TRUE(row["snapshot"]["stale"].as<bool>());EXPECT_TRUE(row["snapshot"]["age"].IsNull());
  EXPECT_TRUE(row["snapshot"]["mode_valid"].as<bool>());
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, UnknownCommandKeepsUnknownAndUnavailableIdentityAndSnapshot)
{
  auto c=config();PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(request()));
  massage_motion::ComplianceOperationResult receipt;
  receipt.result={false,massage_motion::ComplianceError::kControlFailed,0,"unknown enable"};
  receipt.evidence.operation="START";receipt.evidence.recovery_required=true;
  receipt.evidence.delivery=massage_motion::CommandDelivery::kUnknown;
  receipt.evidence.outcome=massage_motion::CommandOutcome::kUnknown;
  recorder.command("START",receipt);
  const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  const auto row=event_named(recorder_events(result.directory),"START");ASSERT_TRUE(row);
  EXPECT_EQ(row["command_delivery"].as<int>(),int(massage_motion::CommandDelivery::kUnknown));
  EXPECT_EQ(row["command_outcome"].as<int>(),int(massage_motion::CommandOutcome::kUnknown));
  EXPECT_TRUE(row["recovery_required"].as<bool>());
  EXPECT_TRUE(row["command_identity"]["logical_request_id"].IsNull());
  EXPECT_TRUE(row["command_identity"]["target_session_id"].IsNull());
  EXPECT_TRUE(row["force_session_id"].IsNull());EXPECT_TRUE(row["owner_after"].IsNull());
  EXPECT_EQ(row["snapshot"]["feedback_source"].as<std::string>(),"unavailable");
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, PreparationPairUsesOneBoundedSlotAndPreservesOverflowPhysicalOutcome)
{
  auto c=config();c.queue_capacity=1;auto io=std::make_shared<FaultIo>(FaultIo::BlockedWrite);
  PressTrialRecorder recorder(c,io);ASSERT_TRUE(recorder.begin(request()));io->await_block();
  PressPreparationRecord preparation;
  preparation.configuration=command_value();
  preparation.configuration->evidence.operation="CONFIGURE";
  preparation.summary=massage_motion::ComplianceResult{false,massage_motion::ComplianceError::kFeedbackUnavailable,
    0,"later wait failed",massage_motion::ComplianceStatus::kFault};
  recorder.preparation(preparation);EXPECT_TRUE(recorder.healthy());
  recorder.preparation(preparation);EXPECT_FALSE(recorder.healthy());
  io->unblock();MassageTaskResult physical;physical.contact.separated=true;
  const auto result=recorder.finalize(physical);EXPECT_FALSE(result.complete);
  const auto rows=recorder_events(result.directory);
  const auto configured=event_named(rows,"CONFIGURE");ASSERT_TRUE(configured);
  EXPECT_TRUE(configured["success"].as<bool>());
  const auto summary=event_named(rows,"PREPARE_FORCE");ASSERT_TRUE(summary);
  EXPECT_EQ(summary["record_kind"].as<std::string>(),"preparation_summary");
  EXPECT_TRUE(summary["returned"].as<bool>());EXPECT_FALSE(summary["result"]["success"].as<bool>());
  EXPECT_EQ(summary["result"]["message"].as<std::string>(),"later wait failed");
  EXPECT_TRUE(summary["configuration_receipt"]["available"].as<bool>());
  EXPECT_EQ(summary["enqueue_time_ns"].as<int64_t>(),configured["enqueue_time_ns"].as<int64_t>());
  EXPECT_FALSE(summary["command_delivery"]);EXPECT_FALSE(summary["command_outcome"]);
  EXPECT_FALSE(summary["sdk_error"]);EXPECT_FALSE(summary["owner_after"]);EXPECT_FALSE(summary["force_session_id"]);
  const auto quality=YAML::LoadFile(result.directory+"/quality.json");
  EXPECT_EQ(quality["overflow_count"].as<int>(),1);
  EXPECT_TRUE(YAML::LoadFile(result.directory+"/outcome.json")["contact"]["separated"].as<bool>());
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, MissingConfigurationReceiptIsNotInventedNotSentEvidence)
{
  auto c=config();PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(request()));
  PressPreparationRecord preparation;
  preparation.summary=massage_motion::ComplianceResult{false,massage_motion::ComplianceError::kBackendUnavailable,
    0,"before configuration",massage_motion::ComplianceStatus::kFault};
  recorder.preparation(preparation);
  const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  const auto rows=recorder_events(result.directory);EXPECT_FALSE(event_named(rows,"CONFIGURE"));
  const auto summary=event_named(rows,"PREPARE_FORCE");ASSERT_TRUE(summary);
  EXPECT_FALSE(summary["configuration_receipt"]["available"].as<bool>());
  EXPECT_EQ(summary["configuration_receipt"]["status"].as<std::string>(),"not_returned");
  EXPECT_FALSE(summary["command_delivery"]);EXPECT_FALSE(summary["sdk_error"]);
  EXPECT_EQ(summary["result"]["message"].as<std::string>(),"before configuration");
  std::filesystem::remove_all(c.root);
}
TEST(PressRecorder, ExceptionAfterConfigurationKeepsReceiptWithoutFabricatedAggregate)
{
  auto c=config();PressTrialRecorder recorder(c);ASSERT_TRUE(recorder.begin(request()));
  PressPreparationRecord preparation;preparation.configuration=command_value();
  preparation.configuration->evidence.operation="CONFIGURE";
  preparation.exception="exception after CONFIGURE";
  recorder.preparation(preparation);
  const auto result=recorder.finalize({});ASSERT_TRUE(result.complete)<<result.error;
  const auto rows=recorder_events(result.directory);EXPECT_TRUE(event_named(rows,"CONFIGURE"));
  const auto summary=event_named(rows,"PREPARE_FORCE");ASSERT_TRUE(summary);
  EXPECT_FALSE(summary["returned"].as<bool>());EXPECT_TRUE(summary["result"].IsNull());
  EXPECT_EQ(summary["exception"].as<std::string>(),"exception after CONFIGURE");
  EXPECT_FALSE(summary["command_delivery"]);EXPECT_FALSE(summary["command_outcome"]);
  EXPECT_FALSE(summary["sdk_error"]);EXPECT_FALSE(summary["owner_after"]);EXPECT_FALSE(summary["force_session_id"]);
  std::filesystem::remove_all(c.root);
}
