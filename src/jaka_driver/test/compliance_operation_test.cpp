#include <gtest/gtest.h>
#include <fstream>
#include <thread>
#include <future>
#include <unistd.h>
#include "jaka_driver/compliance_operation.hpp"
using namespace jaka_driver;
#include "compliance_test_device.hpp"
using namespace compliance_test;
namespace {
class ComplianceTest:public ::testing::Test {
protected:
 Device device;std::mutex sdk;std::atomic<bool> logged{true};std::atomic<ControlOwner> owner{ControlOwner::kIdle};
 int64_t clock=1000000000;std::filesystem::path root;std::unique_ptr<ComplianceOperations> ops;
 void SetUp()override{root=std::filesystem::temp_directory_path()/("compliance-test-"+std::to_string(getpid())+"-"+std::to_string(compliance_now_ns()));reset();}
 void TearDown()override{std::filesystem::remove_all(root);}
 void reset(std::size_t cap=512){ops=std::make_unique<ComplianceOperations>(device,sdk,logged,owner,root,.1,.05,cap,[this]{return clock;});normal();}
 void normal(int code=0,bool valid=true){ControllerDiagnostic f;f.read_monotonic_ns=clock;f.valid=valid;f.controller_code=code;f.controller_text=code?"old function called":"";f.motion_state=code?4:0;f.power_state=1;f.servo_state=1;f.collision_state=0;ops->ingest(f);}
 ComplianceJson observed(const std::string & id){for(int i=0;i<6;++i){clock+=20000000;normal();}return ops->query(id);}
};
TEST_F(ComplianceTest, DurableBaselineIntentsAndFiniteObservation) {
 auto r=ops->configure(request());ASSERT_EQ(r["result"],"configuration_acknowledged_observation_pending");EXPECT_FALSE(r["success"].asBool());
 auto p=std::filesystem::path(r["journal_path"].asString());EXPECT_TRUE(std::filesystem::exists(p/"baseline.json"));EXPECT_TRUE(std::filesystem::exists(p/"intent-1-set_compliant_speed_limit.json"));EXPECT_EQ(device.writes_seen.size(),3u);
 auto final=observed(r["operation_id"].asString());EXPECT_TRUE(final["success"].asBool());EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
TEST_F(ComplianceTest, InvalidInputAndUnknownCompatibilityDoNotWrite) {
 auto bad=request();bad["compliance_type"]=3;EXPECT_EQ(ops->configure(bad)["result"],"rejected_before_write");
 bad=request();bad["approach_linear_speed_limit_mm_s"]=std::numeric_limits<double>::infinity();EXPECT_EQ(ops->configure(bad)["result"],"rejected_before_write");
 device.rejection="unverified current firmware";auto r=ops->configure(request());EXPECT_EQ(r["result"],"rejected_before_write");EXPECT_NE(r["reason"].asString().find("unverified"),std::string::npos);EXPECT_TRUE(device.writes_seen.empty());
}
TEST_F(ComplianceTest, ReadbackMismatchPreservesAdoptedValuesAndBlocksNewOperation) {
 device.mismatch=true;auto r=ops->configure(request());EXPECT_EQ(r["result"],"possibly_executed_unconfirmed");EXPECT_EQ(r["actual_configuration"]["compliance_linear_speed_limit_mm_s"],999.);
 EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);auto other=ops->configure(request());EXPECT_EQ(other["result"],"rejected_before_write");EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);
}
TEST_F(ComplianceTest, SecondWriteFailsNoRemainingSetterAndNoRollback) {
 device.fail_write=2;auto r=ops->configure(request());EXPECT_EQ(device.writes_seen.size(),2u);EXPECT_EQ(r["result"],"partial_execution");EXPECT_EQ(r["failed_step"],"set_approach_speed_limit");EXPECT_EQ(device.state["sensor_compensation"],0);
}
TEST_F(ComplianceTest, FailedGetterDoesNotInventActualZeros) {
 device.read_fail=true;auto r=ops->configure(request());EXPECT_EQ(r["result"],"possibly_executed_unconfirmed");EXPECT_FALSE(r["actual_configuration"].isMember("sensor_compensation"));
}
TEST_F(ComplianceTest, DelayedNormalFaultNormalIsRetainedAndBlocks) {
 auto r=ops->configure(request());clock+=20000000;normal();clock+=20000000;normal(983151);clock+=20000000;normal();
 auto after=observed(r["operation_id"].asString());EXPECT_EQ(after["result"],"adopted_values_with_diagnostic");EXPECT_EQ(after["diagnostics"].size(),1u);EXPECT_GT(after["observation_frames"].size(),2u);EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);
}
TEST_F(ComplianceTest, PreexistingDiagnosticIsSeparateFromNewScope) {
 normal(983151);clock+=10000000;normal();auto r=ops->configure(request());auto after=observed(r["operation_id"].asString());EXPECT_TRUE(after["success"].asBool());EXPECT_EQ(after["prior_diagnostics"].size(),1u);EXPECT_TRUE(after["diagnostics"].empty());
}
TEST_F(ComplianceTest, CoverageTimeoutAndSessionBreakNeverPass) {
 auto r=ops->configure(request());clock+=200000000;auto after=ops->query(r["operation_id"].asString());EXPECT_EQ(after["result"],"observation_incomplete");
}
TEST_F(ComplianceTest, InvalidFrameAndOverflowAreCoverageLoss) {
 reset(2);auto r=ops->configure(request());clock+=20000000;normal(0,false);auto after=observed(r["operation_id"].asString());EXPECT_EQ(after["result"],"observation_incomplete");EXPECT_TRUE(after["coverage_lost"].asBool());
}
TEST_F(ComplianceTest, SessionChangeFailsObservation) {
 auto r=ops->configure(request());ops->new_session();auto after=observed(r["operation_id"].asString());EXPECT_EQ(after["result"],"observation_incomplete");
}
TEST_F(ComplianceTest, InterruptBetweenSettersStopsWritesAndKeepsLease) {
 ops->interrupt("prior idle stop is not this new explicit operation");
 device.at_write=[this]{ops->interrupt("operator stop");};auto r=ops->configure(request());EXPECT_EQ(device.writes_seen.size(),1u);EXPECT_EQ(r["result"],"possibly_executed_unconfirmed");
}
TEST_F(ComplianceTest, SdkMutexAvailableThroughoutPendingObservation) {
 auto r=ops->configure(request());EXPECT_EQ(r["result"],"configuration_acknowledged_observation_pending");EXPECT_TRUE(sdk.try_lock());sdk.unlock();EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);
}
TEST_F(ComplianceTest, OtherOwnerAndConcurrentRejectionNeverReleaseLease) {
 owner.store(ControlOwner::kNativeForceControl);auto r=ops->configure(request());EXPECT_EQ(r["result"],"rejected_before_write");EXPECT_EQ(owner.load(),ControlOwner::kNativeForceControl);EXPECT_TRUE(device.writes_seen.empty());
}
TEST_F(ComplianceTest, JournalFailureBeforeAnyWriteProducesNoSdkWrite) {
 std::filesystem::create_directories(root.parent_path());{std::ofstream f(root);f<<"not a directory";}
 auto r=ops->configure(request());EXPECT_EQ(r["result"],"rejected_before_write");EXPECT_TRUE(device.writes_seen.empty());
}
TEST_F(ComplianceTest, JournalFailureAfterSdkCallIsUncertainNotUnexecuted) {
 device.at_write=[this]{for(auto & x:std::filesystem::directory_iterator(root))if(x.is_directory()) {auto p=x.path();std::filesystem::rename(p,p.string()+".saved");std::ofstream f(p);f<<"fault injection";break;}};
 auto r=ops->configure(request());EXPECT_EQ(device.writes_seen.size(),1u);EXPECT_EQ(r["result"],"possibly_executed_unconfirmed");EXPECT_EQ(r["writes_started"],1u);EXPECT_FALSE(r["journal_error"].asString().empty());
}
TEST_F(ComplianceTest, ExplicitSelectedRestorationAndExternalChangeRejection) {
 auto r=ops->configure(request());observed(r["operation_id"].asString());auto context=ops->read_context();
 auto restore=request();restore["sensor_compensation"]=0;restore["restore_of_operation_id"]=r["operation_id"];restore["expected_current_context"]=context;restore["selected_groups"].append("set_compliant_type");
 device.state["approach_linear_speed_limit_mm_s"]=44.;auto denied=ops->configure(restore);EXPECT_EQ(denied["result"],"rejected_before_write");EXPECT_EQ(device.writes_seen.size(),3u);
 device.state["approach_linear_speed_limit_mm_s"]=3.;auto accepted=ops->configure(restore);EXPECT_EQ(accepted["result"],"configuration_acknowledged_observation_pending");EXPECT_EQ(device.writes_seen.size(),4u);EXPECT_EQ(device.state["sensor_compensation"],0);
}
TEST_F(ComplianceTest, NonfiniteOriginalPayloadRejectsBeforeWrites) {
 device.nonfinite=true;auto r=ops->configure(request());EXPECT_EQ(r["result"],"rejected_before_write");EXPECT_TRUE(device.writes_seen.empty());
}
TEST_F(ComplianceTest, RejectedInputsAreDurableWithoutTouchingDevice) {
 auto q=request();q["compliance_type"]=99;auto r=ops->configure(q);
 EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(r["journal_path"].asString())/"identity-request.json"));
 EXPECT_TRUE(device.writes_seen.empty());
}
TEST_F(ComplianceTest, ImmediateStatusFaultOverridesPreviouslyHealthyFeedback) {
 device.status_fault=true;
 auto r=ops->configure(request());EXPECT_EQ(r["result"],"rejected_before_write");EXPECT_TRUE(device.writes_seen.empty());
}
TEST_F(ComplianceTest, PerStepMismatchStopsLaterWritesAndRecordsUnexecuted) {
 device.mismatch=true;auto r=ops->configure(request());
 EXPECT_EQ(device.writes_seen.size(),1u);EXPECT_EQ(r["unexecuted_writes"].size(),2u);
 EXPECT_EQ(r["failed_step"],"get_compliant_speed_limit");
}
TEST_F(ComplianceTest, ExplicitRecoveryFailurePreservesOriginalAndNewFailure) {
 device.fail_write=2;auto r=ops->configure(request());auto final=observed(r["operation_id"].asString());
 auto q=request();q["restore_of_operation_id"]=r["operation_id"];q["expected_current_context"]=ops->read_context();
 q["selected_groups"].append("set_compliant_type");device.fail_write=3;
 auto recovery=ops->configure(q);EXPECT_EQ(recovery["result"],"partial_execution");
 EXPECT_EQ(ops->query(r["operation_id"].asString())["failed_step"],"set_approach_speed_limit");
 EXPECT_NE(recovery["operation_id"],r["operation_id"]);EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);
}
TEST_F(ComplianceTest, RecoveryRejectedBeforeWriteKeepsOriginalBlockAndIdentityGuard) {
 device.fail_write=2;auto r=ops->configure(request());observed(r["operation_id"].asString());
 auto q=request();q["restore_of_operation_id"]=r["operation_id"];q["expected_current_context"]=ops->read_context();
 q["expected_current_context"]["identity"]["source"]="different tool or SDK";
 auto reject=ops->configure(q);EXPECT_EQ(reject["result"],"rejected_before_write");
 EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);EXPECT_EQ(device.writes_seen.size(),2u);
 q["expected_current_context"]=ops->read_context();device.fail_write=0;
 auto retry=ops->configure(q);EXPECT_EQ(retry["result"],"configuration_acknowledged_observation_pending");
}

TEST_F(ComplianceTest, FeedbackReadBeforeAckButDeliveredAfterAckDoesNotInventGap) {
 device.at_read=[this]{clock+=1000000;};
 auto r=ops->configure(request());
 ControllerDiagnostic f;f.read_monotonic_ns=clock-1000000;f.valid=true;
 f.motion_state=0;f.power_state=f.servo_state=1;f.collision_state=0;ops->ingest(f);
 EXPECT_TRUE(observed(r["operation_id"].asString())["success"].asBool());
}

TEST_F(ComplianceTest, ConcurrentRejectedCallbackCannotReleaseOrInterruptFirstLease) {
 std::promise<void> entered,release;auto resume=release.get_future().share();bool first=true;
 device.at_write=[&] {if(first){first=false;entered.set_value();resume.wait();}};
 auto running=std::async(std::launch::async,[&]{return ops->configure(request());});
 entered.get_future().wait();auto denied=ops->configure(request());
 EXPECT_EQ(denied["result"],"rejected_before_write");EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);
 release.set_value();auto response=running.get();EXPECT_EQ(response["result"],"configuration_acknowledged_observation_pending");
 EXPECT_EQ(device.writes_seen.size(),3u);
}

}
