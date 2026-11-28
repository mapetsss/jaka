// SDK symbols are supplied below. This test never links or connects a vendor SDK.
#include <gtest/gtest.h>
#include <json/json.h>
#include <limits>
#include <future>
#include <sstream>
#include <stdexcept>
#include <thread>
#include "jaka_driver/force_sensor_modules.hpp"

using namespace jaka_driver;
namespace {
struct FakeSensor {
  int mode{1}, mode_error{0}, raw_error{0}, compensated_error{0}, sensor_error{0};
  int status{7}, zero_error{0}, zero_calls{0}, read_calls{0}, state_error{0};
  int powered{1}, enabled{1};
  bool force{false}, servo{false}, drag{false}, moving{false}, paused{false};
  bool collision{false}, estop{false}, limit{false}, running{false};
  bool nonfinite{false}, throw_zero{false}, post_read_error{false};
  bool throw_raw_read{false};
  double force_z{4.0};
  std::atomic<ControlOwner> * owner{nullptr};
  ControlOwner zero_owner{ControlOwner::kIdle};
} fake;
Json::Value json(const std_srvs::srv::Trigger::Response & response) {
  Json::Value value;Json::CharReaderBuilder builder;std::string error;
  std::istringstream stream(response.message);
  EXPECT_TRUE(Json::parseFromStream(builder, stream, &value, &error)) << response.message;
  return value;
}
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_torque_sensor_mode(int * mode) {++fake.read_calls;*mode=fake.mode;return fake.mode_error;}
errno_t JAKAZuRobot::get_torque_sensor_data(int type, TorqSensorData * data) {
  if(type==2 && fake.throw_raw_read)throw std::runtime_error("raw sensor read interrupted");
  ++fake.read_calls;*data={};data->status=fake.status;data->errorCode=fake.sensor_error;
  data->data={1.0,2.0,fake.force_z,0.1,0.2,0.3};
  if(fake.nonfinite)data->data.fx=std::numeric_limits<double>::quiet_NaN();
  if(fake.zero_calls && fake.post_read_error)return -55;
  return type==2 ? fake.raw_error:fake.compensated_error;
}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL * v) {*v=fake.force;return fake.state_error;}
errno_t JAKAZuRobot::is_in_servomove(BOOL * v) {*v=fake.servo;return fake.state_error;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL * v) {*v=fake.drag;return fake.state_error;}
errno_t JAKAZuRobot::get_program_state(ProgramState * v) {*v=fake.running ? PROGRAM_RUNNING:PROGRAM_IDLE;return fake.state_error;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus * s) {
  *s={};s->inpos=!fake.moving;s->queue=fake.moving ? 1:0;s->paused=fake.paused;
  s->isInCollision=fake.collision;s->isInEstop=fake.estop;s->isOnLimit=fake.limit;
  return fake.state_error;
}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * s) {
  *s={};s->powered_on=fake.powered;s->enabled=fake.enabled;return fake.state_error;
}
errno_t JAKAZuRobot::zero_end_sensor() {
  ++fake.zero_calls;fake.zero_owner=fake.owner->load();
  if(fake.throw_zero)throw std::runtime_error("zero transport interrupted");
  if(!fake.zero_error)fake.force_z=0.125;
  return fake.zero_error;
}

class ForceSensorModulesTest: public ::testing::Test {
protected:
  JAKAZuRobot robot;
  std::atomic<bool> logged{true};
  std::atomic<ControlOwner> owner{ControlOwner::kIdle};
  std::mutex mutex;
  std::vector<int64_t> codes;
  std::shared_ptr<DriverReadIdentity> identity{std::make_shared<DriverReadIdentity>()};
  void SetUp() override {fake=FakeSensor{};fake.owner=&owner;}
  ForceSensorResources resources() {return {robot,logged,owner,mutex,codes,identity};}
};

TEST_F(ForceSensorModulesTest, DiagnosticReadsBothDataTypesButDoesNotInventHealth) {
  const auto response=check_force_sensor(resources());const auto data=json(response);
  ASSERT_TRUE(response.success) << response.message;
  EXPECT_EQ(data["health_state"].asString(),"UNKNOWN");
  EXPECT_FALSE(data["health_known"].asBool());EXPECT_TRUE(data["healthy"].isNull());
  EXPECT_TRUE(data["sensor_enabled"].asBool());EXPECT_TRUE(data["healthy_status_codes"].empty());
  EXPECT_EQ(data["original"]["data_type"].asInt(),2);
  EXPECT_EQ(data["compensated"]["data_type"].asInt(),3);
  EXPECT_EQ(data["original"]["status"].asInt(),7);
  EXPECT_DOUBLE_EQ(data["compensated"]["wrench"][2].asDouble(),4.0);
  EXPECT_EQ(fake.zero_calls,0);EXPECT_EQ(fake.read_calls,3);EXPECT_EQ(owner,ControlOwner::kIdle);
}
TEST_F(ForceSensorModulesTest, DiagnosticUsesOnlyExplicitHealthyPolicy) {
  codes={7};auto data=json(check_force_sensor(resources()));
  EXPECT_EQ(data["health_state"].asString(),"HEALTHY");EXPECT_TRUE(data["healthy"].asBool());
  fake.status=0;data=json(check_force_sensor(resources()));
  EXPECT_EQ(data["health_state"].asString(),"FAULT");EXPECT_FALSE(data["healthy"].asBool());
}
TEST_F(ForceSensorModulesTest, DocumentedEnabledStatusOneUsesExplicitInstallationPolicy) {
  codes={1};fake.status=1;
  auto response=check_force_sensor(resources());auto data=json(response);
  ASSERT_TRUE(response.success);EXPECT_TRUE(data["healthy"].asBool());
  EXPECT_EQ(data["health_state"].asString(),"HEALTHY");
  fake.sensor_error=11;data=json(check_force_sensor(resources()));
  EXPECT_EQ(data["health_state"].asString(),"FAULT");EXPECT_FALSE(data["healthy"].asBool());
  fake.sensor_error=0;fake.status=0;data=json(check_force_sensor(resources()));
  EXPECT_EQ(data["health_state"].asString(),"FAULT");EXPECT_FALSE(data["healthy"].asBool());
}
TEST_F(ForceSensorModulesTest, DiagnosticReportsDisabledAndInternalSensorError) {
  fake.mode=0;auto data=json(check_force_sensor(resources()));
  EXPECT_EQ(data["health_state"].asString(),"DISABLED");
  fake.mode=1;fake.sensor_error=12;const auto response=check_force_sensor(resources());data=json(response);
  EXPECT_TRUE(response.success);EXPECT_EQ(data["health_state"].asString(),"FAULT");
  EXPECT_EQ(data["compensated"]["error_code"].asInt(),12);EXPECT_FALSE(data["healthy"].asBool());
}
TEST_F(ForceSensorModulesTest, FailedReadIsNullAndOtherReadIsPreserved) {
  fake.raw_error=-17;const auto response=check_force_sensor(resources());const auto data=json(response);
  EXPECT_FALSE(response.success);EXPECT_EQ(data["health_state"].asString(),"READ_ERROR");
  EXPECT_FALSE(data["original"]["data_valid"].asBool());EXPECT_TRUE(data["original"]["wrench"].isNull());
  EXPECT_TRUE(data["original"]["status"].isNull());
  EXPECT_EQ(data["original"]["sdk_return"].asInt(),-17);
  EXPECT_TRUE(data["compensated"]["data_valid"].asBool());
}
TEST_F(ForceSensorModulesTest, NonfiniteAndInvalidModeAreNotSuccessfulMeasurements) {
  fake.nonfinite=true;auto response=check_force_sensor(resources());auto data=json(response);
  EXPECT_FALSE(response.success);EXPECT_TRUE(data["compensated"]["wrench"].isNull());
  fake.nonfinite=false;fake.mode=3;response=check_force_sensor(resources());data=json(response);
  EXPECT_FALSE(response.success);EXPECT_TRUE(data["sensor_enabled"].isNull());
}
TEST_F(ForceSensorModulesTest, NoSessionAndBusyOwnerDoNotCallSdk) {
  logged=false;auto response=check_force_sensor(resources());EXPECT_FALSE(response.success);
  EXPECT_EQ(json(response)["error_code"].asString(),"NOT_LOGGED_IN");
  logged=true;owner=ControlOwner::kForceDescent;
  for(bool zero:{false,true}) {
    response=zero ? zero_force_sensor(resources()):check_force_sensor(resources());
    EXPECT_FALSE(response.success);EXPECT_EQ(json(response)["error_code"].asString(),"BUSY");
  }
  EXPECT_EQ(fake.read_calls,0);EXPECT_EQ(fake.zero_calls,0);EXPECT_EQ(owner,ControlOwner::kForceDescent);
}
TEST_F(ForceSensorModulesTest, IdlePassiveReadDoesNotCauseBusyAndCannotQueueSecondOperation) {
  for(bool zero:{false,true}) {
    fake=FakeSensor{};fake.owner=&owner;
    std::promise<void> locked,release;auto resume=release.get_future();
    std::thread holder([&]{std::lock_guard<std::mutex> lock(mutex);locked.set_value();resume.wait();});
    locked.get_future().wait();
    auto first=std::async(std::launch::async,[&]{
      return zero ? zero_force_sensor(resources()):check_force_sensor(resources());
    });
    const auto expected=zero ? ControlOwner::kConfiguration:ControlOwner::kFeedbackDiagnostic;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(owner.load()!=expected && first.wait_for(std::chrono::seconds(0))!=std::future_status::ready &&
          std::chrono::steady_clock::now()<deadline)std::this_thread::yield();
    EXPECT_EQ(owner.load(),expected);
    EXPECT_EQ(first.wait_for(std::chrono::seconds(0)),std::future_status::timeout);
    if(owner.load()==expected) {
      const auto second=zero_force_sensor(resources());
      EXPECT_FALSE(second.success);EXPECT_EQ(json(second)["error_code"].asString(),"BUSY");
      EXPECT_FALSE(json(second)["zero_attempted"].asBool());
    }
    EXPECT_EQ(fake.read_calls,0);EXPECT_EQ(fake.zero_calls,0);
    release.set_value();holder.join();
    const auto response=first.get();
    EXPECT_TRUE(response.success) << response.message;
    EXPECT_EQ(fake.zero_calls,zero ? 1:0);EXPECT_EQ(owner,ControlOwner::kIdle);
  }
}
TEST_F(ForceSensorModulesTest, ReadExceptionIsReportedAndDoesNotEraseOtherRead) {
  fake.throw_raw_read=true;
  const auto response=check_force_sensor(resources());const auto data=json(response);
  EXPECT_FALSE(response.success);EXPECT_TRUE(data["original"]["sdk_return"].isNull());
  EXPECT_EQ(data["original"]["exception"].asString(),"raw sensor read interrupted");
  EXPECT_TRUE(data["compensated"]["data_valid"].asBool());EXPECT_EQ(owner,ControlOwner::kIdle);
  EXPECT_FALSE(zero_force_sensor(resources()).success);EXPECT_EQ(fake.zero_calls,0);
}
TEST_F(ForceSensorModulesTest, ZeroIsSingleDispatchWithBeforeAfterReadingsAndNewBaseline) {
  const auto old_source=identity->measurement_instance_id();
  const auto response=zero_force_sensor(resources());const auto data=json(response);
  ASSERT_TRUE(response.success) << response.message;
  EXPECT_EQ(fake.zero_calls,1);EXPECT_EQ(fake.zero_owner,ControlOwner::kConfiguration);
  EXPECT_EQ(owner,ControlOwner::kIdle);
  EXPECT_TRUE(data["zero_attempted"].asBool());EXPECT_TRUE(data["zero_command_succeeded"].asBool());
  EXPECT_TRUE(data["baseline_changed"].asBool());EXPECT_TRUE(data["task_node_restart_required"].asBool());
  EXPECT_NE(identity->measurement_instance_id(),old_source);
  EXPECT_EQ(data["reader_instance_id_before"].asString(),old_source);
  EXPECT_EQ(data["reader_instance_id_after"].asString(),identity->measurement_instance_id());
  EXPECT_DOUBLE_EQ(data["before"]["compensated"]["wrench"][2].asDouble(),4.0);
  EXPECT_DOUBLE_EQ(data["after"]["compensated"]["wrench"][2].asDouble(),0.125);
  EXPECT_EQ(data["after"]["health_state"].asString(),"UNKNOWN");
  EXPECT_FALSE(data["zero_residual_within_tolerance"].isBool());
}
TEST_F(ForceSensorModulesTest, ZeroRejectsFaultDisabledAndInvalidReadWithoutDispatch) {
  for(int failure=0;failure<5;++failure) {
    fake=FakeSensor{};fake.owner=&owner;codes.clear();
    if(failure==0)fake.sensor_error=3;
    if(failure==1){codes={0};fake.status=7;}
    if(failure==2)fake.mode=0;
    if(failure==3)fake.compensated_error=-2;
    if(failure==4)fake.nonfinite=true;
    const auto source=identity->measurement_instance_id();const auto response=zero_force_sensor(resources());
    EXPECT_FALSE(response.success) << failure;EXPECT_EQ(fake.zero_calls,0) << failure;
    EXPECT_FALSE(json(response)["zero_attempted"].asBool());EXPECT_EQ(identity->measurement_instance_id(),source);
    EXPECT_EQ(owner,ControlOwner::kIdle);
  }
}
TEST_F(ForceSensorModulesTest, ZeroPreservesIdleAndModePreconditions) {
  for(int failure=0;failure<13;++failure) {
    fake=FakeSensor{};fake.owner=&owner;
    switch(failure) {
      case 0:fake.force=true;break;case 1:fake.servo=true;break;case 2:fake.drag=true;break;
      case 3:fake.moving=true;break;case 4:fake.running=true;break;case 5:fake.powered=0;break;
      case 6:fake.enabled=0;break;case 7:fake.collision=true;break;case 8:fake.estop=true;break;
      case 9:fake.limit=true;break;case 10:fake.state_error=-8;break;case 11:fake.paused=true;break;
      case 12:fake.powered=3;break;
    }
    const auto response=zero_force_sensor(resources());EXPECT_FALSE(response.success) << failure;
    EXPECT_EQ(fake.zero_calls,0) << failure;EXPECT_EQ(owner,ControlOwner::kIdle);
  }
}
TEST_F(ForceSensorModulesTest, ZeroSdkFailureInvalidatesBaselineAndDoesNotRetry) {
  fake.zero_error=-61;const auto source=identity->measurement_instance_id();
  const auto response=zero_force_sensor(resources());const auto data=json(response);
  EXPECT_FALSE(response.success);EXPECT_EQ(data["error_code"].asString(),"ZERO_SDK_ERROR");
  EXPECT_TRUE(data["zero_attempted"].asBool());EXPECT_FALSE(data["zero_command_succeeded"].asBool());
  EXPECT_EQ(data["zero_sdk_return"].asInt(),-61);EXPECT_EQ(fake.zero_calls,1);
  EXPECT_TRUE(data["zero_outcome_unknown"].asBool());
  EXPECT_NE(identity->measurement_instance_id(),source);EXPECT_EQ(owner,ControlOwner::kIdle);
}
TEST_F(ForceSensorModulesTest, ZeroExceptionReportsUnknownOutcomeWithoutRetry) {
  fake.throw_zero=true;const auto response=zero_force_sensor(resources());const auto data=json(response);
  EXPECT_FALSE(response.success);EXPECT_EQ(data["error_code"].asString(),"ZERO_OUTCOME_UNKNOWN");
  EXPECT_TRUE(data["zero_attempted"].asBool());EXPECT_TRUE(data["zero_command_succeeded"].isNull());
  EXPECT_TRUE(data["zero_outcome_unknown"].asBool());EXPECT_EQ(fake.zero_calls,1);
  EXPECT_TRUE(data["baseline_changed"].asBool());EXPECT_EQ(owner,ControlOwner::kIdle);
}
TEST_F(ForceSensorModulesTest, PostReadFailureCannotClaimVerifiedZero) {
  fake.post_read_error=true;const auto response=zero_force_sensor(resources());const auto data=json(response);
  EXPECT_FALSE(response.success);EXPECT_EQ(data["error_code"].asString(),"POST_ZERO_READ_FAILED");
  EXPECT_TRUE(data["zero_command_succeeded"].asBool());EXPECT_EQ(fake.zero_calls,1);
  EXPECT_TRUE(data["after"]["compensated"]["wrench"].isNull());EXPECT_EQ(owner,ControlOwner::kIdle);
}
TEST_F(ForceSensorModulesTest, BaselineIdentityChangesWithoutResettingBatchSequence) {
  identity->next_batch=42;const auto before=identity->measurement_instance_id();
  identity->invalidate_sensor_calibration();
  EXPECT_NE(identity->measurement_instance_id(),before);EXPECT_EQ(identity->next_batch.load(),42u);
}
