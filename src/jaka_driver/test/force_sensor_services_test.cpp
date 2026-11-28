// Test-defined SDK symbols only; no vendor library or device connection.
#include <gtest/gtest.h>
#include <json/json.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>
#include "jaka_driver/force_sensor_services.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"

using namespace std::chrono_literals;
using jaka_driver::ControlOwner;
using Trigger = std_srvs::srv::Trigger;

namespace {
struct FakeSensor {
  std::atomic<int> reads{0};
  std::atomic<int> zero_calls{0};
  std::atomic<ControlOwner> zero_owner{ControlOwner::kIdle};
  std::atomic<ControlOwner> * owner{nullptr};
  std::mutex mutex;
  std::condition_variable condition;
  bool zero_entered{false};
  bool zero_released{false};

  void release_zero() {
    {std::lock_guard<std::mutex> lock(mutex);zero_released=true;}
    condition.notify_all();
  }
} fake;

Json::Value document(const Trigger::Response & response) {
  Json::Value value;Json::CharReaderBuilder builder;std::string errors;
  std::istringstream stream(response.message);
  EXPECT_TRUE(Json::parseFromStream(builder, stream, &value, &errors)) << response.message;
  return value;
}
} // namespace

JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_torque_sensor_mode(int * mode) {
  ++fake.reads;*mode=1;return 0;
}
errno_t JAKAZuRobot::get_torque_sensor_data(int, TorqSensorData * data) {
  ++fake.reads;*data={};data->status=7;data->errorCode=0;
  data->data={0.1,0.2,0.125,0.01,0.02,0.03};return 0;
}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL * enabled) {
  ++fake.reads;*enabled=FALSE;return 0;
}
errno_t JAKAZuRobot::is_in_servomove(BOOL * enabled) {
  ++fake.reads;*enabled=FALSE;return 0;
}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL * enabled) {
  ++fake.reads;*enabled=FALSE;return 0;
}
errno_t JAKAZuRobot::get_program_state(ProgramState * state) {
  ++fake.reads;*state=PROGRAM_IDLE;return 0;
}
errno_t JAKAZuRobot::get_motion_status(MotionStatus * state) {
  ++fake.reads;*state={};state->inpos=TRUE;return 0;
}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * state) {
  ++fake.reads;*state={};state->powered_on=1;state->enabled=1;return 0;
}
errno_t JAKAZuRobot::zero_end_sensor() {
  ++fake.zero_calls;fake.zero_owner=fake.owner->load();
  std::unique_lock<std::mutex> lock(fake.mutex);
  fake.zero_entered=true;fake.condition.notify_all();
  fake.condition.wait(lock,[]{return fake.zero_released;});
  return 0;
}

class ForceSensorServicesTest : public ::testing::Test {
protected:
  JAKAZuRobot robot;
  std::atomic<bool> logged_in{true};
  std::atomic<ControlOwner> owner{ControlOwner::kIdle};
  std::mutex session_mutex;
  std::vector<int64_t> healthy_status_codes;
  std::shared_ptr<jaka_driver::DriverReadIdentity> identity{
    std::make_shared<jaka_driver::DriverReadIdentity>()};
  rclcpp::Node::SharedPtr server,client_node;
  rclcpp::CallbackGroup::SharedPtr group;
  std::vector<rclcpp::ServiceBase::SharedPtr> handles;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread executor_thread;

  void SetUp() override {
    ASSERT_NO_THROW(jaka::test::isolated_domain());
    rclcpp::init(0,nullptr);
    fake.reads=0;fake.zero_calls=0;fake.zero_owner=ControlOwner::kIdle;fake.owner=&owner;
    {std::lock_guard<std::mutex> lock(fake.mutex);fake.zero_entered=false;fake.zero_released=false;}
    server=std::make_shared<rclcpp::Node>("force_sensor_registration_test_server");
    client_node=std::make_shared<rclcpp::Node>("force_sensor_registration_test_client");
    group=jaka_driver::register_force_sensor_services(*server,
      {robot,logged_in,owner,session_mutex,healthy_status_codes,identity},handles);
    executor=std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(),3);
    executor->add_node(server);executor->add_node(client_node);
    executor_thread=std::thread([this]{executor->spin();});
    const auto deadline=std::chrono::steady_clock::now()+5s;
    while(!executor->is_spinning() && std::chrono::steady_clock::now()<deadline)
      std::this_thread::yield();
    ASSERT_TRUE(executor->is_spinning());
  }

  void TearDown() override {
    // Release even when an ASSERT/EXPECT fails; never strand the SDK-double thread.
    fake.release_zero();
    if(executor)executor->cancel();
    if(executor_thread.joinable())executor_thread.join();
    if(executor) {
      if(server)executor->remove_node(server);
      if(client_node)executor->remove_node(client_node);
    }
    handles.clear();executor.reset();group.reset();client_node.reset();server.reset();
    fake.owner=nullptr;
    if(rclcpp::ok())rclcpp::shutdown();
  }
};

TEST_F(ForceSensorServicesTest, ConcurrentZeroAndCheckAreBusyBeforeFirstZeroReturns) {
  auto first_client=client_node->create_client<Trigger>("/jaka_driver/zero_ft_sensor");
  auto second_client=client_node->create_client<Trigger>("/jaka_driver/zero_ft_sensor");
  auto check_client=client_node->create_client<Trigger>("/jaka_driver/get_ft_sensor_status");
  ASSERT_TRUE(first_client->wait_for_service(5s));
  ASSERT_TRUE(second_client->wait_for_service(5s));
  ASSERT_TRUE(check_client->wait_for_service(5s));
  const auto old_source=identity->measurement_instance_id();
  auto first=first_client->async_send_request(std::make_shared<Trigger::Request>());
  {
    std::unique_lock<std::mutex> lock(fake.mutex);
    ASSERT_TRUE(fake.condition.wait_for(lock,5s,[]{return fake.zero_entered;}));
  }
  const int reads_before_busy=fake.reads.load();
  ASSERT_EQ(fake.zero_calls.load(),1);
  EXPECT_EQ(owner.load(),ControlOwner::kConfiguration);

  auto second=second_client->async_send_request(std::make_shared<Trigger::Request>());
  auto check=check_client->async_send_request(std::make_shared<Trigger::Request>());
  const bool second_ready=second.wait_for(1s)==std::future_status::ready;
  const bool check_ready=check.wait_for(1s)==std::future_status::ready;
  EXPECT_TRUE(second_ready) << "second zero queued behind the blocking SDK call";
  EXPECT_TRUE(check_ready) << "diagnostic queued behind the blocking SDK call";
  EXPECT_EQ(first.wait_for(0s),std::future_status::timeout);
  EXPECT_EQ(fake.zero_calls.load(),1);
  EXPECT_EQ(fake.reads.load(),reads_before_busy);
  EXPECT_EQ(identity->sensor_calibration_epoch.load(),1u);
  if(second_ready) {
    const auto response=second.get();EXPECT_FALSE(response->success);
    EXPECT_EQ(document(*response)["error_code"].asString(),"BUSY");
    EXPECT_FALSE(document(*response)["zero_attempted"].asBool());
  }
  if(check_ready) {
    const auto response=check.get();EXPECT_FALSE(response->success);
    EXPECT_EQ(document(*response)["error_code"].asString(),"BUSY");
  }

  fake.release_zero();
  ASSERT_EQ(first.wait_for(5s),std::future_status::ready);
  const auto result=first.get();ASSERT_TRUE(result->success) << result->message;
  if(!second_ready) {EXPECT_EQ(second.wait_for(5s),std::future_status::ready);}
  if(!check_ready) {EXPECT_EQ(check.wait_for(5s),std::future_status::ready);}
  EXPECT_EQ(fake.zero_calls.load(),1);
  EXPECT_EQ(fake.reads.load(),reads_before_busy+3);
  EXPECT_EQ(fake.zero_owner.load(),ControlOwner::kConfiguration);
  EXPECT_EQ(owner.load(),ControlOwner::kIdle);
  EXPECT_EQ(identity->sensor_calibration_epoch.load(),1u);
  EXPECT_NE(identity->measurement_instance_id(),old_source);
  EXPECT_EQ(document(*result)["reader_instance_id_after"].asString(),identity->measurement_instance_id());
}
