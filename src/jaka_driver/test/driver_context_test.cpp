// Test-only SDK symbols below replace libjakaAPI. Never link the real SDK here.
#include <gtest/gtest.h>
#include <atomic>
#include <array>
#include <cstdint>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>
#include "jaka_driver/driver_context.hpp"
#include "massage_msgs/srv/get_rapid_rate.hpp"
#include "massage_msgs/srv/set_rapid_rate.hpp"
#include "massage_msgs/srv/set_collision.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"

using namespace std::chrono_literals;
using jaka_driver::ControlOwner;
using jaka_driver::DriverContext;

static_assert(!std::is_copy_constructible_v<DriverContext>);
static_assert(!std::is_copy_assignable_v<DriverContext>);
static_assert(!std::is_move_constructible_v<DriverContext>);
static_assert(!std::is_move_assignable_v<DriverContext>);
static_assert(std::is_same_v<decltype(&jaka_driver::register_lifecycle_services),
  void (*)(rclcpp::Node &, DriverContext &)>);
static_assert(std::is_same_v<decltype(&jaka_driver::register_configuration_services),
  void (*)(rclcpp::Node &, DriverContext &)>);

namespace
{
struct SdkCall
{
  std::string name;
  const JAKAZuRobot * robot;
  ControlOwner owner;
};
std::mutex calls_mutex;
std::vector<SdkCall> sdk_calls;
std::atomic<int> sdk_alive{0};
std::atomic<int> sdk_constructed{0};
std::atomic<int> sdk_destroyed{0};
std::atomic<int> abort_error{0};
std::atomic<int> status_read_error{0};
std::atomic<int> logout_error{0},power_off_error{0};
std::atomic<int> status_read_delay_ms{0};
std::atomic<ControlOwner> * observed_owner{nullptr};
double actual_rapid_rate = 0.5;

void record_sdk(const char * name, const JAKAZuRobot * robot)
{
  std::lock_guard<std::mutex> lock(calls_mutex);
  sdk_calls.push_back({name, robot,
    observed_owner ? observed_owner->load() : ControlOwner::kIdle});
}
std::vector<SdkCall> recorded_calls()
{
  std::lock_guard<std::mutex> lock(calls_mutex);
  return sdk_calls;
}
std::vector<std::string> recorded_names()
{
  std::vector<std::string> names;
  for (const auto & call : recorded_calls()) names.push_back(call.name);
  return names;
}

class DriverContextTest : public ::testing::Test
{
protected:
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<DriverContext> context;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread executor_thread;
  bool node_added{false};

  void SetUp() override
  {
    ASSERT_EQ(sdk_alive.load(), 0) << "a second/global SDK instance already exists";
    sdk_constructed.store(0);
    sdk_destroyed.store(0);
    abort_error.store(0); logout_error=0; power_off_error=0; status_read_error=0; status_read_delay_ms=0;
    actual_rapid_rate = 0.5;
    observed_owner = nullptr;
    {
      std::lock_guard<std::mutex> lock(calls_mutex);
      sdk_calls.clear();
    }
    node = std::make_shared<rclcpp::Node>("driver_context_contract_test");
    context = std::make_unique<DriverContext>("127.0.0.1");
    observed_owner = &context->control_owner;
    jaka_driver::register_lifecycle_services(*node, *context);
    jaka_driver::register_configuration_services(*node, *context);
    executor.add_node(node);
    node_added = true;
    executor_thread = std::thread([this] {executor.spin();});
    // cancel() before spin() starts can be lost. Complete startup before any
    // test may call stop_executor(), including partial-startup shutdown tests.
    const auto spin_deadline = std::chrono::steady_clock::now() + 5s;
    while (!executor.is_spinning()) {
      if (std::chrono::steady_clock::now() >= spin_deadline) {
        std::cerr << "D3_TEST_EXECUTOR_DID_NOT_START" << std::endl;
        std::_Exit(3);
      }
      std::this_thread::yield();
    }
  }

  void stop_executor()
  {
    executor.cancel();
    if (executor_thread.joinable()) executor_thread.join();
    if (node_added) {
      executor.remove_node(node);
      node_added = false;
    }
  }

  void TearDown() override
  {
    stop_executor();
    if (context) context->shutdown();
    observed_owner = nullptr;
    context.reset();
    node.reset();
    EXPECT_EQ(sdk_destroyed.load(), sdk_constructed.load());
    EXPECT_EQ(sdk_alive.load(), 0);
  }

  template<class Service>
  typename Service::Response::SharedPtr call(
    const char * endpoint, typename Service::Request::SharedPtr request)
  {
    auto client = node->create_client<Service>(endpoint);
    if (!client->wait_for_service(2s)) {
      ADD_FAILURE() << "service was not registered: " << endpoint;
      return {};
    }
    auto future = client->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready) {
      // A self-locked callback cannot be joined safely. Fail this isolated test
      // process instead of hanging its executor destructor or detaching a thread.
      std::cerr << "D3_SERVICE_CALLBACK_DID_NOT_RETURN endpoint=" << endpoint << std::endl;
      std::_Exit(3);
    }
    return future.get();
  }

  std_srvs::srv::Trigger::Response::SharedPtr trigger(const char * endpoint)
  {
    return call<std_srvs::srv::Trigger>(endpoint,
      std::make_shared<std_srvs::srv::Trigger::Request>());
  }
};

// Detects a second SDK object, callback state detached from the shared owner,
// missing handle ownership, or lifecycle/configuration calls using another SDK.
TEST_F(DriverContextTest, AllServicesShareOneSdkAndOwner)
{
  ASSERT_EQ(sdk_constructed.load(), 1);
  EXPECT_EQ(sdk_alive.load(), 1);
  EXPECT_TRUE(recorded_calls().empty());  // Construction/registration never logs in.
  EXPECT_FALSE(context->sdk_logged_in.load());
  EXPECT_EQ(context->control_owner.load(), ControlOwner::kIdle);
  std::set<std::string> endpoints;
  for (const auto & handle : context->service_handles) {
    ASSERT_TRUE(handle);
    EXPECT_TRUE(endpoints.insert(handle->get_service_name()).second);
  }
  for (const char * name : {"/jaka_driver/login", "/jaka_driver/disable_robot",
      "/jaka_driver/power_off", "/jaka_driver/logout",
      "/jaka_driver/get_rapid_rate", "/jaka_driver/set_collisionlevel"}) {
    EXPECT_EQ(endpoints.count(name), 1U) << name;
  }

  const auto login = trigger("/jaka_driver/login");
  ASSERT_TRUE(login);
  ASSERT_TRUE(login->success) << login->message;
  EXPECT_TRUE(context->sdk_logged_in.load());
  const auto rapid = call<massage_msgs::srv::GetRapidRate>("/jaka_driver/get_rapid_rate",
    std::make_shared<massage_msgs::srv::GetRapidRate::Request>());
  ASSERT_TRUE(rapid);
  ASSERT_TRUE(rapid->success) << rapid->message;
  EXPECT_DOUBLE_EQ(rapid->rapid_rate, 0.5);
  auto collision_request = std::make_shared<massage_msgs::srv::SetCollision::Request>();
  collision_request->is_enable = 0;
  collision_request->value = 0;
  const auto collision = call<massage_msgs::srv::SetCollision>(
    "/jaka_driver/set_collisionlevel", collision_request);
  ASSERT_TRUE(collision);
  EXPECT_EQ(collision->ret, 1);
  EXPECT_EQ(recorded_names(), (std::vector<std::string>{"login_in",
    "get_rapidrate", "set_collision_level"}));

  // The same owner visible to assembly must gate configuration and login.
  context->control_owner.store(ControlOwner::kNativeForceControl);
  const auto before_rejection = recorded_calls().size();
  const auto rejected = call<massage_msgs::srv::SetCollision>(
    "/jaka_driver/set_collisionlevel", collision_request);
  ASSERT_TRUE(rejected);
  EXPECT_EQ(rejected->ret, 0);
  context->sdk_logged_in.store(false);
  const auto rejected_login = trigger("/jaka_driver/login");
  ASSERT_TRUE(rejected_login);
  EXPECT_FALSE(rejected_login->success);
  EXPECT_EQ(recorded_calls().size(), before_rejection);
  EXPECT_EQ(context->control_owner.load(), ControlOwner::kNativeForceControl);
  EXPECT_FALSE(jaka_driver::try_acquire_control(context->control_owner, ControlOwner::kTrajectory));
  for (const auto & operation : recorded_calls()) EXPECT_EQ(operation.robot, &context->robot);
  EXPECT_EQ(sdk_constructed.load(), 1);
}

TEST_F(DriverContextTest, FailedLogoutRetainsUnknownResponsibilityAndBlocksSessionReplay)
{
 context->sdk_logged_in=true;logout_error=-3;
 auto reply=trigger("/jaka_driver/logout");ASSERT_TRUE(reply);EXPECT_FALSE(reply->success);
 EXPECT_FALSE(context->sdk_logged_in.load());EXPECT_EQ(context->control_owner.load(),ControlOwner::kPreparation);
 const auto names=recorded_names();EXPECT_EQ(names,(std::vector<std::string>{"login_out"}));
 reply=trigger("/jaka_driver/login");ASSERT_TRUE(reply);EXPECT_FALSE(reply->success);
 EXPECT_EQ(recorded_names(),names);
}
TEST_F(DriverContextTest, PowerOffReservesOwnerThroughoutSdkOperation)
{
 context->sdk_logged_in=true;
 auto result=trigger("/jaka_driver/power_off");
 ASSERT_TRUE(result);ASSERT_TRUE(result->success);
 const auto calls=recorded_calls();ASSERT_EQ(calls.size(),1U);
 EXPECT_EQ(calls[0].name,"power_off");EXPECT_EQ(calls[0].owner,ControlOwner::kPreparation);
 EXPECT_EQ(context->control_owner.load(),ControlOwner::kIdle);
}
TEST_F(DriverContextTest, FailedPowerOffKeepsUncertainResponsibilityAndRawError)
{
 context->sdk_logged_in=true;power_off_error=-3;
 auto reply=trigger("/jaka_driver/power_off");ASSERT_TRUE(reply);EXPECT_FALSE(reply->success);
 EXPECT_EQ(context->control_owner.load(),ControlOwner::kPreparation);
 EXPECT_NE(reply->message.find("-3"),std::string::npos);
 EXPECT_FALSE(jaka_driver::try_acquire_control(context->control_owner,ControlOwner::kNativeMotion));
}
TEST_F(DriverContextTest, PowerOffPreventsAcquisitionWhileWaitingForSdkMutex)
{
 context->sdk_logged_in=true;
 std::unique_lock<std::mutex> held(context->session_mutex);
 auto client=node->create_client<std_srvs::srv::Trigger>("/jaka_driver/power_off");
 ASSERT_TRUE(client->wait_for_service(2s));
 auto future=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(context->control_owner.load()==ControlOwner::kIdle && std::chrono::steady_clock::now()<deadline)
   std::this_thread::yield();
 const bool reserved=context->control_owner.load()==ControlOwner::kPreparation;
 const bool competing=jaka_driver::try_acquire_control(context->control_owner,ControlOwner::kNativeMotion);
 held.unlock();
 EXPECT_TRUE(reserved);EXPECT_FALSE(competing);
 ASSERT_EQ(future.wait_for(2s),std::future_status::ready);EXPECT_TRUE(future.get()->success);
 EXPECT_EQ(context->control_owner.load(),ControlOwner::kIdle);
}
TEST_F(DriverContextTest, CachedLoginRequiresFreshStatusAndNeverRelogsOnReadFailure)
{
 context->sdk_logged_in=true;status_read_error=-3;
 auto result=trigger("/jaka_driver/login");ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_EQ(recorded_names(),(std::vector<std::string>{"connection_read"}));
 EXPECT_TRUE(context->sdk_logged_in.load());
 EXPECT_NE(result->message.find("-3"),std::string::npos);
}
TEST_F(DriverContextTest, CachedLoginRejectsStaleConnectionRead)
{
 context->sdk_logged_in=true;status_read_delay_ms=250;
 auto result=trigger("/jaka_driver/login");ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_EQ(recorded_names(),(std::vector<std::string>{"connection_read"}));
}

// Detects an unconditional Idle reset, a shutdown SDK retry, a missing join, or
// acquisition of the SDK lock around sampler/dispatcher quiescence.
TEST_F(DriverContextTest, ShutdownFailureDoesNotReleaseOwner)
{
  const auto login = trigger("/jaka_driver/login");
  ASSERT_TRUE(login);
  ASSERT_TRUE(login->success);
  context->control_owner.store(ControlOwner::kLegacyMotion);
  context->legacy_stop_required = true;
  abort_error.store(-3);
  const auto disable = trigger("/jaka_driver/disable_robot");
  ASSERT_TRUE(disable);
  EXPECT_FALSE(disable->success);
  EXPECT_EQ(context->control_owner.load(), ControlOwner::kLegacyMotion);
  EXPECT_TRUE(context->legacy_stop_required);
  EXPECT_EQ(recorded_names(), (std::vector<std::string>{"login_in",
    "abort", "servo_off", "drag_off",
    "tool_off", "force_off", "disable", "motion_read", "servo_read", "drag_read",
    "tool_read", "force_read", "disabled_read"}));
  const auto before_shutdown = recorded_names();
  stop_executor();  // Main must remove the node before disposing service state.

  std::vector<std::weak_ptr<rclcpp::ServiceBase>> service_lifetimes;
  for (const auto & handle : context->service_handles) service_lifetimes.emplace_back(handle);
  std::atomic<bool> sampler_exited{false};
  std::atomic<bool> escape_failed_shutdown{false};
  context->feedback_thread = std::thread([&] {
    while (!context->feedback_stopping.load() && !escape_failed_shutdown.load())
      std::this_thread::yield();
    sampler_exited.store(true);
  });
  std::atomic<int> dispatched{0};
  auto work = [&](const jaka_driver::FeedbackEnvelope &, std::uint64_t) {++dispatched;};
  context->feedback_dispatcher = std::make_unique<jaka_driver::FeedbackDispatcher>(
    std::array<jaka_driver::FeedbackDispatcher::Work, 3>{work, work, work});
  context->feedback_dispatcher->submit(std::make_shared<jaka_driver::FeedbackEnvelope>());

  std::mutex finished_mutex;
  std::condition_variable finished_cv;
  bool finished = false;
  std::unique_lock<std::mutex> sdk_guard(context->session_mutex);
  std::thread shutdown_thread([&] {
    context->shutdown();
    {
      std::lock_guard<std::mutex> lock(finished_mutex);
      finished = true;
    }
    finished_cv.notify_one();
  });
  bool completed_while_sdk_locked = false;
  {
    std::unique_lock<std::mutex> lock(finished_mutex);
    completed_while_sdk_locked = finished_cv.wait_for(lock, 5s, [&] {return finished;});
  }
  // Unblock a faulty implementation before joining the test helper. The failed
  // oracle is retained; this does not turn a failed shutdown into acceptance.
  if (!completed_while_sdk_locked) escape_failed_shutdown.store(true);
  sdk_guard.unlock();
  shutdown_thread.join();
  EXPECT_TRUE(completed_while_sdk_locked) << "shutdown must quiesce without the SDK mutex";
  EXPECT_TRUE(sampler_exited.load());
  EXPECT_FALSE(context->feedback_thread.joinable());
  EXPECT_FALSE(context->feedback_dispatcher);
  EXPECT_EQ(dispatched.load(), 3);
  EXPECT_TRUE(context->service_handles.empty());
  for (const auto & handle : service_lifetimes) EXPECT_TRUE(handle.expired());
  EXPECT_EQ(context->control_owner.load(), ControlOwner::kLegacyMotion);
  EXPECT_TRUE(context->legacy_stop_required);
  EXPECT_FALSE(jaka_driver::try_acquire_control(context->control_owner, ControlOwner::kNativeMotion));
  EXPECT_EQ(recorded_names(), before_shutdown);
  context->shutdown();
  EXPECT_EQ(context->control_owner.load(), ControlOwner::kLegacyMotion);
  EXPECT_EQ(recorded_names(), before_shutdown);
}

// The old callback locks session_mutex in ScopedLegacyControl and then locks it
// again. A real service call must reach one setter/readback, not time out there.
TEST_F(DriverContextTest, SetRapidRateDoesNotReacquireSdkMutex)
{
  const auto login = trigger("/jaka_driver/login");
  ASSERT_TRUE(login);
  ASSERT_TRUE(login->success);
  {
    std::lock_guard<std::mutex> lock(calls_mutex);
    sdk_calls.clear();
  }
  auto request = std::make_shared<massage_msgs::srv::SetRapidRate::Request>();
  request->rapid_rate = 0.25;
  const auto reply = call<massage_msgs::srv::SetRapidRate>(
    "/jaka_driver/set_rapid_rate", request);
  ASSERT_TRUE(reply);
  EXPECT_TRUE(reply->success) << reply->message;
  EXPECT_EQ(reply->error_code, 0);
  EXPECT_DOUBLE_EQ(reply->actual_rapid_rate, 0.25);
  const auto operations = recorded_calls();
  ASSERT_EQ(operations.size(), 2U);
  EXPECT_EQ(operations[0].name, "set_rapidrate");
  EXPECT_EQ(operations[1].name, "get_rapidrate");
  for (const auto & operation : operations) {
    EXPECT_EQ(operation.robot, &context->robot);
    EXPECT_EQ(operation.owner, ControlOwner::kLegacyMotion);
  }
  EXPECT_EQ(context->control_owner.load(), ControlOwner::kIdle);
  EXPECT_FALSE(context->legacy_stop_required);
}
}  // namespace

JAKAZuRobot::JAKAZuRobot() {++sdk_constructed; ++sdk_alive;}
JAKAZuRobot::~JAKAZuRobot() {++sdk_destroyed; --sdk_alive;}
errno_t JAKAZuRobot::login_in(const char * ip, bool grpc)
{
  record_sdk("login_in", this);
  EXPECT_STREQ(ip, "127.0.0.1");
  EXPECT_FALSE(grpc);
  return 0;
}
errno_t JAKAZuRobot::set_status_data_update_time_interval(float milliseconds)
{
  EXPECT_FLOAT_EQ(milliseconds, 100.0F);
  record_sdk("status_interval_100", this);
  return 0;
}
errno_t JAKAZuRobot::set_block_wait_timeout(float seconds)
{
  EXPECT_FLOAT_EQ(seconds, 120.0F);
  record_sdk("block_timeout_120", this);
  return 0;
}
errno_t JAKAZuRobot::get_rapidrate(double * value)
{
  record_sdk("get_rapidrate", this);
  *value = actual_rapid_rate;
  return 0;
}
errno_t JAKAZuRobot::set_rapidrate(double value)
{
  record_sdk("set_rapidrate", this);
  EXPECT_DOUBLE_EQ(value, 0.25);
  actual_rapid_rate = value;
  return 0;
}
errno_t JAKAZuRobot::set_collision_level(int level)
{
  record_sdk("set_collision_level", this);
  EXPECT_EQ(level, 0);
  return 0;
}
errno_t JAKAZuRobot::motion_abort() {record_sdk("abort", this); return abort_error.load();}
errno_t JAKAZuRobot::servo_move_enable(BOOL enabled)
{
  EXPECT_EQ(enabled, FALSE);
  record_sdk("servo_off", this);
  return 0;
}
errno_t JAKAZuRobot::drag_mode_enable(BOOL enabled)
{
  EXPECT_EQ(enabled, FALSE);
  record_sdk("drag_off", this);
  return 0;
}
errno_t JAKAZuRobot::enable_tool_drive(int enabled)
{
  EXPECT_EQ(enabled, 0);
  record_sdk("tool_off", this);
  return 0;
}
errno_t JAKAZuRobot::disable_force_control() {record_sdk("force_off", this); return 0;}
errno_t JAKAZuRobot::disable_robot() {record_sdk("disable", this); return 0;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus * value)
{
  record_sdk("motion_read", this);
  *value = {};
  value->inpos = TRUE;
  return 0;
}
errno_t JAKAZuRobot::is_in_servomove(BOOL * value) {record_sdk("servo_read", this); *value = FALSE; return 0;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL * value) {record_sdk("drag_read", this); *value = FALSE; return 0;}
errno_t JAKAZuRobot::get_tool_drive_state(int * enabled, int * state)
{
  record_sdk("tool_read", this);
  *enabled = 0;
  *state = 0;
  return 0;
}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL * value) {record_sdk("force_read", this); *value = FALSE; return 0;}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * value)
{
  record_sdk("disabled_read", this);
  if(status_read_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(status_read_delay_ms));
  if(status_read_error)return status_read_error;
  *value = {};
  value->enabled = FALSE;
  return 0;
}

// Unselected branches must link to explicit rejecting test symbols, never the
// real SDK. Any accidental dispatch is a test failure, not a healthy stub.
#define D3_UNEXPECTED_SDK(name, signature) \
  errno_t JAKAZuRobot::name signature { \
    record_sdk("unexpected:" #name, this); \
    ADD_FAILURE() << "unexpected SDK call: " #name; \
    return -999; \
  }
errno_t JAKAZuRobot::login_out() {record_sdk("login_out",this);return logout_error;}
D3_UNEXPECTED_SDK(power_on, ())
errno_t JAKAZuRobot::power_off() {record_sdk("power_off", this);return power_off_error;}
D3_UNEXPECTED_SDK(enable_robot, ())
errno_t JAKAZuRobot::get_robot_status(RobotStatus * value) {
 record_sdk("connection_read",this);
 if(status_read_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(status_read_delay_ms));
 *value={};value->is_socket_connect=1;return status_read_error;
}
D3_UNEXPECTED_SDK(get_joint_position, (JointValue *))
D3_UNEXPECTED_SDK(get_actual_joint_position, (JointValue *))
D3_UNEXPECTED_SDK(get_tcp_position, (CartesianPose *))
D3_UNEXPECTED_SDK(get_program_state, (ProgramState *))
D3_UNEXPECTED_SDK(is_in_pos, (BOOL *))
D3_UNEXPECTED_SDK(get_user_frame_id, (int *))
D3_UNEXPECTED_SDK(get_tool_id, (int *))
D3_UNEXPECTED_SDK(get_tool_data, (int, CartesianPose *))
D3_UNEXPECTED_SDK(set_tool_id, (int))
D3_UNEXPECTED_SDK(set_tool_data, (int, const CartesianPose *, const char *))
D3_UNEXPECTED_SDK(set_user_frame_data, (int, const CartesianPose *, const char *))
D3_UNEXPECTED_SDK(set_payload, (const PayLoad *))
D3_UNEXPECTED_SDK(get_payload, (PayLoad *))
D3_UNEXPECTED_SDK(jog, (int, MoveMode, CoordType, double, double))
D3_UNEXPECTED_SDK(joint_move, (const JointValue *, MoveMode, BOOL, double, double, double, const OptionalCond *))
D3_UNEXPECTED_SDK(linear_move, (const CartesianPose *, MoveMode, BOOL, double, double, double, const OptionalCond *, double, double))
D3_UNEXPECTED_SDK(circular_move, (const CartesianPose *, const CartesianPose *, MoveMode, BOOL, double, double, double, const OptionalCond *, double, int))
D3_UNEXPECTED_SDK(servo_p, (const CartesianPose *, MoveMode, unsigned int))
D3_UNEXPECTED_SDK(servo_j, (const JointValue *, MoveMode, unsigned int))
D3_UNEXPECTED_SDK(servo_move_use_none_filter, ())
D3_UNEXPECTED_SDK(servo_move_use_joint_LPF, (double))
D3_UNEXPECTED_SDK(servo_move_use_joint_NLF, (double, double, double))
D3_UNEXPECTED_SDK(servo_speed_foresight, (int, double))
D3_UNEXPECTED_SDK(set_errorcode_file_path, (char *))
D3_UNEXPECTED_SDK(get_last_error, (ErrorCode *))
D3_UNEXPECTED_SDK(rot_matrix_to_rpy, (const RotMatrix *, Rpy *))
D3_UNEXPECTED_SDK(set_digital_output, (IOType, int, BOOL))
D3_UNEXPECTED_SDK(set_analog_output, (IOType, int, float))
D3_UNEXPECTED_SDK(get_digital_input, (IOType, int, BOOL *))
D3_UNEXPECTED_SDK(get_digital_output, (IOType, int, BOOL *))
D3_UNEXPECTED_SDK(get_analog_input, (IOType, int, float *))
D3_UNEXPECTED_SDK(get_analog_output, (IOType, int, float *))
D3_UNEXPECTED_SDK(kine_forward, (const JointValue *, CartesianPose *))
D3_UNEXPECTED_SDK(kine_inverse, (const JointValue *, const CartesianPose *, JointValue *))
D3_UNEXPECTED_SDK(get_torque_ref_point, (int *))
D3_UNEXPECTED_SDK(get_torque_sensor_data, (int, TorqSensorData *))
D3_UNEXPECTED_SDK(get_torque_sensor_mode, (int *))
D3_UNEXPECTED_SDK(zero_end_sensor, ())
D3_UNEXPECTED_SDK(set_torque_sensor_soft_limit, (FTxyz))
D3_UNEXPECTED_SDK(get_torque_sensor_soft_limit, (FTxyz *))
D3_UNEXPECTED_SDK(set_admit_ctrl_config, (int, int, double, double, int, double))
D3_UNEXPECTED_SDK(get_admit_ctrl_config, (RobotAdmitCtrl *))
D3_UNEXPECTED_SDK(set_ft_ctrl_frame, (FTFrameType))
D3_UNEXPECTED_SDK(get_ft_ctrl_frame, (FTFrameType *))
D3_UNEXPECTED_SDK(set_ft_ctrl_mode, (BOOL))
D3_UNEXPECTED_SDK(set_ft_ctrl_config, (AdmitCtrlType))
D3_UNEXPECTED_SDK(get_ft_ctrl_config, (RobotAdmitCtrl *))
D3_UNEXPECTED_SDK(enable_admittance_ctrl, (int))
D3_UNEXPECTED_SDK(set_compliant_type, (int, int))
D3_UNEXPECTED_SDK(get_compliant_type, (int *, int *))
D3_UNEXPECTED_SDK(set_compliant_speed_limit, (double, double))
D3_UNEXPECTED_SDK(get_compliant_speed_limit, (double *, double *))
D3_UNEXPECTED_SDK(set_approach_speed_limit, (double, double))
D3_UNEXPECTED_SDK(get_approach_speed_limit, (double *, double *))
D3_UNEXPECTED_SDK(set_tool_drive_config, (ToolDriveConfig))
D3_UNEXPECTED_SDK(get_tool_drive_config, (RobotToolDriveCtrl *))
D3_UNEXPECTED_SDK(set_tool_drive_frame, (FTFrameType))
D3_UNEXPECTED_SDK(get_tool_drive_frame, (FTFrameType *))
D3_UNEXPECTED_SDK(set_fusion_drive_sensitivity_level, (int))
D3_UNEXPECTED_SDK(get_fusion_drive_sensitivity_level, (int *))
D3_UNEXPECTED_SDK(set_motion_limit_warning_range, (int))
D3_UNEXPECTED_SDK(get_motion_limit_warning_range, (int *))
D3_UNEXPECTED_SDK(get_torq_sensor_tool_payload, (PayLoad *))
D3_UNEXPECTED_SDK(get_sdk_version, (char *))
#undef D3_UNEXPECTED_SDK

int main(int argc, char ** argv)
{
  rclcpp::InitOptions options;
  options.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(argc, argv, options);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
