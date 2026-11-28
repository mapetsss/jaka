#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <future>
#include <functional>
#include <optional>
#include <thread>
#include <type_traits>
#include <vector>
#include <gtest/gtest.h>
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_jaka/jaka_native_joint_executor.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
namespace
{
struct Gate
{
  std::promise<void> entered;
  std::future<void> ready{entered.get_future()};
  std::mutex mutex;
  std::condition_variable condition;
  bool released{false};
  void wait()
  {
    entered.set_value();
    std::unique_lock<std::mutex> lock(mutex);
    condition.wait_for(lock, 5s, [&] {return released;});
  }
  void open() {std::lock_guard<std::mutex> lock(mutex); released = true; condition.notify_all();}
};

template<typename Backend>
class NativeCancellationTest : public testing::Test
{
protected:
  using Action = typename Backend::Action;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("native_cancellation_fixture");
    group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rate = node->create_service<massage_msgs::srv::GetRapidRate>("/cancel_fixture/rate",
      [this](const std::shared_ptr<massage_msgs::srv::GetRapidRate::Request>,
        std::shared_ptr<massage_msgs::srv::GetRapidRate::Response> response) {
        if (block_rate) rate_gate.wait();
        response->success = true; response->rapid_rate = rapid_value;
        response->approach_limit_valid = true;
        response->approach_linear_speed_limit_mm_s = approach_limit_mm_s;
      }, rmw_qos_profile_services_default, group);
    server = rclcpp_action::create_server<Action>(node, "/cancel_fixture/move",
      [this](const auto & uuid, auto goal) {
        {
          std::lock_guard<std::mutex> lock(identity_mutex);
          submitted_goal_ids.push_back(uuid);
          submitted_goal = goal;
        }
        ++submitted;
        if (block_goal) goal_gate.wait();
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      }, [this](auto canceled_handle) {
        {std::lock_guard<std::mutex> lock(identity_mutex);
          canceled_goal_ids.push_back(canceled_handle->get_goal_id());}
        ++cancels;
        return accept_cancel ? rclcpp_action::CancelResponse::ACCEPT :
               rclcpp_action::CancelResponse::REJECT;
      },
      [this](auto accepted) {
        std::lock_guard<std::mutex> lock(handle_mutex);
        if (track_goal_handles) tracked_goal_handles.push_back(accepted);
        handle = accepted;
      }, rcl_action_server_get_default_options(), group);
    publisher = node->create_publisher<sensor_msgs::msg::JointState>("/cancel_fixture/joints", 10);
    stop_subscription = node->create_subscription<std_msgs::msg::String>(
      "/trajectory_execution_event", 10, [this](const std_msgs::msg::String::SharedPtr event) {
        if (event->data != "stop") return;
        ++stop_events;
        std::lock_guard<std::mutex> lock(handle_mutex);
        if (!stop_acknowledge || !handle) return;
        auto result = std::make_shared<typename Action::Result>();
        if constexpr (std::is_same_v<Backend, massage_motion::MoveItTrajectoryExecutor>)
          result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
        handle->abort(result);
        handle.reset();
      });
    timer = node->create_wall_timer(5ms, [this] {
      sensor_msgs::msg::JointState joints;
      joints.header.stamp = node->now();
      joints.name = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
      joints.position.assign(6, 0.0);
      publisher->publish(joints);
      std::lock_guard<std::mutex> lock(handle_mutex);
      if (!handle) return;
      if (complete) {
        auto result = std::make_shared<typename Action::Result>();
        if constexpr (std::is_same_v<Backend, massage_motion::MoveItTrajectoryExecutor>)
          result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
        else {result->success = true; result->stop_confirmed = confirmed;}
        handle->succeed(result); handle.reset();
      } else if (handle->is_canceling() && acknowledge) {
        auto result = std::make_shared<typename Action::Result>();
        if constexpr (std::is_same_v<Backend, massage_motion::MoveItTrajectoryExecutor>)
          result->error_code.val = moveit_msgs::msg::MoveItErrorCodes::PREEMPTED;
        else result->stop_confirmed = confirmed;
        handle->canceled(result); handle.reset();
      }
    }, group);
    backend = make_backend(node);
    executor.add_node(node);
    spin = std::thread([this] {executor.spin();});
    if constexpr (!std::is_same_v<Backend, massage_motion::MoveItTrajectoryExecutor>) {
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (publisher->get_subscription_count() != 1 && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(5ms);
      ASSERT_EQ(publisher->get_subscription_count(), 1U);
    }
    // Allow a published sample to reach the sole local subscription.
    std::this_thread::sleep_for(30ms);
  }
  std::unique_ptr<Backend> make_backend(const rclcpp::Node::SharedPtr & client_node)
  {
    if constexpr (std::is_same_v<Backend, massage_jaka::JakaNativeJointExecutor>) {
      massage_jaka::JakaNativeJointExecutorConfig config;
      configure(config);
      config.ptp.timeout_margin = 0.01;
      config.ptp.duration_safety_factor = 1.0;
      return std::make_unique<Backend>(client_node, config);
    } else if constexpr (std::is_same_v<Backend, massage_motion::MoveItTrajectoryExecutor>) {
      return std::make_unique<Backend>(client_node, "/cancel_fixture/move");
    } else {
      massage_jaka::JakaNativeCartesianExecutorConfig config;
      configure(config);
      return std::make_unique<Backend>(client_node, config);
    }
  }
  template<typename Config> void configure(Config & config)
  {
    config.action_name = "/cancel_fixture/move";
    config.rapid_rate_service = "/cancel_fixture/rate";
    config.joint_state_topic = "/cancel_fixture/joints";
    config.action_server_timeout = 0.4;
    config.result_grace_period = 0.2;
  }
  void check_independent_callbacks()
  {
    backend.reset();
    // Deliberately never add this node to the fixture's executor. The backend
    // must consume service replies, fresh feedback and Action results itself.
    auto client_node = std::make_shared<rclcpp::Node>("independent_execution_client");
    backend = make_backend(client_node);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    if constexpr (!std::is_same_v<Backend, massage_motion::MoveItTrajectoryExecutor>) {
      while (publisher->get_subscription_count() != 1 &&
        std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
      ASSERT_EQ(publisher->get_subscription_count(), 1U);
      std::this_thread::sleep_for(30ms);
    }
    auto req = request(); req.timeout = 2;
    auto future = std::async(std::launch::async, [&] {return backend->execute(req);});
    bool accepted = false;
    while (std::chrono::steady_clock::now() < deadline) {
      {std::lock_guard<std::mutex> lock(handle_mutex); accepted = bool(handle);}
      if (accepted) break;
      std::this_thread::sleep_for(5ms);
    }
    EXPECT_TRUE(accepted);
    EXPECT_TRUE(backend->cancel());
    const auto result = future.get();
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kCanceled) << result.message;
    EXPECT_TRUE(result.stop_confirmed()) << result.message;
    EXPECT_EQ(submitted, 1);
    EXPECT_EQ(cancels, 1);
  }
  void TearDown() override
  {
    rate_gate.open(); goal_gate.open();
    executor.cancel();
    if (spin.joinable()) spin.join();
    executor.remove_node(node);
    backend.reset(); timer.reset(); stop_subscription.reset(); server.reset(); rate.reset(); publisher.reset();
    group.reset(); node.reset();
  }
  massage_motion::ExecutionRequest request()
  {
    // Discovery may briefly expose a stale or auxiliary node. The actionable
    // safety check is that this fixture and its expected endpoint are present.
    const auto nodes = node->get_node_names();
    const auto fixture_node = std::find(
      nodes.begin(), nodes.end(), "/native_cancellation_fixture");
    EXPECT_NE(fixture_node, nodes.end());
    EXPECT_EQ(node->count_publishers("/cancel_fixture/joints"), 1U);
    if (fixture_node == nodes.end() ||
      node->count_publishers("/cancel_fixture/joints") != 1)
      throw std::runtime_error("unexpected ROS endpoint; no Goal authorized");
    massage_motion::ExecutionRequest result;
    result.request_id = "bounded_cancel";
    result.timeout = 0.1;
    result.has_motion_semantics = true;
    result.velocity_scale = 0.1; result.acceleration_scale = 0.1;
    result.cancellation = std::make_shared<massage_motion::ExecutionCancellation>();
    result.robot_trajectory.joint_trajectory.joint_names =
      {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
    trajectory_msgs::msg::JointTrajectoryPoint start, middle, end;
    start.positions.assign(6, 0.0); start.velocities.assign(6, 0.0);
    start.accelerations.assign(6, 0.0);
    middle = start; middle.positions[0] = 0.01; middle.velocities[0] = 0.05;
    middle.accelerations[0] = 0.1; middle.time_from_start.nanosec = 200000000;
    end = start; end.positions[0] = 0.02; end.time_from_start.nanosec = 400000000;
    result.robot_trajectory.joint_trajectory.points = {start, middle, end};
    if constexpr (std::is_same_v<Backend, massage_jaka::JakaNativeJointExecutor>) {
      result.motion_type = massage_motion::MotionType::kPtp;
      result.motion_target = massage_motion::JointTarget{end.positions};
    } else {
      result.motion_type = massage_motion::MotionType::kLin;
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "world"; pose.pose.orientation.w = 1.0; pose.pose.position.y = .01;
      result.motion_target = massage_motion::PoseTarget{pose};
    }
    return result;
  }
  std::atomic_bool block_rate{false}, block_goal{false}, acknowledge{true}, complete{false}, confirmed{true};
  std::atomic_bool accept_cancel{true}, stop_acknowledge{false};
  std::atomic_int submitted{0}, cancels{0}, stop_events{0};
  double rapid_value{1.0}, approach_limit_mm_s{100.0};
  Gate rate_gate, goal_gate;
  // Test-only wire identity observations; never acquire handle_mutex here.
  std::mutex identity_mutex;
  std::vector<rclcpp_action::GoalUUID> submitted_goal_ids, canceled_goal_ids;
  std::shared_ptr<const typename Action::Goal> submitted_goal;
  std::mutex handle_mutex;
  // Opt-in ownership for the new two-Goal contract test's failure cleanup.
  std::atomic_bool track_goal_handles{false};
  std::vector<std::shared_ptr<Handle>> tracked_goal_handles;
  std::shared_ptr<Handle> handle;
  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr group;
  typename rclcpp_action::Server<Action>::SharedPtr server;
  rclcpp::Service<massage_msgs::srv::GetRapidRate>::SharedPtr rate;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr stop_subscription;
  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 4};
  std::thread spin;
  std::unique_ptr<Backend> backend;
};
using Backends = testing::Types<massage_jaka::JakaNativeJointExecutor,
    massage_jaka::JakaNativeCartesianExecutor>;
TYPED_TEST_SUITE(NativeCancellationTest, Backends);

using CartesianTimingTest = NativeCancellationTest<massage_jaka::JakaNativeCartesianExecutor>;
TEST_F(CartesianTimingTest, LimitedReturnKeepsOneRapidCompensationAndFeasibleActionWindow)
{
  backend.reset();
  massage_jaka::JakaNativeCartesianExecutorConfig config;
  configure(config);
  config.require_actual_approach_limit = true;
  backend = std::make_unique<massage_jaka::JakaNativeCartesianExecutor>(node, config);
  rapid_value = .2;
  approach_limit_mm_s = 10;
  complete = true;
  std::this_thread::sleep_for(30ms);
  for (double length_m : {.0001, .01})
  {
    auto req = request();
    req.allow_motion_time_scaling = true;
    req.desired_cartesian_speed_m_s = .05;
    req.desired_cartesian_acceleration_m_s2 = .8;
    req.cartesian_path_length_m = length_m;
    std::get<massage_motion::PoseTarget>(req.motion_target).pose.pose.position.y = length_m;
    const auto result = backend->execute(req);
    ASSERT_TRUE(result.success) << result.message;
    std::lock_guard<std::mutex> lock(identity_mutex);
    ASSERT_TRUE(submitted_goal);
    EXPECT_DOUBLE_EQ(submitted_goal->speed, 50);
    EXPECT_DOUBLE_EQ(submitted_goal->acceleration, 2000);
    const double length_mm = length_m * 1000;
    const double physical_time = length_mm <= .25 ? 2 * std::sqrt(length_mm / 400) :
                                                  length_mm / 10 + .025;
    EXPECT_NEAR(submitted_goal->timeout, physical_time + config.result_grace_period, 1e-12);
    ASSERT_FALSE(result.limiting_reasons.empty());
  }
}

TYPED_TEST(NativeCancellationTest, CancellationWithoutParentExecutor)
{
  this->check_independent_callbacks();
}

TYPED_TEST(NativeCancellationTest, CancelDuringRateReadSendsNoGoal)
{
  this->block_rate = true;
  auto request = this->request();
  auto result = std::async(std::launch::async, [&] {return this->backend->execute(request);});
  EXPECT_EQ(this->rate_gate.ready.wait_for(2s), std::future_status::ready);
  EXPECT_TRUE(this->backend->cancel());
  this->rate_gate.open();
  const auto outcome = result.get();
  EXPECT_EQ(outcome.error, massage_motion::ExecutionError::kCanceled);
  EXPECT_FALSE(outcome.stop_confirmed());
  EXPECT_EQ(outcome.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
  EXPECT_EQ(outcome.evidence.stop, massage_motion::StopEvidence::Unobserved);
  EXPECT_EQ(outcome.responsibility, massage_motion::ExecutionResponsibility::None);
  EXPECT_EQ(this->submitted, 0);
}

TYPED_TEST(NativeCancellationTest, CancelBeforeAcceptanceCancelsOnlyLateGoal)
{
  this->block_goal = true;
  auto request = this->request();
  auto result = std::async(std::launch::async, [&] {return this->backend->execute(request);});
  EXPECT_EQ(this->goal_gate.ready.wait_for(2s), std::future_status::ready);
  EXPECT_FALSE(this->backend->execute(request).stop_confirmed());
  EXPECT_TRUE(this->backend->cancel());
  EXPECT_TRUE(this->backend->cancel());
  this->goal_gate.open();
  const auto outcome = result.get();
  EXPECT_EQ(outcome.error, massage_motion::ExecutionError::kCanceled);
  EXPECT_TRUE(outcome.stop_confirmed()) << outcome.message;
  EXPECT_EQ(this->submitted, 1);
  EXPECT_EQ(this->cancels, 1);
}

TYPED_TEST(NativeCancellationTest, LostResultHasDeadlineAndBlocksNextRequest)
{
  this->acknowledge = false;
  const auto started = std::chrono::steady_clock::now();
  auto result = this->backend->execute(this->request());
  EXPECT_LT(std::chrono::steady_clock::now() - started, 4s);
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kTimeout) << result.message;
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_FALSE(this->backend->execute(this->request()).stop_confirmed());
  EXPECT_EQ(this->submitted, 1);
}

TYPED_TEST(NativeCancellationTest, CancelResultWithoutStopReadbackKeepsFence)
{
  this->confirmed = false;
  const auto result = this->backend->execute(this->request());
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_FALSE(this->backend->execute(this->request()).stop_confirmed());
  EXPECT_EQ(this->submitted, 1);
}

TYPED_TEST(NativeCancellationTest, ConfirmedCompletionAllowsAnotherRequest)
{
  this->complete = true;
  EXPECT_TRUE(this->backend->execute(this->request()).success);
  EXPECT_TRUE(this->backend->execute(this->request()).success);
  EXPECT_EQ(this->submitted, 2);
}

TYPED_TEST(NativeCancellationTest, ResponseAfterCancelDeadlineIsStillCanceled)
{
  this->block_goal = true;
  auto request = this->request();
  auto future = std::async(std::launch::async, [&] {return this->backend->execute(request);});
  EXPECT_EQ(this->goal_gate.ready.wait_for(2s), std::future_status::ready);
  EXPECT_TRUE(this->backend->cancel());
  const auto result = future.get();
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_FALSE(this->backend->execute(this->request()).stop_confirmed());
  this->goal_gate.open();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!this->cancels && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(5ms);
  EXPECT_EQ(this->cancels, 1);
  EXPECT_EQ(this->submitted, 1);
}

using MoveItCancellationTest = NativeCancellationTest<massage_motion::MoveItTrajectoryExecutor>;
TEST_F(MoveItCancellationTest, CancellationWithoutParentExecutor)
{
  check_independent_callbacks();
}
TEST_F(MoveItCancellationTest, PendingGoalCancellationIsNotLost)
{
  block_goal = true;
  auto req = request(); req.timeout = 2;
  auto future = std::async(std::launch::async, [&] {return backend->execute(req);});
  EXPECT_EQ(goal_gate.ready.wait_for(2s), std::future_status::ready);
  EXPECT_FALSE(backend->execute(req).stop_confirmed());
  EXPECT_TRUE(backend->cancel());
  goal_gate.open();
  const auto result = future.get();
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kCanceled);
  EXPECT_TRUE(result.stop_confirmed());
  EXPECT_EQ(cancels, 1);
}
TEST_F(MoveItCancellationTest, LostResultBlocksNextRequest)
{
  acknowledge = false;
  const auto result = backend->execute(request());
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kTimeout);
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_FALSE(backend->execute(request()).stop_confirmed());
  EXPECT_EQ(submitted, 1);
}
TEST_F(MoveItCancellationTest, ConfirmedCompletionAllowsAnotherRequest)
{
  complete = true;
  EXPECT_TRUE(backend->execute(request()).success);
  EXPECT_TRUE(backend->execute(request()).success);
  EXPECT_EQ(submitted, 2);
}
TEST_F(MoveItCancellationTest, StopEventAbortKeepsStopUnconfirmed)
{
  acknowledge = false;
  stop_acknowledge = true;
  auto req = request(); req.timeout = 2;
  auto future = std::async(std::launch::async, [&] {return backend->execute(req);});
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(handle_mutex);
      if (handle) break;
    }
    if (std::chrono::steady_clock::now() >= deadline) break;
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_EQ(submitted, 1);
  {std::lock_guard<std::mutex> lock(handle_mutex); ASSERT_TRUE(handle);}
  EXPECT_TRUE(backend->cancel());
  const auto result = future.get();
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kCanceled);
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_EQ(stop_events, 1);
  const auto blocked = backend->execute(request());
  EXPECT_EQ(blocked.error, massage_motion::ExecutionError::kRejected);
  EXPECT_FALSE(blocked.stop_confirmed());
  EXPECT_EQ(submitted, 1);
}
TEST_F(MoveItCancellationTest, BackendSuccessAfterRejectedCancelIsNotRewritten)
{
  accept_cancel = false;
  auto req = request(); req.timeout = 2;
  auto future = std::async(std::launch::async, [&] {return backend->execute(req);});
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(handle_mutex);
      if (handle) break;
    }
    if (std::chrono::steady_clock::now() >= deadline) break;
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_EQ(submitted, 1);
  {std::lock_guard<std::mutex> lock(handle_mutex); ASSERT_TRUE(handle);}
  EXPECT_TRUE(backend->cancel());
  complete = true;
  const auto result = future.get();
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kNone);
  EXPECT_EQ(result.status, massage_motion::ExecutionStatus::kSucceeded);
}

TEST_F(MoveItCancellationTest, IncompleteSceneNeverSubmitsAndUpdatesStatus)
{
  auto scene_responses = std::make_shared<std::atomic_int>(0);
  auto scene = node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [scene_responses](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
       std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> response) {
      response->scene.robot_state.joint_state.name = {"joint_1"};
      response->scene.robot_state.joint_state.position = {0.0};
      ++*scene_responses;
    }, rmw_qos_profile_services_default, group);
  auto probe = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  ASSERT_TRUE(probe->wait_for_service(1s));
  auto req = request(); req.timeout = 1.5;
  const auto result = backend->execute(req);
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kRejected) << result.message;
  EXPECT_GT(scene_responses->load(), 0) << result.message;
  EXPECT_NE(result.message.find("stage=start_state"), std::string::npos) << result.message;
  EXPECT_NE(result.message.find("Goal not sent"), std::string::npos) << result.message;
  // The bounded gate may end on an incomplete response or on the final RPC's
  // deadline. Neither may authorize a Goal; callback scheduling decides which
  // diagnostic is last, so a joint-specific string is not the safety outcome.
  const bool missing_joint = result.message.find("joint_2") != std::string::npos;
  const bool response_deadline =
    result.message.find("planning scene response deadline exceeded") != std::string::npos;
  EXPECT_TRUE(missing_joint || response_deadline) << result.message;
  EXPECT_EQ(submitted, 0);
  EXPECT_EQ(backend->status(), result.status);
}

TEST_F(MoveItCancellationTest, CompleteScenePassesStartGate)
{
  auto scene = node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
       std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> response) {
      response->scene.robot_state.joint_state.name =
        {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
      response->scene.robot_state.joint_state.position.assign(6, 0.0);
    }, rmw_qos_profile_services_default, group);
  auto probe = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  ASSERT_TRUE(probe->wait_for_service(1s));
  complete = true;
  auto req = request(); req.timeout = 1.5;
  const auto result = backend->execute(req);
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(submitted, 1);
  EXPECT_EQ(backend->status(), massage_motion::ExecutionStatus::kSucceeded);
}

TEST_F(MoveItCancellationTest, PreparationConsumesExecutionBudget)
{
  auto scene = node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
       std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response>) {
      std::this_thread::sleep_for(150ms);
    }, rmw_qos_profile_services_default, group);
  auto probe = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  ASSERT_TRUE(probe->wait_for_service(1s));
  auto req = request(); req.timeout = 0.05;
  const auto result = backend->execute(req);
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kTimeout) << result.message;
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_EQ(result.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
  EXPECT_EQ(result.evidence.stop, massage_motion::StopEvidence::Unobserved);
  EXPECT_EQ(submitted, 0);
}

TEST_F(MoveItCancellationTest, StopInterruptExceptionPreservesCauseAndBoundsRetries)
{
  using Lifecycle = massage_motion::ActionExecutionLifecycle<moveit_msgs::action::ExecuteTrajectory>;
  auto client = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(node, "/cancel_fixture/move");
  ASSERT_TRUE(client->wait_for_action_server(1s));
  Lifecycle lifecycle;
  auto token = std::make_shared<massage_motion::ExecutionCancellation>();
  auto operation = lifecycle.begin(token);
  moveit_msgs::action::ExecuteTrajectory::Goal goal; goal.trajectory = request().robot_trajectory;
  std::atomic_int interrupts{0};
  acknowledge = false;
  auto future = std::async(std::launch::async, [&] {
    return Lifecycle::run(operation, client, goal, 1.0, 0.2, 5.0,
      [](const auto &) {return massage_motion::ExecutionResult{};},
      [&] {++interrupts; throw std::runtime_error("injected stop publisher failure");});
  });
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (submitted == 0 && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
  EXPECT_EQ(submitted, 1);
  token->cancel();
  const auto result = future.get();
  EXPECT_FALSE(result.stop_confirmed());
  EXPECT_NE(result.message.find("injected stop publisher failure"), std::string::npos);
  EXPECT_EQ(interrupts, 3);
  EXPECT_EQ(cancels, 1);
  const auto receipt = lifecycle.request_cancel();
  EXPECT_EQ(receipt.propagation, massage_motion::CancelPropagation::Requested);
  EXPECT_EQ(receipt.error, massage_motion::ExecutionError::kNone);
}

// A1 new API contract: exercise the actual native wrapper and original ROS
// callbacks after the local wait returns, rather than a lifecycle test model.
TYPED_TEST(NativeCancellationTest, LateAcceptanceAfterTimeoutIsCanceledByIdentity)
{
  using Action = typename TestFixture::Action;
  using Lifecycle = massage_jaka::NativeActionLifecycle<Action>;
  const auto req = this->request();
  auto client = rclcpp_action::create_client<Action>(this->node, "/cancel_fixture/move");
  ASSERT_TRUE(client->wait_for_action_server(1s));
  Lifecycle lifecycle;
  const auto operation = lifecycle.begin(std::make_shared<massage_motion::ExecutionCancellation>());
  ASSERT_TRUE(operation);
  using LocalWaitOutcome = decltype(operation->local_wait_outcome);
  this->track_goal_handles = true;
  std::size_t created_goal_count = 0;
  struct Cleanup {
    std::function<void()> action;
    ~Cleanup() {
      try {action();}
      catch (const std::exception & error) {ADD_FAILURE() << "fixture Goal cleanup: " << error.what();}
      catch (...) {ADD_FAILURE() << "fixture Goal cleanup: unknown exception";}
    }
  } cleanup{[this, &created_goal_count] {
    this->goal_gate.open();
    this->acknowledge = false; this->complete = false;
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    std::size_t seen = 0; bool active = true;
    do {
      std::vector<std::shared_ptr<typename TestFixture::Handle>> owned;
      {std::lock_guard<std::mutex> lock(this->handle_mutex); owned = this->tracked_goal_handles;}
      seen = owned.size();
      for (const auto & owned_handle : owned) {
        if (!owned_handle->is_active()) continue;
        auto stopped = std::make_shared<typename Action::Result>();
        stopped->stop_confirmed = true;
        if (owned_handle->is_canceling()) owned_handle->canceled(stopped);
        else owned_handle->abort(stopped);
      }
      active = std::any_of(owned.begin(), owned.end(), [](const auto & item) {return item->is_active();});
      if (seen == created_goal_count && !active) break;
      std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);
    EXPECT_EQ(seen, created_goal_count);
    EXPECT_FALSE(active) << "all created fixture Goals must reach a terminal state";
  }};
  this->acknowledge = false;
  typename Action::Goal goal; goal.timeout = req.timeout;
  // A second live Goal on the SAME server makes cancel-all observably wrong.
  // It belongs to this fixture, not to the lifecycle operation under test.
  ++created_goal_count;
  auto sentinel_response = client->async_send_goal(goal);
  ASSERT_EQ(sentinel_response.wait_for(2s), std::future_status::ready);
  const auto sentinel_client_handle = sentinel_response.get();
  ASSERT_TRUE(sentinel_client_handle);
  std::shared_ptr<typename TestFixture::Handle> sentinel_server_handle;
  const auto sentinel_deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < sentinel_deadline) {
    {std::lock_guard<std::mutex> lock(this->handle_mutex);
      sentinel_server_handle = this->handle;}
    if (sentinel_server_handle) break;
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(sentinel_server_handle);
  this->block_goal = true;
  ++created_goal_count;
  auto future = std::async(std::launch::async, [&] {
    return Lifecycle::run(operation, client, goal, 0.05, 0.2);
  });
  EXPECT_EQ(this->goal_gate.ready.wait_for(2s), std::future_status::ready);
  const auto local = future.get();
  EXPECT_EQ(local.error, massage_motion::ExecutionError::kTimeout);
  EXPECT_EQ(local.status, massage_motion::ExecutionStatus::kTimedOut);
  EXPECT_EQ(local.evidence.submission, massage_motion::MotionSubmission::Submitted);
  EXPECT_EQ(local.evidence.stop, massage_motion::StopEvidence::Unconfirmed);
  EXPECT_EQ(local.responsibility, massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(lifecycle.execution_responsibility(), massage_motion::ExecutionResponsibility::Pending);
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    EXPECT_EQ(operation->local_wait_outcome, LocalWaitOutcome::TimedOut);
    EXPECT_FALSE(operation->backend_completion.has_value());
  }
  EXPECT_EQ(lifecycle.unresolved_operation(), operation);
  EXPECT_FALSE(lifecycle.begin(std::make_shared<massage_motion::ExecutionCancellation>()));

  this->goal_gate.open();
  const auto cancel_deadline = std::chrono::steady_clock::now() + 2s;
  while (this->cancels == 0 && std::chrono::steady_clock::now() < cancel_deadline)
    std::this_thread::sleep_for(5ms);
  EXPECT_EQ(this->submitted, 2);
  EXPECT_EQ(this->cancels, 1);
  {
    std::lock_guard<std::mutex> lock(this->identity_mutex);
    ASSERT_EQ(this->submitted_goal_ids.size(), 2U);
    ASSERT_EQ(this->canceled_goal_ids.size(), 1U);
    EXPECT_EQ(this->canceled_goal_ids.front(), this->submitted_goal_ids.back());
    EXPECT_NE(this->canceled_goal_ids.front(), sentinel_client_handle->get_goal_id());
  }
  const massage_motion::CancelRequestResult receipt = lifecycle.request_cancel();
  EXPECT_EQ(receipt.propagation, massage_motion::CancelPropagation::Requested);
  EXPECT_EQ(receipt.error, massage_motion::ExecutionError::kNone);
  EXPECT_FALSE(lifecycle.begin(std::make_shared<massage_motion::ExecutionCancellation>()));
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    EXPECT_FALSE(operation->backend_completion.has_value());
  }

  this->acknowledge = true;
  std::optional<massage_motion::ExecutionResult> backend_completion;
  const auto result_deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < result_deadline) {
    {std::lock_guard<std::mutex> lock(operation->mutex);
      backend_completion = operation->backend_completion;}
    if (backend_completion) break;
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(backend_completion.has_value());
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    EXPECT_EQ(operation->local_wait_outcome, LocalWaitOutcome::TimedOut);
    EXPECT_TRUE(operation->backend_completion.has_value());
  }
  EXPECT_EQ(backend_completion->error, massage_motion::ExecutionError::kCanceled);
  EXPECT_EQ(backend_completion->status, massage_motion::ExecutionStatus::kCanceled);
  EXPECT_EQ(backend_completion->evidence.submission, massage_motion::MotionSubmission::Submitted);
  EXPECT_EQ(backend_completion->evidence.stop, massage_motion::StopEvidence::Confirmed);
  // Later backend evidence must not rewrite the already returned timeout.
  EXPECT_EQ(local.error, massage_motion::ExecutionError::kTimeout);
  EXPECT_EQ(local.status, massage_motion::ExecutionStatus::kTimedOut);
  EXPECT_EQ(local.evidence.stop, massage_motion::StopEvidence::Unconfirmed);
  EXPECT_EQ(local.responsibility, massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(lifecycle.execution_responsibility(), massage_motion::ExecutionResponsibility::None);
  EXPECT_TRUE(lifecycle.begin(std::make_shared<massage_motion::ExecutionCancellation>()));
  EXPECT_EQ(this->submitted, 2);
  EXPECT_EQ(this->cancels, 1);
}

TYPED_TEST(NativeCancellationTest, RejectedBeforeSendHasNoObservedStop)
{
  auto req = this->request(); req.has_motion_semantics = false;
  const auto rejected = this->backend->execute(req);
  EXPECT_FALSE(rejected.success);
  EXPECT_EQ(rejected.error, massage_motion::ExecutionError::kInvalidRequest);
  EXPECT_EQ(rejected.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
  EXPECT_EQ(rejected.evidence.stop, massage_motion::StopEvidence::Unobserved);
  EXPECT_EQ(this->submitted, 0);
  EXPECT_EQ(this->cancels, 0);
  // The unsent preparation closes its own gate without inventing a physical stop.
  this->complete = true;
  const auto next = this->backend->execute(this->request());
  EXPECT_TRUE(next.success) << next.message;
  EXPECT_EQ(next.evidence.submission, massage_motion::MotionSubmission::Submitted);
  EXPECT_EQ(next.evidence.stop, massage_motion::StopEvidence::Confirmed);
  EXPECT_EQ(this->submitted, 1);
}

TEST_F(MoveItCancellationTest, InterruptFailureDoesNotOverwriteCancelReceipt)
{
  using Lifecycle = massage_motion::ActionExecutionLifecycle<moveit_msgs::action::ExecuteTrajectory>;
  auto client = rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(node, "/cancel_fixture/move");
  ASSERT_TRUE(client->wait_for_action_server(1s));
  Lifecycle lifecycle;
  const auto operation = lifecycle.begin(std::make_shared<massage_motion::ExecutionCancellation>());
  ASSERT_TRUE(operation);
  moveit_msgs::action::ExecuteTrajectory::Goal goal; goal.trajectory = request().robot_trajectory;
  acknowledge = false;
  std::atomic_int interrupts{0};
  auto future = std::async(std::launch::async, [&] {
    return Lifecycle::run(operation, client, goal, 1.0, 0.2, 5.0,
      [](const auto &) {return massage_motion::ExecutionResult{};},
      [&] {++interrupts; throw std::runtime_error("A1 independent interrupt failure");});
  });
  bool accepted = false;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline) {
    {std::lock_guard<std::mutex> lock(operation->mutex); accepted = bool(operation->handle);}
    if (accepted) break;
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(accepted);
  const massage_motion::CancelRequestResult receipt = lifecycle.request_cancel();
  EXPECT_EQ(receipt.propagation, massage_motion::CancelPropagation::Requested);
  EXPECT_EQ(receipt.error, massage_motion::ExecutionError::kNone);
  EXPECT_EQ(receipt.backend_error_code, 0);
  const auto local = future.get();
  EXPECT_EQ(local.error, massage_motion::ExecutionError::kCanceled);
  EXPECT_EQ(local.evidence.submission, massage_motion::MotionSubmission::Submitted);
  EXPECT_EQ(local.evidence.stop, massage_motion::StopEvidence::Unconfirmed);
  EXPECT_EQ(local.responsibility, massage_motion::ExecutionResponsibility::Pending);
  EXPECT_EQ(lifecycle.execution_responsibility(), massage_motion::ExecutionResponsibility::Pending);
  EXPECT_NE(local.message.find("A1 independent interrupt failure"), std::string::npos);
  EXPECT_EQ(interrupts, 3);
  EXPECT_EQ(cancels, 1);
  const massage_motion::CancelRequestResult after = lifecycle.request_cancel();
  EXPECT_EQ(after.propagation, massage_motion::CancelPropagation::Requested);
  EXPECT_EQ(after.error, massage_motion::ExecutionError::kNone);
  EXPECT_EQ(after.backend_error_code, 0);
  {
    std::lock_guard<std::mutex> lock(operation->mutex);
    EXPECT_FALSE(operation->backend_completion.has_value());
  }
  EXPECT_FALSE(lifecycle.begin(std::make_shared<massage_motion::ExecutionCancellation>()));
}

using JointRecoveryClientTest = NativeCancellationTest<massage_jaka::JakaNativeJointExecutor>;

TEST_F(JointRecoveryClientTest, TerminalUnknownRecoversOriginalOperationWithoutMotionReplay)
{
  confirmed = false;
  auto req = request(); req.timeout = 2;
  auto running = std::async(std::launch::async, [&] {return backend->execute(req);});
  std::string uuid;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (uuid.empty() && std::chrono::steady_clock::now() < deadline) {
    {std::lock_guard<std::mutex> lock(handle_mutex);
      if (handle) uuid = rclcpp_action::to_string(handle->get_goal_id());}
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_FALSE(uuid.empty()); complete = true;
  const auto terminal = running.get(); EXPECT_FALSE(terminal.stop_confirmed());
  EXPECT_FALSE(backend->execute(request()).stop_confirmed()); EXPECT_EQ(submitted, 1);
  using R = massage_msgs::srv::RecoverJointMove;
  std::atomic<int> queries{0}, recoveries{0};
  auto service = node->create_service<R>("/cancel_fixture/move/recover_stop",
    [&](const std::shared_ptr<R::Request> r, std::shared_ptr<R::Response> out) {
      EXPECT_EQ(r->goal_uuid, uuid);
      out->server_epoch = "fixture-epoch"; out->goal_uuid = uuid; out->success = true;
      if (r->query_only) ++queries;
      else {
        ++recoveries; EXPECT_EQ(r->server_epoch, "fixture-epoch");
        out->stop_confirmed = out->owner_released = true;
      }
    }, rmw_qos_profile_services_default, group);
  auto probe = node->create_client<R>("/cancel_fixture/move/recover_stop");
  ASSERT_TRUE(probe->wait_for_service(1s));
  const auto recovered = backend->recover_stop(); EXPECT_TRUE(recovered.success) << recovered.message;
  EXPECT_TRUE(recovered.stop_confirmed()); EXPECT_EQ(submitted, 1); EXPECT_EQ(cancels, 0);
  EXPECT_EQ(queries, 1); EXPECT_EQ(recoveries, 1);
  EXPECT_FALSE(backend->recover_stop().success); EXPECT_EQ(recoveries, 1);
  confirmed = true;
  EXPECT_TRUE(backend->execute(req).success); EXPECT_EQ(submitted, 2);
}

TEST_F(JointRecoveryClientTest, EpochChangeInRecoveryReplyCannotSettleOriginalOperation)
{
  confirmed = false; complete = true;
  auto req = request(); req.timeout = 2;
  EXPECT_FALSE(backend->execute(req).stop_confirmed());
  using R = massage_msgs::srv::RecoverJointMove;
  auto service = node->create_service<R>("/cancel_fixture/move/recover_stop",
    [&](const std::shared_ptr<R::Request> r, std::shared_ptr<R::Response> out) {
      out->server_epoch = r->query_only ? "old-epoch" : "new-epoch";
      out->goal_uuid = r->goal_uuid;
      out->success = out->stop_confirmed = out->owner_released = true;
    }, rmw_qos_profile_services_default, group);
  auto probe = node->create_client<R>("/cancel_fixture/move/recover_stop");
  ASSERT_TRUE(probe->wait_for_service(1s));
  EXPECT_FALSE(backend->recover_stop().stop_confirmed());
  EXPECT_FALSE(backend->execute(req).stop_confirmed()); EXPECT_EQ(submitted, 1);
  // A terminal Goal is never repeatedly canceled as an attempted recovery.
  EXPECT_TRUE(backend->cancel()); EXPECT_EQ(cancels, 0);
}

}  // namespace

int main(int argc, char ** argv)
{
  const char * domain_text = std::getenv("ROS_DOMAIN_ID");
  const char * local = std::getenv("ROS_LOCALHOST_ONLY");
  char * end = nullptr;
  const long domain = domain_text ? std::strtol(domain_text, &end, 10) : -1;
  if (!domain_text || !end || *end || domain < 1 || domain > 232 || domain == 66 ||
    !local || std::string(local) != "1") return 2;
  rclcpp::InitOptions options;
  options.set_domain_id(static_cast<size_t>(domain));
  rclcpp::init(argc, argv, options);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
