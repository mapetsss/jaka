#include <gtest/gtest.h>

#include <atomic>
#include <algorithm>
#include <chrono>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_task/descent_driver_client.hpp"
#include "massage_task/descent_to_force_ros.hpp"

using namespace std::chrono_literals;

namespace
{
using Driver = massage_task::DescentDriverClient;
using Action = Driver::Action;
using Handle = rclcpp_action::ServerGoalHandle<Action>;

struct Planner : massage_motion::IMotionPlanner
{
  massage_motion::PlanResult plan(const massage_motion::MotionRequest &) override
  {massage_motion::PlanResult result; return result;}
};
struct Executor : massage_motion::ITrajectoryExecutor
{
  massage_motion::ExecutionResult execute(const massage_motion::ExecutionRequest &) override
  {return {};}
  massage_motion::CancelRequestResult request_cancel() override {return {};}
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return massage_motion::ExecutionResponsibility::None;}
  massage_motion::ExecutionStatus status() const override
  {return massage_motion::ExecutionStatus::kIdle;}
};

std::shared_ptr<massage_task::MotionFlow> make_flow()
{
  massage_task::MotionFlowConfig config;
  config.joint_names = {"joint_1"};
  return std::make_shared<massage_task::MotionFlow>(config, std::make_shared<Planner>(),
    std::make_shared<Executor>(), [] {massage_task::FlowObservation result; return result;});
}

struct ShutdownBeforeBridgeJoin
{
  rclcpp::Context::SharedPtr context;
  ~ShutdownBeforeBridgeJoin() {context->shutdown("bridge test cleanup");}
};

class DescentDriverClientTest : public testing::Test
{
protected:
  rclcpp::Context::SharedPtr context, driver_context;
  rclcpp::Node::SharedPtr node, driver_node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> driver_ros;
  rclcpp_action::Server<Action>::SharedPtr server;
  std::unique_ptr<Driver> client;
  std::shared_ptr<massage_motion::ExecutionCancellation> cancellation;
  std::future<Driver::Outcome> running;
  std::thread driver_worker;
  std::atomic_bool hold{false}, reject{false}, delay_admission{false};
  std::atomic_bool admission_entered{false}, stopping{false};
  std::mutex mutex;
  std::vector<std::shared_ptr<Handle>> dispatched;
  std::vector<rclcpp_action::GoalUUID> canceled;
  Action::Result receipt;

  static rclcpp::Context::SharedPtr make_context()
  {
    rclcpp::InitOptions options;
    options.set_domain_id(jaka::test::isolated_domain());
    options.auto_initialize_logging(false);
    auto result = std::make_shared<rclcpp::Context>();
    result->init(0, nullptr, options);
    return result;
  }

  void SetUp() override
  {
    context = make_context();
    driver_context = make_context();
    node = std::make_shared<rclcpp::Node>("shared_descent_client_test",
      rclcpp::NodeOptions().context(context));
    driver_node = std::make_shared<rclcpp::Node>("fake_descent_driver",
      rclcpp::NodeOptions().context(driver_context));
    rclcpp::ExecutorOptions options;
    options.context = driver_context;
    driver_ros = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    driver_ros->add_node(driver_node);
    receipt.success = receipt.target_reached = receipt.stop_confirmed =
      receipt.actual_pose_valid = true;
    receipt.actual_pose.header.frame_id = "measured_base";
    receipt.actual_pose.header.stamp.sec = 123;
    receipt.actual_pose.pose.position.x = .123;
    receipt.actual_pose.pose.position.z = .345;
    receipt.actual_pose.pose.orientation.w = 1;
    receipt.initial_force_n = 1.25;
    receipt.observed_force_n = 7.375;
    receipt.peak_force_n = 7.625;
    receipt.travel_mm = 2.75;
    receipt.elapsed_s = .42;
    receipt.initial_pose_valid = true;
    receipt.initial_pose = receipt.actual_pose;
    receipt.initial_pose.pose.position.z = .4;
    receipt.observation_source = "fake_driver_reads";
    receipt.initial_batch_id = 7;
    receipt.actual_batch_id = 8;
    receipt.tool_id = 2;
    receipt.user_frame_id = 0;
    receipt.tool_tcp_mm_rad[2] = 10;
    receipt.force_frame = receipt.torque_reference = 0;
    create_server();
    driver_worker = std::thread([this] {
      while (!stopping.load() && rclcpp::ok(driver_context)) driver_ros->spin_once(20ms);
    });
    client = std::make_unique<Driver>(node);
    cancellation = std::make_shared<massage_motion::ExecutionCancellation>();
  }

  void create_server()
  {
    server = rclcpp_action::create_server<Action>(driver_node, "/jaka_driver/descend_to_force",
      [this](const auto &, auto) {
        admission_entered.store(true);
        while (delay_admission.load() && !stopping.load()) std::this_thread::sleep_for(1ms);
        return reject.load() ? rclcpp_action::GoalResponse::REJECT :
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<Handle> goal) {
        std::lock_guard<std::mutex> lock(mutex);
        canceled.push_back(goal->get_goal_id());
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<Handle> goal) {
        Action::Result result;
        {
          std::lock_guard<std::mutex> lock(mutex);
          dispatched.push_back(goal);
          result = receipt;
        }
        if (!hold.load()) goal->succeed(std::make_shared<Action::Result>(result));
      });
  }

  void start(double target = 7.375, Driver::Feedback feedback = {})
  {
    running = std::async(std::launch::async,
      [this, target, feedback] {return client->run(target, cancellation, feedback);});
  }

  template<class Predicate>
  static bool until(Predicate predicate, std::chrono::milliseconds timeout = 3s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
    }
    return predicate();
  }

  std::vector<std::shared_ptr<Handle>> goals()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return dispatched;
  }

  std::vector<rclcpp_action::GoalUUID> cancel_ids()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return canceled;
  }

  void destroy_driver_endpoint()
  {
    const std::weak_ptr<rclcpp_action::Server<Action>> endpoint = server;
    stopping.store(true);
    driver_ros->cancel();
    if (driver_worker.joinable()) driver_worker.join();
    // Executor wait-set snapshots can retain a server after its external shared
    // pointer resets. Destroy that executor too to model a truly lost endpoint.
    driver_ros->remove_node(driver_node);
    driver_ros.reset();
    server.reset();
    EXPECT_TRUE(endpoint.expired());
  }

  void TearDown() override
  {
    // Closing only the client context releases a pending run even after a fatal assertion.
    context->shutdown("test cleanup");
    delay_admission.store(false);
    if (running.valid()) {
      EXPECT_EQ(running.wait_for(2s), std::future_status::ready);
      if (running.wait_for(0ms) == std::future_status::ready) running.get();
    }
    client.reset();
    stopping.store(true);
    if (driver_ros) driver_ros->cancel();
    if (driver_worker.joinable()) driver_worker.join();
    for (const auto & goal : goals()) {
      if (!goal->is_active()) continue;
      auto result = std::make_shared<Action::Result>(receipt);
      if (goal->is_canceling()) goal->canceled(result); else goal->abort(result);
    }
    if (driver_ros) driver_ros->remove_node(driver_node);
    dispatched.clear();
    server.reset();
    driver_node.reset();
    driver_ros.reset();
    node.reset();
    driver_context->shutdown("test cleanup");
  }
};

TEST_F(DescentDriverClientTest, ForwardsOnlyTargetAndCopiesMeasuredReceiptWithoutParentExecutor)
{
  start();
  ASSERT_EQ(running.wait_for(3s), std::future_status::ready);
  const auto outcome = running.get();
  ASSERT_EQ(goals().size(), 1U);
  EXPECT_DOUBLE_EQ(goals().front()->get_goal()->target_force_n, 7.375);
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.command_outcome_unknown);
  EXPECT_EQ(outcome.result, receipt);
}

TEST_F(DescentDriverClientTest, ReportsFeedbackWhileRunning)
{
  hold.store(true);
  std::promise<Action::Feedback> observed;
  start(7.375, [&observed](const Action::Feedback & value) {observed.set_value(value);});
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->phase = "DESCENDING";
  feedback->force_n = 3.125;
  feedback->speed_mm_s = 2.5;
  feedback->travel_mm = 1.25;
  goals().front()->publish_feedback(feedback);
  auto received = observed.get_future();
  ASSERT_EQ(received.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(received.get(), *feedback);
  goals().front()->succeed(std::make_shared<Action::Result>(receipt));
  ASSERT_EQ(running.wait_for(2s), std::future_status::ready);
  EXPECT_TRUE(running.get().result.success);
}

TEST_F(DescentDriverClientTest, CancellationBeforeDispatchNeverSendsGoal)
{
  cancellation->cancel();
  start();
  ASSERT_EQ(running.wait_for(1s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_FALSE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.command_outcome_unknown);
  EXPECT_FALSE(outcome.result.recovery_required);
  EXPECT_EQ(outcome.result.error_code, "CANCELED");
  EXPECT_TRUE(goals().empty());
}

TEST_F(DescentDriverClientTest, InvalidForceNeverDispatches)
{
  start(std::numeric_limits<double>::quiet_NaN());
  ASSERT_EQ(running.wait_for(1s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_FALSE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.command_outcome_unknown);
  EXPECT_FALSE(outcome.result.recovery_required);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_TRUE(goals().empty());
}

TEST_F(DescentDriverClientTest, DriverRejectionIsKnownAndNeedsNoRecovery)
{
  reject.store(true);
  start();
  ASSERT_EQ(running.wait_for(3s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_FALSE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.command_outcome_unknown);
  EXPECT_FALSE(outcome.result.recovery_required);
  EXPECT_EQ(outcome.result.error_code, "DRIVER_REJECTED");
  EXPECT_TRUE(goals().empty());
}

TEST_F(DescentDriverClientTest, CancelTargetsOnlyOwnHandleAndWaitsForStoppedReceipt)
{
  hold.store(true);
  // A second real client establishes an unrelated driver goal in the same test domain.
  auto direct = rclcpp_action::create_client<Action>(driver_node, "/jaka_driver/descend_to_force");
  ASSERT_TRUE(direct->wait_for_action_server(2s));
  Action::Goal goal;
  goal.target_force_n = 4.0;
  auto unrelated = direct->async_send_goal(goal);
  ASSERT_EQ(unrelated.wait_for(2s), std::future_status::ready);
  ASSERT_TRUE(unrelated.get());
  start(6.25);
  ASSERT_TRUE(until([this] {return goals().size() == 2U;}));
  cancellation->cancel();
  ASSERT_TRUE(until([this] {return cancel_ids().size() == 1U;}));
  EXPECT_EQ(cancel_ids().front(), goals()[1]->get_goal_id());
  EXPECT_NE(cancel_ids().front(), unrelated.get()->get_goal_id());
  EXPECT_FALSE(goals().front()->is_canceling());
  EXPECT_EQ(running.wait_for(100ms), std::future_status::timeout);
  auto stopped = std::make_shared<Action::Result>(receipt);
  stopped->success = stopped->target_reached = false;
  stopped->error_code = "CANCELED";
  goals()[1]->canceled(stopped);
  ASSERT_EQ(running.wait_for(2s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.command_outcome_unknown);
  EXPECT_EQ(outcome.result, *stopped);
}

TEST_F(DescentDriverClientTest, DiscoveryWaitDoesNotBecomeExecutionDeadline)
{
  hold.store(true);
  start();
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  EXPECT_EQ(running.wait_for(5200ms), std::future_status::timeout);
  EXPECT_TRUE(cancel_ids().empty());
  goals().front()->succeed(std::make_shared<Action::Result>(receipt));
  ASSERT_EQ(running.wait_for(2s), std::future_status::ready);
  EXPECT_TRUE(running.get().result.success);
}

TEST_F(DescentDriverClientTest, InvalidSuccessReceiptRetainsRecoveryResponsibility)
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    receipt.stop_confirmed = false;
  }
  start();
  ASSERT_EQ(running.wait_for(3s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_TRUE(outcome.result.recovery_required);
  EXPECT_EQ(outcome.result.error_code, "DRIVER_RECEIPT_INVALID");
}

TEST_F(DescentDriverClientTest, SuccessClaimWithRecoveryResponsibilityIsInvalid)
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    receipt.recovery_required = true;
  }
  start();
  ASSERT_EQ(running.wait_for(3s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_TRUE(outcome.result.recovery_required);
  EXPECT_EQ(outcome.result.error_code, "DRIVER_RECEIPT_INVALID");
}

TEST_F(DescentDriverClientTest, ContextShutdownDuringAdmissionReturnsUnknownWithoutResend)
{
  delay_admission.store(true);
  start();
  ASSERT_TRUE(until([this] {return admission_entered.load();}));
  context->shutdown("pending admission test");
  ASSERT_EQ(running.wait_for(2s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_FALSE(outcome.driver_accepted);
  EXPECT_TRUE(outcome.command_outcome_unknown);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_TRUE(outcome.result.recovery_required);
  EXPECT_EQ(outcome.result.error_code, "DRIVER_OUTCOME_UNKNOWN");
  delay_admission.store(false);
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  EXPECT_EQ(goals().size(), 1U);
}

TEST_F(DescentDriverClientTest, ContextShutdownAfterAcceptanceReturnsUnknown)
{
  hold.store(true);
  start();
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  // Wait for a client feedback receipt to establish that its accepted handle is known.
  std::this_thread::sleep_for(50ms);
  context->shutdown("accepted execution test");
  ASSERT_EQ(running.wait_for(2s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_TRUE(outcome.command_outcome_unknown);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_TRUE(outcome.result.recovery_required);
}

TEST_F(DescentDriverClientTest, LostAcceptedDriverReturnsUnknownWithoutResend)
{
  hold.store(true);
  start();
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  std::this_thread::sleep_for(50ms);
  // Destroy only the fake endpoint; the pending goal deliberately has no final receipt.
  destroy_driver_endpoint();
  ASSERT_EQ(running.wait_for(3s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_TRUE(outcome.command_outcome_unknown);
  EXPECT_TRUE(outcome.result.recovery_required);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_EQ(goals().size(), 1U);
}

TEST_F(DescentDriverClientTest, UnknownGoalResultAfterDriverRestartRetainsResponsibility)
{
  // A restarted endpoint can answer GetResult with STATUS_UNKNOWN for an old
  // accepted UUID. Exercise that real wire response rather than a terminal abort.
  stopping.store(true);
  driver_ros->cancel();
  driver_worker.join();
  server.reset();
  using SendGoal = Action::Impl::SendGoalService;
  using GetResult = Action::Impl::GetResultService;
  using CancelGoal = Action::Impl::CancelGoalService;
  std::atomic_int requests{0};
  auto goal_service = driver_node->create_service<SendGoal>(
    "/jaka_driver/descend_to_force/_action/send_goal",
    [&requests](std::shared_ptr<SendGoal::Request>, std::shared_ptr<SendGoal::Response> response) {
      ++requests;
      response->accepted = true;
    });
  auto result_service = driver_node->create_service<GetResult>(
    "/jaka_driver/descend_to_force/_action/get_result",
    [witness = receipt](std::shared_ptr<GetResult::Request>, std::shared_ptr<GetResult::Response> response) {
      response->status = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
      response->result = witness;
    });
  auto cancel_service = driver_node->create_service<CancelGoal>(
    "/jaka_driver/descend_to_force/_action/cancel_goal",
    [](std::shared_ptr<CancelGoal::Request>, std::shared_ptr<CancelGoal::Response>) {});
  auto feedback_publisher = driver_node->create_publisher<Action::Impl::FeedbackMessage>(
    "/jaka_driver/descend_to_force/_action/feedback", 10);
  auto status_publisher = driver_node->create_publisher<Action::Impl::GoalStatusMessage>(
    "/jaka_driver/descend_to_force/_action/status", rclcpp::QoS(1).transient_local());
  stopping.store(false);
  driver_worker = std::thread([this] {
    while (!stopping.load() && rclcpp::ok(driver_context)) driver_ros->spin_once(20ms);
  });
  auto probe = rclcpp_action::create_client<Action>(node, "/jaka_driver/descend_to_force");
  ASSERT_TRUE(probe->wait_for_action_server(2s));
  start();
  ASSERT_EQ(running.wait_for(3s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_TRUE(outcome.command_outcome_unknown);
  EXPECT_TRUE(outcome.result.recovery_required);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_FALSE(outcome.result.target_reached);
  EXPECT_FALSE(outcome.result.stop_confirmed);
  EXPECT_FALSE(outcome.result.actual_pose_valid);
  EXPECT_EQ(outcome.result.actual_pose, Action::Result().actual_pose);
  EXPECT_EQ(outcome.result.actual_batch_id, 0U);
  EXPECT_FALSE(outcome.result.initial_pose_valid);
  EXPECT_EQ(outcome.result.error_code, "DRIVER_OUTCOME_UNKNOWN");
  EXPECT_EQ(requests.load(), 1);
  stopping.store(true);
  driver_ros->cancel();
  driver_worker.join();
}

TEST_F(DescentDriverClientTest, PendingAdmissionCancellationUsesOnlyItsKnownUuid)
{
  stopping.store(true);
  driver_ros->cancel();
  driver_worker.join();
  server.reset();
  using SendGoal = Action::Impl::SendGoalService;
  using GetResult = Action::Impl::GetResultService;
  using CancelGoal = Action::Impl::CancelGoalService;
  std::shared_ptr<rmw_request_id_t> pending_header;
  rclcpp_action::GoalUUID received_uuid{};
  std::vector<CancelGoal::Request> cancel_requests;
  std::atomic_int requests{0};
  auto stopped = receipt;
  stopped.success = stopped.target_reached = false;
  stopped.error_code = "CANCELED";
  auto goal_service = driver_node->create_service<SendGoal>(
    "/jaka_driver/descend_to_force/_action/send_goal",
    [&](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<SendGoal::Request> request) {
      // Defer only the reply: this fake driver has admitted the UUID and remains
      // responsive to CancelGoal while the client has no accepted handle yet.
      {
        std::lock_guard<std::mutex> lock(mutex);
        pending_header = header;
        received_uuid = request->goal_id.uuid;
      }
      ++requests;
      admission_entered.store(true);
    });
  auto result_service = driver_node->create_service<GetResult>(
    "/jaka_driver/descend_to_force/_action/get_result",
    [stopped](std::shared_ptr<GetResult::Request>, std::shared_ptr<GetResult::Response> response) {
      response->status = action_msgs::msg::GoalStatus::STATUS_CANCELED;
      response->result = stopped;
    });
  auto cancel_service = driver_node->create_service<CancelGoal>(
    "/jaka_driver/descend_to_force/_action/cancel_goal",
    [&](std::shared_ptr<CancelGoal::Request> request, std::shared_ptr<CancelGoal::Response> response) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        cancel_requests.push_back(*request);
      }
      response->return_code = CancelGoal::Response::ERROR_NONE;
      response->goals_canceling.push_back(request->goal_info);
    });
  auto feedback_publisher = driver_node->create_publisher<Action::Impl::FeedbackMessage>(
    "/jaka_driver/descend_to_force/_action/feedback", 10);
  auto status_publisher = driver_node->create_publisher<Action::Impl::GoalStatusMessage>(
    "/jaka_driver/descend_to_force/_action/status", rclcpp::QoS(1).transient_local());
  stopping.store(false);
  driver_worker = std::thread([this] {
    while (!stopping.load() && rclcpp::ok(driver_context)) driver_ros->spin_once(20ms);
  });
  auto probe = rclcpp_action::create_client<Action>(node, "/jaka_driver/descend_to_force");
  ASSERT_TRUE(probe->wait_for_action_server(2s));
  start();
  ASSERT_TRUE(until([this] {return admission_entered.load();}));
  cancellation->cancel();
  ASSERT_TRUE(until([&] {
    std::lock_guard<std::mutex> lock(mutex);
    return !cancel_requests.empty();
  }, 500ms));
  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_TRUE(std::any_of(received_uuid.begin(), received_uuid.end(), [](auto b) {return b != 0;}));
    for (const auto & request : cancel_requests) {
      EXPECT_EQ(request.goal_info.goal_id.uuid, received_uuid);
      EXPECT_EQ(request.goal_info.stamp.sec, 0);
      EXPECT_EQ(request.goal_info.stamp.nanosec, 0U);
    }
  }
  // The accept response stays lost. Its known UUID still permits the client to
  // retrieve the real canceled/stopped terminal receipt.
  ASSERT_TRUE(pending_header);
  ASSERT_EQ(running.wait_for(2s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_FALSE(outcome.command_outcome_unknown);
  EXPECT_EQ(outcome.result, stopped);
  EXPECT_EQ(requests.load(), 1);
  stopping.store(true);
  driver_ros->cancel();
  driver_worker.join();
}

TEST_F(DescentDriverClientTest, CancellationWithoutTerminalReceiptReturnsUnknownAndRequiresRecovery)
{
  hold.store(true);
  start();
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  cancellation->cancel();
  ASSERT_TRUE(until([this] {return cancel_ids().size() == 1U;}));
  ASSERT_EQ(running.wait_for(6s), std::future_status::ready);
  const auto outcome = running.get();
  EXPECT_TRUE(outcome.driver_accepted);
  EXPECT_TRUE(outcome.command_outcome_unknown);
  EXPECT_TRUE(outcome.result.recovery_required);
  EXPECT_FALSE(outcome.result.stop_confirmed);
  EXPECT_FALSE(outcome.result.success);
  EXPECT_EQ(outcome.result.error_code, "DRIVER_OUTCOME_UNKNOWN");
}

TEST_F(DescentDriverClientTest, BridgeCompletionReceivesRequestedForceWhileMotionFlowIsOwned)
{
  auto flow = make_flow();
  std::shared_ptr<Driver> shared_driver(std::move(client));
  std::atomic_int completions{0};
  double completed_target = 0;
  Action::Result completed_result;
  bool owned_during_completion = false;
  massage_task::DescentToForceRos bridge(node, flow, {}, shared_driver,
    [&](double target, const Action::Result & result) {
      owned_during_completion = std::async(std::launch::async,
        [&flow] {return !flow->acquire();}).get();
      completed_target = target;
      completed_result = result;
      ++completions;
    });
  ShutdownBeforeBridgeJoin shutdown{context};
  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::SingleThreadedExecutor public_ros(options);
  public_ros.add_node(node);
  auto public_client = rclcpp_action::create_client<Action>(node, "/massage_task/descend_to_force");
  ASSERT_TRUE(public_client->wait_for_action_server(2s));
  Action::Goal goal;
  goal.target_force_n = 6.25;
  auto accepted = public_client->async_send_goal(goal);
  ASSERT_EQ(public_ros.spin_until_future_complete(accepted, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(accepted.get());
  auto finished = public_client->async_get_result(accepted.get());
  ASSERT_EQ(public_ros.spin_until_future_complete(finished, 3s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(completions.load(), 1);
  EXPECT_DOUBLE_EQ(completed_target, 6.25);
  EXPECT_EQ(completed_result, receipt);
  EXPECT_TRUE(owned_during_completion);
  EXPECT_TRUE(flow->acquire());
}

TEST_F(DescentDriverClientTest, BridgeNonstandardPreflightFailureDoesNotTerminateWorker)
{
  auto flow = make_flow();
  std::shared_ptr<Driver> shared_driver(std::move(client));
  massage_task::DescentToForceRos bridge(node, flow, [] {throw 42;}, shared_driver);
  ShutdownBeforeBridgeJoin shutdown{context};
  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::SingleThreadedExecutor public_ros(options);
  public_ros.add_node(node);
  auto public_client = rclcpp_action::create_client<Action>(node, "/massage_task/descend_to_force");
  ASSERT_TRUE(public_client->wait_for_action_server(2s));
  Action::Goal goal;
  goal.target_force_n = 6.25;
  auto accepted = public_client->async_send_goal(goal);
  ASSERT_EQ(public_ros.spin_until_future_complete(accepted, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(accepted.get());
  auto finished = public_client->async_get_result(accepted.get());
  ASSERT_EQ(public_ros.spin_until_future_complete(finished, 3s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(finished.get().result->success);
  EXPECT_EQ(finished.get().result->error_code, "DESCENT_BRIDGE_EXCEPTION");
  EXPECT_FALSE(finished.get().result->recovery_required);
  EXPECT_FALSE(finished.get().result->stop_confirmed);
  EXPECT_FALSE(finished.get().result->actual_pose_valid);
  EXPECT_TRUE(goals().empty());
  EXPECT_FALSE(flow->blocked());
}

TEST_F(DescentDriverClientTest, BridgeNonstandardCompletionFailurePreservesConfirmedStopEvidence)
{
  auto flow = make_flow();
  std::shared_ptr<Driver> shared_driver(std::move(client));
  massage_task::DescentToForceRos bridge(node, flow, {}, shared_driver,
    [](double, const Action::Result &) {throw 42;});
  ShutdownBeforeBridgeJoin shutdown{context};
  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::SingleThreadedExecutor public_ros(options);
  public_ros.add_node(node);
  auto public_client = rclcpp_action::create_client<Action>(node, "/massage_task/descend_to_force");
  ASSERT_TRUE(public_client->wait_for_action_server(2s));
  Action::Goal goal;
  goal.target_force_n = 6.25;
  auto accepted = public_client->async_send_goal(goal);
  ASSERT_EQ(public_ros.spin_until_future_complete(accepted, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(accepted.get());
  auto finished = public_client->async_get_result(accepted.get());
  ASSERT_EQ(public_ros.spin_until_future_complete(finished, 3s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(finished.get().result->success);
  EXPECT_EQ(finished.get().result->error_code, "DESCENT_BRIDGE_EXCEPTION");
  EXPECT_TRUE(finished.get().result->stop_confirmed);
  EXPECT_TRUE(finished.get().result->actual_pose_valid);
  EXPECT_EQ(finished.get().result->actual_pose, receipt.actual_pose);
  EXPECT_FALSE(finished.get().result->recovery_required);
  EXPECT_FALSE(flow->blocked());
}

TEST_F(DescentDriverClientTest, BridgeInvalidSuccessBlocksMotionFlowAndSkipsCompletion)
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    receipt.actual_pose_valid = false;
  }
  auto flow = make_flow();
  std::shared_ptr<Driver> shared_driver(std::move(client));
  std::atomic_int completions{0};
  massage_task::DescentToForceRos bridge(node, flow, {}, shared_driver,
    [&](double, const Action::Result &) {++completions;});
  ShutdownBeforeBridgeJoin shutdown{context};
  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::SingleThreadedExecutor public_ros(options);
  public_ros.add_node(node);
  auto public_client = rclcpp_action::create_client<Action>(node, "/massage_task/descend_to_force");
  ASSERT_TRUE(public_client->wait_for_action_server(2s));
  Action::Goal goal;
  goal.target_force_n = 6.25;
  auto accepted = public_client->async_send_goal(goal);
  ASSERT_EQ(public_ros.spin_until_future_complete(accepted, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(accepted.get());
  auto finished = public_client->async_get_result(accepted.get());
  ASSERT_EQ(public_ros.spin_until_future_complete(finished, 3s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(finished.get().result->error_code, "DRIVER_RECEIPT_INVALID");
  EXPECT_EQ(completions.load(), 0);
  EXPECT_TRUE(flow->blocked());
  EXPECT_FALSE(flow->acquire());
}

TEST_F(DescentDriverClientTest, BridgeLostDriverBlocksMotionFlowBeforeReleasingSession)
{
  hold.store(true);
  auto flow = make_flow();
  std::shared_ptr<Driver> shared_driver(std::move(client));
  massage_task::DescentToForceRos bridge(node, flow, {}, shared_driver);
  ShutdownBeforeBridgeJoin shutdown{context};
  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::SingleThreadedExecutor public_ros(options);
  public_ros.add_node(node);
  auto public_client = rclcpp_action::create_client<Action>(node, "/massage_task/descend_to_force");
  ASSERT_TRUE(public_client->wait_for_action_server(2s));
  Action::Goal goal;
  goal.target_force_n = 6.25;
  auto accepted = public_client->async_send_goal(goal);
  ASSERT_EQ(public_ros.spin_until_future_complete(accepted, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(accepted.get());
  auto finished = public_client->async_get_result(accepted.get());
  ASSERT_TRUE(until([this] {return goals().size() == 1U;}));
  destroy_driver_endpoint();
  ASSERT_EQ(public_ros.spin_until_future_complete(finished, 3s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(finished.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(finished.get().result->recovery_required);
  EXPECT_TRUE(flow->blocked());
  EXPECT_FALSE(flow->acquire());
}
}  // namespace
