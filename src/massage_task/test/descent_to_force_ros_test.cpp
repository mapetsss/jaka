#include <gtest/gtest.h>
#include <stdexcept>
#include <vector>
#include <thread>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_task/descent_to_force_ros.hpp"
#include "massage_task/real_task_shutdown.hpp"

using namespace std::chrono_literals;
namespace
{
using Action = massage_msgs::action::DescendToForce;
using DriverHandle = rclcpp_action::ServerGoalHandle<Action>;
using Client = rclcpp_action::Client<Action>;
struct Planner : massage_motion::IMotionPlanner
{
  massage_motion::PlanResult plan(const massage_motion::MotionRequest &) override
  {
    massage_motion::PlanResult result;
    return result;
  }
};
struct Executor : massage_motion::ITrajectoryExecutor
{
  massage_motion::ExecutionResult execute(const massage_motion::ExecutionRequest &) override {return {};}
  massage_motion::CancelRequestResult request_cancel() override {return {};}
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return massage_motion::ExecutionResponsibility::None;}
  massage_motion::ExecutionStatus status() const override {return massage_motion::ExecutionStatus::kIdle;}
};

class DescentToForceRosTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::InitOptions options; options.set_domain_id(jaka::test::isolated_domain());
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();}
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor ros;
  std::shared_ptr<massage_task::MotionFlow> flow;
  std::unique_ptr<massage_task::DescentToForceRos> bridge;
  rclcpp_action::Server<Action>::SharedPtr driver;
  Client::SharedPtr client, direct;
  std::vector<std::shared_ptr<DriverHandle>> dispatched;
  std::vector<rclcpp_action::GoalUUID> canceled;
  bool hold{false}, preflight_failure{false};
  Action::Result receipt;

  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("descent_to_force_protocol_test");
    receipt.success = receipt.target_reached = receipt.stop_confirmed = receipt.actual_pose_valid = true;
    receipt.actual_pose.header.frame_id = "measured_base";
    receipt.actual_pose.header.stamp.sec = 123;
    receipt.actual_pose.pose.position.x = .123;
    receipt.actual_pose.pose.position.y = -.234;
    receipt.actual_pose.pose.position.z = .345;
    receipt.actual_pose.pose.orientation.w = 1;
    receipt.initial_force_n = 1.25; receipt.observed_force_n = 7.375;
    receipt.peak_force_n = 7.625; receipt.travel_mm = 2.75; receipt.elapsed_s = .42;
    driver = rclcpp_action::create_server<Action>(node, "/jaka_driver/descend_to_force",
      [](const auto &, auto) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [this](std::shared_ptr<DriverHandle> h) {
        canceled.push_back(h->get_goal_id());
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<DriverHandle> h) {
        dispatched.push_back(h);
        if (!hold) h->succeed(std::make_shared<Action::Result>(receipt));
      });
    massage_task::MotionFlowConfig config; config.joint_names = {"joint_1"};
    flow = std::make_shared<massage_task::MotionFlow>(config, std::make_shared<Planner>(),
      std::make_shared<Executor>(), []
      {
        massage_task::FlowObservation observation;
        return observation;
      });
    bridge = std::make_unique<massage_task::DescentToForceRos>(node, flow, [this] {
      if (preflight_failure) throw std::runtime_error("preflight denied");
    });
    ros.add_node(node);
    client = rclcpp_action::create_client<Action>(node, "/massage_task/descend_to_force");
    direct = rclcpp_action::create_client<Action>(node, "/jaka_driver/descend_to_force");
    ASSERT_TRUE(client->wait_for_action_server(2s));
    ASSERT_TRUE(direct->wait_for_action_server(2s));
  }
  template<class Future> bool wait(Future &future)
  {return ros.spin_until_future_complete(future, 3s) == rclcpp::FutureReturnCode::SUCCESS;}
  template<class Predicate> bool until(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      ros.spin_some(); std::this_thread::sleep_for(1ms);
    }
    return ready();
  }
  void TearDown() override
  {
    // Release retained fake goals even after a fatal assertion so bridge join is bounded.
    hold = false;
    for (const auto &h : dispatched) if (h->is_active()) {
      auto result = std::make_shared<Action::Result>(receipt);
      if (h->is_canceling()) h->canceled(result); else h->succeed(result);
    }
    ros.spin_some();
    bridge.reset(); ros.remove_node(node);
    client.reset(); direct.reset(); driver.reset(); node.reset();
  }
  void invalid_receipt(int missing)
  {
    if (missing == 0) receipt.stop_confirmed = false;
    if (missing == 1) receipt.actual_pose_valid = false;
    if (missing == 2) receipt.target_reached = false;
    Action::Goal goal; goal.target_force_n = 7.375;
    auto accepted = client->async_send_goal(goal); ASSERT_TRUE(wait(accepted)); ASSERT_TRUE(accepted.get());
    auto done = client->async_get_result(accepted.get()); ASSERT_TRUE(wait(done));
    EXPECT_EQ(done.get().code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_FALSE(done.get().result->success);
    EXPECT_EQ(done.get().result->error_code, "DRIVER_RECEIPT_INVALID");
    EXPECT_TRUE(done.get().result->recovery_required); EXPECT_TRUE(flow->blocked());
    auto next = client->async_send_goal(goal); ASSERT_TRUE(wait(next)); EXPECT_FALSE(next.get());
    EXPECT_EQ(dispatched.size(), 1U);
  }
};

TEST_F(DescentToForceRosTest, ForwardsForceAndFlatMeasuredReceipt)
{
  Action::Goal goal; goal.target_force_n = 7.375;
  auto accepted = client->async_send_goal(goal); ASSERT_TRUE(wait(accepted)); ASSERT_TRUE(accepted.get());
  auto done = client->async_get_result(accepted.get()); ASSERT_TRUE(wait(done));
  ASSERT_EQ(dispatched.size(), 1U);
  EXPECT_DOUBLE_EQ(dispatched.front()->get_goal()->target_force_n, goal.target_force_n);
  EXPECT_EQ(done.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  const auto &r = *done.get().result;
  EXPECT_TRUE(r.success); EXPECT_TRUE(r.target_reached); EXPECT_TRUE(r.stop_confirmed);
  EXPECT_TRUE(r.actual_pose_valid); EXPECT_FALSE(r.recovery_required);
  EXPECT_EQ(r.actual_pose, receipt.actual_pose);
  EXPECT_DOUBLE_EQ(r.initial_force_n, receipt.initial_force_n);
  EXPECT_DOUBLE_EQ(r.observed_force_n, receipt.observed_force_n);
  EXPECT_DOUBLE_EQ(r.peak_force_n, receipt.peak_force_n);
  EXPECT_DOUBLE_EQ(r.travel_mm, receipt.travel_mm); EXPECT_DOUBLE_EQ(r.elapsed_s, receipt.elapsed_s);
  EXPECT_FALSE(flow->blocked());
}
TEST_F(DescentToForceRosTest, PreflightFailureNeverDispatches)
{
  preflight_failure = true;
  Action::Goal goal; goal.target_force_n = 7;
  auto accepted = client->async_send_goal(goal); ASSERT_TRUE(wait(accepted)); ASSERT_TRUE(accepted.get());
  auto done = client->async_get_result(accepted.get()); ASSERT_TRUE(wait(done));
  EXPECT_EQ(done.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(done.get().result->success);
  EXPECT_EQ(done.get().result->error_code, "DESCENT_BRIDGE_EXCEPTION");
  EXPECT_EQ(done.get().result->message, "preflight denied");
  EXPECT_TRUE(dispatched.empty()); EXPECT_FALSE(flow->blocked());
}
TEST_F(DescentToForceRosTest, ExistingMotionFlowOwnerPreventsDispatch)
{
  auto owner = flow->acquire(); ASSERT_TRUE(owner);
  Action::Goal goal; goal.target_force_n = 7;
  auto accepted = client->async_send_goal(goal); ASSERT_TRUE(wait(accepted)); ASSERT_TRUE(accepted.get());
  auto done = client->async_get_result(accepted.get()); ASSERT_TRUE(wait(done));
  EXPECT_EQ(done.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(done.get().result->error_code, "MOTION_FLOW_BUSY");
  EXPECT_TRUE(dispatched.empty()); EXPECT_FALSE(flow->blocked());
}
TEST_F(DescentToForceRosTest, CancelTargetsOwnedDriverGoalAndWaitsForStoppedReceipt)
{
  hold = true;
  Action::Goal goal; goal.target_force_n = 6.25;
  auto unrelated = direct->async_send_goal(goal); ASSERT_TRUE(wait(unrelated)); ASSERT_TRUE(unrelated.get());
  auto accepted = client->async_send_goal(goal); ASSERT_TRUE(wait(accepted)); ASSERT_TRUE(accepted.get());
  ASSERT_TRUE(until([this] {return dispatched.size() == 2U;}));
  auto done = client->async_get_result(accepted.get());
  auto cancel = client->async_cancel_goal(accepted.get()); ASSERT_TRUE(wait(cancel));
  ASSERT_EQ(cancel.get()->goals_canceling.size(), 1U);
  ASSERT_TRUE(until([this] {return canceled.size() == 1U;}));
  EXPECT_EQ(canceled.front(), dispatched[1]->get_goal_id());
  EXPECT_NE(canceled.front(), unrelated.get()->get_goal_id());
  EXPECT_TRUE(dispatched.front()->is_active()); EXPECT_FALSE(dispatched.front()->is_canceling());
  EXPECT_EQ(ros.spin_until_future_complete(done, 100ms), rclcpp::FutureReturnCode::TIMEOUT);
  EXPECT_FALSE(flow->acquire());
  auto stopped = std::make_shared<Action::Result>(receipt);
  stopped->success = false; stopped->target_reached = false; stopped->error_code = "CANCELED";
  dispatched[1]->canceled(stopped);
  ASSERT_TRUE(wait(done));
  EXPECT_EQ(done.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_FALSE(done.get().result->success); EXPECT_TRUE(done.get().result->stop_confirmed);
  EXPECT_EQ(done.get().result->actual_pose, stopped->actual_pose);
  EXPECT_FALSE(flow->blocked());
}
TEST_F(DescentToForceRosTest, SuccessWithoutStopBlocksMotionFlow) {invalid_receipt(0);}
TEST_F(DescentToForceRosTest, NoDriverDispatchStillNeedsIndependentStopReviewBeforeExit)
{
  preflight_failure = true;
  bool stopped = false;
  massage_task::real::RealTaskShutdown shutdown(node, flow, [this] { return bridge->finish(); },
      [&](int64_t)
      {
        massage_task::FlowResult result;
        result.success = stopped;
        return result;
      });
  Action::Goal goal;
  goal.target_force_n = 6;
  auto accepted = client->async_send_goal(goal);
  ASSERT_TRUE(wait(accepted));
  ASSERT_TRUE(accepted.get());
  auto done = client->async_get_result(accepted.get());
  ASSERT_TRUE(wait(done));
  EXPECT_TRUE(dispatched.empty());
  EXPECT_FALSE(done.get().result->stop_confirmed);
  auto cancel = node->create_client<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow");
  ASSERT_TRUE(cancel->wait_for_service(2s));
  auto response = cancel->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(wait(response));
  EXPECT_FALSE(shutdown.poll().success);
  stopped = true;
  EXPECT_TRUE(until([&] { return shutdown.poll().success; }));
}
TEST_F(DescentToForceRosTest, OwnedDescentWaitsForClientResultReceiptAndWorkerFinish)
{
  bridge.reset();
  const std::string identity(32, '1');
  massage_task::real::RealTaskShutdown shutdown(node, flow, [this] { return bridge->finish(); },
      [](int64_t)
      {
        ADD_FAILURE() << "normal descent must not require stop_move";
        return massage_task::FlowResult{};
      }, identity, "/massage_task/descend_to_force", [](int64_t)
      {
        massage_task::FlowResult result;
        result.success = true;
        return result;
      });
  bridge = std::make_unique<massage_task::DescentToForceRos>(node, flow,
      std::function<void()>{}, std::shared_ptr<massage_task::DescentDriverClient>{},
      std::function<void(double,const Action::Result &)>{},
      [&](const std::string &endpoint, const rclcpp_action::GoalUUID &id)
      {
        return shutdown.admit(endpoint, id);
      });
  using SendGoal = Action::Impl::SendGoalService;
  using GetResult = Action::Impl::GetResultService;
  auto sender = node->create_client<SendGoal>("/massage_task/descend_to_force/_action/send_goal");
  ASSERT_TRUE(sender->wait_for_service(2s));
  auto request = std::make_shared<SendGoal::Request>();
  request->goal_id.uuid.fill(0x11);
  request->goal.target_force_n = 6;
  auto accepted = sender->async_send_request(request);
  ASSERT_TRUE(wait(accepted));
  ASSERT_TRUE(accepted.get()->accepted);
  auto getter = node->create_client<GetResult>("/massage_task/descend_to_force/_action/get_result");
  ASSERT_TRUE(getter->wait_for_service(2s));
  auto query = std::make_shared<GetResult::Request>();
  query->goal_id = request->goal_id;
  auto done = getter->async_send_request(query);
  ASSERT_TRUE(wait(done));
  const auto outcome = done.get();
  ASSERT_TRUE(outcome);
  EXPECT_EQ(outcome->status, 4);
  EXPECT_TRUE(outcome->result.success);
  EXPECT_FALSE(shutdown.poll().success);
  auto received = node->create_client<std_srvs::srv::Trigger>(
      "/massage_task/session_" + identity + "/result_received");
  ASSERT_TRUE(received->wait_for_service(2s));
  auto response = received->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(wait(response));
  EXPECT_TRUE(response.get()->success);
  EXPECT_TRUE(until([&] { return shutdown.poll().success; }));
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(DescentToForceRosTest, ServiceCancelWaitsForDriverTerminalAndRetainsRecoveryFailure)
{
  hold=true;
  bool stopped=true;
  massage_task::real::RealTaskShutdown shutdown(node,flow,[this]{return bridge->finish();},
    [&](int64_t){massage_task::FlowResult result;result.success=stopped;return result;});
  Action::Goal goal;goal.target_force_n=6;
  auto accepted=client->async_send_goal(goal);ASSERT_TRUE(wait(accepted));ASSERT_TRUE(accepted.get());
  ASSERT_TRUE(until([this]{return dispatched.size()==1U;}));
  auto done=client->async_get_result(accepted.get());
  auto cancel=node->create_client<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow");
  ASSERT_TRUE(cancel->wait_for_service(2s));
  auto response=cancel->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(wait(response));EXPECT_TRUE(response.get()->success);
  EXPECT_FALSE(shutdown.poll().success);
  auto next=client->async_send_goal(goal);ASSERT_TRUE(wait(next));EXPECT_FALSE(next.get());
  ASSERT_TRUE(until([this]{return canceled.size()==1U;}));
  auto failed=std::make_shared<Action::Result>();
  failed->error_code="STOP_UNCONFIRMED";failed->recovery_required=true;
  dispatched.front()->canceled(failed);
  ASSERT_TRUE(wait(done));
  EXPECT_EQ(done.get().result->error_code,"STOP_UNCONFIRMED");
  EXPECT_TRUE(done.get().result->recovery_required);
  EXPECT_FALSE(shutdown.poll().success);
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(DescentToForceRosTest, ServiceCancelAllowsExitOnlyAfterStoppedDescentReceipt)
{
  hold=true;
  massage_task::real::RealTaskShutdown shutdown(node,flow,[this]{return bridge->finish();},
    [](int64_t){massage_task::FlowResult result;result.success=true;return result;});
  Action::Goal goal;goal.target_force_n=6;
  auto accepted=client->async_send_goal(goal);ASSERT_TRUE(wait(accepted));ASSERT_TRUE(accepted.get());
  ASSERT_TRUE(until([this]{return dispatched.size()==1U;}));
  auto done=client->async_get_result(accepted.get());
  auto cancel=node->create_client<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow");
  ASSERT_TRUE(cancel->wait_for_service(2s));
  auto response=cancel->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(wait(response));EXPECT_TRUE(response.get()->success);
  EXPECT_FALSE(shutdown.poll().success);
  ASSERT_TRUE(until([this]{return canceled.size()==1U;}));
  auto stopped=std::make_shared<Action::Result>(receipt);
  stopped->success=false;stopped->target_reached=false;stopped->error_code="CANCELED";
  dispatched.front()->canceled(stopped);
  ASSERT_TRUE(wait(done));EXPECT_TRUE(done.get().result->stop_confirmed);
  EXPECT_FALSE(done.get().result->recovery_required);
  EXPECT_TRUE(until([&]{return shutdown.poll().success;}));
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(DescentToForceRosTest, SuccessWithoutMeasuredPoseBlocksMotionFlow) {invalid_receipt(1);}
TEST_F(DescentToForceRosTest, SuccessWithoutTargetReceiptBlocksMotionFlow) {invalid_receipt(2);}
}  // namespace
