#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <thread>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_task/real_technique_ros.hpp"
#include "massage_task/real_task_shutdown.hpp"
using namespace massage_task;
using namespace massage_task::realtech;
using namespace std::chrono_literals;
namespace
{
struct Planner:massage_motion::IMotionPlanner
{
  massage_motion::PlanResult plan(const massage_motion::MotionRequest &) override
  {
    massage_motion::PlanResult result;
    return result;
  }
};
struct Executor:massage_motion::ITrajectoryExecutor
{
  massage_motion::ExecutionResult execute(const massage_motion::ExecutionRequest &)override{return {};}
  massage_motion::CancelRequestResult request_cancel()override{return {};}
  massage_motion::ExecutionResponsibility execution_responsibility()const override{return massage_motion::ExecutionResponsibility::None;}
  massage_motion::ExecutionStatus status()const override{return massage_motion::ExecutionStatus::kIdle;}
};
struct Backend:IModuleBackend
{
  std::atomic<bool> block{false},started{false},wait_fault{false};
  bool report_actual{false};
  bool knead_depth{false};
  Context context()override
  {Context c;c.origin_m={0,0,knead_depth?.099:.1};c.depth=DepthEvidence{10,{0,0,.1},{0,0,.099},"measured"};c.translation_tolerance_m=.001;c.maximum_points=20000;return c;}
  Limits limits()const override{return {3,500,"test speed","test acceleration"};}
  std::string preflight(Plan &,const Context &,Cancel)override{return {};}
  Receipt execute_once(const Plan &p,Cancel canceled,StageProgress progress)override
  {
    started=true;if(progress)progress(p.stages.front().kind);
    while(block && !canceled())std::this_thread::sleep_for(1ms);
    Receipt r;r.success=!canceled();r.stop_confirmed=true;r.actual_position_valid=true;r.actual_position_m=position_at(p,1);return r;
  }
  Receipt wait(double seconds,Cancel canceled)override
  {
    Receipt r;
    if(wait_fault){r.message="owner lost during wait";r.control_identity="original-owner";r.recovery_required=true;return r;}
    auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    while(std::chrono::steady_clock::now()<end)
    {if(canceled()){r.message="canceled wait";r.stop_confirmed=true;return r;}std::this_thread::sleep_for(1ms);}
    r.success=r.stop_confirmed=true;return r;
  }
  double now_s()const override{return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  Receipt confirm()override{Receipt r;r.success=r.stop_confirmed=true;r.actual_position_valid=report_actual;return r;}
};
class RealTechniqueRosTest:public testing::Test
{
protected:
  static void SetUpTestSuite(){rclcpp::InitOptions o;o.set_domain_id(jaka::test::isolated_domain());rclcpp::init(0,nullptr,o);}
  static void TearDownTestSuite(){rclcpp::shutdown();}
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<Backend> backend;
  std::shared_ptr<MotionFlow> flow;
  bool stopped{false};
  std::unique_ptr<massage_task::real::RealTaskShutdown> shutdown;
  std::unique_ptr<RealTechniqueRos> server;
  rclcpp::executors::SingleThreadedExecutor ros;
  void SetUp()override
  {
    node=std::make_shared<rclcpp::Node>("real_technique_protocol_test");backend=std::make_shared<Backend>();
    MotionFlowConfig c;c.joint_names={"joint_1"};
    flow=std::make_shared<MotionFlow>(c,std::make_shared<Planner>(),std::make_shared<Executor>(),[]{FlowObservation o;return o;});
    server=std::make_unique<RealTechniqueRos>(node,flow,backend,[]{FlowObservation o;return o;});ros.add_node(node);
  }
  void install_preparation(Prepare prepare)
  {
    server.reset();server=std::make_unique<RealTechniqueRos>(node,flow,backend,
      []{FlowObservation o;return o;},std::move(prepare));
  }
  void TearDown() override
  {
    // Keep the managed session and its callback group alive through node removal.
    ros.remove_node(node);
    server.reset();
    shutdown.reset();
    node.reset();
  }
  template<class Future>void wait(Future &f){ASSERT_EQ(ros.spin_until_future_complete(f,5s),rclcpp::FutureReturnCode::SUCCESS);}
  template<class Action> void complete_owned_goal(const typename Action::Goal &goal,
                                                 const std::string &endpoint)
  {
    server.reset();
    const std::string identity(32, '1');
    shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
        [this] { return server->finish(); },
        [](int64_t)
        {
          ADD_FAILURE() << "normal completion must not call cancellation review";
          return FlowResult{};
        }, identity, endpoint, [](int64_t)
        {
          FlowResult result;
          result.success = true;
          return result;
        });
    server = std::make_unique<RealTechniqueRos>(node, flow, backend,
        []
        {
          FlowObservation observation;
          return observation;
        }, Prepare{},
        [this](const std::string &name, const rclcpp_action::GoalUUID &id)
        {
          return shutdown->admit(name, id);
        });
    using SendGoal = typename Action::Impl::SendGoalService;
    using GetResult = typename Action::Impl::GetResultService;
    auto sender = node->create_client<SendGoal>(endpoint + "/_action/send_goal");
    ASSERT_TRUE(sender->wait_for_service(2s));
    auto request = std::make_shared<typename SendGoal::Request>();
    request->goal_id.uuid.fill(0x11);
    request->goal = goal;
    auto accepted = sender->async_send_request(request);
    wait(accepted);
    ASSERT_TRUE(accepted.get()->accepted);
    auto getter = node->create_client<GetResult>(endpoint + "/_action/get_result");
    ASSERT_TRUE(getter->wait_for_service(2s));
    auto query = std::make_shared<typename GetResult::Request>();
    query->goal_id = request->goal_id;
    auto done = getter->async_send_request(query);
    wait(done);
    const auto outcome = done.get();
    ASSERT_TRUE(outcome);
    ASSERT_EQ(outcome->status, 4);
    EXPECT_TRUE(outcome->result.result.success);
    EXPECT_TRUE(outcome->result.result.stop_confirmed);
    EXPECT_FALSE(shutdown->poll().success);
    auto received = node->create_client<std_srvs::srv::Trigger>(
        "/massage_task/session_" + identity + "/result_received");
    ASSERT_TRUE(received->wait_for_service(2s));
    auto response = received->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    wait(response);
    ASSERT_TRUE(response.get()->success);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!shutdown->poll().success && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(1ms);
    EXPECT_TRUE(shutdown->poll().success);
    EXPECT_TRUE(rclcpp::ok());
  }
  template<class Action> void reject_owned_preparation(const typename Action::Goal &goal,
      const std::string &endpoint, bool motion_not_started, bool recovery_required = false)
  {
    server.reset();
    const std::string identity(32, '1');
    stopped = false;
    shutdown = std::make_unique<massage_task::real::RealTaskShutdown>(node, flow,
        [this] { return server->finish(); },
        [](int64_t)
        {
          ADD_FAILURE() << "preparation rejection must not submit or require stop_move";
          return FlowResult{};
        }, identity, endpoint, [this](int64_t)
        {
          FlowResult result;
          result.success = stopped;
          return result;
        });
    server = std::make_unique<RealTechniqueRos>(node, flow, backend,
        []
        {
          FlowObservation observation;
          return observation;
        },
        [=](const Input &, auto)
        {
          PreparationResult result;
          result.error_code = "POSITION_FEEDBACK_INVALID";
          result.message = "test preparation rejected before measured position was available";
          result.motion_not_started = motion_not_started;
          result.evidence.recovery_required = recovery_required;
          return result;
        },
        [this](const std::string &name, const rclcpp_action::GoalUUID &id)
        {
          return shutdown->admit(name, id);
        });
    using SendGoal = typename Action::Impl::SendGoalService;
    using GetResult = typename Action::Impl::GetResultService;
    auto sender = node->create_client<SendGoal>(endpoint + "/_action/send_goal");
    ASSERT_TRUE(sender->wait_for_service(2s));
    auto request = std::make_shared<typename SendGoal::Request>();
    request->goal_id.uuid.fill(0x11);
    request->goal = goal;
    auto accepted = sender->async_send_request(request);
    wait(accepted);
    ASSERT_TRUE(accepted.get()->accepted);
    auto getter = node->create_client<GetResult>(endpoint + "/_action/get_result");
    ASSERT_TRUE(getter->wait_for_service(2s));
    auto query = std::make_shared<typename GetResult::Request>();
    query->goal_id = request->goal_id;
    auto done = getter->async_send_request(query);
    wait(done);
    const auto outcome = done.get();
    ASSERT_TRUE(outcome);
    ASSERT_EQ(outcome->status, 6);
    EXPECT_FALSE(outcome->result.result.success);
    EXPECT_EQ(outcome->result.result.error_code, "POSITION_FEEDBACK_INVALID");
    EXPECT_FALSE(outcome->result.result.stop_confirmed);
    EXPECT_EQ(outcome->result.result.recovery_required, recovery_required);
    EXPECT_FALSE(backend->started);
    EXPECT_FALSE(shutdown->poll().success);
    auto received = node->create_client<std_srvs::srv::Trigger>(
        "/massage_task/session_" + identity + "/result_received");
    ASSERT_TRUE(received->wait_for_service(2s));
    auto response = received->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    wait(response);
    ASSERT_TRUE(response.get()->success);
    // Receipt and no dispatch never substitute for current physical stop evidence.
    EXPECT_FALSE(shutdown->poll().success);
    stopped = true;
    const bool may_exit = motion_not_started && !recovery_required;
    const auto deadline = std::chrono::steady_clock::now() + (may_exit ? 2s : 100ms);
    while (!shutdown->poll().success && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(1ms);
    EXPECT_EQ(shutdown->poll().success, may_exit);
    EXPECT_EQ(flow->blocked(), recovery_required);
    EXPECT_TRUE(rclcpp::ok());
  }
  template<class Action> void close_during_execution(const typename Action::Goal &goal,
                                                    const std::string &endpoint)
  {
    backend->block=true;
    bool stopped=false;
    massage_task::real::RealTaskShutdown shutdown(node,flow,[this]{return server->finish();},
      [&](int64_t){FlowResult result;result.success=stopped;return result;});
    auto client=rclcpp_action::create_client<Action>(node,endpoint);
    ASSERT_TRUE(client->wait_for_action_server(2s));
    auto accepted=client->async_send_goal(goal);wait(accepted);ASSERT_TRUE(accepted.get());
    auto done=client->async_get_result(accepted.get());
    const auto deadline=std::chrono::steady_clock::now()+2s;
    while(!backend->started && std::chrono::steady_clock::now()<deadline)
      std::this_thread::sleep_for(1ms);
    ASSERT_TRUE(backend->started);
    auto cancel=node->create_client<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow");
    ASSERT_TRUE(cancel->wait_for_service(2s));
    auto response=cancel->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    wait(response);ASSERT_TRUE(response.get()->success);
    auto rejected=client->async_send_goal(goal);wait(rejected);EXPECT_FALSE(rejected.get());
    wait(done);EXPECT_FALSE(done.get().result->result.success);
    EXPECT_EQ(done.get().result->result.error_code,"CANCELED");
    EXPECT_TRUE(done.get().result->result.stop_confirmed);
    EXPECT_FALSE(done.get().result->result.recovery_required);
    EXPECT_FALSE(shutdown.poll().success);
    stopped=true;
    while(!shutdown.poll().success && std::chrono::steady_clock::now()<deadline)
      std::this_thread::sleep_for(1ms);
    EXPECT_TRUE(shutdown.poll().success);
    EXPECT_TRUE(rclcpp::ok());
  }
};
}
TEST(RealRequestConversion, MissingDirectionDoesNotBecomeValidZero)
{
  massage_msgs::action::RunPush::Goal g;g.maximum_force_n=10;g.duration_s=2;g.frequency_per_min=30;g.stroke_mm=20;
  EXPECT_THROW(real_request(g),ContractError);
  g.direction_deg={0};EXPECT_NO_THROW(cadence(real_request(g)));
  g.maximum_force_n=0;EXPECT_THROW(cadence(real_request(g)),ContractError);
}
TEST_F(RealTechniqueRosTest, OwnedPressCompletesOnlyAfterClientReceivesResult)
{
  massage_msgs::action::RunPress::Goal goal;
  goal.maximum_force_n=10;goal.duration_s=.02;goal.frequency_per_min=3000;
  complete_owned_goal<massage_msgs::action::RunPress>(goal,"/massage_task/press");
}
TEST_F(RealTechniqueRosTest, OwnedPushCompletesOnlyAfterClientReceivesResult)
{
  massage_msgs::action::RunPush::Goal goal;
  goal.maximum_force_n=10;goal.duration_s=.02;goal.frequency_per_min=3000;
  goal.stroke_mm=1;goal.direction_deg={0};
  complete_owned_goal<massage_msgs::action::RunPush>(goal,"/massage_task/push");
}
TEST_F(RealTechniqueRosTest, OwnedKneadCompletesOnlyAfterClientReceivesResult)
{
  backend->knead_depth=true;
  massage_msgs::action::RunKnead::Goal goal;
  goal.maximum_force_n=10;goal.duration_s=.02;goal.frequency_per_min=3000;goal.radius_mm=1;
  complete_owned_goal<massage_msgs::action::RunKnead>(goal,"/massage_task/knead");
}
TEST_F(RealTechniqueRosTest, PressPreparationRejectionExitsAfterResultAndIndependentStop)
{
  massage_msgs::action::RunPress::Goal goal;
  goal.maximum_force_n = 10;
  goal.duration_s = .02;
  goal.frequency_per_min = 3000;
  reject_owned_preparation<massage_msgs::action::RunPress>(goal, "/massage_task/press", true);
}
TEST_F(RealTechniqueRosTest, PushPreparationRejectionExitsAfterResultAndIndependentStop)
{
  massage_msgs::action::RunPush::Goal goal;
  goal.maximum_force_n = 10;
  goal.duration_s = .02;
  goal.frequency_per_min = 3000;
  goal.stroke_mm = 1;
  goal.direction_deg = {0};
  reject_owned_preparation<massage_msgs::action::RunPush>(goal, "/massage_task/push", true);
}
TEST_F(RealTechniqueRosTest, KneadPreparationRejectionExitsAfterResultAndIndependentStop)
{
  massage_msgs::action::RunKnead::Goal goal;
  goal.maximum_force_n = 10;
  goal.duration_s = .02;
  goal.frequency_per_min = 3000;
  goal.radius_mm = 1;
  reject_owned_preparation<massage_msgs::action::RunKnead>(goal, "/massage_task/knead", true);
}
TEST_F(RealTechniqueRosTest, UnknownPreparationDispatchRetainsNodeAfterIndependentStop)
{
  massage_msgs::action::RunPress::Goal goal;
  goal.maximum_force_n = 10;
  goal.duration_s = .02;
  goal.frequency_per_min = 3000;
  reject_owned_preparation<massage_msgs::action::RunPress>(goal, "/massage_task/press", false);
}
TEST_F(RealTechniqueRosTest, PreparationRecoveryRetainsNodeDespiteNoDispatchAndIndependentStop)
{
  massage_msgs::action::RunPress::Goal goal;
  goal.maximum_force_n = 10;
  goal.duration_s = .02;
  goal.frequency_per_min = 3000;
  reject_owned_preparation<massage_msgs::action::RunPress>(goal, "/massage_task/press", true, true);
}
TEST_F(RealTechniqueRosTest, ServiceCancelDrainsPressBeforeExit)
{
  massage_msgs::action::RunPress::Goal goal;
  goal.maximum_force_n=10;goal.duration_s=.04;goal.frequency_per_min=3000;
  close_during_execution<massage_msgs::action::RunPress>(goal,"/massage_task/press");
}
TEST_F(RealTechniqueRosTest, ServiceCancelDrainsKneadBeforeExit)
{
  backend->knead_depth=true;
  massage_msgs::action::RunKnead::Goal goal;
  goal.maximum_force_n=10;goal.duration_s=.04;goal.frequency_per_min=3000;goal.radius_mm=1;
  close_during_execution<massage_msgs::action::RunKnead>(goal,"/massage_task/knead");
}
TEST_F(RealTechniqueRosTest, ServiceCancelRacingCompletionStillPublishesTerminalBeforeJoin)
{
  using Action=massage_msgs::action::RunPress;
  backend->block=true;
  massage_task::real::RealTaskShutdown shutdown(node,flow,[this]{return server->finish();},
    [](int64_t){FlowResult result;result.success=true;return result;});
  auto client=rclcpp_action::create_client<Action>(node,"/massage_task/press");
  ASSERT_TRUE(client->wait_for_action_server(2s));
  Action::Goal goal;goal.maximum_force_n=10;goal.duration_s=.02;goal.frequency_per_min=3000;
  auto accepted=client->async_send_goal(goal);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());
  const auto deadline=std::chrono::steady_clock::now()+2s;
  while(!backend->started && std::chrono::steady_clock::now()<deadline)
    std::this_thread::sleep_for(1ms);
  ASSERT_TRUE(backend->started);
  auto cancel=node->create_client<std_srvs::srv::Trigger>("/massage_task/cancel_motion_flow");
  ASSERT_TRUE(cancel->wait_for_service(2s));
  auto response=cancel->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  backend->block=false;
  wait(response);ASSERT_TRUE(response.get()->success);
  wait(done);
  EXPECT_TRUE(done.get().result->result.stop_confirmed);
  EXPECT_FALSE(done.get().result->result.recovery_required);
  while(!shutdown.poll().success && std::chrono::steady_clock::now()<deadline)
    std::this_thread::sleep_for(1ms);
  EXPECT_TRUE(shutdown.poll().success);
  EXPECT_TRUE(rclcpp::ok());
}
TEST_F(RealTechniqueRosTest, PressReportsFrozenCountsAndDepthRole)
{
  using A=massage_msgs::action::RunPress;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/press");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.04;g.frequency_per_min=3000;
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_TRUE(r.success)<<r.message;EXPECT_EQ(r.requested_cycles,2U);EXPECT_EQ(r.completed_cycles,2U);EXPECT_EQ(r.force_role,"DEPTH_REFERENCE");
}
TEST_F(RealTechniqueRosTest, FractionalPressFeedbackAndResultReportTheSameCumulativeTiming)
{
  using Action = massage_msgs::action::RunPress;
  auto client = rclcpp_action::create_client<Action>(node, "/massage_task/press");
  ASSERT_TRUE(client->wait_for_action_server(2s));
  std::vector<massage_msgs::msg::RealTechniqueFeedback> feedback;
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.feedback_callback = [&](auto, const std::shared_ptr<const Action::Feedback> value)
  {
    feedback.push_back(value->progress);
  };
  Action::Goal goal;
  goal.maximum_force_n = 10;
  goal.duration_s = .05;
  goal.frequency_per_min = 3000;
  auto accepted = client->async_send_goal(goal, options);
  wait(accepted);
  ASSERT_TRUE(accepted.get());
  auto done = client->async_get_result(accepted.get());
  wait(done);
  ros.spin_some();
  const auto &result = done.get().result->result;
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.requested_cycles, 2U);
  EXPECT_EQ(result.completed_cycles, 2U);
  ASSERT_FALSE(feedback.empty());
  for (const auto &value : feedback)
    EXPECT_DOUBLE_EQ(value.requested_period_s, .025);
  const auto timing = std::find_if(result.reasons.begin(), result.reasons.end(),
      [](const std::string &text) { return text.find("PRESS_SERIES_TIMING: ") == 0; });
  ASSERT_NE(timing, result.reasons.end());
  EXPECT_NE(timing->find("target_completion_s=0.050000000"), std::string::npos);
  const double elapsed = std::stod(timing->substr(timing->find("actual_duration_s=") + 18));
  const double overrun = std::stod(timing->substr(timing->find("remaining_overrun_s=") + 20));
  EXPECT_NEAR(overrun, std::max(0.0, elapsed - .05), 1e-8);
  EXPECT_GE(result.actual_duration_s + 1e-8, elapsed);
}
TEST_F(RealTechniqueRosTest, ThreeEntrypointsShareBusyStateAndCancelOnlyOwnedGoal)
{
  using A=massage_msgs::action::RunPress;using B=massage_msgs::action::RunPush;
  backend->block=true;
  auto press=rclcpp_action::create_client<A>(node,"/massage_task/press");ASSERT_TRUE(press->wait_for_action_server(2s));
  auto push=rclcpp_action::create_client<B>(node,"/massage_task/push");ASSERT_TRUE(push->wait_for_action_server(2s));
  A::Goal a;a.maximum_force_n=10;a.duration_s=.04;a.frequency_per_min=3000;
  auto accepted=press->async_send_goal(a);wait(accepted);ASSERT_TRUE(accepted.get());
  B::Goal b;b.maximum_force_n=10;b.duration_s=.02;b.frequency_per_min=3000;b.stroke_mm=1;b.direction_deg={0};
  auto busy=push->async_send_goal(b);wait(busy);EXPECT_FALSE(busy.get());
  auto cancel=press->async_cancel_goal(accepted.get());wait(cancel);
  auto done=press->async_get_result(accepted.get());wait(done);
  EXPECT_EQ(done.get().code,rclcpp_action::ResultCode::CANCELED);
  backend->block=false;
}
TEST_F(RealTechniqueRosTest, WaitOwnershipFaultLatchesFlowAndDoesNotPublishStaleExit)
{
  using A=massage_msgs::action::RunPress;
  backend->wait_fault=true;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/press");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.04;g.frequency_per_min=3000;
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_FALSE(r.success);EXPECT_EQ(r.completed_cycles,1U);EXPECT_TRUE(r.recovery_required);
  EXPECT_FALSE(r.stop_confirmed);EXPECT_FALSE(r.actual_exit_valid);EXPECT_EQ(r.control_identity,"original-owner");
  auto next=client->async_send_goal(g);wait(next);EXPECT_FALSE(next.get());
}

TEST_F(RealTechniqueRosTest, PreparedPushReportsForceForPreparationOnly) {
  install_preparation([](const Input &,auto) {
    PreparationResult p;p.success=p.force_applied=true;p.elapsed_s=.01;
    p.evidence.success=p.evidence.stop_confirmed=p.evidence.actual_position_valid=true;p.evidence.observed_peak_force_n=10.;return p;
  });
  using A=massage_msgs::action::RunPush;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/push");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.02;g.frequency_per_min=3000;g.stroke_mm=1;g.direction_deg={0};
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_TRUE(r.success)<<r.message;EXPECT_TRUE(r.preparation_succeeded);EXPECT_TRUE(r.force_input_applied);
  EXPECT_EQ(r.force_role,"PREPARATION_ONLY");EXPECT_EQ(r.completed_cycles,1u);
  EXPECT_DOUBLE_EQ(r.preparation_duration_s,.01);EXPECT_TRUE(r.observed_peak_force_valid);EXPECT_DOUBLE_EQ(r.observed_peak_force_n,10.);
}
TEST_F(RealTechniqueRosTest, FailedPreparationNeverExecutesAndRetainsRecoveryBlock) {
  install_preparation([](const Input &,auto) {
    PreparationResult p;p.error_code="STOP_UNCONFIRMED";p.evidence.recovery_required=true;return p;
  });
  using A=massage_msgs::action::RunPress;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/press");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.02;g.frequency_per_min=3000;
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"STOP_UNCONFIRMED");EXPECT_FALSE(r.preparation_succeeded);
  EXPECT_EQ(r.completed_cycles,0u);EXPECT_FALSE(backend->started);EXPECT_TRUE(flow->blocked());
}
TEST_F(RealTechniqueRosTest, SameFlowOwnsPreparationAndCancellation) {
  std::atomic<bool> preparing{false};
  install_preparation([&](const Input &,auto token) {
    preparing=true;while(!token->canceled())std::this_thread::sleep_for(1ms);
    PreparationResult p;p.error_code="CANCELED";p.evidence.stop_confirmed=true;return p;
  });
  using A=massage_msgs::action::RunPress;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/press");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.02;g.frequency_per_min=3000;
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  const auto deadline=std::chrono::steady_clock::now()+2s;
  while(!preparing && std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(1ms);
  ASSERT_TRUE(preparing);EXPECT_FALSE(flow->acquire());
  auto cancel=client->async_cancel_goal(accepted.get());wait(cancel);
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_EQ(done.get().code,rclcpp_action::ResultCode::CANCELED);EXPECT_EQ(r.completed_cycles,0u);
  EXPECT_FALSE(backend->started);EXPECT_TRUE(r.stop_confirmed);EXPECT_FALSE(flow->blocked());
}

TEST_F(RealTechniqueRosTest, NonstandardPreparationExceptionCannotTerminateWorker) {
  install_preparation([](const Input &,auto)->PreparationResult {throw 17;});
  using A=massage_msgs::action::RunPress;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/press");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.02;g.frequency_per_min=3000;
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_FALSE(r.success);EXPECT_EQ(r.error_code,"ACTION_EXECUTION_EXCEPTION");EXPECT_TRUE(r.recovery_required);
  EXPECT_FALSE(r.actual_exit_valid);EXPECT_FALSE(r.stop_confirmed);EXPECT_TRUE(flow->blocked());EXPECT_FALSE(backend->started);
}

namespace {
class OwnershipProbeError:public std::exception {
public:
  OwnershipProbeError(std::shared_ptr<MotionFlow> flow,std::atomic<bool> &held):flow_(std::move(flow)),held_(held){}
  const char *what()const noexcept override {
    try {std::thread probe([this]{held_=!flow_->acquire();});probe.join();}catch(...) {}
    return "exit feedback lost";
  }
private:
  std::shared_ptr<MotionFlow> flow_;std::atomic<bool> &held_;
};
}
TEST_F(RealTechniqueRosTest, ExitObservationExceptionCannotRetainSuccessPayload) {
  std::atomic<bool> held_during_exception{false};server.reset();backend->report_actual=true;
  server=std::make_unique<RealTechniqueRos>(node,flow,backend,[&]()->FlowObservation {throw OwnershipProbeError(flow,held_during_exception);});
  using A=massage_msgs::action::RunPush;
  auto client=rclcpp_action::create_client<A>(node,"/massage_task/push");ASSERT_TRUE(client->wait_for_action_server(2s));
  A::Goal g;g.maximum_force_n=10;g.duration_s=.02;g.frequency_per_min=3000;g.stroke_mm=1;g.direction_deg={0};
  auto accepted=client->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
  auto done=client->async_get_result(accepted.get());wait(done);const auto r=done.get().result->result;
  EXPECT_EQ(done.get().code,rclcpp_action::ResultCode::ABORTED);EXPECT_FALSE(r.success);
  EXPECT_EQ(r.error_code,"ACTION_EXECUTION_EXCEPTION");EXPECT_FALSE(r.stop_confirmed);EXPECT_FALSE(r.actual_exit_valid);
  EXPECT_TRUE(r.recovery_required);EXPECT_TRUE(flow->blocked());EXPECT_TRUE(held_during_exception.load());
}
