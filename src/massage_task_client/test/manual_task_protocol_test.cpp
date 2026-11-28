// 在隔离域内嵌入正式人工入口，使用软件服务替身验证会话与等待流程。
#define MASSAGE_TASK_CLIENT_EMBEDDED_ENTRYPOINT
#include "../src/manual_task_client.cpp"
#include "../src/manual/task_protocol_attempts.hpp"
#include <mutex>
#include <filesystem>
#include "gtest/gtest.h"

namespace
{
using Client = massage_task_client::TaskRequestClient;
using Recovery = Client::Recovery;
using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;
using RecoveryServerHandle = rclcpp_action::ServerGoalHandle<Recovery>;

class ManualTaskProtocolTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    ASSERT_NE(std::getenv("JAKA_TEST_DOMAIN_ID"), nullptr);
    ASSERT_STREQ(std::getenv("ROS_DOMAIN_ID"), std::getenv("JAKA_TEST_DOMAIN_ID"));
    ASSERT_STREQ(std::getenv("ROS_LOCALHOST_ONLY"), "1");
    const auto domain = parse_uint64(std::getenv("ROS_DOMAIN_ID"), "ROS_DOMAIN_ID");
    ASSERT_GE(domain, 80U);
    ASSERT_LE(domain, 101U);
    rclcpp::InitOptions init;
    init.set_domain_id(domain);
    rclcpp::init(0, nullptr, init);
    auto probe = std::make_shared<rclcpp::Node>("manual_protocol_domain_probe");
    std::this_thread::sleep_for(700ms);
    ASSERT_EQ(probe->get_node_names(), std::vector<std::string>{"/manual_protocol_domain_probe"});
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    interrupt_requested = 0;
    interrupt_enabled = false;
    event_journal.reset();
    server_ = std::make_shared<rclcpp::Node>("technique_task_sim_node");
    group_ = server_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    action_ = rclcpp_action::create_server<Action>(server_, "/massage_task/execute_technique_task",
        [this](const auto &, auto goal) {
          if (!goal->communication_probe) {
            accepting_ = true;
            std::this_thread::sleep_for(acceptance_delay_);
          }
          return goal->communication_probe ?
                 rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](auto) {
          std::lock_guard<std::mutex> lock(mutex_);
          ++cancel_requests_;
          cancel_delay_ms_ = std::chrono::duration<double, std::milli>(Clock::now() - accepted_at_).count();
          return reject_cancel_ ? rclcpp_action::CancelResponse::REJECT : rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](auto handle) {
          std::lock_guard<std::mutex> lock(mutex_);
          active_ = handle;
          accepted_at_ = Clock::now();
          ++task_goals_;
          received_goals_.push_back(*handle->get_goal());
        }, rcl_action_server_get_default_options(), group_);
    recovery_ = rclcpp_action::create_server<Recovery>(server_, "/massage_task/recover_press_contact",
        [](const auto &, auto goal) {
          return goal->communication_probe ?
                 rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](auto) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](auto handle) {
          ++recovery_goals_;
          auto result = std::make_shared<Recovery::Result>();
          result->contact.session_id = handle->get_goal()->force_session_id;
          result->success = recovery_succeeds_;
          result->recovery_confirmed = recovery_succeeds_;
          result->recovery_required = !recovery_succeeds_;
          result->contact.force_disabled = true;
          result->contact.unloaded = recovery_succeeds_;
          result->contact.separated = recovery_succeeds_;
          result->contact.configuration_restored = recovery_succeeds_;
          if (recovery_succeeds_)
            handle->succeed(result);
          else
            handle->abort(result);
        }, rcl_action_server_get_default_options(), group_);
    update_ = server_->create_service<Client::UpdateService>("/massage_task/update_technique_task",
        [this](Client::UpdateService::Request::SharedPtr, Client::UpdateService::Response::SharedPtr response) {
          ++updates_;
          std::this_thread::sleep_for(update_delay_);
          response->accepted = true;
          response->applied_revision = 2;
        }, rmw_qos_profile_services_default, group_);
    state_ = server_->create_service<Client::StateService>("/massage_task/get_technique_task_state",
        [](Client::StateService::Request::SharedPtr, Client::StateService::Response::SharedPtr response) {
          response->active = false;
          response->recovery_confirmed = true;
        });
    timer_ = server_->create_wall_timer(10ms, [this] {
          tick();
        });
    server_executor_.add_node(server_);
    thread_ = std::thread([this] {
          server_executor_.spin();
        });
    runtime_ = std::make_unique<Runtime>(Action::Goal::ENVIRONMENT_SIMULATION);
  }
  void TearDown() override
  {
    server_executor_.cancel();
    if (thread_.joinable())
      thread_.join();
    server_executor_.remove_node(server_);
    runtime_.reset();
    timer_.reset();
    state_.reset();
    update_.reset();
    recovery_.reset();
    action_.reset();
    group_.reset();
    server_.reset();
    event_journal.reset();
    interrupt_enabled = false;
    interrupt_requested = 0;
  }
  void tick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_)
      return;
    const auto elapsed = Clock::now() - accepted_at_;
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->phase = elapsed >= running_delay_ ? 4 : 1;
    active_->publish_feedback(feedback);
    if (!active_->is_canceling() && elapsed < completion_delay_)
      return;
    auto result = std::make_shared<Action::Result>();
    result->task_id = active_->get_goal()->task_id;
    result->task_revision = active_->get_goal()->revision;
    if (active_->is_canceling())
    {
      result->stop_confirmed = true;
      result->recovery_required = active_->get_goal()->segments.front().press_force.enabled;
      result->recovery_confirmed = !result->recovery_required;
      if (result->recovery_required)
      {
        result->contact.session_id = "original_force_session";
        result->contact.force_disabled = true;
      }
      active_->canceled(result);
    }
    else
    {
      result->success = true;
      result->stop_confirmed = success_stop_confirmed_;
      result->recovery_confirmed = true;
      active_->succeed(result);
    }
    active_.reset();
  }
  Options task_options() const
  {
    Options options;
    options.task_id = "protocol_task";
    options.execute = true;
    return options;
  }
  Action::Goal task_goal(bool contact = false) const
  {
    Action::Goal goal;
    goal.task_id = "protocol_task";
    goal.revision = 1;
    goal.environment = goal.ENVIRONMENT_SIMULATION;
    goal.execution_mode = contact ? goal.EXECUTION_COMPLIANT_CONTACT : goal.EXECUTION_FREE_SPACE;
    goal.execute = true;
    if (contact)
    {
      Options options;
      options.force_profile = "fixture";
      options.force_profile_revision = 1;
      goal.segments.push_back(parse_force_segment("press,0.1,0.2,0.3,2,1,1",
        options.force_profile, options.force_profile_revision));
    }
    else
      goal.segments.push_back(parse_segment("press,press,0.1,0.2,0.3,1"));
    return goal;
  }
  Recovery::Goal recovery_goal() const
  {
    Recovery::Goal goal;
    goal.recovery_id = "recovery_1";
    goal.task_id = "protocol_task";
    goal.expected_revision = 1;
    goal.force_session_id = "original_force_session";
    goal.execute = true;
    goal.parameters_confirmed = true;
    return goal;
  }
  using Clock = std::chrono::steady_clock;
  std::mutex mutex_;
  Clock::time_point accepted_at_;
  std::shared_ptr<ServerHandle> active_;
  std::chrono::milliseconds running_delay_{0}, update_delay_{0}, completion_delay_{300};
  std::atomic_bool reject_cancel_{false}, recovery_succeeds_{true};
  std::atomic_int cancel_requests_{0};
  std::atomic_bool accepting_{false};
  std::chrono::milliseconds acceptance_delay_{0};
  bool success_stop_confirmed_{true};
  std::vector<Action::Goal> received_goals_;
  std::atomic_int task_goals_{0}, recovery_goals_{0}, updates_{0};
  double cancel_delay_ms_{0};
  std::unique_ptr<Runtime> runtime_;
  rclcpp::Node::SharedPtr server_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp_action::Server<Action>::SharedPtr action_;
  rclcpp_action::Server<Recovery>::SharedPtr recovery_;
  rclcpp::Service<Client::UpdateService>::SharedPtr update_;
  rclcpp::Service<Client::StateService>::SharedPtr state_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::executors::MultiThreadedExecutor server_executor_{rclcpp::ExecutorOptions(), 3};
  std::thread thread_;
};

TEST_F(ManualTaskProtocolTest, ContactCancelAllowsBoundRecoveryAndBlocksNewTask)
{
  auto options = task_options();
  options.cancel_after = .05;
  ASSERT_EQ(execute_task(options, *runtime_, task_goal(true), nullptr), 3);
  EXPECT_FALSE(runtime_->state.unknown());
  EXPECT_TRUE(runtime_->state.recovery_required());
  EXPECT_THROW(execute_task(options, *runtime_, task_goal(), nullptr), std::runtime_error);
  auto recovery = recovery_goal();
  recovery.force_session_id = "another_session";
  EXPECT_THROW(run_recovery(options, *runtime_, recovery), std::runtime_error);
  recovery = recovery_goal();
  recovery.task_id = "another_task";
  EXPECT_THROW(run_recovery(options, *runtime_, recovery), std::runtime_error);
  recovery = recovery_goal();
  ++recovery.expected_revision;
  EXPECT_THROW(run_recovery(options, *runtime_, recovery), std::runtime_error);
  EXPECT_EQ(recovery_goals_, 0);
  ASSERT_EQ(run_recovery(options, *runtime_, recovery_goal()), 0);
  EXPECT_FALSE(runtime_->state.recovery_required());
  options.cancel_after.reset();
  EXPECT_EQ(execute_task(options, *runtime_, task_goal(), nullptr), 0);
  EXPECT_EQ(task_goals_, 2);
}

TEST_F(ManualTaskProtocolTest, InterruptPolicyDoesNotEraseKnownContactRecoveryIdentity)
{
  auto options=task_options();options.cancel_after=.05;options.cancel_on_interrupt=true;
  EXPECT_EQ(execute_task(options,*runtime_,task_goal(true),nullptr),3);
  EXPECT_FALSE(runtime_->state.unknown());EXPECT_TRUE(runtime_->state.recovery_required());
  EXPECT_THROW(execute_task(options,*runtime_,task_goal(),nullptr),std::runtime_error);
  options.cancel_on_interrupt=false;
  EXPECT_EQ(run_recovery(options,*runtime_,recovery_goal()),0);
}

TEST_F(ManualTaskProtocolTest, ExplicitStopWithoutInterruptFlagCancelsTheSameGoalOnce)
{
  auto options=task_options();ASSERT_FALSE(options.cancel_on_interrupt);
  ASSERT_TRUE(runtime_->client->wait_for_servers());require_task_endpoints(runtime_->node,options.environment);
  prepare_goal_channel(*runtime_);require_task_endpoints(runtime_->node,options.environment);
  auto goal_future=runtime_->client->async_send_goal(task_goal(true));
  ASSERT_TRUE(wait_future(*runtime_->executor,goal_future,3s));auto handle=goal_future.get();ASSERT_TRUE(handle);
  auto result=runtime_->client->async_get_result(handle);
  runtime_->goal.emplace(task_goal(true).task_id, task_goal(true).revision);
  runtime_->goal->adopt_accepted(handle);
  runtime_->goal->attach_result(result);
  TaskResultWait waiter(options,*runtime_,*runtime_->goal,nullptr,std::make_shared<std::atomic_bool>(false),3s,[](const char*){});
  waiter.request_stop();waiter.request_stop();waiter.run();
  EXPECT_EQ(cancel_requests_,1);EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(task_goals_,1);ASSERT_EQ(received_goals_.size(),1U);
  EXPECT_EQ(received_goals_.front().task_id,task_goal(true).task_id);
}

TEST_F(ManualTaskProtocolTest, FailedRecoveryKeepsIdentityAndAllowsExplicitNewRecovery)
{
  auto options = task_options();
  options.cancel_after = .05;
  ASSERT_EQ(execute_task(options, *runtime_, task_goal(true), nullptr), 3);
  recovery_succeeds_ = false;
  ASSERT_EQ(run_recovery(options, *runtime_, recovery_goal()), 4);
  EXPECT_TRUE(runtime_->state.recovery_required());
  EXPECT_THROW(execute_task(options, *runtime_, task_goal(), nullptr), std::runtime_error);
  recovery_succeeds_ = true;
  auto next = recovery_goal();
  next.recovery_id = "explicit_recovery_2";
  EXPECT_EQ(run_recovery(options, *runtime_, next), 0);
  EXPECT_EQ(recovery_goals_, 2);
}

TEST_F(ManualTaskProtocolTest, QueryDoesNotClearUnknownAndNoNewGoalIsSent)
{
  runtime_->state.mark_unknown();
  const auto options = task_options();
  EXPECT_EQ(query_state(options, *runtime_), 0);
  EXPECT_TRUE(runtime_->state.unknown());
  EXPECT_THROW(execute_task(options, *runtime_, task_goal(), nullptr), std::runtime_error);
  EXPECT_THROW(run_recovery(options, *runtime_, recovery_goal()), std::runtime_error);
  EXPECT_EQ(task_goals_, 0);
  EXPECT_EQ(recovery_goals_, 0);
}

TEST_F(ManualTaskProtocolTest, CancelDeadlineRunsWhileWaitingForExecutionWindow)
{
  running_delay_ = 2s;
  auto options = task_options();
  options.cancel_after = .08;
  options.has_update = true;
  auto update = std::make_shared<Client::UpdateService::Request>();
  update->task_id = options.task_id;
  update->expected_revision = 1;
  update->replacement_segments = task_goal().segments;
  EXPECT_EQ(execute_task(options, *runtime_, task_goal(), update), 3);
  EXPECT_EQ(updates_, 0);
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_LT(cancel_delay_ms_, 600);
}

TEST_F(ManualTaskProtocolTest, CancelDeadlineRunsWhileUpdateReplyIsDelayed)
{
  update_delay_ = 700ms;
  auto options = task_options();
  options.cancel_after = .15;
  options.has_update = true;
  auto update = std::make_shared<Client::UpdateService::Request>();
  update->task_id = options.task_id;
  update->expected_revision = 1;
  update->replacement_segments = task_goal().segments;
  EXPECT_EQ(execute_task(options, *runtime_, task_goal(), update), 3);
  EXPECT_EQ(updates_, 1);
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_LT(cancel_delay_ms_, 600);
}

TEST_F(ManualTaskProtocolTest, EarlyResultDoesNotWaitForCancelDeadline)
{
  auto options = task_options();
  options.cancel_after = 60;
  const auto began = Clock::now();
  EXPECT_EQ(execute_task(options, *runtime_, task_goal(), nullptr), 0);
  EXPECT_LT(Clock::now() - began, 5s);
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(cancel_delay_ms_, 0);
}

TEST_F(ManualTaskProtocolTest, RejectedCancelIsReportedAndDoesNotClaimStop)
{
  reject_cancel_ = true;
  auto options = task_options();
  options.cancel_after = .05;
  EXPECT_EQ(execute_task(options, *runtime_, task_goal(), nullptr), 5);
  EXPECT_FALSE(runtime_->state.unknown());
}

TEST_F(ManualTaskProtocolTest, InterruptBeforeSendProducesNoBusinessGoal)
{
  interrupt_enabled = true;
  interrupt_requested = 1;
  EXPECT_THROW(execute_task(task_options(), *runtime_, task_goal(), nullptr), std::runtime_error);
  EXPECT_EQ(task_goals_, 0);
}

TEST_F(ManualTaskProtocolTest, InterruptDuringAcceptanceCancelsOneGoalAfterHandle)
{
  interrupt_enabled = true;
  const auto previous = std::signal(SIGINT, interrupt_handler);
  acceptance_delay_ = 200ms;
  completion_delay_ = 5s;
  std::thread interrupt([this] {
    while (!accepting_) std::this_thread::sleep_for(5ms);
    ::kill(::getpid(), SIGINT);
  });
  auto options = task_options();
  options.cancel_on_interrupt = true;
  const auto code = execute_task(options, *runtime_, task_goal(), nullptr);
  interrupt.join();
  std::signal(SIGINT, previous);
  EXPECT_EQ(code, 3);
  EXPECT_EQ(task_goals_, 1);
  EXPECT_FALSE(runtime_->state.unknown());
  EXPECT_LT(cancel_delay_ms_, 600);
}

TEST_F(ManualTaskProtocolTest, StopUnconfirmedRemainsUnknownWithNewFlag)
{
  auto options = task_options();
  options.cancel_on_interrupt = true;
  success_stop_confirmed_ = false;
  EXPECT_EQ(execute_task(options, *runtime_, task_goal(), nullptr), 2);
  EXPECT_TRUE(runtime_->state.unknown());
  EXPECT_THROW(execute_task(options, *runtime_, task_goal(), nullptr), std::runtime_error);
  EXPECT_EQ(task_goals_, 1);
}

TEST_F(ManualTaskProtocolTest, LateHandleIsCanceledWithoutClearingUnknown)
{
  auto options = task_options();
  prepare_goal_channel(*runtime_);
  acceptance_delay_ = 100ms;
  completion_delay_ = 5s;
  runtime_->state.mark_unknown();
  runtime_->goal.emplace(task_goal().task_id, task_goal().revision);
  runtime_->goal->begin_acceptance(runtime_->client->async_send_goal(task_goal()), Clock::now() + 15s);
  runtime_->goal->retain_late_diagnostics();
  const auto deadline = Clock::now() + 4s;
  while (Clock::now() < deadline && runtime_->goal->late_pending()) {
    runtime_->poll_late();
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(task_goals_, 1);
  EXPECT_TRUE(runtime_->state.unknown());
  EXPECT_FALSE(runtime_->goal->acceptance_pending());
  EXPECT_FALSE(runtime_->goal->result_pending());
  EXPECT_FALSE(runtime_->goal->cancel.pending());
  EXPECT_GT(cancel_delay_ms_, 0);
}

TEST_F(ManualTaskProtocolTest, FailedEventJournalStopsBeforeSend)
{
  char path[] = "/tmp/manual-journal-XXXXXX";
  int temp = ::mkstemp(path);
  ASSERT_GE(temp, 0);
  ::close(temp);
  ::unlink(path);
  event_journal = std::make_unique<manual_events::Journal>(path);
  // Invalidate only this journal's descriptor to inject an actual write error.
  for (const auto & entry : std::filesystem::directory_iterator("/proc/self/fd")) {
    std::error_code error;
    if (std::filesystem::read_symlink(entry.path(), error) == path)
      ::close(std::stoi(entry.path().filename()));
  }
  event("test");
  EXPECT_TRUE(event_journal->failed());
  EXPECT_THROW(execute_task(task_options(), *runtime_, task_goal(), nullptr), std::runtime_error);
  EXPECT_EQ(task_goals_, 0);
  event_journal.reset();
  ::unlink(path);
}
}  // 匿名命名空间

TEST_F(ManualTaskProtocolTest, SessionProfileDefaultsFreezeIntoActualGoalsAndLineOverrideDoesNotPersist)
{
  Options startup;startup.session=true;startup.knead_defaults.peak_speed_m_s=.04;
  std::istringstream commands(
    "--task-id knead_override --cycle-segment k,knead,0.1,0.2,0.3,3 --knead-peak-speed-mm-s 50 --execute\n"
    "--task-id knead_inherited --cycle-segment k,knead,0.1,0.2,0.3,1 --execute\nquit\n");
  const auto original=std::cin.rdbuf(commands.rdbuf());
  int code=2;
  try {code=run_session(startup,runtime_);} catch (...) {std::cin.rdbuf(original);throw;}
  std::cin.rdbuf(original);
  EXPECT_EQ(code,0);ASSERT_EQ(received_goals_.size(),2U);
  const auto & first=received_goals_[0].segments.front();
  const auto & second=received_goals_[1].segments.front();
  EXPECT_DOUBLE_EQ(first.knead_radius,.0125);EXPECT_DOUBLE_EQ(first.knead_peak_speed_m_s,.05);
  EXPECT_DOUBLE_EQ(first.knead_ramp_duration_s,.2);EXPECT_EQ(first.knead_cycles,3U);
  EXPECT_EQ(first.knead_profile_version,2U);EXPECT_DOUBLE_EQ(first.knead_cycle_duration,0.0);
  EXPECT_NEAR(first.knead_action_duration_s,4.91238898038469,1e-12);
  EXPECT_DOUBLE_EQ(second.knead_peak_speed_m_s,.04);
  EXPECT_EQ(second.knead_profile_version,2U);EXPECT_DOUBLE_EQ(second.knead_cycle_duration,0.0);
  EXPECT_NEAR(second.knead_action_duration_s,2.1634954084936207,1e-12);
}


TEST(ProtocolAttemptContexts, UpdateAndCancelResolveIndependentlyOutOfOrder)
{
  using namespace massage_task_client::manual;
  const auto began = ProtocolClock::time_point{};
  std::promise<Client::UpdateService::Response::SharedPtr> update_reply;
  std::promise<rclcpp_action::Client<Action>::CancelResponse::SharedPtr> cancel_reply;
  UpdateAttempt update;
  CancelAttempt cancel;
  rclcpp_action::GoalUUID original_uuid{};
  original_uuid[0] = 7;
  update.start(update_reply.get_future().share(), 17, began + 15s);
  cancel.start(cancel_reply.get_future().share(), original_uuid, began + 15s);
  auto response = std::make_shared<rclcpp_action::Client<Action>::CancelResponse>();
  response->return_code = response->ERROR_NONE;
  response->goals_canceling.emplace_back();
  response->goals_canceling.back().goal_id.uuid = original_uuid;
  cancel_reply.set_value(response);
  ASSERT_TRUE(cancel.ready());
  EXPECT_TRUE(cancel.consume()->return_code == response->ERROR_NONE);
  EXPECT_EQ(cancel.phase(), AttemptPhase::Completed);
  EXPECT_EQ(cancel.request_id(), original_uuid);
  EXPECT_EQ(update.phase(), AttemptPhase::Waiting);
  EXPECT_EQ(update.request_id(), 17);
  EXPECT_EQ(update.deadline(), began + 15s);
  auto updated = std::make_shared<Client::UpdateService::Response>();
  updated->accepted = true;
  update_reply.set_value(updated);
  ASSERT_TRUE(update.ready());
  EXPECT_TRUE(update.consume()->accepted);
  EXPECT_EQ(update.phase(), AttemptPhase::Completed);
  EXPECT_THROW(update.start({}, 18, began + 15s), std::logic_error);
  EXPECT_THROW(cancel.start({}, original_uuid, began + 15s), std::logic_error);

  std::promise<Client::UpdateService::Response::SharedPtr> withheld_update;
  std::promise<rclcpp_action::Client<Action>::CancelResponse::SharedPtr> withheld_cancel;
  UpdateAttempt timed_update;
  CancelAttempt pending_cancel;
  timed_update.start(withheld_update.get_future().share(), 23, began + 15s);
  pending_cancel.start(withheld_cancel.get_future().share(), original_uuid, began + 15s);
  EXPECT_TRUE(timed_update.expire(began + 15s));
  EXPECT_EQ(timed_update.phase(), AttemptPhase::TimedOut);
  EXPECT_EQ(pending_cancel.phase(), AttemptPhase::Waiting);
  EXPECT_EQ(pending_cancel.deadline(), began + 15s);
}

TEST_F(ManualTaskProtocolTest, QueryAndLateResultDoNotClearUnknown)
{
  prepare_goal_channel(*runtime_);
  runtime_->state.mark_unknown();
  runtime_->goal.emplace(task_goal().task_id, task_goal().revision);
  auto & context = *runtime_->goal;
  context.begin_acceptance(runtime_->client->async_send_goal(task_goal()), Clock::now() + 15s);
  context.retain_late_diagnostics();
  EXPECT_EQ(query_state(task_options(), *runtime_), 0);
  const auto deadline = Clock::now() + 4s;
  while (Clock::now() < deadline && context.late_pending()) {
    runtime_->poll_late();
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(runtime_->state.unknown());
  EXPECT_FALSE(context.late_pending());
  EXPECT_THROW(execute_task(task_options(), *runtime_, task_goal(), nullptr), std::runtime_error);
  EXPECT_THROW(run_recovery(task_options(), *runtime_, recovery_goal()), std::runtime_error);
  EXPECT_EQ(task_goals_, 1);
  EXPECT_EQ(recovery_goals_, 0);
}

TEST_F(ManualTaskProtocolTest, LateAcceptanceUsesOriginalGoalIdentity)
{
  prepare_goal_channel(*runtime_);
  acceptance_delay_ = 100ms;
  completion_delay_ = 5s;
  auto original = task_goal();
  original.task_id = "original_late_task";
  original.revision = 9;
  runtime_->state.mark_unknown();
  runtime_->goal.emplace(original.task_id, original.revision);
  auto & context = *runtime_->goal;
  context.begin_acceptance(runtime_->client->async_send_goal(original), Clock::now() + 15s);
  context.retain_late_diagnostics();
  auto other = task_options();
  other.task_id = "query_must_not_replace_original";
  EXPECT_EQ(query_state(other, *runtime_), 0);
  const auto deadline = Clock::now() + 4s;
  while (Clock::now() < deadline && context.late_pending()) {
    runtime_->poll_late();
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_FALSE(context.late_pending());
  EXPECT_TRUE(runtime_->state.unknown());
  EXPECT_EQ(context.identity().task_id, original.task_id);
  EXPECT_EQ(context.identity().revision, original.revision);
  ASSERT_TRUE(context.handle());
  EXPECT_EQ(context.cancel.request_id(), context.handle()->get_goal_id());
  EXPECT_EQ(context.update.phase(), massage_task_client::manual::AttemptPhase::NotStarted);
  EXPECT_EQ(task_goals_, 1);
  EXPECT_EQ(cancel_requests_, 1);
  ASSERT_EQ(received_goals_.size(), 1U);
  EXPECT_EQ(received_goals_.front().task_id, original.task_id);
  EXPECT_EQ(received_goals_.front().revision, original.revision);
}
