#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

#include "massage_task/technique_task_ros_interface.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace massage_task
{

// 仅拦截接收确认回调，所有协议处理函数仍使用正式实现。
struct TechniqueTaskRosInterfaceTestAccess
{
  using Interface = TechniqueTaskRosInterface;
  using GoalHandle = Interface::GoalHandle;

  static void intercept(
    Interface & interface,
    std::function<void(std::shared_ptr<GoalHandle>)> accepted)
  {
    interface.action_server_.reset();
    interface.action_server_ = rclcpp_action::create_server<Interface::Action>(
      interface.node_, "/massage_task/execute_technique_task",
      [&interface](const auto & uuid, auto goal) {
        return interface.handle_goal(uuid, goal);
      },
      [&interface](auto handle) {return interface.handle_cancel(handle);},
      std::move(accepted), rcl_action_server_get_default_options(),
      interface.callback_group_);
  }

  static auto reserve_recovery(Interface & interface, const std::string & id,
    std::uint64_t revision, const std::string & session, const std::string & recovery_id)
  {
    auto request = std::make_shared<Interface::Recovery::Goal>();
    request->task_id = id;
    request->expected_revision = revision;
    request->force_session_id = session;
    request->recovery_id = recovery_id;
    request->execute = true;
    request->parameters_confirmed = true;
    rclcpp_action::GoalUUID uuid{};
    const auto response = interface.handle_recovery_goal(uuid, request);
    std::lock_guard<std::mutex> lock(interface.goal_mutex_);
    interface.recovery_pending_.release();
    return response;
  }

  static void age_pending(Interface & interface, const rclcpp_action::GoalUUID & uuid)
  {
    std::lock_guard<std::mutex> lock(interface.goal_mutex_);
    ASSERT_TRUE(interface.pending_goal_.matches(uuid));
    interface.pending_goal_.reserve(
      uuid, TechniqueGoalReservation::Clock::now() - TechniqueGoalReservation::kTimeout);
  }

  static void accept(Interface & interface, const std::shared_ptr<GoalHandle> & handle)
  {
    interface.handle_accepted(handle);
  }
};

}  // 命名空间 massage_task

namespace
{

using namespace std::chrono_literals;
using Action = massage_msgs::action::ExecuteTechniqueTask;

massage_task::TechniqueSegment segment(const std::string & id)
{
  massage_task::TechniqueSegment value;
  value.segment_id = id;
  value.technique = massage_motion::TechniquePathType::kPush;
  value.work_point.target_id = id + "_target";
  value.work_point.frame_id = "world";
  value.work_point.position.x = 0.75;
  value.work_point.position.y = -0.02;
  value.work_point.position.z = 0.10;
  value.direction.profile = "world_z_y";
  value.direction.surface_normal.z = 1.0;
  value.direction.tangent_direction.y = 1.0;
  massage_motion::PushPathRequest parameters;
  parameters.direction_y = 1.0;
  parameters.length = 0.08;
  parameters.speed = 0.005;
  parameters.sample_period = 0.02;
  parameters.maximum_speed = 0.01;
  value.parameters = parameters;
  return value;
}

massage_msgs::action::ExecuteTechniqueTask::Goal goal(
  const std::string & id, std::vector<std::string> segment_ids)
{
  massage_msgs::action::ExecuteTechniqueTask::Goal value;
  value.task_id = id;
  value.environment = Action::Goal::ENVIRONMENT_SIMULATION;
  value.execution_mode = Action::Goal::EXECUTION_PLAN_ONLY;
  value.execute = false;
  for (const auto & segment_id : segment_ids)
  {
    value.segments.push_back(massage_task::to_ros(segment(segment_id)));
  }
  return value;
}

class FakeDispatcher final : public massage_task::ITechniqueSegmentDispatcher
{
public:
  massage_task::TechniqueSegmentDispatchResult execute(
    const massage_task::TechniqueTaskRequest &,
    const massage_task::TechniqueSegment & value,
    std::size_t, massage_task::TechniqueSegmentExecutionOptions = {}) override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    calls.push_back(value.segment_id);
    entered_ = true;
    condition_.notify_all();
    condition_.wait(lock, [&]() {return released_ || canceled_;});

    massage_task::TechniqueSegmentDispatchResult result;
    result.accepted = !canceled_;
    result.message = canceled_ ? "canceled" : "completed";
    result.raw_result.success = !canceled_;
    result.raw_result.final_state = canceled_ ?
      massage_task::MassageTaskState::kCanceled :
      massage_task::MassageTaskState::kComplete;
    result.raw_result.error = canceled_ ?
      massage_task::MassageTaskError::kCanceled :
      massage_task::MassageTaskError::kNone;
    result.raw_result.recovery_attempted = canceled_;
    result.raw_result.recovery_succeeded = canceled_;
    result.raw_result.last_execution_result.evidence = {massage_motion::MotionSubmission::Submitted, canceled_ ? massage_motion::StopEvidence::Confirmed : massage_motion::StopEvidence::Unconfirmed};
    result.raw_result.last_execution_result.responsibility = canceled_ ? massage_motion::ExecutionResponsibility::None : massage_motion::ExecutionResponsibility::Pending;
    return result;
  }

  bool recovery_matches(const std::string &, std::uint64_t,
    const std::string & session) const override
  {
    return session == recovery_session;
  }
  std::string recovery_session;

  bool cancel() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    canceled_ = true;
    condition_.notify_all();
    return true;
  }

  bool reset_after_segment() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = false;
    entered_ = false;
    canceled_ = false;
    return true;
  }

  void wait_until_entered()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ASSERT_TRUE(condition_.wait_for(
      lock, 2s, [&]() {return entered_;}));
  }

  void release()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    condition_.notify_all();
  }

  std::vector<std::string> calls;

private:
  std::mutex mutex_;
  std::condition_variable condition_;
  bool entered_{false};
  bool released_{false};
  bool canceled_{false};
};

class SpinGuard final
{
public:
  SpinGuard(rclcpp::Executor & executor, std::thread & thread)
  : executor_(executor), thread_(thread) {}

  ~SpinGuard()
  {
    executor_.cancel();
    if (thread_.joinable()) thread_.join();
  }

private:
  rclcpp::Executor & executor_;
  std::thread & thread_;
};

template<typename Future>
bool wait_ready(Future & future)
{
  return future.wait_for(3s) == std::future_status::ready;
}

TEST(TechniqueGoalReservationTest, ExpiredResponseCannotStartAStaleGoal)
{
  massage_task::TechniqueGoalReservation reservation;
  rclcpp_action::GoalUUID first{};
  rclcpp_action::GoalUUID second{};
  first[0] = 1U;
  second[0] = 2U;
  const auto started = massage_task::TechniqueGoalReservation::Clock::now();

  reservation.reserve(first, started);
  EXPECT_TRUE(reservation.matches(first));
  EXPECT_FALSE(reservation.expire(started + std::chrono::seconds(29)));
  EXPECT_TRUE(reservation.matches(first));
  EXPECT_TRUE(reservation.expire(started + std::chrono::seconds(30)));
  EXPECT_FALSE(reservation.matches(first));
  reservation.reserve(second, started + std::chrono::seconds(31));
  EXPECT_FALSE(reservation.matches(first));
  EXPECT_TRUE(reservation.matches(second));
  reservation.release();
  EXPECT_FALSE(reservation.reserved());
}

class TechniqueTaskRosInterfaceTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    ASSERT_NE(std::getenv("JAKA_TEST_DOMAIN_ID"), nullptr);
    ASSERT_STREQ(std::getenv("ROS_DOMAIN_ID"), std::getenv("JAKA_TEST_DOMAIN_ID"));
    const auto domain = std::stoi(std::getenv("ROS_DOMAIN_ID"));
    ASSERT_GE(domain, 80);
    ASSERT_LE(domain, 101);
    ASSERT_STREQ(std::getenv("ROS_LOCALHOST_ONLY"), "1");
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::InitOptions options;
    options.set_domain_id(static_cast<size_t>(domain));
    rclcpp::init(argc, argv, options);
    auto probe = std::make_shared<rclcpp::Node>("interface_test_domain_probe");
    std::this_thread::sleep_for(700ms);
    ASSERT_EQ(probe->get_node_names(), std::vector<std::string>{"/interface_test_domain_probe"});
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(TechniqueTaskRosInterfaceTest, ProbesNeverReserveOrDispatchEvenWhenMalformed)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("probe_safety_server");
  auto client_node = std::make_shared<rclcpp::Node>("probe_safety_client");
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  auto client = rclcpp_action::create_client<Action>(client_node, "/massage_task/execute_technique_task");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard spin_guard(executor, spin_thread);
  ASSERT_TRUE(client->wait_for_action_server(2s));
  for (unsigned i = 0; i < 4; ++i) {
    Action::Goal probe;
    probe.communication_probe = true;
    probe.execute = true;
    probe.parameters_confirmed = true;
    probe.execution_mode = 255U;
    probe.environment = 255U;
    auto reply = client->async_send_goal(probe);
    ASSERT_TRUE(wait_ready(reply));
    EXPECT_FALSE(reply.get());
    EXPECT_FALSE(orchestrator->active());
    EXPECT_TRUE(dispatcher->calls.empty());
  }
  auto sent = client->async_send_goal(goal("after_probes", {"press"}));
  ASSERT_TRUE(wait_ready(sent));
  auto handle = sent.get();
  ASSERT_TRUE(handle);  // 通信探测未占用 30 s 的待接收任务保留槽。
  dispatcher->wait_until_entered();
  Action::Goal probe;
  probe.communication_probe = true;
  auto reply = client->async_send_goal(probe);
  ASSERT_TRUE(wait_ready(reply));
  EXPECT_FALSE(reply.get());
  EXPECT_TRUE(orchestrator->active());
  auto canceled = client->async_cancel_goal(handle);
  ASSERT_TRUE(wait_ready(canceled));
  EXPECT_EQ(canceled.get()->goals_canceling.size(), 1U);
  auto result = client->async_get_result(handle);
  ASSERT_TRUE(wait_ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(dispatcher->calls, std::vector<std::string>{"press"});
}

TEST_F(TechniqueTaskRosInterfaceTest, RunsActionAndServesState)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(
    dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("technique_task_server_test");
  auto client_node = std::make_shared<rclcpp::Node>("technique_task_client_test");
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  rclcpp_action::Client<Action>::SharedPtr client =
    rclcpp_action::create_client<Action>(
    client_node, "/massage_task/execute_technique_task");
  auto update_client = client_node->create_client<
    massage_msgs::srv::UpdateTechniqueTask>(
    "/massage_task/update_technique_task");
  auto state_client = client_node->create_client<
    massage_msgs::srv::GetTechniqueTaskState>(
    "/massage_task/get_technique_task_state");

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard spin_guard(executor, spin_thread);

  ASSERT_TRUE(client->wait_for_action_server(2s));
  auto goal_future = client->async_send_goal(goal("task", {"first"}));
  ASSERT_TRUE(wait_ready(goal_future));
  auto goal_handle = goal_future.get();
  ASSERT_TRUE(goal_handle);

  dispatcher->wait_until_entered();
  auto state_request =
    std::make_shared<massage_msgs::srv::GetTechniqueTaskState::Request>();
  state_request->task_id = "task";
  auto state_future = state_client->async_send_request(state_request);
  ASSERT_TRUE(wait_ready(state_future));
  const auto state_response = state_future.get();
  EXPECT_TRUE(state_response->active);
  EXPECT_EQ(state_response->task_id, "task");

  dispatcher->release();
  auto result_future = client->async_get_result(goal_handle);
  ASSERT_TRUE(wait_ready(result_future));
  const auto action_result = result_future.get();
  EXPECT_EQ(action_result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(action_result.result->success);

}

TEST_F(TechniqueTaskRosInterfaceTest, UpdatesFutureSegmentsAndCancels)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(
    dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("technique_task_server_test_2");
  auto client_node = std::make_shared<rclcpp::Node>("technique_task_client_test_2");
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  auto client = rclcpp_action::create_client<Action>(
    client_node, "/massage_task/execute_technique_task");
  auto update_client = client_node->create_client<
    massage_msgs::srv::UpdateTechniqueTask>(
    "/massage_task/update_technique_task");

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard spin_guard(executor, spin_thread);

  ASSERT_TRUE(client->wait_for_action_server(2s));
  auto goal_future = client->async_send_goal(goal("task_2", {"first", "second"}));
  ASSERT_TRUE(wait_ready(goal_future));
  auto goal_handle = goal_future.get();
  ASSERT_TRUE(goal_handle);
  dispatcher->wait_until_entered();

  auto update_request =
    std::make_shared<massage_msgs::srv::UpdateTechniqueTask::Request>();
  update_request->task_id = "task_2";
  update_request->expected_revision = 0U;
  update_request->first_replaced_segment = 1U;
  update_request->replacement_segments.push_back(
    massage_task::to_ros(segment("replacement")));
  auto update_future = update_client->async_send_request(update_request);
  ASSERT_TRUE(wait_ready(update_future));
  const auto update_response = update_future.get();
  ASSERT_TRUE(update_response->accepted);
  EXPECT_EQ(update_response->applied_revision, 1U);

  ASSERT_TRUE(client->async_cancel_goal(goal_handle).wait_for(2s) ==
    std::future_status::ready);
  auto result_future = client->async_get_result(goal_handle);
  ASSERT_TRUE(wait_ready(result_future));
  const auto action_result = result_future.get();
  EXPECT_EQ(action_result.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(dispatcher->calls.size(), 1U);

}

class DelayedAcceptance
{
public:
  using ServerHandle = massage_task::TechniqueTaskRosInterface::GoalHandle;

  void capture(std::shared_ptr<ServerHandle> handle)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    handles_.push_back(std::move(handle));
    condition_.notify_all();
  }

  std::shared_ptr<ServerHandle> wait_for(std::size_t index)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!condition_.wait_for(lock, 3s, [&]() {return handles_.size() > index;})) {
      return nullptr;
    }
    return handles_[index];
  }

private:
  std::mutex mutex_;
  std::condition_variable condition_;
  std::vector<std::shared_ptr<ServerHandle>> handles_;
};

TEST_F(TechniqueTaskRosInterfaceTest, MissingAcceptanceReleasesOnlyAfterExpiry)
{
  using Access = massage_task::TechniqueTaskRosInterfaceTestAccess;
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("missing_acceptance_server_test");
  auto client_node = std::make_shared<rclcpp::Node>("missing_acceptance_client_test");
  DelayedAcceptance delayed;
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  Access::intercept(interface, [&](auto handle) {delayed.capture(handle);});
  auto client = rclcpp_action::create_client<Action>(
    client_node, "/massage_task/execute_technique_task");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard guard(executor, spin_thread);

  ASSERT_TRUE(client->wait_for_action_server(2s));
  auto lost = client->async_send_goal(goal("lost", {"must_not_execute"}));
  ASSERT_TRUE(wait_ready(lost));
  ASSERT_TRUE(lost.get());
  auto old_handle = delayed.wait_for(0U);
  ASSERT_TRUE(old_handle);
  EXPECT_FALSE(orchestrator->active());
  EXPECT_TRUE(dispatcher->calls.empty());

  auto blocked = client->async_send_goal(goal("blocked", {"blocked"}));
  ASSERT_TRUE(wait_ready(blocked));
  EXPECT_FALSE(blocked.get());
  Access::age_pending(interface, old_handle->get_goal_id());
  auto next = client->async_send_goal(goal("next", {"next"}));
  ASSERT_TRUE(wait_ready(next));
  auto next_handle = next.get();
  ASSERT_TRUE(next_handle);
  auto accepted = delayed.wait_for(1U);
  ASSERT_TRUE(accepted);
  Access::accept(interface, accepted);
  dispatcher->wait_until_entered();
  dispatcher->release();
  auto result = client->async_get_result(next_handle);
  ASSERT_TRUE(wait_ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(dispatcher->calls, std::vector<std::string>{"next"});
  // 确认孤立 Goal 未再次占用执行权后，再结束它。
  Access::accept(interface, old_handle);
}

TEST_F(TechniqueTaskRosInterfaceTest, CancelBeforeAcceptanceNeverDispatches)
{
  using Access = massage_task::TechniqueTaskRosInterfaceTestAccess;
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("cancel_before_acceptance_server");
  auto client_node = std::make_shared<rclcpp::Node>("cancel_before_acceptance_client");
  DelayedAcceptance delayed;
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  Access::intercept(interface, [&](auto handle) {delayed.capture(handle);});
  auto client = rclcpp_action::create_client<Action>(
    client_node, "/massage_task/execute_technique_task");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard guard(executor, spin_thread);
  ASSERT_TRUE(client->wait_for_action_server(2s));
  auto sent = client->async_send_goal(goal("early_cancel", {"must_not_execute"}));
  ASSERT_TRUE(wait_ready(sent));
  auto handle = sent.get();
  ASSERT_TRUE(handle);
  auto server_handle = delayed.wait_for(0U);
  ASSERT_TRUE(server_handle);
  auto cancel = client->async_cancel_goal(handle);
  ASSERT_TRUE(wait_ready(cancel));
  EXPECT_EQ(cancel.get()->goals_canceling.size(), 1U);
  Access::accept(interface, server_handle);
  auto result = client->async_get_result(handle);
  ASSERT_TRUE(wait_ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  orchestrator->wait();
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST_F(TechniqueTaskRosInterfaceTest, ExpiredAcceptanceAbortsWithoutExecution)
{
  using Access = massage_task::TechniqueTaskRosInterfaceTestAccess;
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("expired_acceptance_server_test");
  auto client_node = std::make_shared<rclcpp::Node>("expired_acceptance_client_test");
  DelayedAcceptance delayed;
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  Access::intercept(interface, [&](auto handle) {delayed.capture(handle);});
  auto client = rclcpp_action::create_client<Action>(
    client_node, "/massage_task/execute_technique_task");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard guard(executor, spin_thread);

  ASSERT_TRUE(client->wait_for_action_server(2s));
  auto sent = client->async_send_goal(goal("expired", {"must_not_execute"}));
  ASSERT_TRUE(wait_ready(sent));
  auto handle = sent.get();
  ASSERT_TRUE(handle);
  auto accepted = delayed.wait_for(0U);
  ASSERT_TRUE(accepted);
  Access::age_pending(interface, accepted->get_goal_id());
  Access::accept(interface, accepted);
  auto result = client->async_get_result(handle);
  ASSERT_TRUE(wait_ready(result));
  const auto response = result.get();
  EXPECT_EQ(response.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_NE(response.result->message.find("未启动任务"), std::string::npos);
  EXPECT_FALSE(orchestrator->active());
  EXPECT_TRUE(dispatcher->calls.empty());
}

TEST_F(TechniqueTaskRosInterfaceTest, LateAcceptanceCannotReleaseNewPendingOrActiveGoal)
{
  using Access = massage_task::TechniqueTaskRosInterfaceTestAccess;
  auto dispatcher = std::make_shared<FakeDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(dispatcher);
  auto server_node = std::make_shared<rclcpp::Node>("late_acceptance_server_test");
  auto client_node = std::make_shared<rclcpp::Node>("late_acceptance_client_test");
  DelayedAcceptance delayed;
  massage_task::TechniqueTaskRosInterface interface(server_node, orchestrator);
  Access::intercept(interface, [&](auto handle) {delayed.capture(handle);});
  auto client = rclcpp_action::create_client<Action>(
    client_node, "/massage_task/execute_technique_task");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(server_node);
  executor.add_node(client_node);
  std::thread spin_thread([&]() {executor.spin();});
  SpinGuard guard(executor, spin_thread);
  ASSERT_TRUE(client->wait_for_action_server(2s));

  std::vector<std::shared_ptr<Access::GoalHandle>> stale;
  std::vector<rclcpp_action::ClientGoalHandle<Action>::SharedPtr> stale_clients;
  for (std::size_t i = 0U; i < 2U; ++i) {
    auto sent = client->async_send_goal(goal("old_" + std::to_string(i), {"old"}));
    ASSERT_TRUE(wait_ready(sent));
    ASSERT_TRUE(sent.get());
    stale_clients.push_back(sent.get());
    auto handle = delayed.wait_for(i);
    ASSERT_TRUE(handle);
    stale.push_back(handle);
    Access::age_pending(interface, handle->get_goal_id());
  }
  auto sent = client->async_send_goal(goal("current", {"current"}));
  ASSERT_TRUE(wait_ready(sent));
  auto current = sent.get();
  ASSERT_TRUE(current);
  auto current_server = delayed.wait_for(2U);
  ASSERT_TRUE(current_server);

  Access::accept(interface, stale[0]);
  auto pending_block = client->async_send_goal(goal("pending_block", {"blocked"}));
  ASSERT_TRUE(wait_ready(pending_block));
  EXPECT_FALSE(pending_block.get());
  Access::accept(interface, current_server);
  dispatcher->wait_until_entered();
  Access::accept(interface, stale[1]);
  EXPECT_TRUE(orchestrator->active());
  auto active_block = client->async_send_goal(goal("active_block", {"blocked"}));
  ASSERT_TRUE(wait_ready(active_block));
  EXPECT_FALSE(active_block.get());
  for (const auto & old : stale_clients) {
    auto result = client->async_get_result(old);
    ASSERT_TRUE(wait_ready(result));
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  }
  dispatcher->release();
  auto result = client->async_get_result(current);
  ASSERT_TRUE(wait_ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(dispatcher->calls, std::vector<std::string>{"current"});
}

}  // 匿名命名空间

TEST_F(TechniqueTaskRosInterfaceTest, RecoveryDeduplicationExpiresWithContactSession)
{
  auto dispatcher = std::make_shared<FakeDispatcher>();
  dispatcher->recovery_session = "old_session";
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(dispatcher);
  auto node = std::make_shared<rclcpp::Node>("recovery_history_test");
  massage_task::TechniqueTaskRosInterface interface(node, orchestrator);
  using Access = massage_task::TechniqueTaskRosInterfaceTestAccess;
  const auto accepted = rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  for (unsigned i = 0; i < 128U; ++i)
    ASSERT_EQ(Access::reserve_recovery(interface, "task", 1U, "old_session",
      "recover_" + std::to_string(i)), accepted);
  EXPECT_EQ(Access::reserve_recovery(interface, "task", 1U, "old_session", "recover_0"),
    rclcpp_action::GoalResponse::REJECT);
  // 失配请求不得清空有效会话的记录。
  EXPECT_EQ(Access::reserve_recovery(interface, "task", 1U, "fake_session", "recover_0"),
    rclcpp_action::GoalResponse::REJECT);
  EXPECT_EQ(Access::reserve_recovery(interface, "task", 1U, "old_session", "recover_0"),
    rclcpp_action::GoalResponse::REJECT);
  dispatcher->recovery_session = "new_session";
  EXPECT_EQ(Access::reserve_recovery(interface, "task", 2U, "new_session", "recover_0"), accepted);
  EXPECT_TRUE(dispatcher->calls.empty());
}
