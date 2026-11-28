#include <chrono>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <cstdio>
#include <future>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

#include "gtest/gtest.h"
#include "massage_task_client/task_request_client.hpp"

namespace
{

using namespace std::chrono_literals;
using Client = massage_task_client::TaskRequestClient;
using Action = Client::Action;
using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;

Client::Config config()
{
  Client::Config value;
  value.action_name = "/client_protocol_test/execute";
  value.update_service_name = "/client_protocol_test/update";
  value.state_service_name = "/client_protocol_test/state";
  value.expected_environment = Action::Goal::ENVIRONMENT_SIMULATION;
  return value;
}

Action::Goal goal(const std::string & id)
{
  Action::Goal value;
  value.task_id = id;
  value.revision = 1U;
  value.environment = Action::Goal::ENVIRONMENT_SIMULATION;
  value.execution_mode = Action::Goal::EXECUTION_PLAN_ONLY;
  Client::Segment segment;
  segment.segment_id = "press";
  segment.repetitions = 1U;
  segment.technique = Client::Segment::TECHNIQUE_PRESS;
  segment.work_point.target_id = "manual_point";
  segment.work_point.revision = 1U;
  segment.work_point.frame_id = "world";
  segment.work_point.source = "manual_test";
  segment.work_point.position.x = -0.47;
  segment.work_point.position.y = 0.15;
  segment.work_point.position.z = 0.28;
  segment.direction.revision = 1U;
  segment.direction.profile = "world_z_y";
  segment.direction.surface_normal.z = 1.0;
  segment.direction.tangent_direction.y = 1.0;
  segment.press_stroke = 0.004;
  segment.press_cycle_duration = 0.6;
  segment.press_cycles = 1U;
  segment.press_sample_period = 0.02;
  segment.press_maximum_speed = 0.02;
  value.segments.push_back(segment);
  return value;
}

template<typename Future>
bool ready(Future & future)
{
  return future.wait_for(3s) == std::future_status::ready;
}

class TaskRequestClientRosTest : public ::testing::Test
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
    rclcpp::InitOptions options;
    options.set_domain_id(static_cast<size_t>(domain));
    rclcpp::init(argc, nullptr, options);
    auto probe = std::make_shared<rclcpp::Node>("client_test_domain_probe");
    std::this_thread::sleep_for(700ms);
    ASSERT_EQ(probe->get_node_names(), std::vector<std::string>{"/client_test_domain_probe"});
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    server_node_ = std::make_shared<rclcpp::Node>("client_protocol_server_test");
    client_node_ = std::make_shared<rclcpp::Node>("client_protocol_client_test");
    action_group_ = server_node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    executor_.add_node(server_node_);
    executor_.add_node(client_node_);
    spin_thread_ = std::thread([this]() {
          executor_.spin();
        });
  }

  void TearDown() override
  {
    executor_.cancel();
    if (spin_thread_.joinable())
      spin_thread_.join();
    executor_.remove_node(server_node_);
    executor_.remove_node(client_node_);
    server_node_.reset();
    client_node_.reset();
  }

  rclcpp_action::Server<Action>::SharedPtr action_server(
    std::function<void(std::shared_ptr<ServerHandle>)> accepted = {})
  {
    return rclcpp_action::create_server<Action>(
      server_node_, config().action_name,
      [](const auto &, auto request) {
        return request->communication_probe || request->task_id == "reject" ?
               rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](auto) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [accepted](auto handle) {
        if (accepted)
          accepted(handle);
      },
      rcl_action_server_get_default_options(), action_group_);
  }

  rclcpp::Node::SharedPtr server_node_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::CallbackGroup::SharedPtr action_group_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 2};
  std::thread spin_thread_;
};

TEST_F(TaskRequestClientRosTest, UsesConfiguredDiscoveryTimeout)
{
  auto settings = config();
  settings.discovery_timeout = 100ms;
  Client client(client_node_, settings);
  const auto started = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.wait_for_servers());
  const auto elapsed = std::chrono::steady_clock::now() - started;
  EXPECT_GE(elapsed, 90ms);
  EXPECT_LT(elapsed, 500ms);
  EXPECT_FALSE(client.wait_for_servers(0ms));
}

TEST_F(TaskRequestClientRosTest, DiscoveryEndpointsShareOneDeadline)
{
  auto settings = config();
  settings.discovery_timeout = 800ms;
  Client client(client_node_, settings);
  auto delayed_server = std::async(std::launch::async, [this]() {
        std::this_thread::sleep_for(550ms);
        return action_server();
      });
  const auto started = std::chrono::steady_clock::now();
  EXPECT_FALSE(client.wait_for_servers());
  const auto elapsed = std::chrono::steady_clock::now() - started;
  auto server = delayed_server.get();
  EXPECT_GE(elapsed, 750ms);
  EXPECT_LT(elapsed, 1100ms);
}

TEST_F(TaskRequestClientRosTest, RejectsNegativeTimeoutsAndInvalidRequests)
{
  auto settings = config();
  settings.discovery_timeout = -1ms;
  EXPECT_THROW(Client(client_node_, settings), std::invalid_argument);
  Client client(client_node_, config());
  EXPECT_THROW(client.wait_for_servers(-1ms), std::invalid_argument);
  auto request = goal("invalid");
  request.segments.front().work_point.frame_id = "camera";
  EXPECT_THROW(client.async_send_goal(request), std::invalid_argument);
  request = goal("wrong_environment");
  request.environment = Action::Goal::ENVIRONMENT_REAL;
  EXPECT_THROW(client.async_send_goal(request), std::invalid_argument);
  EXPECT_THROW(client.async_get_result(nullptr), std::invalid_argument);
  EXPECT_THROW(client.async_cancel_goal(nullptr), std::invalid_argument);
  EXPECT_THROW(client.async_update(nullptr), std::invalid_argument);
  EXPECT_THROW(client.async_get_state(nullptr), std::invalid_argument);
}

TEST_F(TaskRequestClientRosTest, SendsFeedbackUpdatesStateCancelAndNextGoal)
{
  std::mutex mutex;
  std::condition_variable condition;
  std::vector<std::shared_ptr<ServerHandle> > handles;
  std::uint64_t revision = 1U;
  std::string replacement_id;
  auto server = action_server([&](auto handle) {
        std::lock_guard<std::mutex> lock(mutex);
        handles.push_back(handle);
        condition.notify_all();
      });
  auto update_server = server_node_->create_service<Client::UpdateService>(
    config().update_service_name, [&](Client::UpdateService::Request::SharedPtr request,
    Client::UpdateService::Response::SharedPtr response) {
      std::lock_guard<std::mutex> lock(mutex);
      response->accepted = request->task_id == "first" &&
      request->expected_revision == revision && request->first_replaced_segment == 1U;
      if (response->accepted)
      {
        replacement_id = request->replacement_segments.front().segment_id;
        ++revision;
      }
      response->applied_revision = revision;
    });
  auto state_server = server_node_->create_service<Client::StateService>(
    config().state_service_name, [&](Client::StateService::Request::SharedPtr,
    Client::StateService::Response::SharedPtr response) {
      std::lock_guard<std::mutex> lock(mutex);
      response->active = !handles.empty() && handles.back()->is_active();
      response->task_id = handles.empty() ? "" : handles.back()->get_goal()->task_id;
      response->task_revision = revision;
    });
  Client client(client_node_, config());
  ASSERT_TRUE(client.wait_for_servers(2s));
  EXPECT_TRUE(client.wait_for_servers(0ms));
  auto probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  ASSERT_FALSE(probe.get());
  auto rejected = client.async_send_goal(goal("reject"));
  ASSERT_TRUE(ready(rejected));
  EXPECT_FALSE(rejected.get());
  std::promise<std::string> feedback_promise;
  auto feedback = feedback_promise.get_future();
  probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  ASSERT_FALSE(probe.get());
  auto sent = client.async_send_goal(goal("first"), [&](auto message) {
        feedback_promise.set_value(message->task_id);
      });
  ASSERT_TRUE(ready(sent));
  auto first = sent.get();
  ASSERT_TRUE(first);
  std::shared_ptr<ServerHandle> first_server;
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(condition.wait_for(lock, 3s, [&]() {
        return handles.size() == 1U;
      }));
    first_server = handles.front();
  }
  auto message = std::make_shared<Action::Feedback>();
  message->task_id = "first";
  first_server->publish_feedback(message);
  ASSERT_TRUE(ready(feedback));
  EXPECT_EQ(feedback.get(), "first");
  auto update = std::make_shared<Client::UpdateService::Request>();
  update->task_id = "first";
  update->expected_revision = 1U;
  update->first_replaced_segment = 1U;
  update->replacement_segments = goal("replacement").segments;
  update->replacement_segments.front().segment_id = "replacement";
  auto updated = client.async_update(update);
  ASSERT_TRUE(ready(updated));
  ASSERT_TRUE(updated.get()->accepted);
  EXPECT_EQ(updated.get()->applied_revision, 2U);
  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(replacement_id, "replacement");
  }
  auto stale = client.async_update(update);
  ASSERT_TRUE(ready(stale));
  EXPECT_FALSE(stale.get()->accepted);
  auto query = std::make_shared<Client::StateService::Request>();
  query->task_id = "first";
  auto state = client.async_get_state(query);
  ASSERT_TRUE(ready(state));
  EXPECT_TRUE(state.get()->active);
  EXPECT_EQ(state.get()->task_id, "first");
  EXPECT_EQ(state.get()->task_revision, 2U);
  auto canceled = client.async_cancel_goal(first);
  ASSERT_TRUE(ready(canceled));
  ASSERT_EQ(canceled.get()->goals_canceling.size(), 1U);
  auto canceled_result = std::make_shared<Action::Result>();
  first_server->canceled(canceled_result);
  auto result = client.async_get_result(first);
  ASSERT_TRUE(ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  state = client.async_get_state(query);
  ASSERT_TRUE(ready(state));
  EXPECT_FALSE(state.get()->active);

  probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  ASSERT_FALSE(probe.get());
  sent = client.async_send_goal(goal("next"));
  ASSERT_TRUE(ready(sent));
  auto next = sent.get();
  ASSERT_TRUE(next);
  std::shared_ptr<ServerHandle> next_server;
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(condition.wait_for(lock, 3s, [&]() {
        return handles.size() == 2U;
      }));
    next_server = handles.back();
  }
  auto completed = std::make_shared<Action::Result>();
  completed->success = true;
  next_server->succeed(completed);
  result = client.async_get_result(next);
  ASSERT_TRUE(ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(TaskRequestClientRosTest, RequiresFreshSameClientProbeBeforeEveryGoal)
{
  auto server = action_server();
  Client client(client_node_, config());
  ASSERT_TRUE(client.wait_for_servers(100ms) == false);  // 本测试不创建其他服务。
  EXPECT_THROW(client.async_send_goal(goal("unprepared")), std::runtime_error);
  EXPECT_THROW(client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_REAL), std::invalid_argument);
  EXPECT_THROW(client.async_probe_goal_channel(255U), std::invalid_argument);
  auto probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  EXPECT_FALSE(probe.get());
  client.invalidate_goal_channel();
  EXPECT_THROW(client.async_send_goal(goal("invalidated")), std::runtime_error);
  probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  EXPECT_FALSE(probe.get());
  auto rejected = client.async_send_goal(goal("reject"));
  ASSERT_TRUE(ready(rejected));
  EXPECT_FALSE(rejected.get());
  EXPECT_THROW(client.async_send_goal(goal("reject")), std::runtime_error);
  auto disguised = goal("probe");
  disguised.communication_probe = true;
  EXPECT_THROW(client.async_send_goal(disguised), std::invalid_argument);
}

TEST_F(TaskRequestClientRosTest, LateExpiredProbeDoesNotRearmPreparation)
{
  std::promise<void> entered;
  auto entered_future = entered.get_future();
  std::promise<void> release;
  auto release_future = release.get_future().share();
  auto server = rclcpp_action::create_server<Action>(
    server_node_, config().action_name,
    [&](const auto &, auto) {
      entered.set_value();
      release_future.wait_for(2s);
      return rclcpp_action::GoalResponse::REJECT;
    },
    [](auto) {
      return rclcpp_action::CancelResponse::REJECT;
    }, [](auto) {
    });
  Client client(client_node_, config());
  (void)client.wait_for_servers(2s);
  auto probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  const bool reached = ready(entered_future);
  client.invalidate_goal_channel();
  release.set_value();
  ASSERT_TRUE(reached);
  ASSERT_TRUE(ready(probe));
  EXPECT_FALSE(probe.get());
  EXPECT_THROW(client.async_send_goal(goal("late")), std::runtime_error);
}

TEST_F(TaskRequestClientRosTest, BoundsUnansweredProbesAndExpiredRepliesReleaseCapacity)
{
  std::promise<void> entered;
  auto entered_future = entered.get_future();
  std::promise<void> release;
  auto release_future = release.get_future().share();
  std::atomic_uint requests{0U};
  auto server = rclcpp_action::create_server<Action>(
    server_node_, config().action_name,
    [&](const auto &, auto request) {
      EXPECT_TRUE(request->communication_probe);
      if (requests.fetch_add(1U) == 0U)
        entered.set_value();
      release_future.wait_for(2s);
      return rclcpp_action::GoalResponse::REJECT;
    }, [](auto) {
      return rclcpp_action::CancelResponse::REJECT;
    }, [](auto) {
    });
  auto bounded_config = config();
  bounded_config.maximum_unanswered_probes = 2U;
  Client client(client_node_, bounded_config);
  (void)client.wait_for_servers(100ms);
  auto first = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  const bool reached = ready(entered_future);
  auto second = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  EXPECT_THROW(client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION), std::runtime_error);
  EXPECT_EQ(client.goal_channel_diagnostics().unanswered_probes, 2U);
  EXPECT_EQ(client.goal_channel_diagnostics().probe_limit_rejections, 1U);
  release.set_value();
  ASSERT_TRUE(reached);
  ASSERT_TRUE(ready(first));
  ASSERT_TRUE(ready(second));
  EXPECT_FALSE(first.get());
  EXPECT_FALSE(second.get());
  EXPECT_EQ(client.goal_channel_diagnostics().unanswered_probes, 0U);
  EXPECT_EQ(client.goal_channel_diagnostics().probe_replies, 2U);
  EXPECT_THROW(client.async_send_goal(goal("expired")), std::runtime_error);
  auto fresh = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(fresh));
  EXPECT_FALSE(fresh.get());
  EXPECT_EQ(client.goal_channel_diagnostics().unanswered_probes, 0U);
  EXPECT_EQ(requests.load(), 3U);  // 超过上限的请求未发送。
  auto invalid = config();
  invalid.maximum_unanswered_probes = 0U;
  EXPECT_THROW(Client(client_node_, invalid), std::invalid_argument);
}

TEST_F(TaskRequestClientRosTest, IncorrectlyAcceptedProbeDoesNotAllowTask)
{
  auto server = rclcpp_action::create_server<Action>(
    server_node_, config().action_name,
    [](const auto &, auto) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](auto) {
      return rclcpp_action::CancelResponse::REJECT;
    },
    [](auto handle) {
      handle->abort(std::make_shared<Action::Result>());
    });
  Client client(client_node_, config());
  (void)client.wait_for_servers(2s);
  auto probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  EXPECT_TRUE(probe.get());
  EXPECT_THROW(client.async_send_goal(goal("unexpected")), std::runtime_error);
}

TEST_F(TaskRequestClientRosTest, ProbeDuringTaskDoesNotReplaceGoalOrPreventCancel)
{
  std::promise<std::shared_ptr<ServerHandle> > accepted;
  auto accepted_future = accepted.get_future();
  auto server = action_server([&](auto handle) {
        accepted.set_value(handle);
      });
  Client active(client_node_, config());
  (void)active.wait_for_servers(2s);
  auto probe = active.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  ASSERT_TRUE(ready(probe));
  ASSERT_FALSE(probe.get());
  auto sent = active.async_send_goal(goal("active"));
  ASSERT_TRUE(ready(sent));
  auto handle = sent.get();
  ASSERT_TRUE(handle);
  ASSERT_TRUE(ready(accepted_future));
  auto server_handle = accepted_future.get();
  Client newcomer(client_node_, config());
  (void)newcomer.wait_for_servers(2s);
  const char * arm = std::getenv("JAKA_TEST_REPLY_HOLD_ONCE");
  if (arm)
  {
    std::remove((std::string(arm) + ".entered").c_str());
    std::ofstream file(arm);
    file << "arm";
  }
  auto other_probe = newcomer.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
  if (arm)
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!std::ifstream(std::string(arm) + ".entered").good() &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(std::ifstream(std::string(arm) + ".entered").good());
  }
  const auto started = std::chrono::steady_clock::now();
  auto canceled = active.async_cancel_goal(handle);
  ASSERT_TRUE(ready(canceled));
  const auto elapsed = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  std::cout << "CANCEL_COMPETITION elapsed_ms=" << elapsed << std::endl;
  EXPECT_LT(elapsed, 1500.0);
  EXPECT_EQ(canceled.get()->goals_canceling.size(), 1U);
  server_handle->canceled(std::make_shared<Action::Result>());
  auto result = active.async_get_result(handle);
  ASSERT_TRUE(ready(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  if (!arm)
  {
    ASSERT_TRUE(ready(other_probe));
    EXPECT_FALSE(other_probe.get());
  }
  newcomer.invalidate_goal_channel();
}

TEST_F(TaskRequestClientRosTest, ExpiredRecoveryProbeCannotRearmAndDiagnosticsRemainIndependent)
{
  auto entered = std::make_shared<std::promise<void> >();
  auto entered_future = entered->get_future();
  std::atomic_int probes{0};
  const auto server = rclcpp_action::create_server<Client::Recovery>(server_node_,
      "/client_protocol_test/recover",
      [entered, &probes](const auto &, auto request) {
        if (request->communication_probe && ++probes == 1)
        {
          entered->set_value();
          std::this_thread::sleep_for(150ms);
        }
        return rclcpp_action::GoalResponse::REJECT;
      }, [](auto) {
        return rclcpp_action::CancelResponse::ACCEPT;
      }, [](auto) {
      },
      rcl_action_server_get_default_options(), action_group_);
  auto settings = config();
  settings.recovery_action_name = "/client_protocol_test/recover";
  settings.maximum_unanswered_probes = 1;
  Client client(client_node_, settings);
  ASSERT_TRUE(client.wait_for_recovery_server());
  auto probe = client.async_probe_recovery_channel();
  ASSERT_EQ(entered_future.wait_for(2s), std::future_status::ready);
  client.invalidate_recovery_channel();
  EXPECT_THROW(client.async_probe_recovery_channel(), std::runtime_error);
  ASSERT_TRUE(ready(probe));
  EXPECT_FALSE(probe.get());
  Client::Recovery::Goal recovery;
  recovery.recovery_id = "new_recovery";
  recovery.task_id = "original";
  recovery.expected_revision = 1;
  recovery.force_session_id = "original_session";
  recovery.execute = recovery.parameters_confirmed = true;
  EXPECT_THROW(client.async_recover_contact(recovery), std::runtime_error);
  EXPECT_EQ(client.recovery_channel_diagnostics().unanswered_probes, 0U);
  EXPECT_EQ(client.recovery_channel_diagnostics().probe_replies, 1U);
  EXPECT_EQ(client.recovery_channel_diagnostics().probe_limit_rejections, 1U);
  EXPECT_EQ(client.goal_channel_diagnostics().probes_started, 0U);
  probe = client.async_probe_recovery_channel();
  ASSERT_TRUE(ready(probe));
  EXPECT_FALSE(probe.get());
  auto sent = client.async_recover_contact(recovery);
  ASSERT_TRUE(ready(sent));
  EXPECT_FALSE(sent.get());
  EXPECT_THROW(client.async_recover_contact(recovery), std::runtime_error);
  EXPECT_THROW(client.async_recovery_result(nullptr), std::invalid_argument);
  EXPECT_THROW(client.async_cancel_recovery(nullptr), std::invalid_argument);
}

TEST_F(TaskRequestClientRosTest, DiscardsUnansweredStateRequestAndAllowsNextQuery)
{
  auto entered = std::make_shared<std::promise<void> >();
  auto entered_future = entered->get_future();
  auto release = std::make_shared<std::promise<void> >();
  const auto released = release->get_future().share();
  const auto service = server_node_->create_service<Client::StateService>(config().state_service_name,
      [entered, released](Client::StateService::Request::SharedPtr request, Client::StateService::Response::SharedPtr response) {
        if (request->task_id == "delayed")
        {
          entered->set_value();
          released.wait_for(2s);
        }
        response->task_id = request->task_id;
      });
  Client client(client_node_, config());
  auto request = std::make_shared<Client::StateService::Request>();
  request->task_id = "delayed";
  std::int64_t request_id;
  // 端点发现由创建的实际服务确认，避免首条请求早于 DDS 匹配。
  std::this_thread::sleep_for(300ms);
  auto pending = client.async_get_state(request, &request_id);
  ASSERT_EQ(entered_future.wait_for(2s), std::future_status::ready);
  EXPECT_TRUE(client.discard_state_request(request_id));
  EXPECT_FALSE(client.discard_state_request(request_id));
  release->set_value();
  request->task_id = "next";
  auto next = client.async_get_state(request);
  ASSERT_TRUE(ready(next));
  EXPECT_EQ(next.get()->task_id, "next");
}

}  // 匿名命名空间

TEST_F(TaskRequestClientRosTest, OfflineDraftValidationCannotAuthorizeAsyncSend)
{
  auto settings = config();
  settings.expected_environment = Action::Goal::ENVIRONMENT_REAL;
  Client client(client_node_, settings);
  auto request = goal("draft_must_not_send");
  request.environment = Action::Goal::ENVIRONMENT_REAL;
  request.execution_mode = Action::Goal::EXECUTION_COMPLIANT_CONTACT;
  auto &segment = request.segments.front();
  segment.press_stroke = segment.press_cycle_duration = segment.press_sample_period = 0.0;
  segment.press_maximum_speed = 0.0;
  segment.press_cycles = 0U;
  segment.current.enabled = true;
  segment.current.press_mode = massage_msgs::msg::CurrentTechniqueParameters::PRESS_FORCE_ROUND_TRIP;
  segment.current.cycles = 1U;
  segment.current.force_n = 0.0;
  segment.current.duration_s = 5.0;
  segment.current.speed_mm_s = 10.0;
  segment.transition_policy = Client::Segment::TRANSITION_REQUIRE_RELEASE;
  ASSERT_TRUE(Client::validate_goal(request, nullptr, true).valid);
  EXPECT_THROW(client.async_send_goal(request), std::invalid_argument);
  EXPECT_FALSE(request.execute);
  EXPECT_FALSE(request.parameters_confirmed);
}
