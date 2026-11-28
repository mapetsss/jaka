// 仅用于隔离仿真：使用正式 C++ 客户端探测、提交和取消。
// 在新鲜的实际 TCP 与目标 TCP 均到达按压深度后请求取消。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <thread>
#include "massage_task_client/task_request_client.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
using namespace std::chrono_literals;
using Client = massage_task_client::TaskRequestClient;
using Action = Client::Action;

int main(int argc, char ** argv)
{
  const char * raw = std::getenv("ROS_DOMAIN_ID");
  const char * local = std::getenv("ROS_LOCALHOST_ONLY");
  char * end = nullptr;
  const long domain = raw ? std::strtol(raw, &end, 10) : -1;
  if (!raw || !end || *end || domain < 1 || domain > 101 || domain == 66 ||
    !local || std::string(local) != "1")
    return 2;
  rclcpp::InitOptions init;
  init.set_domain_id(domain);
  rclcpp::init(argc, argv, init);
  auto node = std::make_shared<rclcpp::Node>("press_hold_cancel_sim_fixture");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  Client client(node);
  const auto wait = [&](auto & future, auto timeout) {
    if (executor.spin_until_future_complete(future, timeout) != rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("fixture request timeout; UNKNOWN; never resend");
  };
  int code = 1;
  Client::GoalHandle::SharedPtr accepted_handle;
  std::optional<Client::ResultFuture> pending_result;
  bool cancel_sent = false;
  try
  {
    if (!client.wait_for_servers())
      throw std::runtime_error("task endpoints unavailable");
    const auto graph = node->get_node_graph_interface();
    const auto graph_deadline = std::chrono::steady_clock::now() + 3s;
    while (true)
    {
      bool missing = false;
      const auto nodes = graph->get_node_names_and_namespaces();
      for (const auto & [name, ns] : nodes)
        if (name.find("driver") != std::string::npos)
          throw std::runtime_error("unexpected driver");
      for (const auto & endpoint : {"/massage_task/execute_technique_task/_action/send_goal",
                                    "/massage_task/execute_technique_task/_action/get_result",
                                    "/massage_task/execute_technique_task/_action/cancel_goal",
                                    "/massage_task/update_technique_task", "/massage_task/get_technique_task_state"})
      {
        std::vector<std::pair<std::string, std::string> > owners;
        for (const auto & [name, ns] : nodes)
        {
          const auto services = graph->get_service_names_and_types_by_node(name, ns);
          if (services.count(endpoint))
            owners.push_back({name, ns});
        }
        if (owners.empty())
          missing = true;
        else if (owners != std::vector<std::pair<std::string, std::string> >{{"technique_task_sim_node", "/"}})
          throw std::runtime_error(std::string("unexpected task endpoint owner: ") + endpoint);
      }
      for (const auto & topic : {"/joint_states", "/massage_mujoco/tcp/actual_pose", "/massage_mujoco/tcp/target_pose"})
      {
        const auto publishers = node->get_publishers_info_by_topic(topic);
        if (publishers.empty())
          missing = true;
        else if (publishers.size() != 1U)
          throw std::runtime_error(std::string("multiple simulation feedback publishers: ") + topic);
        else
        {
          const auto & publisher = publishers[0];
          // DDS 可能先发现端点，再关联节点身份；在同一期限内等待，
          // 身份未解析时禁止发送 Goal。
          if (publisher.node_name().empty() || publisher.node_name() == "_NODE_NAME_UNKNOWN_" ||
            publisher.node_namespace().empty() ||
            publisher.node_namespace() == "_NODE_NAMESPACE_UNKNOWN_")
          {
            missing = true;
            std::cerr << "waiting for simulation feedback identity: " << topic << " node="
                      << publisher.node_name() << " namespace=" << publisher.node_namespace() << '\n';
          }
          else if (publisher.node_name() != "massage_mujoco" || publisher.node_namespace() != "/")
            throw std::runtime_error(std::string("unexpected simulation feedback source: ") + topic +
                    " node=" + publisher.node_name() + " namespace=" + publisher.node_namespace());
        }
      }
      if (!missing)
        break;
      if (std::chrono::steady_clock::now() >= graph_deadline)
        throw std::runtime_error("simulation endpoint missing");
      executor.spin_some();
      std::this_thread::sleep_for(50ms);
    }
    bool prepared = false;
    for (int i = 0; i < 3 && !prepared; ++i)
    {
      auto probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
      if (executor.spin_until_future_complete(probe, 1200ms) != rclcpp::FutureReturnCode::SUCCESS)
      {
        client.invalidate_goal_channel();
        continue;
      }
      if (probe.get())
        throw std::runtime_error("probe was accepted");
      prepared = true;
    }
    if (!prepared)
      throw std::runtime_error("probe did not prepare the channel");
    Action::Goal goal;
    goal.task_id = "press_hold_cancel";
    goal.revision = 1;
    goal.environment = goal.ENVIRONMENT_SIMULATION;
    goal.execution_mode = goal.EXECUTION_FREE_SPACE;
    goal.execute = true;
    massage_msgs::msg::TechniqueSegment s;
    s.segment_id = "cancel_press";
    s.technique = s.TECHNIQUE_PRESS;
    s.repetitions = 1;
    s.work_point.target_id = "cancel_point";
    s.work_point.revision = 1;
    s.work_point.frame_id = "world";
    s.work_point.source = "fixture";
    s.work_point.position.x = -0.451238630147741;
    s.work_point.position.y = 0.156275068796867;
    s.work_point.position.z = 0.281381721182422;
    s.direction.revision = 1;
    s.direction.profile = "world_z_y";
    s.direction.surface_normal.z = 1;
    s.direction.tangent_direction.y = 1;
    s.press_stroke = .004;
    s.press_cycle_duration = std::acos(-1.) * .004 / .008;
    s.press_cycles = 2;
    s.press_hold_duration = 5;
    s.press_sample_period = .02;
    s.press_maximum_speed = .05;
    goal.segments = {s};
    using Pose = geometry_msgs::msg::PoseStamped;
    Pose actual, target, previous_target;
    bool target_stationary = false;
    std::chrono::steady_clock::time_point actual_at, target_at;
    const auto actual_sub = node->create_subscription<Pose>("/massage_mujoco/tcp/actual_pose", 10,
        [&](Pose::SharedPtr p) {
          actual = *p;
          actual_at = std::chrono::steady_clock::now();
        });
    const auto target_sub = node->create_subscription<Pose>("/massage_mujoco/tcp/target_pose", 10,
        [&](Pose::SharedPtr p) {
          const auto & a = previous_target.pose.position;
          const auto & b = p->pose.position;
          target_stationary = std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z) < 1e-8;
          previous_target = *p;
          target = *p;
          target_at = std::chrono::steady_clock::now();
        });
    auto running = std::make_shared<bool>(false);
    auto sent = client.async_send_goal(goal, [running](const auto & feedback) {
          *running = *running || feedback->phase == 4U;
        });
    wait(sent, 15s);
    const auto handle = sent.get();
    if (!handle)
      throw std::runtime_error("fixture Goal rejected");
    accepted_handle = handle;
    auto result = client.async_get_result(handle);
    pending_result = result;
    std::optional<std::chrono::steady_clock::time_point> stable;
    const auto deadline = std::chrono::steady_clock::now() + 40s;
    bool confirmed = false;
    const auto at_depth = [&](const Pose & p, double tolerance) {
      return p.header.frame_id == "world" &&
             std::hypot(std::hypot(p.pose.position.x - s.work_point.position.x,
               p.pose.position.y - s.work_point.position.y),
               p.pose.position.z - (s.work_point.position.z - s.press_stroke)) <= tolerance;
    };
    while (std::chrono::steady_clock::now() < deadline && result.wait_for(0s) != std::future_status::ready)
    {
      executor.spin_some();
      const auto now = std::chrono::steady_clock::now();
      if (*running && target_stationary && now - actual_at < 200ms && now - target_at < 200ms &&
        at_depth(target, 5e-5) && at_depth(actual, 5e-4))
      {
        if (!stable)
          stable = now;
        if (now - *stable >= 200ms)
        {
          confirmed = true;
          break;
        }
      }
      else
        stable.reset();
      std::this_thread::sleep_for(5ms);
    }
    if (!confirmed)
      throw std::runtime_error("holding not confirmed; attempt bounded cancellation for cleanup");
    std::cout << "HOLDING confirmed from fresh target and actual TCP; cancel now\n";
    const auto started = std::chrono::steady_clock::now();
    cancel_sent = true;
    auto canceled = client.async_cancel_goal(handle);
    wait(canceled, 15s);
    wait(result, 5s);
    const auto wrapped = result.get();
    if (!wrapped.result || wrapped.code != rclcpp_action::ResultCode::CANCELED ||
      !wrapped.result->stop_confirmed || !wrapped.result->recovery_confirmed || wrapped.result->recovery_required)
      throw std::runtime_error("cancel stop/recovery not confirmed; UNKNOWN");
    std::cout << "cancel_to_result_ms=" << std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count() << " stop_confirmed=true recovery_confirmed=true completed_cycles="
              << wrapped.result->completed_cycles << '\n';
    code = 0;
  }
  catch (const std::exception & error)
  {
    std::cerr << error.what() << '\n';
    try
    {
      if (accepted_handle && pending_result && pending_result->wait_for(0s) != std::future_status::ready)
      {
        if (!cancel_sent)
        {
          cancel_sent = true;
          auto canceled = client.async_cancel_goal(accepted_handle);
          wait(canceled, 3s);
          const auto response = canceled.get();
          if (!response || response->return_code != 0)
            std::cerr << "cleanup cancellation not accepted; stop remains unconfirmed\n";
        }
        wait(*pending_result, 5s);
      }
      if (pending_result)
      {
        const auto wrapped = pending_result->get();
        if (!wrapped.result || !wrapped.result->stop_confirmed || !wrapped.result->recovery_confirmed ||
          wrapped.result->recovery_required)
          std::cerr << "cleanup stop/recovery unconfirmed; outcome UNKNOWN\n";
        else
          std::cerr << "cleanup stop/recovery confirmed\n";
      }
      else
        std::cerr << "no accepted Goal identity available; cleanup cannot confirm server outcome\n";
    } catch (const std::exception & cleanup_error)
    {
      std::cerr << "cleanup failure (primary error preserved): " << cleanup_error.what() << '\n';
    }
  }
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return code;
}
