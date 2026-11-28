// 通过正式 C++ 请求核心完成三个接触任务；额外的拒绝请求验证恢复锁存。
// 业务任务不自动重发。
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <thread>
#include "massage_task_client/task_request_client.hpp"
using namespace std::chrono_literals;
using Client = massage_task_client::TaskRequestClient;
using Action = Client::Action;
using Contact = massage_msgs::msg::PressContactState;
namespace
{
void require(bool value, const std::string & why)
{
  if (!value)
    throw std::runtime_error(why);
}
Action::Goal goal(const std::string & id, int cycles, double hold)
{
  Action::Goal g;
  g.task_id = id;
  g.revision = 1;
  g.environment = g.ENVIRONMENT_SIMULATION;
  g.execution_mode = g.EXECUTION_COMPLIANT_CONTACT;
  g.execute = g.parameters_confirmed = true;
  Client::Segment s;
  s.segment_id = "press";
  s.technique = s.TECHNIQUE_PRESS;
  s.repetitions = 1;
  s.work_point.target_id = "slider_surface";
  s.work_point.revision = 1;
  s.work_point.frame_id = "world";
  s.work_point.source = "isolated_physics_fixture";
  s.direction.revision = 1;
  s.direction.profile = "world_z_y";
  s.direction.surface_normal.z = 1;
  s.direction.tangent_direction.y = 1;
  s.press_force.enabled = true;
  s.press_force.profile_id = "isolated_slider";
  s.press_force.profile_revision = 1;
  s.press_force.target_normal_force = 2;
  s.press_cycles = cycles;
  s.press_hold_duration = hold;
  g.segments = {s};
  return g;
}
}
int main(int argc, char ** argv)
{
  const char * raw = std::getenv("ROS_DOMAIN_ID"), * agreement = std::getenv("JAKA_FIXTURE_DOMAIN_ID");
  const char * local = std::getenv("ROS_LOCALHOST_ONLY");
  const std::string text = raw?raw:"";
  int domain = 0;
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), domain);
  if (!agreement || text != agreement || parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() ||
    domain < 1 || domain > 101 || domain == 66 || !local || std::string(local) != "1" || argc != 2)
    return 2;
  std::ofstream trace(argv[1]);
  if (!trace)
    return 2;
  trace << "wall_s,task,phase,stage,cycle,force_n,effective_s,hold_wall_s,off,unloaded,separated,session,depth_m,lateral_m,wrench_age_s,tcp_age_s,mode_age_s\n";
  const auto began = std::chrono::steady_clock::now();
  std::cout << std::setprecision(15) << "CLIENT_TIME_BASE monotonic_s="
            << std::chrono::duration<double>(began.time_since_epoch()).count() << '\n' << std::flush;
  rclcpp::InitOptions init;
  init.set_domain_id(domain);
  rclcpp::init(argc, argv, init);
  auto node = std::make_shared<rclcpp::Node>("press_force_sim_client");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  Client::Config config;
  config.expected_environment = Action::Goal::ENVIRONMENT_SIMULATION;
  Client client(node, config);
  int code = 1;
  try
  {
    const auto wait = [&](auto & f, auto timeout) {
      require(executor.spin_until_future_complete(f, timeout) == rclcpp::FutureReturnCode::SUCCESS,
        "request timeout: UNKNOWN; no business resend or later task");
    };
    require(client.wait_for_servers(), "formal task endpoints missing");
    require(client.wait_for_recovery_server(), "formal recovery endpoint missing");
    const auto check_graph = [&] {
      const auto deadline = std::chrono::steady_clock::now() + 3s;
      while (true) {
        bool missing = false;
        const auto peers = node->get_node_graph_interface()->get_node_names_and_namespaces();
        for (const auto & peer:peers)
          require(peer.second == "/" && (peer.first == "press_force_sim_client" ||
            peer.first == "press_force_sim_fixture" || peer.first == "press_force_mujoco_bridge"), "foreign ROS peer");
        for (const auto & endpoint:{"/massage_task/execute_technique_task/_action/send_goal",
                                    "/massage_task/execute_technique_task/_action/get_result", "/massage_task/execute_technique_task/_action/cancel_goal",
                                    "/massage_task/get_technique_task_state", "/massage_task/update_technique_task",
                                    "/massage_task/recover_press_contact/_action/send_goal", "/massage_task/recover_press_contact/_action/get_result",
                                    "/massage_task/recover_press_contact/_action/cancel_goal", "/fixture/force", "/fixture/rapid", "/fixture/motion/_action/send_goal"})
        {
          std::vector<std::pair<std::string, std::string> > owners;
          for (const auto & peer:peers)
            if (node->get_service_names_and_types_by_node(peer.first, peer.second).count(endpoint))
              owners.push_back(peer);
          const std::string expected = std::string(endpoint).find("/fixture/") == 0 ? "press_force_mujoco_bridge":"press_force_sim_fixture";
          if (owners.empty())
            missing = true;
          else
            require(owners == std::vector<std::pair<std::string, std::string> >{{expected, "/"}}, "unexpected endpoint owner");
        }
        for (const auto & topic:{"/fixture/joints", "/fixture/wrench", "/fixture/tcp"})
        {
          const auto publishers = node->get_publishers_info_by_topic(topic);
          if (publishers.empty())
          {
            missing = true;
            continue;
          }
          require(publishers.size() == 1, "duplicate feedback publisher");
          const auto & p = publishers.front();
          if (p.node_name().empty() || p.node_name() == "_NODE_NAME_UNKNOWN_" || p.node_namespace().empty() ||
            p.node_namespace() == "_NODE_NAMESPACE_UNKNOWN_")
            missing = true;
          else
            require(p.node_name() == "press_force_mujoco_bridge" && p.node_namespace() == "/", "foreign feedback publisher");
        }
        if (!missing)
          return;
        require(std::chrono::steady_clock::now() < deadline, "endpoint identity unresolved; no Goal sent");
        executor.spin_some();
        std::this_thread::sleep_for(20ms);
      }
    };
    const auto prepare = [&] {
      check_graph();
      bool ready = false;
      for (int n = 0; n < 3 && !ready; ++n)
      {
        auto probe = client.async_probe_goal_channel(Action::Goal::ENVIRONMENT_SIMULATION);
        if (executor.spin_until_future_complete(probe, 1200ms) != rclcpp::FutureReturnCode::SUCCESS)
        {
          client.invalidate_goal_channel();
          continue;
        }
        require(!probe.get(), "side-effect-free probe accepted");
        ready = true;
      }
      require(ready, "Goal channel not prepared; no business request");
    };
    std::map<unsigned, double> holds;
    Contact last;
    bool holding = false;
    const auto feedback = [&](const auto & f) {
      const auto & c = f->contact;
      last = c;
      trace << std::setprecision(12) << std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count()
            << ',' << f->task_id << ',' << static_cast<int>(f->phase) << ',' << static_cast<int>(c.stage) << ',' << c.current_cycle
            << ',' << c.normal_force << ',' << c.effective_hold_duration << ',' << c.hold_wall_duration << ',' << c.force_disabled
            << ',' << c.unloaded << ',' << c.separated << ',' << c.session_id << ',' << c.normal_displacement << ',' << c.lateral_displacement
            << ',' << c.wrench_age << ',' << c.tcp_age << ',' << c.mode_age << '\n';
      if (c.stage == Contact::HOLDING)
      {
        holds[c.current_cycle] = std::max(holds[c.current_cycle], c.effective_hold_duration);
        holding = holding || c.effective_hold_duration >= .25;
      }
    };
    prepare();
    auto sent = client.async_send_goal(goal("force_normal", 2, 2), feedback);
    wait(sent, 15s);
    require(bool(sent.get()), "normal task rejected");
    auto normal = client.async_get_result(sent.get());
    wait(normal, 35s);
    const auto nr = normal.get().result;
    if (nr && !nr->success)
      std::cerr << "normal terminal: " << nr->message << '\n';
    require(nr && nr->success && nr->completed_cycles == 2 && !nr->recovery_required && nr->contact.separated &&
      nr->contact.configuration_restored && holds[1] >= 2 && holds[2] >= 2, "two-cycle hold/release incomplete");
    std::cout << "CASE normal PASS cycles=2 hold1=" << holds[1] << " hold2=" << holds[2] << '\n' << std::flush;
    holds.clear();
    holding = false;
    prepare();
    sent = client.async_send_goal(goal("force_cancel", 1, 5), feedback);
    wait(sent, 15s);
    require(bool(sent.get()), "cancel task rejected");
    auto canceled = client.async_get_result(sent.get());
    const auto deadline = std::chrono::steady_clock::now() + 12s;
    while (!holding && canceled.wait_for(0s) != std::future_status::ready && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(5ms);
    }
    require(holding, "cancel was not triggered from confirmed effective hold");
    check_graph();
    const auto cancel_at = std::chrono::steady_clock::now();
    auto cancel = client.async_cancel_goal(sent.get());
    wait(cancel, 3s);
    require(cancel.get() && !cancel.get()->goals_canceling.empty(), "cancel reply rejected");
    wait(canceled, 5s);
    const double cancel_to_terminal_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cancel_at).count();
    const auto cr = canceled.get().result;
    require(cr && !cr->success && cr->completed_cycles == 0 && cr->recovery_required && cr->contact.stage == Contact::BLOCKED &&
      cr->contact.stop_confirmed && cr->contact.force_disabled && !cr->contact.session_id.empty(), "cancel lock/stop/mode incomplete");
    const auto session = cr->contact.session_id;
    auto query = std::make_shared<Client::StateService::Request>();
    query->task_id = "force_cancel";
    auto state = client.async_get_state(query);
    wait(state, 3s);
    require(state.get()->task_id == "force_cancel" && state.get()->task_revision == 1 && !state.get()->active && state.get()->contact.session_id == session &&
      state.get()->contact.stage == Contact::BLOCKED, "query lost retained contact identity");
    prepare();
    auto rejected = client.async_send_goal(goal("must_be_rejected", 1, 0));
    wait(rejected, 15s);
    require(!rejected.get(), "new task was accepted while recovery blocked");
    std::cout << "CASE cancel PASS held=" << last.effective_hold_duration << " protocol_ms="
              << cancel_to_terminal_ms
              << " retained_session=" << session << " new_goal_rejected=1\n" << std::flush;
    check_graph();
    bool ready = false;
    for (int n = 0; n < 3 && !ready; ++n)
    {
      auto probe = client.async_probe_recovery_channel();
      if (executor.spin_until_future_complete(probe, 1200ms) != rclcpp::FutureReturnCode::SUCCESS)
      {
        client.invalidate_recovery_channel();
        continue;
      }
      require(!probe.get(), "recovery probe accepted");
      ready = true;
    }
    require(ready, "recovery channel not prepared");
    Client::Recovery::Goal recovery;
    recovery.recovery_id = "force_recovery";
    recovery.task_id = "force_cancel";
    recovery.expected_revision = 1;
    recovery.force_session_id = session;
    recovery.execute = recovery.parameters_confirmed = true;
    auto recovered = client.async_recover_contact(recovery);
    wait(recovered, 15s);
    require(bool(recovered.get()), "recovery rejected");
    auto recovery_result = client.async_recovery_result(recovered.get());
    wait(recovery_result, 12s);
    const auto rr = recovery_result.get().result;
    require(rr && rr->success && rr->recovery_confirmed && !rr->recovery_required && rr->contact.separated &&
      rr->contact.configuration_restored, "explicit release recovery incomplete");
    std::cout << "CASE recovery PASS original_session=" << session << '\n' << std::flush;
    holds.clear();
    prepare();
    auto next = client.async_send_goal(goal("force_after_recovery", 1, 0), feedback);
    wait(next, 15s);
    require(bool(next.get()), "new task rejected after recovery");
    auto result = client.async_get_result(next.get());
    wait(result, 20s);
    const auto r = result.get().result;
    require(r && r->success && r->completed_cycles == 1 && !r->recovery_required && r->contact.separated &&
      r->contact.configuration_restored, "zero hold task failed after recovery");
    query->task_id = "force_after_recovery";
    state = client.async_get_state(query);
    wait(state, 3s);
    require(state.get()->task_id == "force_after_recovery" && state.get()->task_revision == 1 && !state.get()->active && state.get()->contact.stage == Contact::SEPARATED, "final task not idle/separated");
    std::cout << "CASE after_recovery PASS cycles=1 hold=0; accepted_business_tasks=3 recovery_actions=1\n" << std::flush;
    code = 0;
  } catch (const std::exception & e)
  {
    std::cerr << "FIXTURE FAIL " << e.what() << '\n';
  }
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return code;
}
