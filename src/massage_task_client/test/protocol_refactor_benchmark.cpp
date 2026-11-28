// Test-only fixed protocol replay. Uses the real candidate attempt methods and
// typed original future types; no ROS init, action send, SDK or copied algorithm.
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#if __has_include("../src/manual/task_protocol_attempts.hpp")
#include "../src/manual/task_protocol_attempts.hpp"
#define A3_HAS_ATTEMPTS 1
#else
#define A3_HAS_ATTEMPTS 0
#endif

int main(int argc, char ** argv)
{
  try {
    std::filesystem::path output;
    for (int i = 1; i < argc; ++i) {
      const std::string argument = argv[i];
      if (argument == "--case" && i + 1 < argc) {
        if (std::string(argv[++i]) != "client_attempts") throw std::runtime_error("wrong fixed case");
      } else if (argument == "--output" && i + 1 < argc) output = argv[++i];
      else if (argument == "--input")
        throw std::runtime_error("client_attempts JSON input/metric contract is not frozen; bounded built-in replay only");
      else throw std::runtime_error("--case client_attempts --output PATH required");
    }
    if (output.empty() || std::filesystem::exists(output) || std::filesystem::is_symlink(output))
      throw std::runtime_error("fresh output path required");
#if A3_HAS_ATTEMPTS
    using namespace massage_task_client::manual;
    using Client = massage_task_client::TaskRequestClient;
    using namespace std::chrono_literals;
    const auto epoch = ProtocolClock::time_point{};
    unsigned update_submissions = 0, cancel_submissions = 0;
    const auto submit_update = [&](std::promise<Client::UpdateService::Response::SharedPtr> & reply) {
      ++update_submissions; return reply.get_future().share();
    };
    const auto submit_cancel = [&](std::promise<CancelAttempt::Response> & reply) {
      ++cancel_submissions; return reply.get_future().share();
    };
    std::promise<Client::UpdateService::Response::SharedPtr> update_reply, withheld_update;
    std::promise<CancelAttempt::Response> cancel_reply, withheld_cancel;
    auto update_response = std::make_shared<Client::UpdateService::Response>();
    update_response->accepted = true;
    auto cancel_response = std::make_shared<rclcpp_action::Client<Client::Action>::CancelResponse>();
    rclcpp_action::GoalUUID target{}; target[0] = 7;
    cancel_response->return_code = cancel_response->ERROR_NONE;
    cancel_response->goals_canceling.emplace_back();
    cancel_response->goals_canceling.back().goal_id.uuid = target;
    GoalContext first("fixture_original", 1), timeout("fixture_timeout", 2);
    const auto began = ProtocolClock::now();
    first.update.start(submit_update(update_reply), 17, epoch + 15s);
    first.cancel.start(submit_cancel(cancel_reply), target, epoch + 15s);
    cancel_reply.set_value(cancel_response);
    first.cancel.consume();
    if (first.cancel.phase() != AttemptPhase::Completed || first.update.phase() != AttemptPhase::Waiting)
      throw std::runtime_error("out-of-order cancel changed update");
    update_reply.set_value(update_response);
    first.update.consume();
    timeout.update.start(submit_update(withheld_update), 23, epoch + 15s);
    timeout.cancel.start(submit_cancel(withheld_cancel), target, epoch + 15s);
    if (!timeout.update.expire(epoch + 15s) || timeout.cancel.phase() != AttemptPhase::Waiting)
      throw std::runtime_error("update deadline changed cancel");
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(ProtocolClock::now() - began).count();
    if (elapsed < 0 || update_submissions != 2 || cancel_submissions != 2)
      throw std::runtime_error("replay facts invalid");
    std::ofstream out(output, std::ios::out);
    if (!out) throw std::runtime_error("output open failed");
    out << "{\"case\":\"client_attempts\",\"status\":\"INCONCLUSIVE_METRIC_CONTRACT_AND_BASELINE_BACKPORT_OPEN\","
        << "\"elapsed_ns\":" << elapsed << ",\"allocations\":null,\"locks\":null,\"threads\":null,"
        << "\"actual_packet_sends\":null,\"fixture_update_submissions\":" << update_submissions
        << ",\"fixture_cancel_submissions\":" << cancel_submissions
        << ",\"sequence\":[\"cancel_reply_before_update\",\"update_reply\",\"update_timeout_cancel_still_pending\"],"
        << "\"counter_reason\":\"no allocation interposer; never report favorable invented zeros\","
        << "\"transport_scope\":\"actual in-process promise submissions only; no ROS transport boundary\","
        << "\"elapsed_scope\":\"typed future submissions, real attempt transitions and promise resolution; no JSON/IO\","
        << "\"baseline_adapter\":\"requires frozen old TaskResultWait extraction/backport review; no copied old algorithm\","
        << "\"performance_pass\":false}\n";
    if (!out) throw std::runtime_error("output write failed");
    return 2; // observed bounded control is not a performance/P0 pass
#else
    (void)output;
    throw std::runtime_error("frozen baseline lacks task_protocol_attempts.hpp; reviewed baseline adapter is required");
#endif
  } catch (const std::exception & error) {
    std::cerr << "protocol_refactor_benchmark: " << error.what() << '\n';
    return 2;
  }
}
