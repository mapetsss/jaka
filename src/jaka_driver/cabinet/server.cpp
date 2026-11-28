#include "executor.hpp"
#include <csignal>
#include <poll.h>
#include <condition_variable>
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <future>
#include <iostream>
#include <mutex>
#include <optional>
#include <thread>

namespace jc = jaka_driver::cabinet;
namespace
{
std::atomic_bool stop_requested{false};
static_assert(std::atomic_bool::is_always_lock_free, "signal stop flag must be lock-free");
void stop_signal(int) { stop_requested = 1; }
}
int main(int argc, char **argv)
{
  if (argc != 5)
  {
    std::cerr << "usage: jaka_cabinet_executor CONFIG_JSON ROBOT_IP LISTEN_PORT TRACE_DIRECTORY\n";
    return 2;
  }
  try
  {
    std::signal(SIGTERM, stop_signal);
    std::signal(SIGINT, stop_signal);
    Json::Value config;
    std::ifstream input(argv[1]);
    if (!(input >> config))
      throw std::runtime_error("cannot read explicit cabinet configuration");
    const int port = std::stoi(argv[3]);
    if (port <= 0 || port > 65535)
      throw std::runtime_error("invalid listen port");
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listener < 0)
      throw std::runtime_error("socket failed");
    int reuse = 1;
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET; address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(port);
    if (::bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address)) || ::listen(listener, 1))
      throw std::runtime_error("cabinet endpoint already in use or unavailable");
    // Single SDK worker survives client disconnects; no second SDK login is created.
    std::mutex mutex;
    std::condition_variable cv;
    std::function<void()> pending;
    bool closing = false, busy = false, recovery = false;
    std::string task_id;
    std::atomic_bool cancel{false};
    Json::Value state;
    std::optional<jc::Table> loaded;
    std::unique_ptr<jc::IO> sdk;
    std::thread logger;
    std::thread worker([&] {
      for (;;)
      {
        std::function<void()> job;
        {
          std::unique_lock<std::mutex> lock(mutex);
          cv.wait(lock, [&] { return closing || bool(pending); });
          if (closing)
            break;
          job = std::move(pending); pending = {};
        }
        job();
      }
      sdk.reset();
    });
    const auto call = [&](const std::function<Json::Value(jc::IO &)> &function) {
      auto promise = std::make_shared<std::promise<Json::Value>>();
      auto future = promise->get_future();
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (busy || pending)
          throw std::runtime_error("SDK task busy");
        pending = [&, promise, function] {
          try
          {
            if (!sdk)
              sdk = jc::make_device(argv[2]);
            promise->set_value(function(*sdk));
          }
          catch (...) { promise->set_exception(std::current_exception()); }
        };
      }
      cv.notify_one();
      return future.get();
    };
    std::cout << "cabinet service listening; no power, enable or motion at startup\n";
    while (!stop_requested)
    {
      pollfd ready{listener, POLLIN, 0};
      if (::poll(&ready, 1, 100) <= 0)
        continue;
      const int fd = ::accept(listener, nullptr, nullptr);
      if (fd < 0)
        continue;
      int no_delay = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay));
      timeval timeout{2, 0};
      setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
      setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
      try
      {
        while (!stop_requested)
        {
          const auto request = jc::receive_json(fd);
          const auto request_received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch()).count();
          Json::Value response;
          try
          {
            const auto command = request["command"].asString();
            if (command == "state")
            {
              bool active;
              { std::lock_guard<std::mutex> lock(mutex); active = busy; response = state; }
              if (!active)
              {
                auto sample = call([](jc::IO &io) { return jc::sample_json(io.observe()); });
                {
                  std::lock_guard<std::mutex> lock(mutex);
                  state["actual"] = sample;
                  response = state;
                }
              }
              response["busy"] = active;
              { std::lock_guard<std::mutex> lock(mutex);
                response["recovery_required"] = recovery; response["task_id"] = task_id; }
            }
            else if (command == "rapid_rate")
            {
              response = call([](jc::IO &io) { return io.rapid_rate(); });
              // The host compiles against the force-mode ceiling before any mode switch.
              for (const auto *name : {"push", "knead"})
                if (config[name]["approach_speed_mm_s"].isNumeric() &&
                    config[name]["approach_speed_mm_s"].asDouble() > 0)
                  response["linear"] = std::min(response["linear"].asDouble(),
                      config[name]["approach_speed_mm_s"].asDouble());
            }
            else if (command == "load")
            {
              auto candidate = jc::parse_table(request["table"]);
              jc::parse_profile(config[candidate.technique], candidate.technique != "press");
              std::lock_guard<std::mutex> lock(mutex);
              if (busy || recovery || candidate.task_id == task_id)
                throw std::runtime_error("task active, recovery pending or task already started");
              loaded = std::move(candidate);
              response["loaded_points"] = Json::UInt64(loaded->points.size());
            }
            else if (command == "cancel")
            {
              std::lock_guard<std::mutex> lock(mutex);
              const auto id = request["task_id"].asString();
              if (loaded && loaded->task_id == id && !busy)
              {
                loaded.reset();
              }
              else if (id.empty() || id != task_id)
                throw std::runtime_error("cancel identity does not own active task");
              cancel = true;
            }
            else if (command == "stop")
            {
              bool active;
              { std::lock_guard<std::mutex> lock(mutex); cancel = true; active = busy; loaded.reset(); }
              if (!active)
              {
                response = call([](jc::IO &io) { return jc::outcome_json(io.finish()); });
                std::lock_guard<std::mutex> lock(mutex);
                recovery = response["recovery_required"].asBool(); state = response;
              }
            }
            else if (command == "start" || command == "prepare" || command == "move")
            {
              const auto id = request["task_id"].asString();
              const auto profile_name = command == "start" ?
                  request["technique"].asString() : std::string("preparation");
              auto profile = jc::parse_profile(config[profile_name], command == "start" && profile_name != "press");
              std::optional<jc::Table> table;
              {
                std::lock_guard<std::mutex> lock(mutex);
                if (busy || pending || recovery || id.empty() || id == task_id)
                  throw std::runtime_error("task busy, repeated identity or recovery pending");
                if (command == "start")
                {
                  if (!loaded || loaded->task_id != id || loaded->technique != profile_name)
                    throw std::runtime_error("matching complete table not loaded");
                  table = std::move(loaded); loaded.reset();
                }
                task_id = id; busy = true; cancel = false;
                const auto last_actual = state["actual"];
                state = Json::Value{}; state["task_id"] = id; state["busy"] = true;
                state["actual"] = last_actual;
                pending = [&, command, request, id, profile, table = std::move(table)]() mutable {
                  Json::Value result;
                  try
                  {
                    if (!sdk)
                      sdk = jc::make_device(argv[2]);
                    const auto sample_update = [&](const jc::Sample &s) {
                      std::lock_guard<std::mutex> lock(mutex);
                      state["actual"] = jc::sample_json(s);
                    };
                    if (command == "start")
                    {
                      std::vector<jc::Trace> trace;
                      const auto value = jc::execute(*table, profile, *sdk, [&] { return cancel.load() || stop_requested; }, trace,
                          [&](const jc::Outcome &r) {
                            std::lock_guard<std::mutex> lock(mutex); state = jc::outcome_json(r);
                          });
                      result = jc::outcome_json(value);
                      // The logger owns only completed records; it never calls the SDK
                      // or holds the state mutex while writing to disk.
                      if (logger.joinable()) logger.join();
                      logger = std::thread([&, id, profile, trace = std::move(trace),
                                             points = std::move(table->points), technique = table->technique, final = result]() mutable {
                        const auto path = std::string(argv[4]) + "/last-execution.jsonl";
                        std::ofstream log(path + ".tmp", std::ios::trunc);
                        for (const auto &row : trace)
                        {
                          Json::Value line;
                          line["task_id"] = id; line["index"] = Json::UInt64(row.index);
                          line["command_pose"] = jc::array(points.at(row.index).pose);
                          line["technique"] = technique;
                          line["stage"] = points.at(row.index).stage;
                          line["cycle"] = Json::UInt64(points.at(row.index).cycle);
                          line["force_enabled"] = profile.force_enabled;
                          if (profile.force_enabled)
                          {
                            line["target_force_n"] = profile.target_force_n;
                            line["native_force_sign"] = profile.native_force_sign;
                          }
                          line["planned_ns"] = Json::Int64(row.planned_ns);
                          line["call_start_ns"] = Json::Int64(row.call_start_ns);
                          line["call_end_ns"] = Json::Int64(row.call_end_ns);
                          line["feedback"] = jc::sample_json(row.feedback);
                          line["aligned_feedback_read_ns"] = Json::Int64(row.feedback.start_ns - profile.fixed_delay_ns);
                          Json::StreamWriterBuilder writer; writer["indentation"] = "";
                          log << Json::writeString(writer, line) << '\n';
                        }
                        log.close();
                        bool written = bool(log) && std::rename((path + ".tmp").c_str(), path.c_str()) == 0;
                        final["task_id"] = id;
                        const auto result_path = std::string(argv[4]) + "/last-result.json";
                        std::ofstream summary(result_path + ".tmp", std::ios::trunc);
                        summary << final << '\n';
                        summary.close();
                        written = written && bool(summary) &&
                            std::rename((result_path + ".tmp").c_str(), result_path.c_str()) == 0;
                        std::lock_guard<std::mutex> lock(mutex);
                        if (task_id == id) state["trace_written"] = written;
                      });
                    }
                    else if (command == "prepare")
                    {
                      result = sdk->prepare(request["target_force_n"].asDouble(), profile,
                          [&] { return cancel.load() || stop_requested; }, sample_update);
                    }
                    else
                    {
                      result = jc::outcome_json(sdk->move(request, profile, [&] { return cancel.load() || stop_requested; }, sample_update));
                    }
                  }
                  catch (const std::exception &e)
                  {
                    if (sdk)
                      result = jc::outcome_json(sdk->finish());
                    result["success"] = false; result["error_code"] = "CABINET_OPERATION_FAILED";
                    result["message"] = e.what();
                  }
                  std::lock_guard<std::mutex> lock(mutex);
                  result["task_id"] = id; result["busy"] = false;
                  if (state.isMember("trace_written")) result["trace_written"] = state["trace_written"];
                  recovery = result["recovery_required"].asBool(); state = result; busy = false;
                };
              }
              cv.notify_one();
            }
            else
              throw std::runtime_error("unsupported cabinet command");
            response["ok"] = true;
          }
          catch (const std::exception &e)
          {
            response["ok"] = false; response["error"] = e.what();
          }
          response["request_received_ns"] = Json::Int64(request_received_ns);
          response["server_send_ns"] = Json::Int64(std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch()).count());
          jc::send_json(fd, response);
        }
      }
      catch (const std::exception &)
      {
        std::lock_guard<std::mutex> lock(mutex);
        cancel = true; loaded.reset();
      }
      ::close(fd);
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      cancel = true; closing = true;
    }
    cv.notify_one();
    worker.join();
    if (logger.joinable()) logger.join();
    ::close(listener);
  }
  catch (const std::exception &e)
  {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
