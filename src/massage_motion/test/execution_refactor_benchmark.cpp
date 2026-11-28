// A1: actual production lifecycle/native decoder, separate test-only RPC transport.
// No Node, real Action Client, SDK, lifecycle model or alternative decoder.
#include "execution_refactor/hooks.hpp"
#include "execution_refactor/cold_comparison.hpp"
#include "massage_msgs/action/execute_joint_move.hpp"
#include "massage_jaka/native_action_lifecycle.hpp"
#include "a1_native_decoder.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include <jsoncpp/json/json.h>
#include <openssl/sha.h>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <link.h>
#include <optional>
#include <spawn.h>
#include <sstream>
#include <string_view>
#include <sys/wait.h>
#include <thread>
#include <type_traits>
#include <unistd.h>
#include <vector>

extern char ** environ;
namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace state_bench {
thread_local unsigned depth = 0;
thread_local std::uint64_t excluded_ns = 0;
thread_local unsigned pause_depth = 0;
bool measurement_invalid = false;
Counts counts;
std::uint64_t elapsed_ns = 0, regions = 0;
// D1's shared observer expects these symbols; A1 has no SDK invocation boundary.
void sdk(const char *, bool, int, int, int) noexcept {std::abort();}
void decision(const char *) noexcept {std::abort();}
void iteration() noexcept {std::abort();}
}

namespace a1_bench {
using Action = massage_msgs::action::ExecuteJointMove;
using Lifecycle = massage_jaka::NativeActionLifecycle<Action>;
using Common = massage_motion::ActionExecutionLifecycle<Action>;
using Client = Lifecycle::Client;
using Operation = Lifecycle::Operation;
using OperationPtr = Lifecycle::OperationPtr;
using Clock = state_bench::Clock;
std::thread::id measured_thread;
void (*dispatch)() = nullptr;
struct Event {
  const char * name;
  rclcpp_action::GoalUUID uuid;
  int code;
  std::uint64_t steady_ns;
  bool measured;
};
std::array<Event, 2048> events;
std::size_t event_count{};
unsigned polls{}, callback_count{};
bool overflow{}, callback_probe{};
unsigned probe_seen{};
constexpr std::array<const char *, 3> required_callback_kinds{
  "goal_response_callback", "result_callback", "cancel_response_callback"};
std::array<unsigned, 3> callback_entries_by_kind{}, probe_seen_by_kind{}, hook_pause_depth_max{};
std::uint64_t fixture_wait_ns{};
volatile std::uintptr_t sink;
using AlignedAllocation = void * (*)(std::size_t, std::size_t);
// This calibration-only opaque call prevents allocator builtin assumptions
// from eliding the observer-visible Region TLS depth store at -O3.
AlignedAllocation volatile aligned_allocation_probe = &std::aligned_alloc;

void need(bool condition, const std::string & reason)
{if (!condition) throw std::runtime_error(reason);}
void need(bool condition, const char * reason)
{if (!condition) throw std::runtime_error(reason);}
void check_thread()
{need(std::this_thread::get_id() == measured_thread, "off-thread measured work; shared observer is inapplicable");}
void before_callback()
{
  check_thread();
  need(state_bench::pause_depth == 0, "callback boundary rejected: active outer Pause");
}
std::uint64_t ns()
{return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
void record(const char * name, const rclcpp_action::GoalUUID & uuid, int code)
{
  check_thread();
  const bool measured = state_bench::depth != 0;
  state_bench::Pause fixture;
  if (event_count == events.size()) {overflow = true; return;}
  events[event_count++] = {name, uuid, code, ns(), measured};
}
void callback(const char * name)
{
  check_thread();
  std::size_t kind = required_callback_kinds.size();
  for (std::size_t i = 0; i < required_callback_kinds.size(); ++i)
    if (std::string_view(name) == required_callback_kinds[i]) kind = i;
  need(kind < required_callback_kinds.size(), "unrecognized actual callback kind");
  const unsigned incoming_pause_depth = state_bench::pause_depth;
  {
    state_bench::Pause fixture;
    ++callback_count; ++callback_entries_by_kind[kind];
    hook_pause_depth_max[kind] = std::max(hook_pause_depth_max[kind], incoming_pause_depth);
  }
  record(name);
  if (!callback_probe) return;
  // Calibration deliberately allocates/locks at the actual production callback
  // entry. The outer-Pause negatives independently verify before_callback's
  // pre-Region check; depth alone cannot detect an outer caller Pause.
  need(state_bench::depth != 0, "actual callback hidden behind fixture Pause");
  const auto before = state_bench::counts;
  constexpr unsigned n = 7;
  std::mutex mutex;
  for (unsigned i = 0; i < n; ++i) {
    void * pointer = ::operator new(67 + i);
    sink = reinterpret_cast<std::uintptr_t>(pointer);
    ::operator delete(pointer);
    std::lock_guard<std::mutex> lock(mutex);
  }
#ifdef STATE_BENCH_OBSERVER
  need(state_bench::counts.allocations - before.allocations == n,
    "known-N actual callback allocation calibration missed");
  need(state_bench::counts.locks - before.locks == n,
    "known-N actual callback lock calibration missed");
#else
  (void)before;
#endif
  {state_bench::Pause fixture; ++probe_seen; ++probe_seen_by_kind[kind];}
}
void poll()
{
  check_thread();
  {state_bench::Pause fixture; ++polls;}
  need(dispatch != nullptr, "run reached polling seam without a fixture dispatcher");
  dispatch(); // Each production entry/callback is invoked after its fixture Pause.
}
void reset()
{
  need(!state_bench::depth && !state_bench::pause_depth, "measurement scope leaked");
  state_bench::counts = {}; state_bench::elapsed_ns = state_bench::regions = 0;
  state_bench::excluded_ns = 0; state_bench::measurement_invalid = false;
  event_count = polls = callback_count = probe_seen = 0;
  callback_entries_by_kind.fill(0); probe_seen_by_kind.fill(0); hook_pause_depth_max.fill(0);
  overflow = false; fixture_wait_ns = 0;
}
Json::Value counters()
{
  need(!overflow && !state_bench::measurement_invalid, "trace overflow or invalid paused time");
  Json::Value value;
  value["elapsed_ns"] = Json::UInt64(state_bench::elapsed_ns);
  value["regions"] = Json::UInt64(state_bench::regions);
  value["polls"] = polls; value["callbacks"] = callback_count;
  value["fixture_wait_ns"] = Json::UInt64(fixture_wait_ns);
  for (std::size_t i = 0; i < required_callback_kinds.size(); ++i) {
    value["callback_kind_entries"][required_callback_kinds[i]] = callback_entries_by_kind[i];
    value["known_N_callback_kind_coverage"][required_callback_kinds[i]] = probe_seen_by_kind[i];
    value["callback_hook_pause_depth_max"][required_callback_kinds[i]] = hook_pause_depth_max[i];
  }
  for (const char * key : {"sdk_calls", "sdk_reads"}) value[key] = Json::Value();
  value["sdk_reason"] = "not applicable: common lifecycle/RPC boundary has no SDK link or call";
#ifdef STATE_BENCH_OBSERVER
  value["allocations"] = Json::UInt64(state_bench::counts.allocations);
  value["locks"] = Json::UInt64(state_bench::counts.locks);
  value["threads"] = Json::UInt64(state_bench::counts.threads);
#else
  for (const char * key : {"allocations", "locks", "threads"}) value[key] = Json::Value();
#endif
  return value;
}

template<class T, class = void> struct HasEvidence : std::false_type {};
template<class T> struct HasEvidence<T, std::void_t<decltype(std::declval<T>().evidence)>> : std::true_type {};
template<class T, class = void> struct HasStop : std::false_type {};
template<class T> struct HasStop<T, std::void_t<decltype(std::declval<T>().stop_confirmed)>> : std::true_type {};
template<class T, class = void> struct HasPropagation : std::false_type {};
template<class T> struct HasPropagation<T, std::void_t<decltype(std::declval<T>().propagation)>> : std::true_type {};
template<class T, class = void> struct HasRequestCancel : std::false_type {};
template<class T> struct HasRequestCancel<T, std::void_t<decltype(std::declval<T>().request_cancel())>> : std::true_type {};
template<class T, class = void> struct HasBackendCompletion : std::false_type {};
template<class T> struct HasBackendCompletion<T, std::void_t<decltype(std::declval<T>().backend_completion)>> : std::true_type {};

template<class T> Json::Value result_json(const T & result)
{
  Json::Value value;
  value["error"] = static_cast<int>(result.error);
  value["backend_error_code"] = result.backend_error_code;
  value["message"] = result.message;
  if constexpr (HasPropagation<T>::value) {
    value["propagation"] = static_cast<int>(result.propagation);
  } else {
    value["success"] = result.success;
    value["status"] = static_cast<int>(result.status);
    if constexpr (HasStop<T>::value) value["stop_confirmed"] = result.stop_confirmed;
    if constexpr (HasEvidence<T>::value) {
      value["evidence"]["submission"] = static_cast<int>(result.evidence.submission);
      value["evidence"]["stop"] = static_cast<int>(result.evidence.stop);
      value["responsibility"] = static_cast<int>(result.responsibility);
    }
  }
  return value;
}
template<class T> auto request_cancel(T & lifecycle)
{
  if constexpr (HasRequestCancel<T>::value) return lifecycle.request_cancel();
  else return lifecycle.cancel_with_result();
}
template<class T> Json::Value backend_json(const std::shared_ptr<T> & operation)
{
  std::lock_guard<std::mutex> lock(operation->mutex);
  if constexpr (HasBackendCompletion<T>::value) {
    return operation->backend_completion ? result_json(*operation->backend_completion) : Json::Value();
  } else {
    return operation->result ? result_json(*operation->result) : Json::Value();
  }
}
const char * side()
{return HasEvidence<massage_motion::ExecutionResult>::value ? "typed" : "legacy";}

struct Fixture {
  Lifecycle lifecycle;
  OperationPtr operation;
  std::shared_ptr<Client> client;
  Action::Goal goal;
  std::string name;
  std::string backend_route;
  unsigned interrupt_attempts{}, interrupt_throws{};
  Clock::time_point last_interrupt{};
  bool cancel_called{}, cancel_reply_delivered{};
  Json::Value receipt;
  Json::Value fences{Json::arrayValue};
  Fixture(std::string scenario, std::string route)
  : name(std::move(scenario)), backend_route(std::move(route))
  {
    need(backend_route == "native_wrapper" || backend_route == "common_with_native_decoder",
      "scenario must explicitly declare a supported actual backend route");
    rclcpp_action::GoalUUID uuid{}; uuid[0] = 0xa1; uuid[15] = 1;
    client = std::make_shared<Client>(uuid);
    client->result->success = true;
    client->result->sdk_error_code = 0;
    client->result->stop_confirmed = true;
    client->result->message = "a1 fixture backend result";
    goal.timeout = 5.0;
    if (name == "ambiguous_send_late_accept") client->throw_after_send = true;
    if (name == "interrupt_retry_and_cancel_reply_error") {
      interrupt_throws = 3;
      client->cancel_response->return_code = 7;
    }
    if (name == "cancel_reply_missing_uuid") client->cancel_response->goals_canceling.clear();
    if (name == "targeted_cancel_send_retry") client->cancel_throws = 2;
    if (name == "unconfirmed_backend_result") client->result->stop_confirmed = false;
  }
  void cancel()
  {
    record("cancel_request", client->handle->get_goal_id());
    auto result = request_cancel(lifecycle); // Actual original/new public entry.
    {state_bench::Pause fixture; receipt = result_json(result); cancel_called = true;}
  }
  void interrupt()
  {
    // This function is the transport double for the independent stop channel.
    // Production invocation and error handling remain in the original header.
    state_bench::Pause fixture;
    ++interrupt_attempts; last_interrupt = Clock::now();
    record("interrupt", client->handle->get_goal_id());
    if (interrupt_attempts <= interrupt_throws)
      throw std::runtime_error("a1 injected independent interrupt failure");
  }
  void fence(bool blocked)
  {
    auto next = lifecycle.begin({}); // Must measure the actual public fence.
    need(bool(next) != blocked, "actual begin fence differs from explicit scenario contract");
    {
      state_bench::Pause fixture;
      fences.append(blocked ? "blocked" : "allowed");
      record(blocked ? "begin_blocked" : "begin_allowed");
    }
    if (next) {
      typename Lifecycle::PreparationGuard guard{next};
    }
  }
  using Delivery = void (*)(Fixture &);
  Delivery select_delivery()
  {
    // Select fixture delivery while paused, then return a non-owning function
    // pointer. The Pause has ended before any actual callback/public entry.
    state_bench::Pause fixture;
    if (!client->accepted) return [](Fixture & f) {f.client->deliver_acceptance();};
    if (name == "accepted_success" || name == "unconfirmed_backend_result")
      return [](Fixture & f) {f.client->deliver_result(rclcpp_action::ResultCode::SUCCEEDED);};
    if (!cancel_called) return [](Fixture & f) {f.cancel(); f.fence(true);};
    if (client->cancel_pending) return [](Fixture & f) {
        f.client->deliver_cancel_receipt();
        {state_bench::Pause bookkeeping; f.cancel_reply_delivered = true;}
        f.fence(true);
      };
    const bool interrupt_retry = interrupt_attempts < interrupt_throws;
    const bool cancel_retry = client->cancel_attempts <= client->cancel_throws;
    if (interrupt_retry || cancel_retry) return [](Fixture & f) {
        // Original request_stop will make the retry decision on the real Clock
        // after this fixture delay and before its unchanged original 5ms sleep.
        state_bench::Pause bookkeeping;
        auto due = Clock::time_point::min();
        if (f.interrupt_attempts < f.interrupt_throws) due = f.last_interrupt + 55ms;
        if (f.client->cancel_attempts <= f.client->cancel_throws)
          due = std::max(due, f.client->last_cancel + 55ms);
        const auto before = Clock::now();
        if (before < due) std::this_thread::sleep_until(due);
        fixture_wait_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - before).count();
      };
    return [](Fixture & f) {
        need(f.cancel_reply_delivered, "backend fixture result preceded its cancel receipt");
        {state_bench::Pause bookkeeping; f.client->result->success = false;}
        f.client->deliver_result(rclcpp_action::ResultCode::CANCELED);
      };
  }
  void tick() {const auto deliver = select_delivery(); deliver(*this);}
};
Fixture * current_fixture{};
void dispatch_current()
{need(current_fixture != nullptr, "fixture dispatcher lost owner"); current_fixture->tick();}

bool stable_event(const char * name)
{
  for (const char * expected : {"send_goal", "goal_response", "cancel_request", "interrupt",
      "cancel_goal", "cancel_response", "backend_result"})
    if (std::string_view(name) == expected) return true;
  return false;
}
Json::Value event_json(const Event & event, bool full)
{
  Json::Value value;
  value["event"] = event.name; value["uuid"] = rclcpp_action::to_string(event.uuid);
  value["code"] = event.code;
  if (full) {
    value["steady_ns"] = Json::UInt64(event.steady_ns);
    value["measured"] = event.measured;
  }
  return value;
}
void expected_subset(const Json::Value & actual, const Json::Value & expected, const std::string & path)
{
  if (expected.isObject()) {
    need(actual.isObject(), path + ": expected object");
    for (const auto & key : expected.getMemberNames()) {
      need(actual.isMember(key), path + ": missing expected field " + key);
      expected_subset(actual[key], expected[key], path + "/" + key);
    }
  } else {
    bool same = actual == expected;
    const auto integer = [](const Json::Value & value) {
        return value.type() == Json::intValue || value.type() == Json::uintValue;
      };
    // JsonCpp parses small JSON counts as signed integers; actual counters may
    // be UInt/UInt64. Compare integer values without accepting real/null/bool.
    if (integer(actual) && integer(expected)) {
      const bool negative = (actual.isInt64() && actual.asInt64() < 0) ||
        (expected.isInt64() && expected.asInt64() < 0);
      same = negative ? actual.isInt64() && expected.isInt64() && actual.asInt64() == expected.asInt64() :
        actual.isUInt64() && expected.isUInt64() && actual.asUInt64() == expected.asUInt64();
    }
    need(same, path + ": literal side-specific expected value differs");
  }
}

Json::Value scenario(const Json::Value & input)
{
  Fixture fixture(input["name"].asString(), input["backend_route"].asString());
  current_fixture = &fixture; dispatch = dispatch_current;
  reset();
  Json::Value local;
  fixture.operation = fixture.lifecycle.begin({});
  need(bool(fixture.operation), "first begin rejected");
  {
    typename Lifecycle::PreparationGuard guard{fixture.operation};
    if (fixture.name != "prepare_guard_only") {
      if (fixture.name == "canceled_before_send") fixture.cancel();
      const bool timeout = fixture.name == "timeout_then_late_accept";
      if (timeout) dispatch = [] { // First poll intentionally delivers no transport event.
          check_thread();
        };
      const auto result = [&] {
          if (fixture.backend_route == "native_wrapper")
            return Lifecycle::run(fixture.operation, fixture.client, fixture.goal,
              timeout ? 0.0 : 1.0, timeout ? 0.0 : 0.3);
          return Common::run(fixture.operation, fixture.client, fixture.goal,
            timeout ? 0.0 : 1.0, timeout ? 0.0 : 0.3, fixture.goal.timeout,
            a1_extracted_native::Decoder<Action>::get(), [&fixture] {fixture.interrupt();});
        }();
      local = result_json(result); // Outside all production regions.
      record("local_return");
    }
  }
  Json::Value backend_at_return = backend_json(fixture.operation);
  const bool late = fixture.name == "timeout_then_late_accept" ||
    fixture.name == "ambiguous_send_late_accept";
  if (late) {
    fixture.fence(true);
    fixture.client->deliver_acceptance();
    fixture.fence(true); // Acceptance/cancel request receipt is not stop proof.
    fixture.client->deliver_cancel_receipt();
    fixture.fence(true); // RPC acknowledgement is not backend completion.
    fixture.client->result->success = false;
    fixture.client->deliver_result(rclcpp_action::ResultCode::CANCELED);
    fixture.fence(false);
  } else fixture.fence(fixture.name == "unconfirmed_backend_result");
  Json::Value result = counters();
  result["name"] = fixture.name; result["side"] = side();
  result["backend_route"] = fixture.backend_route;
  result["measurement_scope"] = fixture.backend_route == "native_wrapper" ?
    "actual five-argument native wrapper and common decisions; native decoder included, no independent interrupt" :
    "actual eight-argument Common public API with independent interrupt and exact extracted native decoder; no native-wrapper interrupt path";
  if (fixture.name == "prepare_guard_only")
    result["measurement_scope"] = "actual begin/PreparationGuard only; no run method or decoder invoked";
  result["local"] = local;
  result["backend_at_local_return"] = backend_at_return;
  result["backend_after_delivery"] = backend_json(fixture.operation);
  result["cancel_receipt"] = fixture.receipt; result["fences"] = fixture.fences;
  result["send_attempts"] = fixture.client->sends;
  result["cancel_attempts"] = fixture.client->cancel_attempts;
  result["interrupt_attempts"] = fixture.interrupt_attempts;
  result["full_events"] = Json::Value(Json::arrayValue);
  result["stable_signals"] = Json::Value(Json::arrayValue);
  Json::Value names(Json::arrayValue);
  std::vector<std::uint64_t> interrupt_times;
  std::vector<std::uint64_t> cancel_times;
  for (std::size_t i = 0; i < event_count; ++i) {
    result["full_events"].append(event_json(events[i], true));
    if (stable_event(events[i].name)) {
      result["stable_signals"].append(event_json(events[i], false));
      names.append(events[i].name);
    }
    if (std::string_view(events[i].name) == "interrupt") interrupt_times.push_back(events[i].steady_ns);
    if (std::string_view(events[i].name) == "cancel_goal") cancel_times.push_back(events[i].steady_ns);
  }
  for (std::size_t i = 1; i < interrupt_times.size(); ++i)
    need(interrupt_times[i] - interrupt_times[i - 1] >= 50000000ULL, "actual interrupt retry interval shortened");
  for (std::size_t i = 1; i < cancel_times.size(); ++i)
    need(cancel_times[i] - cancel_times[i - 1] >= 50000000ULL, "actual cancel retry interval shortened");
  need(names == input["stable_signal_names"], fixture.name + ": stable transport order differs");
  expected_subset(result, input["expected"][side()], fixture.name + "/" + side());
  if (input.isMember("message_fragments")) {
    for (const auto & field : input["message_fragments"].getMemberNames())
      for (const auto & fragment : input["message_fragments"][field])
        need(result[field]["message"].asString().find(fragment.asString()) != std::string::npos,
          fixture.name + ": original channel/local error missing from " + field);
  }
  need(probe_seen == (callback_probe ? callback_count : 0), "executed callback probe count mismatch");
  dispatch = nullptr; current_fixture = nullptr;
  return result;
}

// Root observed R1/R3 RED on these actual boundaries. Keep all assertions while
// correcting the transport signature and pre-Region Pause guard in test code.
struct ProbeFlag {
  bool previous{callback_probe};
  explicit ProbeFlag(bool enabled) {callback_probe = enabled;}
  ~ProbeFlag() {callback_probe = previous;}
};

Json::Value cancel_argument_boundary_probe()
{
  Lifecycle lifecycle;
  auto operation = lifecycle.begin({});
  need(bool(operation), "argument-boundary probe could not prepare an Operation");
  rclcpp_action::GoalUUID uuid{}; uuid[0] = 0xa1; uuid[15] = 0xc1;
  auto client = std::make_shared<Client>(uuid);
  const auto goal_id = client->handle->get_goal_id();
  // Same nontrivial ownership/UUID capture shape as the production cancel call.
  // Do not pre-convert it to std::function: the callee's formal parameter must
  // force that conversion while the CALLER Region is active.
  auto pending = [operation, goal_id](std::shared_ptr<Client::CancelResponse> response) {
      need(operation && operation->cancellation && response && !response->goals_canceling.empty() &&
        response->goals_canceling.front().goal_id.uuid == goal_id,
        "Operation/UUID capture did not survive the actual cancel RPC boundary");
    };
  using ActualCancelCallback = rclcpp_action::Client<Action>::CancelCallback;
  static_assert(std::is_convertible<decltype(pending), ActualCancelCallback>::value,
    "probe closure must be accepted by the real ROS CancelCallback ABI");
  static_assert(!std::is_trivially_copyable<decltype(pending)>::value,
    "probe must retain nontrivial Operation shared ownership, not a trivial ordinary lambda");
  reset();
  {
    state_bench::Region caller("actual_cancel_argument_boundary");
    client->async_cancel_goal(client->handle, std::move(pending));
  }
  auto item = counters();
  item["expected_allocations"] = 1;
  item["actual_allocations"] = Json::UInt64(state_bench::counts.allocations);
  item["closure_bytes"] = Json::UInt64(sizeof(pending));
  item["closure_nontrivial"] = true;
  item["actual_callee"] = "a1_test_rpc::Client<ExecuteJointMove>::async_cancel_goal";
  item["capture_contract"] = "Operation shared_ptr plus exact original UUID; real CancelCallback by-value argument conversion";
  need(client->cancel_attempts == 1 && client->cancel_pending,
    "argument probe did not traverse the actual fake cancel API once");
  // Verify the stored closure/identity after the caller Region, so callback body
  // costs do not masquerade as the required argument-conversion allocation.
  client->deliver_cancel_receipt();
  item["stored_capture_receipt_verified"] = true;
  item["pass"] = state_bench::counts.allocations == 1;
  return item;
}

Json::Value outer_pause_callback_probe(std::size_t target)
{
  need(target < required_callback_kinds.size(), "invalid callback-negative kind");
  ProbeFlag probe(true);
  Fixture fixture("actual_callback_outer_pause_negative", "native_wrapper");
  reset();
  fixture.operation = fixture.lifecycle.begin({});
  need(bool(fixture.operation), "callback-negative probe could not begin");
  current_fixture = &fixture;
  dispatch = [] {check_thread();};
  {
    typename Lifecycle::PreparationGuard guard{fixture.operation};
    const auto returned = Lifecycle::run(fixture.operation, fixture.client, fixture.goal, 0.0, 0.0);
    need(returned.error == massage_motion::ExecutionError::kTimeout,
      "callback-negative setup must keep the original timed-out callbacks alive");
  }
  // Deliver prerequisite ACTUAL callbacks normally. Only the selected original
  // callback is delivered under an intentional caller Pause.
  if (target != 0) fixture.client->deliver_acceptance();
  if (target == 1) fixture.client->deliver_cancel_receipt();
  const auto entries_before = callback_entries_by_kind[target];
  const auto probes_before = probe_seen_by_kind[target];
  const auto regions_before = state_bench::regions;
  bool rejected = false;
  std::string exception;
  try {
    state_bench::Pause deliberately_forbidden_caller_pause;
    if (target == 0) fixture.client->deliver_acceptance();
    else if (target == 1) fixture.client->deliver_result(rclcpp_action::ResultCode::CANCELED);
    else fixture.client->deliver_cancel_receipt();
  } catch (const std::exception & error) {
    rejected = true; exception = error.what();
  }
  auto item = counters();
  const auto entered = callback_entries_by_kind[target] - entries_before;
  const auto probed = probe_seen_by_kind[target] - probes_before;
  const auto regions_entered = state_bench::regions - regions_before;
  item["callback_kind"] = required_callback_kinds[target];
  item["expected_outer_pause_rejected"] = true;
  item["actual_rejected"] = rejected;
  item["exception"] = exception;
  item["target_hook_entries"] = entered;
  item["target_known_N_probes"] = probed;
  item["target_regions_entered"] = Json::UInt64(regions_entered);
  item["pass"] = rejected && exception.find("Pause") != std::string::npos &&
    entered == 0 && regions_entered == 0;
  return item;
}

Json::Value calibration(const Json::Value & input)
{
  Json::Value result;
  result["checks"] = Json::Value(Json::arrayValue);
  result["failure_count"] = 0;
  result["purpose"] = "P0 actual-boundary measurement assertions; no production API RED or performance acceptance";
  result["isolation"] = "external";
  result["ros_context_initialized"] = true;
  result["required_callback_kinds"] = Json::Value(Json::arrayValue);
  for (const char * name : required_callback_kinds) result["required_callback_kinds"].append(name);
#ifdef STATE_BENCH_OBSERVER
  unsigned failures = 0;
  auto collect = [&](const char * name, auto function) {
      Json::Value item;
      try {
        item = function();
        if (!item.isMember("pass")) item["pass"] = true;
      } catch (const std::exception & error) {
        item["pass"] = false; item["exception"] = error.what();
      }
      // Always finish this finite check set and preserve every failure row.
      // No early R1 assertion may hide the three R3 boundary negatives.
      item["name"] = name;
      if (!item["pass"].asBool()) ++failures;
      result["checks"].append(item);
      callback_probe = false; dispatch = nullptr; current_fixture = nullptr;
    };
  auto one = [&](const char * name, auto function, int allocations, unsigned locks, unsigned threads) {
      collect(name, [&] {
        reset();
        {state_bench::Region measured("calibration"); function();}
        auto item = counters();
        item["expected_allocations"] = allocations;
        item["expected_locks"] = locks; item["expected_threads"] = threads;
        const bool allocation_match = allocations < 0 ? state_bench::counts.allocations >= 1 :
          state_bench::counts.allocations == static_cast<unsigned>(allocations);
        item["pass"] = allocation_match && state_bench::counts.locks == locks &&
          state_bench::counts.threads == threads;
        return item;
      });
    };
  one("empty", [] {}, 0, 0, 0);
  one("seven_operator_new", [] {
    for (unsigned i = 0; i < 7; ++i) {void * p = ::operator new(71 + i); sink = reinterpret_cast<std::uintptr_t>(p); ::operator delete(p);}
  }, 7, 0, 0);
  one("seven_aligned_alloc", [] {
    for (unsigned i = 0; i < 7; ++i) {void * p = aligned_allocation_probe(64, 128); sink = reinterpret_cast<std::uintptr_t>(p); std::free(p);}
  }, 7, 0, 0);
  one("vector_and_string_growth", [] {
    std::vector<int> vector; vector.reserve(37); sink = reinterpret_cast<std::uintptr_t>(vector.data());
    std::string string; string.reserve(257); sink = reinterpret_cast<std::uintptr_t>(string.data());
  }, 2, 0, 0);
  one("seven_mutex_locks_and_trylocks", [] {
    std::mutex mutex;
    for (unsigned i = 0; i < 7; ++i) {
      mutex.lock(); mutex.unlock();
      need(mutex.try_lock(), "calibration trylock unexpectedly failed"); mutex.unlock();
    }
  }, 0, 14, 0);
  one("one_actual_thread", [] {std::thread worker([] {}); worker.join();}, -1, 0, 1);
  collect("fixture_pause_discrimination", [] {
    reset();
    {
      state_bench::Region measured("fixture_callback_discrimination");
      {state_bench::Pause fixture; void * p = ::operator new(41); sink = reinterpret_cast<std::uintptr_t>(p); ::operator delete(p);}
      void * p = ::operator new(43); sink = reinterpret_cast<std::uintptr_t>(p); ::operator delete(p);
    }
    auto item = counters(); item["pass"] = state_bench::counts.allocations == 1;
    return item;
  });
  collect("nested_pause_union", [] {
    reset(); const auto started = Clock::now();
    {
      state_bench::Region measured("nested_pause_union");
      state_bench::Pause outer;
      {state_bench::Pause inner; std::this_thread::sleep_for(1ms);}
    }
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - started).count();
    auto item = counters();
    item["pass"] = !state_bench::measurement_invalid &&
      state_bench::excluded_ns <= static_cast<std::uint64_t>(wall);
    return item;
  });
  collect("R1_actual_cancel_callback_argument_allocation", cancel_argument_boundary_probe);
  std::array<unsigned, 3> positive_coverage{};
  auto positive_callbacks = [&](const char * scenario_name) {
      const Json::Value * selected = nullptr;
      for (const auto & row : input["scenarios"])
        if (row["name"].asString() == scenario_name) selected = &row;
      need(selected != nullptr, "required actual callback calibration scenario is absent");
      ProbeFlag probe(true);
      auto item = scenario(*selected);
      for (std::size_t i = 0; i < required_callback_kinds.size(); ++i)
        positive_coverage[i] += probe_seen_by_kind[i];
      item["known_N_per_callback"] = 7; item["pass"] = true;
      return item;
    };
  collect("R3_known_N_actual_native_goal_and_result", [&] {return positive_callbacks("accepted_success");});
  collect("R3_known_N_actual_common_goal_cancel_and_result", [&] {return positive_callbacks("common_explicit_cancel");});
  collect("R3_required_three_callback_kind_coverage", [&] {
    Json::Value item; bool complete = true;
    for (std::size_t i = 0; i < required_callback_kinds.size(); ++i) {
      item["observed_positive_known_N"][required_callback_kinds[i]] = positive_coverage[i];
      item["required_minimum"][required_callback_kinds[i]] = 1;
      complete = complete && positive_coverage[i] >= 1;
    }
    item["pass"] = complete; return item;
  });
  collect("R3_outer_Pause_reject_goal_response", [] {return outer_pause_callback_probe(0);});
  collect("R3_outer_Pause_reject_result", [] {return outer_pause_callback_probe(1);});
  collect("R3_outer_Pause_reject_cancel_response", [] {return outer_pause_callback_probe(2);});
  result["failure_count"] = failures;
  result["status"] = failures ? "FAIL_actual_boundary_assertions" : "PASS_measurement_calibration_only";
#else
  (void)input;
  result["status"] = "not_instrumented_raw_binary";
#endif
  return result;
}

std::string hash(const fs::path & path)
{
  std::ifstream stream(path, std::ios::binary); need(bool(stream), "missing artifact: " + path.string());
  const std::string bytes((std::istreambuf_iterator<char>(stream)), {});
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(), digest);
  std::ostringstream output;
  for (auto byte : digest) output << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
  return output.str();
}
// Cold evidence only: all measurement Regions and fixture Pauses have ended.
// Collect names first; filesystem resolution and hashing occur after enumeration.
Json::Value loaded_modules()
{
  need(state_bench::depth == 0 && state_bench::pause_depth == 0,
    "loaded-module capture must be outside every Region and Pause");
  struct Names {std::vector<std::string> paths; bool failed = false;} names;
  const int code = dl_iterate_phdr([](dl_phdr_info * info, std::size_t, void * opaque) {
    auto & collected = *static_cast<Names *>(opaque);
    try {collected.paths.emplace_back(info->dlpi_name ? info->dlpi_name : "");}
    catch (...) {collected.failed = true; return 1;}
    return 0;
  }, &names);
  need(code == 0 && !names.failed, "actual loaded-module enumeration failed");
  Json::Value result(Json::arrayValue);
  for (const auto & name : names.paths) {
    Json::Value item; item["raw_name"] = name;
    if (name == "linux-vdso.so.1") {
      item["kind"] = "kernel_vdso"; item["path"] = Json::Value();
      item["sha256"] = Json::Value();
      item["reason"] = "kernel supplied mapping, no file";
    } else {
      const bool main = name.empty();
      const fs::path actual = main ? fs::path("/proc/self/exe") : fs::path(name);
      need(actual.is_absolute(), "loaded module has unresolved relative path: " + name);
      const auto path = fs::canonical(actual);
      need(fs::is_regular_file(path), "loaded module is not a regular file: " + name);
      item["kind"] = "file"; item["path"] = path.string();
      item["sha256"] = hash(path); item["main_executable"] = main;
    }
    result.append(item);
  }
  return result;
}
Json::Value read_json(const fs::path & path)
{std::ifstream stream(path); need(bool(stream), "missing JSON: " + path.string()); Json::Value value; stream >> value; return value;}
void write_json(const fs::path & path, const Json::Value & value)
{std::ofstream stream(path); need(bool(stream), "cannot write JSON: " + path.string()); stream << value << '\n'; need(bool(stream), "JSON write failed");}
Json::Value run(const Json::Value & input)
{
  Json::Value result, full(Json::arrayValue), stable(Json::arrayValue);
  std::uint64_t elapsed = 0, allocations = 0, locks = 0, threads = 0;
  need(input["schema_version"].asInt() == 1 && input["case"].asString() == "action_lifecycle" &&
    input["region_contract"].asString() == "a1-actual-lifecycle-decisions-rpc-routes-v2", "wrong input/route contract");
  for (const auto & item : input["scenarios"]) {
    auto row = scenario(item);
    Json::Value identity; identity["name"] = row["name"];
    identity["backend_route"] = row["backend_route"]; identity["signals"] = row["stable_signals"];
    stable.append(identity); full.append(row);
    elapsed += row["elapsed_ns"].asUInt64();
    auto & route = result["route_metrics"][row["backend_route"].asString()];
    route["elapsed_ns"] = Json::UInt64(route["elapsed_ns"].asUInt64() + row["elapsed_ns"].asUInt64());
    route["polls"] = Json::UInt64(route["polls"].asUInt64() + row["polls"].asUInt64());
    route["regions"] = Json::UInt64(route["regions"].asUInt64() + row["regions"].asUInt64());
    route["callbacks"] = Json::UInt64(route["callbacks"].asUInt64() + row["callbacks"].asUInt64());
#ifdef STATE_BENCH_OBSERVER
    allocations += row["allocations"].asUInt64(); locks += row["locks"].asUInt64(); threads += row["threads"].asUInt64();
    for (const char * key : {"allocations", "locks", "threads"})
      route[key] = Json::UInt64(route[key].asUInt64() + row[key].asUInt64());
#else
    for (const char * key : {"allocations", "locks", "threads"}) route[key] = Json::Value();
#endif
  }
  result["trace"] = stable; // Comparable actual transport facts, not normalized evidence.
  result["side_specific_evidence"] = full; // Full literal old/new facts are retained.
  result["side"] = side(); result["elapsed_ns"] = Json::UInt64(elapsed);
  result["sdk_calls"] = Json::Value(); result["sdk_reads"] = Json::Value();
  result["sdk_reason"] = "not applicable: no native SDK link or call at this boundary";
  result["not_applicable"]["sdk_calls"] = "no native SDK link or invocation boundary in this actual lifecycle scope";
  result["not_applicable"]["sdk_reads"] = "no native SDK state-read boundary in this actual lifecycle scope";
  result["send_intervals_ns"] = Json::Value();
  result["not_applicable"]["send_intervals_ns"] = "one Action Goal per scripted operation; no periodic motion-send cadence is measured";
#ifdef STATE_BENCH_OBSERVER
  result["allocations"] = Json::UInt64(allocations); result["locks"] = Json::UInt64(locks); result["threads"] = Json::UInt64(threads);
#else
  (void)allocations; (void)locks; (void)threads;
  for (const char * key : {"allocations", "locks", "threads"}) result[key] = Json::Value();
#endif
  return result;
}
}  // namespace a1_bench

#ifdef STATE_BENCH_OBSERVER
void state_bench_prepare_observer();
#endif
int main(int argc, char ** argv)
{
  using namespace a1_bench;
  fs::path output;
  try {
    measured_thread = std::this_thread::get_id();
    fs::path input_path;
    std::string name;
    bool calibrate_only = false;
    for (int i = 1; i < argc; ++i) {
      const std::string option = argv[i];
      if (option == "--calibrate") calibrate_only = true;
      else if (option == "--case" && i + 1 < argc) name = argv[++i];
      else if (option == "--input" && i + 1 < argc) input_path = fs::canonical(argv[++i]);
      else if (option == "--output" && i + 1 < argc) output = fs::absolute(argv[++i]);
      else throw std::runtime_error("invalid benchmark option: " + option);
    }
    need(name == "action_lifecycle" && !input_path.empty() && !output.empty(), "--case action_lifecycle --input --output required");
    const unsigned domain = jaka::test::isolated_domain(); // Reject 66 before any ROS initialization.
#ifdef STATE_BENCH_OBSERVER
    state_bench_prepare_observer();
#else
    need(!calibrate_only, "--calibrate requires observer executable");
#endif
    const auto input = read_json(input_path);
    need(input["scenarios"].size() > 0 && input["scenarios"][0]["name"].asString() == "accepted_success", "callback calibration requires first actual successful scenario");
    const fs::path self = fs::canonical("/proc/self/exe");
    const auto root = input_path.parent_path().parent_path().parent_path().parent_path();
    Json::Value observer;
#ifndef STATE_BENCH_OBSERVER
    const auto child = self.parent_path() / "execution_refactor_benchmark_observer";
    const fs::path child_output = output.string() + ".observer.json";
    std::array<std::string, 7> arguments{child.string(), "--case", name, "--input", input_path.string(), "--output", child_output.string()};
    std::array<char *, 8> pointers{};
    for (std::size_t i = 0; i < arguments.size(); ++i) pointers[i] = arguments[i].data();
    pid_t pid;
    need(posix_spawn(&pid, child.c_str(), nullptr, nullptr, pointers.data(), environ) == 0, "owned observer spawn failed");
    int status;
    need(waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0,
      "observer/calibration failed; raw run not started");
    observer = read_json(child_output);
#endif
    rclcpp::InitOptions options; options.set_domain_id(domain);
    rclcpp::init(0, nullptr, options);
    auto calibrated = calibration(input);
    if (calibrate_only || calibrated["failure_count"].asUInt() != 0) {
      calibrated["loaded_modules"] = loaded_modules();
      // Preserve the complete finite assertion set before signaling RED.
      write_json(output, calibrated); rclcpp::shutdown();
      return calibrated["failure_count"].asUInt() == 0 ? 0 : 2;
    }
    auto result = run(input);
    result["loaded_modules"] = loaded_modules();
    rclcpp::shutdown();
    Json::Value linkage;
    linkage["input_sha256"] = hash(input_path);
    linkage["snapshot_root"] = root.string();
    linkage["executable_sha256"] = hash(self);
    const auto overlay_path = self.parent_path() / "execution_refactor_overlay/source-overlay.json";
    linkage["source_overlay_sha256"] = hash(overlay_path);
    const auto overlay = read_json(overlay_path);
    linkage["native_decoder_source_sha256"] = overlay["native_decoder"]["source_sha256"];
    linkage["native_decoder_fragment_sha256"] = overlay["native_decoder"]["fragment_sha256"];
    need(overlay["native_decoder"]["stripped_fragment_matches_source"].asBool() &&
      overlay["native_decoder"]["reconstructed_matches_source"].asBool() &&
      hash(overlay["native_decoder"]["source"].asString()) == linkage["native_decoder_source_sha256"].asString(),
      "native decoder extraction/source receipt differs from actual original header");
    linkage["measurement_source"] = A1_MEASUREMENT_SOURCE;
    linkage["observer_source"] = A1_OBSERVER_SOURCE;
    linkage["measurement_sha256"] = hash(A1_MEASUREMENT_SOURCE);
    linkage["observer_source_sha256"] = hash(A1_OBSERVER_SOURCE);
    need(linkage["measurement_sha256"].asString() == A1_MEASUREMENT_SHA &&
      linkage["observer_source_sha256"].asString() == A1_OBSERVER_SHA,
      "shared measurement source changed since CMake configuration");
    linkage["build_receipt_sha256"] = hash(self.parent_path() / "execution_refactor_benchmark.build.json");
    linkage["runtime_receipt_sha256"] = hash(root / ".agents/state-refactor-20261020/a1/P0/benchmark_runtime.json");
    linkage["region_contract"] = "a1-actual-lifecycle-decisions-rpc-routes-v2";
    linkage["isolation"] = "external";
    linkage["measured_thread_model"] = "single-thread actual lifecycle/callback decisions; no Node or real Client constructed";
    result["linkage"] = linkage;
#ifdef STATE_BENCH_OBSERVER
    result["instrumentation"] = "observer"; result["calibration"] = calibrated;
#else
    result["instrumentation"] = "raw";
    result["status"] = "INCONCLUSIVE_pending_observer_trace_linkage_checks";
    write_json(output, result);
    need(result["trace"] == observer["trace"], "raw/observer stable transport facts differ");
    need(result["side_specific_evidence"].size() == observer["side_specific_evidence"].size(), "raw/observer scenario count differs");
    for (Json::ArrayIndex i = 0; i < result["side_specific_evidence"].size(); ++i) {
      for (const char * key : {"name", "side", "backend_route", "measurement_scope", "local", "backend_at_local_return", "backend_after_delivery",
          "cancel_receipt", "fences"})
        need(result["side_specific_evidence"][i][key] == observer["side_specific_evidence"][i][key],
          std::string("raw/observer actual work differs: ") + key);
      for (const char * key : {"send_attempts", "cancel_attempts", "interrupt_attempts", "polls", "callbacks", "regions"})
        need(cold_compare::row_count_equal(result, observer, i, key),
          std::string("raw/observer actual work differs: ") + key);
    }
    for (const char * key : {"snapshot_root", "input_sha256", "source_overlay_sha256", "measurement_sha256",
        "native_decoder_source_sha256", "native_decoder_fragment_sha256", "observer_source_sha256",
        "build_receipt_sha256", "runtime_receipt_sha256", "region_contract", "isolation"})
      need(linkage[key] == observer["linkage"][key], std::string("raw/observer linkage differs: ") + key);
    for (const char * key : {"allocations", "locks", "threads"}) result[key] = observer[key];
    for (const auto & route_name : result["route_metrics"].getMemberNames()) {
      for (const char * key : {"polls", "regions", "callbacks"})
        need(cold_compare::route_count_equal(result, observer, route_name, key),
          "raw/observer per-route actual work differs");
      for (const char * key : {"allocations", "locks", "threads"})
        result["route_metrics"][route_name][key] = observer["route_metrics"][route_name][key];
    }
    result["observer_executable_sha256"] = observer["linkage"]["executable_sha256"];
    result["observer_artifact"] = output.string() + ".observer.json";
    result["observer_artifact_sha256"] = hash(output.string() + ".observer.json");
#endif
    result["status"] = "sample_collected_not_performance_acceptance";
    write_json(output, result);
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "execution_refactor_benchmark: " << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 2;
  }
}
