// A2 P0 source apparatus: actual service adapters and their real asynchronous workers.
// Exact reversible test overlay; no alternate controller algorithm or automatic child/sample loop.
// Required async-worker allocation/lock/thread coverage is OPEN: exit 2 even if facts agree.
#include "measurement.hpp"
#include "production_hooks.hpp"
#include "compliance_callback/measurement_output.hpp"
#include "compliance_callback/typed_transport_payload.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_jaka/jaka_compliance_controller.hpp"
#include "massage_jaka/jaka_tool_drive_client.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include "massage_msgs/srv/set_admittance_config.hpp"
#include "massage_msgs/srv/get_admittance_state.hpp"
#include "massage_msgs/srv/set_force_control_frame.hpp"
#include "massage_msgs/srv/set_torque_sensor_soft_limit.hpp"
#include "massage_msgs/srv/get_tool_drive_state.hpp"
#include "massage_msgs/srv/set_tool_drive_config.hpp"
#include "massage_msgs/srv/set_tool_drive_frame.hpp"
#include "massage_msgs/srv/set_tool_drive_tuning.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "rclcpp/serialization.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include <jsoncpp/json/json.h>
#include <openssl/sha.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <exception>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <vector>
#include <new>
#include <iterator>
#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <memory>
#include <chrono>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <type_traits>
#include <unistd.h>
#include <sys/syscall.h>

namespace fs = std::filesystem;
using namespace std::chrono_literals;
using namespace massage_motion;
namespace state_bench {
thread_local unsigned depth = 0, pause_depth = 0;
thread_local std::uint64_t excluded_ns = 0;
bool measurement_invalid = false;
Counts counts;
std::uint64_t elapsed_ns = 0, regions = 0;
void sdk(const char *, bool, int, int, int) noexcept {std::abort();}
void decision(const char *) noexcept {std::abort();}
void iteration() noexcept {std::abort();}
}
namespace a2 {
using Clock = std::chrono::steady_clock;
void need(bool ok, const std::string & why) {if (!ok) throw std::runtime_error(why);}
std::uint64_t ns()
{return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
std::string hash(const fs::path & path) {
  std::ifstream in(path, std::ios::binary); need(bool(in), "cannot hash " + path.string());
  const std::string bytes((std::istreambuf_iterator<char>(in)), {});
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(), digest);
  std::ostringstream out;
  for (auto value : digest) out << std::hex << std::setw(2) << std::setfill('0') << unsigned(value);
  return out.str();
}
Json::Value read(const fs::path & path) {
  std::ifstream in(path); need(bool(in), "missing JSON " + path.string());
  Json::Value value; in >> value; return value;
}
void save(const fs::path & path, const Json::Value & value) {
  std::ofstream out(path); need(bool(out), "cannot write output " + path.string());
  out << value << '\n'; need(bool(out), "output write failed");
}
template<class Sequence> Json::Value array(const Sequence & values) {
  Json::Value result(Json::arrayValue); for (const auto & value : values) result.append(value); return result;
}
template<class Message> Json::Value wire(const Message & value) {
  // Complete actual ROS request/response bytes, not a hand-reimplemented mapping.
  // This is fixture/cold evidence work, outside caller measurement Regions.
  rclcpp::Serialization<Message> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&value, &serialized);
  const auto & buffer = serialized.get_rcl_serialized_message();
  std::ostringstream hex;
  for (std::size_t i = 0; i < buffer.buffer_length; ++i)
    hex << std::hex << std::setw(2) << std::setfill('0') << unsigned(buffer.buffer[i]);
  Json::Value out; out["cdr_hex"] = hex.str(); out["bytes"] = Json::UInt64(buffer.buffer_length);
  return out;
}
Json::Value identity(const rmw_request_id_t & header) {
  Json::Value out; out["sequence_number"] = Json::Int64(header.sequence_number);
  out["writer_guid"] = array(header.writer_guid); return out;
}
Json::Value tasks() {
  Json::Value out(Json::arrayValue);
  for (const auto & entry : fs::directory_iterator("/proc/self/task")) {
    std::ifstream in(entry.path() / "stat"); std::string stat; std::getline(in, stat);
    const auto end = stat.rfind(')'); if (end == std::string::npos) continue;
    std::istringstream fields(stat.substr(end + 2)); std::string ignored, ticks;
    for (int field = 3; field < 22; ++field) fields >> ignored;
    fields >> ticks;
    Json::Value row; row["tid"] = entry.path().filename().string(); row["start_ticks"] = ticks;
    row["stat"] = stat; out.append(row);
  }
  return out;
}
class Trace {
  mutable std::mutex mutex_;
  Json::Value rows_{Json::arrayValue};
  bool overflow_{false};
public:
  template<class Message> void record(const char * service, const char * phase,
      const rmw_request_id_t & header, const Message & message, bool read_request) {
    constexpr bool is_request = rosidl_generator_traits::is_service_request<Message>::value;
    constexpr bool is_response = rosidl_generator_traits::is_service_response<Message>::value;
    static_assert(is_request != is_response, "Trace requires an actual service request or response");
    // Real backend callback work has TLS depth0. It is NOT secretly counted as zero:
    // required full-worker counters remain null and the apparatus exits INCONCLUSIVE.
    const auto at = ns(); const auto tid = ::syscall(SYS_gettid);
    auto bytes = wire(message);
    std::lock_guard<std::mutex> lock(mutex_);
    if (rows_.size() == 2048) {overflow_ = true; return;}
    Json::Value row; row["service"] = service; row["phase"] = phase;
    row["request_identity"] = identity(header); row["wire"] = std::move(bytes);
    row["service_read"] = read_request; row["host_monotonic_ns"] = Json::UInt64(at);
    row["callback_tid"] = Json::Int64(tid); row["tls_region_depth"] = state_bench::depth;
    rows_.append(row);
    // Keep the reached wire/identity row even if extra typed evidence throws.
    auto & saved = rows_[rows_.size() - 1];
    saved["typed_payload_complete"] = false;
    saved["message_type"] = rosidl_generator_traits::name<Message>();
    saved["message_kind"] = is_request ? "request" : "response";
    saved["typed_payload"] = a2::transport::typed_payload(message);
    need(saved["typed_payload"].isObject(), "typed transport payload must be an object");
    saved["typed_payload_complete"] = true;
  }
  Json::Value snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    Json::Value out; out["events"] = rows_; out["overflow"] = overflow_;
    unsigned received = 0, reads = 0, replies = 0, native = 0, native_reads = 0;
    for (const auto & row : rows_) {
      if (row["phase"] == "received") {
        ++received; reads += row["service_read"].asBool();
        if (row["service"] == "NativeForceControl") {
          ++native; native_reads += row["service_read"].asBool();
        }
      }
      if (row["phase"] == "replied") ++replies;
    }
    out["service_requests_received"] = received; out["service_reads_received"] = reads;
    out["service_replies_send_response_calls"] = replies;
    out["native_control_requests_received"] = native;
    out["native_control_STATE_reads_received"] = native_reads;
    out["scope"] = "actual fixture receive and send_response calls; not client-send/leaf-SDK multipliers";
    return out;
  }
};
// Preserve reached transport evidence even if a later operation/health invariant throws.
struct TraceSave {
  Trace & trace; Json::Value & row;
  ~TraceSave() {try {row["transport"] = trace.snapshot();} catch (...) {row["trace_save_failed"] = true;}}
};
void reset_diagnostic() {
  need(!state_bench::depth && !state_bench::pause_depth, "caller Region/Pause leak");
  state_bench::counts = {}; state_bench::elapsed_ns = state_bench::regions = 0;
  state_bench::excluded_ns = 0; state_bench::measurement_invalid = false;
}
Json::Value diagnostic() {
  Json::Value out; out["elapsed_ns"] = Json::UInt64(state_bench::elapsed_ns);
  out["regions"] = Json::UInt64(state_bench::regions);
  out["measurement_invalid"] = state_bench::measurement_invalid;
  out["excluded_ns"] = Json::UInt64(state_bench::excluded_ns);
  out["allocations"] = out["locks"] = out["threads"] = Json::Value();
  out["counter_reason"] = "caller wall diagnostic only; counters are in closed owned-stage snapshots";
  out["coverage"] = "CALLER_THREAD_ONLY_DIAGNOSTIC_NOT_ALL_ASYNC_WORKERS";
  out["wall_scope"] = "actual public call entry-to-return, including blocking service wait; no wait subtraction";
  return out;
}
Json::Value result_json(const ComplianceResult & result) {
  Json::Value out;
  out["success"] = result.success; out["error"] = static_cast<int>(result.error);
  out["backend_error_code"] = result.backend_error_code; out["message"] = result.message;
  out["status"] = static_cast<int>(result.status);
  out["peak_absolute_wrench"] = array(result.peak_absolute_wrench);
  out["peak_joint_displacement"] = result.peak_joint_displacement;
  out["peak_selected_axis_translation"] = result.peak_selected_axis_translation; return out;
}
template<class T,class=void> struct EvidenceIdentity : std::false_type {};
template<class T> struct EvidenceIdentity<T,std::void_t<decltype(std::declval<T>().command_identity)>> : std::true_type {};
template<class T> Json::Value evidence_json(const T & evidence) {
  Json::Value out; out["operation"] = evidence.operation;
  out["delivery"] = static_cast<int>(evidence.delivery); out["outcome"] = static_cast<int>(evidence.outcome);
  out["reason"] = evidence.reason; out["recovery_required"] = evidence.recovery_required;
  out["command_identity"]["logical_request_id"] = Json::Value();
  out["command_identity"]["target_session_id"] = Json::Value();
  if constexpr(EvidenceIdentity<T>::value) {
    if(evidence.command_identity.logical_request_id)
      out["command_identity"]["logical_request_id"] = *evidence.command_identity.logical_request_id;
    if(evidence.command_identity.target_session_id)
      out["command_identity"]["target_session_id"] = *evidence.command_identity.target_session_id;
  }
  return out;
}
Json::Value feedback_json(const ComplianceFeedback & f) {
  Json::Value out; out["read_batch"] = wire(f.read_batch); out["feedback_source"] = f.feedback_source;
  out["receive_monotonic_ns"] = Json::Int64(f.receive_monotonic_ns);
  out["used_monotonic_ns"] = Json::Int64(f.used_monotonic_ns);
  out["response_send_monotonic_ns"] = Json::Int64(f.response_send_monotonic_ns);
  out["response_send_unix_ns"] = Json::Int64(f.response_send_unix_ns);
  out["ros_clock_type"] = f.ros_clock_type; out["mode_valid"] = f.mode_valid;
  out["force_enabled"] = f.force_enabled; out["release_active"] = f.release_active;
  out["stop_confirmed"] = f.stop_confirmed; out["configuration_restored"] = f.configuration_restored;
  out["unloaded"] = f.unloaded; out["separated"] = f.separated; out["session_id"] = f.session_id;
  out["status"] = static_cast<int>(f.status); out["wrench"] = array(f.wrench);
  out["joint_names"] = array(f.joint_names); out["joint_positions"] = array(f.joint_positions);
  out["wrench_stamp_nanoseconds"] = Json::Int64(f.wrench_stamp_nanoseconds); out["stale"] = f.stale;
  // Preserve invalid infinities/NaNs without the JSON codec inventing finite physical values.
  const auto number = [](double value) -> Json::Value {
    return std::isfinite(value) ? Json::Value(value) : Json::Value(std::isnan(value) ? "NaN" :
        value > 0 ? "positive_infinity" : "negative_infinity");
  };
  for (double value : f.tcp_position) out["tcp_position"].append(number(value));
  out["age"] = number(f.age); out["tcp_age"] = number(f.tcp_age); out["mode_age"] = number(f.mode_age);
  return out;
}
// Only caller wall timing uses the old header. Owned counters come exclusively
// from the reviewed core/interposer and selected original method/callback hooks.
Json::Value owned_counts(a2_owned::Counts counts) {
  Json::Value out;
  out["allocations"] = Json::UInt64(counts.allocations);
  out["locks"] = Json::UInt64(counts.locks);
  out["threads"] = Json::UInt64(counts.threads);
  return out;
}
constexpr bool owned_observer_linked() {
#ifdef STATE_BENCH_OBSERVER
  return true;
#else
  return false;
#endif
}
struct FixtureClosure {
  bool timer_quiesced{false};
  bool fake_executor_joined{false};
  bool executor_destroyed_before_nodes{false};
  bool controller_destroyed{false};
  bool services_destroyed{false};
  bool publishers_destroyed{false};
  bool nodes_destroyed{false};
  bool cleanup_threw{false};
  bool complete() const {
    return timer_quiesced && fake_executor_joined && executor_destroyed_before_nodes && controller_destroyed &&
      services_destroyed && publishers_destroyed && nodes_destroyed && !cleanup_threw;
  }
};
struct OwnedStage {
  a2_owned::Measurement measurement;
  a2_callback::Recorder recorder;
  a2_owned::Token token;
  a2_callback::Backend backend;
  FixtureClosure closure;
  bool functional_complete{false};

  explicit OwnedStage(a2_callback::Backend selected) : backend(selected) {
    static std::atomic<std::uint64_t> serial{1};
    const auto sequence = serial.fetch_add(1, std::memory_order_relaxed);
    need(sequence < (std::uint64_t{1} << 32), "owned stage identity exhausted");
    const auto owner = (std::uint64_t(::getpid()) << 32) | sequence;
    token = measurement.begin(owner);
    need(bool(token), "owned stage begin failed");
  }
  a2_callback::Context context() {
    return {&measurement, token, &recorder, a2_owned::Role::Caller,
      a2_callback::Mode::Measure, backend};
  }
  bool finish(Json::Value & out, std::initializer_list<a2_callback::Site> required) {
    const bool workers_closed = recorder.workers_entered.load(std::memory_order_acquire) ==
      recorder.workers_exited.load(std::memory_order_acquire);
    const bool external = closure.complete() && workers_closed;
    const bool closed = measurement.close(token, a2_owned::ExternalClosure{external});
    const auto snapshot = measurement.snapshot();
    out["owner"] = Json::UInt64(token.owner);
    out["epoch"] = Json::UInt64(token.epoch);
    out["backend"] = a2_callback::backend_name(backend);
    out["observer_interposer_linked"] = owned_observer_linked();
    out["mode"] = "Measure: complete selected original bodies, no synthetic probe";
    out["close_return"] = closed;
    out["external_closure_attested"] = snapshot.external_closure_attested;
    out["quiescent"] = snapshot.quiescent;
    out["core_valid"] = snapshot.core_valid;
    out["core_errors"] = Json::UInt64(snapshot.errors);
    out["hook_errors"] = Json::UInt64(recorder.errors.load());
    out["core_production_callback_coverage_complete"] = snapshot.production_callback_coverage_complete;
    out["workers_entered"] = Json::UInt64(recorder.workers_entered.load());
    out["workers_exited"] = Json::UInt64(recorder.workers_exited.load());
    out["functional_complete"] = functional_complete;
    out["closure"]["timer_quiesced"] = closure.timer_quiesced;
    out["closure"]["fake_executor_joined"] = closure.fake_executor_joined;
    out["closure"]["executor_destroyed_before_nodes"] = closure.executor_destroyed_before_nodes;
    out["closure"]["controller_destroyed"] = closure.controller_destroyed;
    out["closure"]["services_destroyed"] = closure.services_destroyed;
    out["closure"]["publishers_destroyed"] = closure.publishers_destroyed;
    out["closure"]["nodes_destroyed"] = closure.nodes_destroyed;
    out["closure"]["cleanup_threw"] = closure.cleanup_threw;
    out["closure"]["logical_unknown_cleared_by_transport_teardown"] = false;
    out["aggregate_counts"] = Json::Value();
    out["scope"] = "named project method/callback/monitor bodies only; not complete ROS causality";
    out["excluded"] = "constructor initializers, TF/library/RMW/DDS/fake-executor work; inline APIs without hooks";
    // Failed external closure never licenses reads of live plain hook rows.
    if (!external) {
      out["application_scope_complete"] = false;
      out["unavailable_reason"] = "actual fixture/transport/worker closure incomplete";
      return false;
    }
    bool records_complete = snapshot.used > 0 && snapshot.used <= a2_owned::kSlots;
    const auto used = recorder.used.load(std::memory_order_acquire);
    records_complete = records_complete && used > 0 && used <= a2_callback::kRecords;
    if (snapshot.used > a2_owned::kSlots || used > a2_callback::kRecords) {
      out["application_scope_complete"] = false;
      out["unavailable_reason"] = "fixed slot or record capacity exceeded; no truncation accepted";
      return false;
    }
    for (std::size_t index = 0; index < snapshot.used; ++index) {
      const auto & slot = snapshot.slots[index];
      Json::Value item;
      item["slot"] = Json::UInt64(index);
      item["actual_tid"] = Json::UInt64(slot.tid);
      item["thread_instance"] = Json::UInt64(slot.thread_instance);
      item["role"] = static_cast<int>(slot.role);
      item["binding"] = static_cast<int>(slot.binding);
      item["registrations"] = Json::UInt64(slot.registrations);
      item["entries"] = Json::UInt64(slot.entries);
      item["exits"] = Json::UInt64(slot.exits);
      item["observed_counts"] = owned_observer_linked() ? owned_counts(slot.counts) : Json::Value();
      records_complete = records_complete && slot.tid && slot.thread_instance &&
        slot.registrations && slot.entries == slot.exits;
      out["slots"].append(item);
    }
    for (std::size_t index = 0; index < used; ++index) {
      const auto & record = recorder.rows[index];
      Json::Value item;
      item["site"] = a2_callback::site_name(record.site);
      item["source"] = a2_callback::source_name(record);
      item["owner"] = Json::UInt64(record.owner);
      item["epoch"] = Json::UInt64(record.epoch);
      item["actual_tid"] = Json::UInt64(record.tid);
      item["hook_thread_instance"] = Json::UInt64(record.instance);
      item["role"] = static_cast<int>(record.role);
      item["backend"] = a2_callback::backend_name(record.backend);
      item["worker_registration_event"] = record.worker;
      item["registration_bound"] = record.registration_bound;
      item["full_body_region_entered"] = record.region_entered;
      item["exited"] = record.exited;
      item["per_site_observed_counts"] = Json::Value();
      item["counter_scope"] = "actual counts are per closed core slot, not fabricated site deltas";
      unsigned matches = 0;
      for (std::size_t slot = 0; slot < snapshot.used; ++slot) {
        if (snapshot.slots[slot].tid == record.tid && snapshot.slots[slot].role == record.role) {
          item["core_slot"] = Json::UInt64(slot);
          ++matches;
        }
      }
      const bool same_stage = record.owner == token.owner && record.epoch == token.epoch &&
        record.backend == backend;
      const bool body_entered = record.worker || record.region_entered;
      records_complete = records_complete && record.exited && record.registration_bound &&
        record.tid && record.instance && same_stage && body_entered && matches == 1;
      out["actual_entries"].append(item);
    }
    bool reachable_complete = true;
    for (const auto site : required) {
      const auto entries = recorder.entries[static_cast<std::size_t>(site)].load(std::memory_order_acquire);
      out["required_reachable_entries"][a2_callback::site_name(site)] = Json::UInt64(entries);
      reachable_complete = reachable_complete && entries > 0;
    }
    const bool valid = closed && snapshot.core_valid && snapshot.quiescent &&
      snapshot.external_closure_attested && snapshot.errors == 0 && recorder.errors.load() == 0 &&
      records_complete && reachable_complete && functional_complete;
    out["records_complete"] = records_complete;
    out["application_scope_complete"] = valid;
    if (valid && owned_observer_linked()) {
      out["aggregate_counts"] = owned_counts(snapshot.counts);
      out["counter_status"] = "closed actual named project scopes; full P0 remains open";
    } else {
      out["unavailable_reason"] = owned_observer_linked() ?
        "failed/incomplete stage; reached slot evidence preserved" : "raw has no A/L/T interposer";
    }
    return valid;
  }
};
void finish_owned_stage(OwnedStage & stage, Json::Value & output,
  std::initializer_list<a2_callback::Site> required, const std::exception_ptr & failure) {
  bool valid = false;
  try {
    valid = stage.finish(output, required);
  } catch (...) {
    if (failure) {
      std::rethrow_exception(failure);
    }
    throw;
  }
  if (failure) {
    std::rethrow_exception(failure);
  }
  need(valid, "owned stage closure/entry validation failed; reached evidence preserved");
}

template<class T, class = void> struct AtomicReceipt : std::false_type {};
template<class T> struct AtomicReceipt<T, std::void_t<decltype(std::declval<T>().result),
    decltype(std::declval<T>().evidence), decltype(std::declval<T>().snapshot)>> : std::true_type {};
template<class T, class = void> struct LastEvidence : std::false_type {};
template<class T> struct LastEvidence<T, std::void_t<decltype(std::declval<T>().last_operation_evidence())>> : std::true_type {};
template<class Controller, class Function>
Json::Value command(Json::Value & row, const char * label, Controller & controller, Function function) {
  row["operations"].append(Json::Value(Json::objectValue));
  auto & out = row["operations"][row["operations"].size() - 1]; out["name"] = label;
  reset_diagnostic();
  try {
    // Actual methods only; the optional API shim selects returned values, never replays a command.
    auto value = [&] {state_bench::Region region(label); return function();}();
    out["caller_diagnostic"] = diagnostic();
    if constexpr (AtomicReceipt<decltype(value)>::value) {
      out["result"] = result_json(value.result); out["evidence"] = evidence_json(value.evidence);
      out["snapshot"] = feedback_json(value.snapshot); out["api"] = "atomic_return";
    } else {
      out["result"] = result_json(value); out["snapshot"] = Json::Value();
      if constexpr (LastEvidence<Controller>::value) {
        out["evidence"] = evidence_json(controller.last_operation_evidence());
        out["evidence_source"] = "explicit existing separate getter AFTER return, not atomic";
      } else {
        out["evidence"] = Json::Value(); out["evidence_source"] = "old backend has no typed delivery channel";
      }
      out["snapshot_reason"] = "old result has no snapshot; only explicit scenario feedback observations below";
      out["api"] = "legacy_separate_return";
    }
    out["returned"] = true; need(!state_bench::measurement_invalid, "invalid caller diagnostic subtraction");
    return out;
  } catch (...) {out["caller_diagnostic"] = diagnostic(); out["threw"] = true; throw;}
}
template<class Controller> Json::Value observe(Json::Value & row, const char * label, Controller & controller) {
  reset_diagnostic();
  auto sample = [&] {state_bench::Region region(label); return controller.feedback();}();
  Json::Value out; out["name"] = label; out["snapshot"] = feedback_json(sample);
  out["caller_diagnostic"] = diagnostic(); row["observations"].append(out); return out["snapshot"];
}
ComplianceRequest native_request() {
  ComplianceRequest r; r.request_id = "force_client"; r.enabled_axes[2] = true; r.target_wrench[2] = -1;
  r.max_absolute_wrench = {5,5,5,1,1,1}; r.max_joint_displacement = .2;
  r.max_linear_displacement = .01; r.timeout = 3; return r;
}
class NativeFixture {
  using S = massage_jaka::JakaNativeForceController::Service;
  Trace & trace_;
  OwnedStage & stage_;
  rclcpp::Node::SharedPtr backend_, adapter_;
  // Nodes are declared first: exceptional unwinding destroys cached executor
  // handles before node handles, even if explicit post-join cleanup throws.
  std::optional<rclcpp::executors::MultiThreadedExecutor> executor_{
    std::in_place, rclcpp::ExecutorOptions(), 3};
  std::thread spin_;
  bool teardown_done_{false};
  rclcpp::Service<S>::SharedPtr service_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_; std::condition_variable changed_;
  bool enabled_{false}, release_{false}, hold_old_{false}, hold_after_old_{false}, hold_start_{false};
  std::string owner_; std::uint64_t batch_{0};
  struct Held {std::shared_ptr<rmw_request_id_t> id; S::Response response; Clock::time_point captured; bool read_request;};
  std::optional<Held> old_, after_old_, start_;
  S::Response response() {
    S::Response r; r.success = r.mode_valid = true;
    r.force_control_enabled = enabled_; r.session_id = owner_; r.release_active = release_;
    r.sampled_at_unix_ns = massage_msgs::host_clock::unix_ns();
    r.response_send_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
    r.response_send_unix_ns = r.sampled_at_unix_ns;
    auto & b = r.read_batch; b.host_id = massage_msgs::host_clock::host_id();
    b.boot_id = massage_msgs::host_clock::boot_id(); b.reader_instance_id = "service-fixture";
    b.feedback_source = "state_sdk"; b.session_id = owner_; b.batch_id = ++batch_;
    b.valid = b.mode_valid = b.joints_valid = true;
    b.start_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
    b.end_monotonic_ns = b.start_monotonic_ns; b.start_unix_ns = r.sampled_at_unix_ns;
    b.end_unix_ns = b.start_unix_ns; b.force_enabled = enabled_;
    b.joint_position_rad.fill(0); b.tcp_raw_mm_rad = {0,0,10,0,0,0};
    r.world_wrench = {0,0,1,0,0,0}; r.tcp_position_mm = {0,0,10}; return r;
  }
  void reply(Held & held) {
    service_->send_response(*held.id, held.response);
    trace_.record("NativeForceControl", "replied", *held.id, held.response, held.read_request);
  }
public:
  std::shared_ptr<massage_jaka::JakaNativeForceController> client;
  NativeFixture(Trace & trace, OwnedStage & stage, bool hold_start = false)
    : trace_(trace), stage_(stage), hold_start_(hold_start) {
    try {
      backend_ = std::make_shared<rclcpp::Node>("a2_native_backend");
      adapter_ = std::make_shared<rclcpp::Node>("a2_native_adapter");
      service_ = backend_->create_service<S>("/test_force",
        [this](rclcpp::Service<S>::SharedPtr, std::shared_ptr<rmw_request_id_t> id, S::Request::SharedPtr request) {
          trace_.record("NativeForceControl", "received", *id, *request, request->command == S::Request::STATE);
          std::lock_guard<std::mutex> lock(mutex_);
          if (request->command == S::Request::START || request->command == S::Request::COMMISSION) {
            enabled_ = true; owner_ = request->session_id;
          } else if (request->command == S::Request::STOP) {enabled_ = false; owner_.clear();}
          else if (request->command == S::Request::BEGIN_RELEASE) {enabled_ = false; release_ = true;}
          auto value = response();
          if (request->command == S::Request::START && hold_start_) {
            start_ = Held{id, value, Clock::now(), false}; changed_.notify_all(); return;
          }
          if (request->command == S::Request::STATE && hold_old_) {
            hold_old_ = false; old_ = Held{id, value, Clock::now(), true}; changed_.notify_all(); return;
          }
          if (request->command == S::Request::STATE && hold_after_old_) {
            after_old_ = Held{id, value, Clock::now(), true}; hold_after_old_ = false; changed_.notify_all(); return;
          }
          service_->send_response(*id, value);
          trace_.record("NativeForceControl", "replied", *id, value, request->command == S::Request::STATE);
        });
      wrench_ = backend_->create_publisher<geometry_msgs::msg::WrenchStamped>("/test_wrench", 10);
      joints_ = backend_->create_publisher<sensor_msgs::msg::JointState>("/test_joints", 10);
      timer_ = backend_->create_wall_timer(10ms, [this] {
        geometry_msgs::msg::WrenchStamped w; w.header.stamp = backend_->now(); w.header.frame_id = "world";
        w.wrench.force.z = 1; wrench_->publish(w);
        sensor_msgs::msg::JointState j; j.header.stamp = w.header.stamp; j.name = {"joint_1"}; j.position = {0};
        joints_->publish(j); changed_.notify_all();
      });
      jaka::test::require_graph(backend_, {"a2_native_backend","a2_native_adapter"},
        {{"/test_force","a2_native_backend"}}, {{"/test_wrench","a2_native_backend"},{"/test_joints","a2_native_backend"}});
      massage_jaka::JakaNativeForceConfig config;
      config.service = "/test_force"; config.wrench_topic = "/test_wrench"; config.wrench_frame = "world";
      config.joint_topic = "/test_joints"; config.damping[2] = 10; config.compliance_speed_mm_s = 1;
      config.approach_speed_mm_s = 2; config.angular_speed_rad_s = .1;
      config.service_timeout = .15; config.feedback_timeout = .1; // exact existing native fixture overrides
      try {
        a2_callback::ConstructionScope construction(stage_.context());
        client = std::make_shared<massage_jaka::JakaNativeForceController>(adapter_, config);
      } catch (...) {
        a2_callback::forget_failed_construction(stage_.context());
        throw;
      }
      executor_->add_node(backend_); executor_->add_node(adapter_); spin_ = std::thread([this] {executor_->spin();});
    } catch (...) {
      teardown();
      a2_callback::forget_failed_construction(stage_.context());
      throw;
    }
  }
  ~NativeFixture() {teardown();}
  void teardown() noexcept {
    if (teardown_done_) {
      return;
    }
    teardown_done_ = true;
    std::exception_ptr first_cleanup_failure;
    const auto write_failure_text = [](const char * text) noexcept {
      if (text) {
        (void)::write(STDERR_FILENO, text, std::char_traits<char>::length(text));
      }
    };
    const auto remember_failure = [&](const char * step) noexcept {
      stage_.closure.cleanup_threw = true;
      if (first_cleanup_failure) {
        return;
      }
      first_cleanup_failure = std::current_exception();
      // Preserve the first cleanup fault without JSON allocation blocking join.
      write_failure_text("A2 Native teardown first cleanup exception at ");
      write_failure_text(step);
      write_failure_text(": ");
      try {
        std::rethrow_exception(first_cleanup_failure);
      } catch (const std::exception & error) {
        write_failure_text(error.what());
      } catch (...) {
        write_failure_text("non-std exception");
      }
      write_failure_text("\n");
    };
    try {
      if (timer_) {
        timer_->cancel();
      }
      stage_.closure.timer_quiesced = true;
    } catch (...) {
      remember_failure("timer cancel");
    }
    try {
      executor_->cancel();
    } catch (...) {
      remember_failure("fake executor cancel");
    }
    // A preceding STOP/cancel/diagnostic failure cannot skip this join attempt.
    try {
      if (spin_.joinable()) {
        spin_.join();
      }
    } catch (...) {
      remember_failure("fake executor join");
    }
    stage_.closure.fake_executor_joined = !spin_.joinable();
    if (!stage_.closure.fake_executor_joined) {
      // Do not unwind members or detach a live thread whose callbacks capture this.
      write_failure_text("A2 Native teardown JOIN_UNCONFIRMED; aggregate unavailable; fail closed without member destruction\n");
      std::_Exit(2);
    }
    // Only a confirmed join licenses destruction/forget of raw-this callback owners.
    try {
      const auto pointer = client.get();
      client.reset();
      stage_.closure.controller_destroyed = !client;
      if (pointer) {
        a2_callback::forget_object(pointer);
      }
      service_.reset();
      stage_.closure.services_destroyed = !service_;
      timer_.reset();
      wrench_.reset();
      joints_.reset();
      stage_.closure.publishers_destroyed = !wrench_ && !joints_;
      if (backend_) {
        executor_->remove_node(backend_);
      }
      if (adapter_) {
        executor_->remove_node(adapter_);
      }
      // remove_node only detaches associations; destroy the wait-set/cache
      // while both node handles are still alive, before releasing either node.
      executor_.reset();
      stage_.closure.executor_destroyed_before_nodes = !executor_.has_value();
      adapter_.reset();
      backend_.reset();
      stage_.closure.nodes_destroyed = !adapter_ && !backend_;
    } catch (...) {
      remember_failure("post-join destruction");
    }
  }
  bool ready() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 2s, [this] {return !client->feedback().stale;});
  }
  void arm_old() {std::lock_guard<std::mutex> lock(mutex_); hold_old_ = true;}
  bool wait_old() {
    std::unique_lock<std::mutex> lock(mutex_); return changed_.wait_for(lock, 1s, [this] {return bool(old_);});
  }
  void deliver_old() {
    std::lock_guard<std::mutex> lock(mutex_); need(bool(old_), "old STATE absent");
    need(Clock::now() - old_->captured <= 80ms, "original 80ms fixture old-STATE delivery budget exceeded");
    hold_after_old_ = true; reply(*old_);
  }
  bool wait_after_old() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 1s, [this] {return bool(after_old_);});
  }
  void deliver_after_old() {
    std::lock_guard<std::mutex> lock(mutex_); need(bool(after_old_), "post-old STATE absent"); reply(*after_old_);
  }
  void deliver_start() {
    std::lock_guard<std::mutex> lock(mutex_); need(bool(start_), "original START absent"); reply(*start_);
  }
  Json::Value held_identity() {
    std::lock_guard<std::mutex> lock(mutex_); need(bool(old_), "old identity absent");
    Json::Value out; out["request_identity"] = identity(*old_->id); out["response"] = wire(old_->response);
    out["session_id"] = old_->response.session_id; return out;
  }
};
} // namespace a2


namespace a2 {
template<class Service> void answer(Trace & trace, const char * name,
    const std::shared_ptr<rclcpp::Service<Service>> & service,
    const std::shared_ptr<rmw_request_id_t> & id,
    const typename Service::Response & response, bool read_request) {
  auto copy = response;
  service->send_response(*id, copy);
  trace.record(name, "replied", *id, copy, read_request);
}
ComplianceRequest legacy_request() {
  ComplianceRequest request; request.request_id = "fake_jaka_compliance"; request.enabled_axes[2] = true;
  request.target_wrench[2] = .4; request.max_absolute_wrench = {5,5,5,1,1,1};
  request.max_joint_displacement = .1; request.max_linear_displacement = .1; request.timeout = 1;
  return request;
}
class LegacyFixture {
  using Enable = std_srvs::srv::SetBool;
  Trace & trace_;
  OwnedStage & stage_;
  Json::Value & cleanup_;
  rclcpp::Node::SharedPtr backend_, adapter_;
  // Nodes are declared first: exceptional unwinding destroys cached executor
  // handles before node handles, even if explicit post-join cleanup throws.
  std::optional<rclcpp::executors::MultiThreadedExecutor> executor_{
    std::in_place, rclcpp::ExecutorOptions(), 4};
  std::thread spin_;
  bool teardown_done_{false}, deferred_{true};
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Service<Enable>::SharedPtr enable_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr robot_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_; std::condition_variable changed_;
  massage_jaka::JakaComplianceConfig config_;
  std::array<double,6> limits_{};
  std::array<massage_msgs::srv::SetAdmittanceConfig::Request,6> axes_{};
  std::int32_t frame_{0}; bool enabled_{false};
  std::vector<std::shared_ptr<rmw_request_id_t>> held_;
public:
  std::shared_ptr<massage_jaka::JakaComplianceController> client;
  LegacyFixture(Trace & trace, Json::Value & cleanup, OwnedStage & stage, bool deferred = true)
    : trace_(trace), stage_(stage), cleanup_(cleanup), deferred_(deferred) {
    try {
      backend_ = std::make_shared<rclcpp::Node>("a2_legacy_backend");
      adapter_ = std::make_shared<rclcpp::Node>("a2_legacy_adapter");
      config_.wrench_topic = "/test_jaka/wrench"; config_.soft_limit_service = "/test_jaka/set_ft_soft_limit";
      config_.config_service = "/test_jaka/set_admittance_config"; config_.enable_service = "/test_jaka/enable_admittance";
      config_.force_control_frame_service = "/test_jaka/set_force_control_frame";
      config_.admittance_state_service = "/test_jaka/get_admittance_state";
      config_.joint_state_topic = "/test_jaka/joint_states"; config_.robot_state_topic = "/test_jaka/robot_states";
      config_.wrench_frame = "test_ft"; config_.base_frame = "test_world"; config_.tool_frame = "test_tool";
      config_.service_timeout = .5; config_.feedback_timeout = .2; config_.state_timeout = .2;
      config_.monitor_period = .005; config_.maximum_speed_wrench[2] = 3; config_.rebound_wrench[2] = .2;
      using Limit = massage_msgs::srv::SetTorqueSensorSoftLimit;
      services_.push_back(backend_->create_service<Limit>(config_.soft_limit_service,
        [this](rclcpp::Service<Limit>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Limit::Request::SharedPtr r) {
          trace_.record("SetTorqueSensorSoftLimit", "received", *id, *r, false);
          {std::lock_guard<std::mutex> lock(mutex_); limits_ = r->limits;}
          Limit::Response response; response.success = true;
          answer<Limit>(trace_, "SetTorqueSensorSoftLimit", service, id, response, false);
        }));
      using Axis = massage_msgs::srv::SetAdmittanceConfig;
      services_.push_back(backend_->create_service<Axis>(config_.config_service,
        [this](rclcpp::Service<Axis>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Axis::Request::SharedPtr r) {
          trace_.record("SetAdmittanceConfig", "received", *id, *r, false);
          {std::lock_guard<std::mutex> lock(mutex_); axes_.at(static_cast<std::size_t>(r->axis)) = *r;}
          Axis::Response response; response.success = true;
          answer<Axis>(trace_, "SetAdmittanceConfig", service, id, response, false);
        }));
      using Frame = massage_msgs::srv::SetForceControlFrame;
      services_.push_back(backend_->create_service<Frame>(config_.force_control_frame_service,
        [this](rclcpp::Service<Frame>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Frame::Request::SharedPtr r) {
          trace_.record("SetForceControlFrame", "received", *id, *r, false);
          {std::lock_guard<std::mutex> lock(mutex_); frame_ = r->frame;}
          Frame::Response response; response.success = true;
          answer<Frame>(trace_, "SetForceControlFrame", service, id, response, false);
        }));
      enable_ = backend_->create_service<Enable>(config_.enable_service,
        [this](rclcpp::Service<Enable>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Enable::Request::SharedPtr r) {
          trace_.record("EnableAdmittance", "received", *id, *r, false);
          std::lock_guard<std::mutex> lock(mutex_);
          if (r->data && deferred_) {held_.push_back(id); changed_.notify_all(); return;}
          enabled_ = r->data;
          Enable::Response response; response.success = true;
          response.message = r->data ? "fake enable replied" : "fake disable replied; earlier enable still unresolved";
          answer<Enable>(trace_, "EnableAdmittance", service, id, response, false);
        });
      using State = massage_msgs::srv::GetAdmittanceState;
      services_.push_back(backend_->create_service<State>(config_.admittance_state_service,
        [this](rclcpp::Service<State>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, State::Request::SharedPtr r) {
          trace_.record("GetAdmittanceState", "received", *id, *r, true);
          State::Response response;
          {std::lock_guard<std::mutex> lock(mutex_);
            response.success = true; response.soft_limits = limits_; response.force_control_enabled = false;
            response.manual_admittance_commanded = enabled_; response.control_idle = !enabled_;
            response.control_owner = enabled_ ? "compliance" : "idle"; response.force_control_frame = frame_;
            for (std::size_t i = 0; i < axes_.size(); ++i) {
              response.axis_options[i] = axes_[i].option;
              response.maximum_speed_wrench[i] = axes_[i].maximum_speed_wrench;
              response.constant_wrench[i] = axes_[i].constant_wrench;
              response.normal_track[i] = axes_[i].normal_track; response.rebound_wrench[i] = axes_[i].rebound_wrench;
            }
          }
          answer<State>(trace_, "GetAdmittanceState", service, id, response, true);
        }));
      wrench_ = backend_->create_publisher<geometry_msgs::msg::WrenchStamped>(config_.wrench_topic, rclcpp::SensorDataQoS());
      joints_ = backend_->create_publisher<sensor_msgs::msg::JointState>(config_.joint_state_topic, rclcpp::SensorDataQoS());
      robot_ = backend_->create_publisher<massage_msgs::msg::RobotMsg>(config_.robot_state_topic, rclcpp::SensorDataQoS());
      jaka::test::require_graph(backend_, {"a2_legacy_backend","a2_legacy_adapter"},
        {{config_.enable_service,"a2_legacy_backend"},{config_.admittance_state_service,"a2_legacy_backend"}});
      try {
        a2_callback::ConstructionScope construction(stage_.context());
        client = std::make_shared<massage_jaka::JakaComplianceController>(adapter_, config_);
      } catch (...) {
        a2_callback::forget_failed_construction(stage_.context());
        throw;
      }
      broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(backend_);
      geometry_msgs::msg::TransformStamped tf; tf.header.stamp = backend_->now();
      tf.header.frame_id = config_.base_frame; tf.child_frame_id = config_.tool_frame;
      tf.transform.rotation.w = 1; broadcaster_->sendTransform(tf);
      timer_ = backend_->create_wall_timer(10ms, [this] {
        sensor_msgs::msg::JointState j; j.header.stamp = backend_->now();
        j.name.assign(config_.joint_names.begin(), config_.joint_names.end());
        j.position.assign(config_.joint_names.size(), 0);
        geometry_msgs::msg::WrenchStamped w; w.header.stamp = j.header.stamp;
        w.header.frame_id = config_.wrench_frame; w.wrench.force.z = .2;
        massage_msgs::msg::RobotMsg r; r.power_state = r.servo_state = 1; r.motion_state = r.collision_state = 0;
        joints_->publish(j); wrench_->publish(w); robot_->publish(r); changed_.notify_all();
      });
      executor_->add_node(backend_); executor_->add_node(adapter_); spin_ = std::thread([this] {executor_->spin();});
    } catch (...) {
      teardown();
      a2_callback::forget_failed_construction(stage_.context());
      throw;
    }
  }
  ~LegacyFixture() {teardown();}
  void teardown() noexcept {
    if (teardown_done_) {
      return;
    }
    teardown_done_ = true;
    std::exception_ptr first_cleanup_failure;
    const auto write_failure_text = [](const char * text) noexcept {
      if (text) {
        (void)::write(STDERR_FILENO, text, std::char_traits<char>::length(text));
      }
    };
    const auto remember_failure = [&](const char * step) noexcept {
      stage_.closure.cleanup_threw = true;
      if (first_cleanup_failure) {
        return;
      }
      first_cleanup_failure = std::current_exception();
      // Preserve the first cleanup fault without JSON allocation blocking join.
      write_failure_text("A2 Legacy teardown first cleanup exception at ");
      write_failure_text(step);
      write_failure_text(": ");
      try {
        std::rethrow_exception(first_cleanup_failure);
      } catch (const std::exception & error) {
        write_failure_text(error.what());
      } catch (...) {
        write_failure_text("non-std exception");
      }
      write_failure_text("\n");
    };
    bool stop_cleanup_threw = false;
    // Retain exactly the original public STOP while fake services still work.
    try {
      if (client) {
        (void)client->stop();
      }
    } catch (...) {
      stop_cleanup_threw = true;
      remember_failure("public STOP");
    }
    try {
      if (timer_) {
        timer_->cancel();
      }
      stage_.closure.timer_quiesced = true;
    } catch (...) {
      remember_failure("timer cancel");
    }
    try {
      executor_->cancel();
    } catch (...) {
      remember_failure("fake executor cancel");
    }
    // A preceding STOP/cancel/diagnostic failure cannot skip this join attempt.
    try {
      if (spin_.joinable()) {
        spin_.join();
      }
    } catch (...) {
      remember_failure("fake executor join");
    }
    stage_.closure.fake_executor_joined = !spin_.joinable();
    if (!stage_.closure.fake_executor_joined) {
      // Do not unwind members or detach a live thread whose callbacks capture this.
      write_failure_text("A2 Legacy teardown JOIN_UNCONFIRMED; aggregate unavailable; fail closed without member destruction\n");
      std::_Exit(2);
    }
    // Only a confirmed join licenses destruction/forget of raw-this callback owners.
    try {
      const auto pointer = client.get();
      client.reset();
      stage_.closure.controller_destroyed = !client;
      if (pointer) {
        a2_callback::forget_object(pointer);
      }
      timer_.reset();
      broadcaster_.reset();
      wrench_.reset();
      joints_.reset();
      robot_.reset();
      stage_.closure.publishers_destroyed = !wrench_ && !joints_ && !robot_ && !broadcaster_;
      services_.clear();
      enable_.reset();
      stage_.closure.services_destroyed = services_.empty() && !enable_;
      if (backend_) {
        executor_->remove_node(backend_);
      }
      if (adapter_) {
        executor_->remove_node(adapter_);
      }
      // remove_node only detaches associations; destroy the wait-set/cache
      // while both node handles are still alive, before releasing either node.
      executor_.reset();
      stage_.closure.executor_destroyed_before_nodes = !executor_.has_value();
      adapter_.reset();
      backend_.reset();
      stage_.closure.nodes_destroyed = !adapter_ && !backend_;
    } catch (...) {
      remember_failure("post-join destruction");
    }
    // JSON bookkeeping is last and cannot prevent required quiescence or join.
    try {
      cleanup_["stop_cleanup_threw"] = stop_cleanup_threw;
      cleanup_["fixture_executor_joined_before_controller_destruction"] =
        stage_.closure.fake_executor_joined && stage_.closure.controller_destroyed;
    } catch (...) {
      remember_failure("post-join cleanup JSON");
    }
  }
  bool wait_monitor_guard(Json::Value & facts) {
    const auto site = static_cast<std::size_t>(a2_callback::Site::LegacyMonitorGuardPassed);
    const auto & entries = stage_.recorder.entries[site];
    std::unique_lock<std::mutex> lock(mutex_);
    facts["entries_before"] = Json::UInt64(entries.load(std::memory_order_acquire));
    const bool entered = changed_.wait_for(lock, 1s, [&] {
      return entries.load(std::memory_order_acquire) > 0;
    });
    facts["entries_after"] = Json::UInt64(entries.load(std::memory_order_acquire));
    facts["completion_boundary"] = "entry progress only; complete rows checked after public STOP/join and teardown";
    return entered;
  }
  bool ready() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 1s, [this] {return !client->feedback().stale;});
  }
  Json::Value truth() {
    std::lock_guard<std::mutex> lock(mutex_);
    Json::Value out; out["fake_backend_enabled"] = enabled_; out["unresolved_enable_headers"] = Json::UInt64(held_.size());
    out["source"] = "fixture truth only, not controller receipt or cabinet observation"; return out;
  }
  void late_first_enable() {
    std::lock_guard<std::mutex> lock(mutex_); need(!held_.empty(), "no original enable request");
    const auto id = held_.front(); enabled_ = true;
    Enable::Response response; response.success = true;
    response.message = "fake original enable completed after disable reply";
    trace_.record("EnableAdmittance", "applied_late_true", *id, response, false);
    answer<Enable>(trace_, "EnableAdmittance", enable_, id, response, false); held_.erase(held_.begin());
  }
};
Json::Value tool_state_json(const massage_jaka::JakaToolDriveState & state) {
  Json::Value out; out["success"] = state.success; out["enabled"] = state.enabled;
  out["warning_state"] = state.warning_state; out["frame"] = state.frame;
  out["sensitivity_level"] = state.sensitivity_level; out["warning_range"] = state.warning_range;
  out["control_owner"] = state.control_owner; out["axis_options"] = array(state.axis_options);
  out["rebound"] = array(state.rebound); out["rigidity"] = array(state.rigidity); out["message"] = state.message;
  return out;
}
class ToolFixture {
  using Enable = std_srvs::srv::SetBool;
  Trace & trace_;
  OwnedStage & stage_;
  rclcpp::Node::SharedPtr backend_, adapter_;
  // Keep the original Tool default options/thread policy. Member reverse order
  // releases cached executor handles before the earlier-declared nodes.
  std::optional<rclcpp::executors::MultiThreadedExecutor> executor_{std::in_place};
  std::thread spin_;
  bool teardown_done_{false};
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Service<Enable>::SharedPtr enable_;
  std::mutex mutex_;
  massage_jaka::JakaToolDriveState state_;
  std::vector<std::shared_ptr<rmw_request_id_t>> held_;
public:
  std::shared_ptr<massage_jaka::JakaToolDriveClient> client;
  ToolFixture(Trace & trace, OwnedStage & stage) : trace_(trace), stage_(stage) {
    try {
      backend_ = std::make_shared<rclcpp::Node>("a2_tool_backend");
      adapter_ = std::make_shared<rclcpp::Node>("a2_tool_adapter");
      state_.success = true; state_.sensitivity_level = 1; state_.warning_range = 2;
      state_.control_owner = "idle";
      using Config = massage_msgs::srv::SetToolDriveConfig;
      services_.push_back(backend_->create_service<Config>("/test_tool_drive/config",
        [this](rclcpp::Service<Config>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Config::Request::SharedPtr r) {
          trace_.record("SetToolDriveConfig", "received", *id, *r, false);
          {std::lock_guard<std::mutex> lock(mutex_); const auto i = static_cast<std::size_t>(r->axis);
            state_.axis_options.at(i) = r->option; state_.rebound.at(i) = r->rebound; state_.rigidity.at(i) = r->rigidity;}
          Config::Response response; response.success = true;
          answer<Config>(trace_, "SetToolDriveConfig", service, id, response, false);
        }));
      using Frame = massage_msgs::srv::SetToolDriveFrame;
      services_.push_back(backend_->create_service<Frame>("/test_tool_drive/frame",
        [this](rclcpp::Service<Frame>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Frame::Request::SharedPtr r) {
          trace_.record("SetToolDriveFrame", "received", *id, *r, false);
          {std::lock_guard<std::mutex> lock(mutex_); state_.frame = r->frame;}
          Frame::Response response; response.success = true;
          answer<Frame>(trace_, "SetToolDriveFrame", service, id, response, false);
        }));
      using Tuning = massage_msgs::srv::SetToolDriveTuning;
      services_.push_back(backend_->create_service<Tuning>("/test_tool_drive/tuning",
        [this](rclcpp::Service<Tuning>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Tuning::Request::SharedPtr r) {
          trace_.record("SetToolDriveTuning", "received", *id, *r, false);
          {std::lock_guard<std::mutex> lock(mutex_); state_.sensitivity_level = r->sensitivity_level;
            state_.warning_range = r->warning_range;}
          Tuning::Response response; response.success = true;
          answer<Tuning>(trace_, "SetToolDriveTuning", service, id, response, false);
        }));
      using State = massage_msgs::srv::GetToolDriveState;
      services_.push_back(backend_->create_service<State>("/test_tool_drive/state",
        [this](rclcpp::Service<State>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, State::Request::SharedPtr r) {
          trace_.record("GetToolDriveState", "received", *id, *r, true);
          State::Response response;
          {std::lock_guard<std::mutex> lock(mutex_);
            response.success = state_.success; response.enabled = state_.enabled;
            response.warning_state = state_.warning_state; response.frame = state_.frame;
            response.sensitivity_level = state_.sensitivity_level; response.warning_range = state_.warning_range;
            response.control_owner = state_.control_owner; response.axis_options = state_.axis_options;
            response.rebound = state_.rebound; response.rigidity = state_.rigidity; response.message = state_.message;}
          answer<State>(trace_, "GetToolDriveState", service, id, response, true);
        }));
      enable_ = backend_->create_service<Enable>("/test_tool_drive/enable",
        [this](rclcpp::Service<Enable>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Enable::Request::SharedPtr r) {
          trace_.record("EnableToolDrive", "received", *id, *r, false);
          std::lock_guard<std::mutex> lock(mutex_);
          state_.enabled = r->data; state_.control_owner = r->data ? "tool_drive" : "idle";
          if (r->data) {held_.push_back(id); return;} // actual effect precedes withheld original reply
          Enable::Response response; response.success = true;
          answer<Enable>(trace_, "EnableToolDrive", service, id, response, false);
        });
      jaka::test::require_graph(backend_, {"a2_tool_backend","a2_tool_adapter"},
        {{"/test_tool_drive/enable","a2_tool_backend"},{"/test_tool_drive/state","a2_tool_backend"}});
      massage_jaka::JakaToolDriveConfig config;
      config.config_service = "/test_tool_drive/config"; config.frame_service = "/test_tool_drive/frame";
      config.tuning_service = "/test_tool_drive/tuning"; config.state_service = "/test_tool_drive/state";
      config.enable_service = "/test_tool_drive/enable"; config.axis = 2; config.frame = 0;
      config.rebound = .2; config.rigidity = .3; config.preserve_existing_axis_parameters = false;
      config.preserve_existing_sensitivity = false; config.sensitivity_level = 1;
      config.preserve_existing_warning_range = true; config.warning_range = 5;
      config.service_timeout = .05; // original uncertain_client override, never unified to 200ms
      try {
        a2_callback::ConstructionScope construction(stage_.context());
        client = std::make_shared<massage_jaka::JakaToolDriveClient>(adapter_, config);
      } catch (...) {
        a2_callback::forget_failed_construction(stage_.context());
        throw;
      }
      executor_->add_node(backend_); executor_->add_node(adapter_); spin_ = std::thread([this] {executor_->spin();});
    } catch (...) {
      teardown();
      a2_callback::forget_failed_construction(stage_.context());
      throw;
    }
  }
  ~ToolFixture() {teardown();}
  void teardown() noexcept {
    if (teardown_done_) {
      return;
    }
    teardown_done_ = true;
    std::exception_ptr first_cleanup_failure;
    const auto write_failure_text = [](const char * text) noexcept {
      if (text) {
        (void)::write(STDERR_FILENO, text, std::char_traits<char>::length(text));
      }
    };
    const auto remember_failure = [&](const char * step) noexcept {
      stage_.closure.cleanup_threw = true;
      if (first_cleanup_failure) {
        return;
      }
      first_cleanup_failure = std::current_exception();
      // Preserve the first cleanup fault without JSON allocation blocking join.
      write_failure_text("A2 Tool teardown first cleanup exception at ");
      write_failure_text(step);
      write_failure_text(": ");
      try {
        std::rethrow_exception(first_cleanup_failure);
      } catch (const std::exception & error) {
        write_failure_text(error.what());
      } catch (...) {
        write_failure_text("non-std exception");
      }
      write_failure_text("\n");
    };
    // This fixture creates no timer. Preserve fake-join -> client destruction.
    stage_.closure.timer_quiesced = true;
    try {
      executor_->cancel();
    } catch (...) {
      remember_failure("fake executor cancel");
    }
    // A preceding STOP/cancel/diagnostic failure cannot skip this join attempt.
    try {
      if (spin_.joinable()) {
        spin_.join();
      }
    } catch (...) {
      remember_failure("fake executor join");
    }
    stage_.closure.fake_executor_joined = !spin_.joinable();
    if (!stage_.closure.fake_executor_joined) {
      // Do not unwind members or detach a live thread whose callbacks capture this.
      write_failure_text("A2 Tool teardown JOIN_UNCONFIRMED; aggregate unavailable; fail closed without member destruction\n");
      std::_Exit(2);
    }
    // Only a confirmed join licenses destruction/forget of raw-this callback owners.
    try {
      const auto pointer = client.get();
      client.reset();
      stage_.closure.controller_destroyed = !client;
      if (pointer) {
        a2_callback::forget_object(pointer);
      }
      services_.clear();
      enable_.reset();
      stage_.closure.services_destroyed = services_.empty() && !enable_;
      stage_.closure.publishers_destroyed = true; // Tool fixture creates none.
      if (backend_) {
        executor_->remove_node(backend_);
      }
      if (adapter_) {
        executor_->remove_node(adapter_);
      }
      // remove_node only detaches associations; destroy the wait-set/cache
      // while both node handles are still alive, before releasing either node.
      executor_.reset();
      stage_.closure.executor_destroyed_before_nodes = !executor_.has_value();
      adapter_.reset();
      backend_.reset();
      stage_.closure.nodes_destroyed = !adapter_ && !backend_;
    } catch (...) {
      remember_failure("post-join destruction");
    }
  }
  void late_first_reply() {
    std::lock_guard<std::mutex> lock(mutex_); need(!held_.empty(), "tool original true reply absent");
    Enable::Response response; response.success = true;
    answer<Enable>(trace_, "EnableToolDrive", enable_, held_.front(), response, false);
    held_.erase(held_.begin());
  }
  Json::Value truth() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto out = tool_state_json(state_); out["unresolved_enable_headers"] = Json::UInt64(held_.size());
    out["source"] = "fixture truth, not an extra GetToolDriveState query"; return out;
  }
};
template<class T, class = void> struct ToolAtomicAPI : std::false_type {};
template<class T> struct ToolAtomicAPI<T, std::void_t<decltype(std::declval<T>().configure())>> : std::true_type {};
template<class T> auto tool_configure(T & t, std::string & message) {
  if constexpr (ToolAtomicAPI<T>::value) return t.configure(); else return t.configure(message);
}
template<class T> auto tool_start(T & t, std::string & message) {
  if constexpr (ToolAtomicAPI<T>::value) return t.start(); else return t.start(message);
}
template<class T> auto tool_stop(T & t, std::string & message) {
  if constexpr (ToolAtomicAPI<T>::value) return t.stop(); else return t.stop(message);
}
template<class Function> Json::Value tool_command(Json::Value & row, const char * label,
    massage_jaka::JakaToolDriveClient & client, Function function) {
  row["operations"].append(Json::Value(Json::objectValue));
  auto & out = row["operations"][row["operations"].size() - 1]; out["name"] = label;
  std::string message; reset_diagnostic();
  try {
    auto result = [&] {state_bench::Region region(label); return function(message);}();
    out["caller_diagnostic"] = diagnostic();
    if constexpr (AtomicReceipt<decltype(result)>::value) {
      out["result"] = result_json(result.result); out["evidence"] = evidence_json(result.evidence);
      out["snapshot"] = tool_state_json(result.snapshot); out["success"] = result.result.success;
      out["api"] = "atomic_return";
    } else {
      out["success"] = result; out["message"] = message; out["api"] = "legacy_bool_out_message";
      out["evidence"] = out["snapshot"] = Json::Value();
      out["snapshot_reason"] = "old bool API returned none; no extra state() query was issued";
    }
    out["recovery_required_after"] = client.recovery_required(); out["returned"] = true; return out;
  } catch (...) {out["threw"] = true; out["caller_diagnostic"] = diagnostic(); throw;}
}
} // namespace a2


namespace a2 {
void pending_case(Json::Value & row) {
  row["name"] = "same_session_old_STATE_across_begin_release";
  Trace trace; TraceSave save_trace{trace, row};
  row["tasks_before_backend"] = tasks();
  OwnedStage stage(a2_callback::Backend::Native);
  std::exception_ptr failure;
  try {
    {
      NativeFixture fixture(trace, stage);
      row["tasks_with_real_backend_workers"] = tasks();
      need(fixture.ready(), "native original 2s feedback precondition failed");
      auto started = command(row, "START", *fixture.client, [&] {return fixture.client->start(native_request());});
      need(started["result"]["success"].asBool(), "native START positive control failed");
      fixture.arm_old(); need(fixture.wait_old(), "old STATE not received within original1s fixture bound");
      row["held_old_STATE"] = fixture.held_identity();
      auto release = command(row, "BEGIN_RELEASE", *fixture.client, [&] {return fixture.client->begin_release();});
      need(release["result"]["success"].asBool(), "BEGIN_RELEASE positive control failed");
      fixture.deliver_old();
      // A subsequent STATE from the actual serial service/timer callback group
      // is an observable worker-progress barrier. Hold its response so it cannot
      // repair an incorrectly adopted old response before the existing65 checks.
      need(fixture.wait_after_old(), "actual service/timer worker did not advance after old reply");
      for (unsigned i = 0; i < 65; ++i) {
        auto f = observe(row, "existing_post_release_feedback", *fixture.client);
        need(!f["force_enabled"].asBool() && f["release_active"].asBool() && f["session_id"] == "force_client",
          "old same-session STATE rolled mode back");
        std::this_thread::sleep_for(1ms); // existing test's fixed65x1ms observations, never a timing microbatch
      }
      fixture.deliver_after_old();
      auto stopped = command(row, "STOP", *fixture.client, [&] {return fixture.client->stop();});
      need(stopped["result"]["success"].asBool(), "native stop did not finish fixture");
    }
    stage.functional_complete = true;
  } catch (...) {
    failure = std::current_exception();
  }
  finish_owned_stage(stage, row["owned_stage"], {
    a2_callback::Site::Construct, a2_callback::Site::Destroy,
    a2_callback::Site::Start, a2_callback::Site::BeginRelease,
    a2_callback::Site::Stop, a2_callback::Site::Timer,
    a2_callback::Site::StateResponse, a2_callback::Site::Joint,
    a2_callback::Site::Wrench, a2_callback::Site::ServiceWorker,
    a2_callback::Site::FeedbackWorker}, failure);
  row["tasks_after_quiescence"] = tasks();
  row["functional_status"] = "fixed_native_generation_observations_completed_not_performance";
  row["comparability_gap"] = "real20ms timer can add STATE requests; retain every actual request, no count normalization";
}
void native_receipt_case(Json::Value & row) {
  row["name"] = "native_original_START_unknown_successful_cleanup";
  Trace trace; TraceSave save_trace{trace, row};
  row["tasks_before_backend"] = tasks();
  OwnedStage stage(a2_callback::Backend::Native);
  std::exception_ptr failure;
  try {
    {
      NativeFixture fixture(trace, stage, true);
      row["tasks_with_real_backend_workers"] = tasks();
      need(fixture.ready(), "native initial feedback precondition failed");
      auto returned = command(row, "START_unknown", *fixture.client, [&] {return fixture.client->start(native_request());});
      need(!returned["result"]["success"].asBool(), "lost START reply unexpectedly reported success");
      need(!returned["evidence"].isNull() &&
        returned["evidence"]["delivery"].asInt() == static_cast<int>(CommandDelivery::kUnknown) &&
        returned["evidence"]["outcome"].asInt() == static_cast<int>(CommandOutcome::kUnknown),
        "cleanup overwrote original unknown command evidence");
      row["explicit_post_cleanup_feedback"] = observe(row, "existing_post_cleanup_feedback", *fixture.client);
      fixture.deliver_start(); // late reply only; its actual effect occurred before the successful STOP
      row["original_return_value_preserved_after_late_reply"] = returned;
      command(row, "explicit_no_session_STOP", *fixture.client, [&] {return fixture.client->stop();});
    }
    stage.functional_complete = true;
  } catch (...) {
    failure = std::current_exception();
  }
  finish_owned_stage(stage, row["owned_stage"], {
    a2_callback::Site::Construct, a2_callback::Site::Destroy,
    a2_callback::Site::Start, a2_callback::Site::Stop,
    a2_callback::Site::Timer, a2_callback::Site::Joint,
    a2_callback::Site::Wrench, a2_callback::Site::ServiceWorker,
    a2_callback::Site::FeedbackWorker}, failure);
  row["tasks_after_quiescence"] = tasks();
  row["functional_status"] = "original_unknown_receipt_retained_not_performance";
}
void legacy_successful_monitor(Json::Value & row) {
  row["name"] = "successful_monitor";
  Trace trace;
  TraceSave save_trace{trace, row};
  OwnedStage stage(a2_callback::Backend::Legacy);
  std::exception_ptr failure;
  try {
    {
      LegacyFixture fixture(trace, row["fixture_cleanup"], stage, false);
      need(fixture.ready(), "legacy original1s feedback precondition failed");
      std::this_thread::sleep_for(50ms); // frozen Phase1 positive-control TF receive phase
      row["original_TF_receive_phase_ms"] = 50;
      auto configured = command(row, "CONFIGURE", *fixture.client, [&] {
        return fixture.client->configure(legacy_request());
      });
      need(configured["result"]["success"].asBool(), "legacy successful-monitor configure failed");
      auto started = command(row, "START_success", *fixture.client, [&] {
        return fixture.client->start(legacy_request());
      });
      need(started["result"]["success"].asBool(), "legacy successful-monitor START failed");
      row["after_true_success"] = fixture.truth();
      need(fixture.wait_monitor_guard(row["actual_monitor_progress"]),
        "original1s monitor precondition lacks real feedback/robot/TF/guard entry");
      auto stopped = command(row, "public_STOP_join_monitor", *fixture.client, [&] {
        return fixture.client->stop();
      });
      row["after_monitor_stop"] = fixture.truth();
      need(stopped["result"]["success"].asBool() &&
        stopped["result"]["error"].asInt() == static_cast<int>(ComplianceError::kNone),
        "legacy successful-monitor disable/verify stop failed");
      need(!row["after_monitor_stop"]["fake_backend_enabled"].asBool(), "legacy positive phase still enabled");
      const bool reset = fixture.client->reset();
      row["reset_bool_return"] = reset;
      need(reset, "legacy successful-monitor reset failed");
      row["status_after_reset"] = static_cast<int>(fixture.client->status());
    }
    stage.functional_complete = true;
  } catch (...) {
    failure = std::current_exception();
  }
  finish_owned_stage(stage, row["owned_stage"], {
    a2_callback::Site::LegacyConstruct, a2_callback::Site::LegacyDestroy,
    a2_callback::Site::LegacyStart, a2_callback::Site::LegacyConfigure,
    a2_callback::Site::LegacyStop, a2_callback::Site::LegacyReset,
    a2_callback::Site::LegacyJoint, a2_callback::Site::LegacyRobot,
    a2_callback::Site::LegacyWrench, a2_callback::Site::MonitorWorker,
    a2_callback::Site::LegacyMonitorLoop, a2_callback::Site::LegacyMonitorIteration,
    a2_callback::Site::LegacyMonitorGuardPassed}, failure);
  row["functional_status"] = "fresh actual successful monitor phase; no performance acceptance";
}
void legacy_receipt_case(Json::Value & row) {
  row["name"] = "legacy_unresolved_enable_disable_reply_reset_restart_and_late_effect";
  legacy_successful_monitor(row["successful_monitor"]);
  Trace trace; TraceSave save_trace{trace, row};
  row["tasks_before_backend"] = tasks();
  OwnedStage stage(a2_callback::Backend::Legacy);
  std::exception_ptr failure;
  try {
    {
      LegacyFixture fixture(trace, row["fixture_cleanup"], stage);
      row["tasks_with_real_backend_workers"] = tasks();
      need(fixture.ready(), "legacy original1s feedback precondition failed");
      auto configured = command(row, "CONFIGURE", *fixture.client, [&] {return fixture.client->configure(legacy_request());});
      need(configured["result"]["success"].asBool(), "legacy configuration positive control failed");
      auto first = command(row, "START_unknown", *fixture.client, [&] {return fixture.client->start(legacy_request());});
      need(!first["result"]["success"].asBool(), "withheld legacy true unexpectedly succeeded");
      need(first["result"]["message"].asString().find("fake disable replied; earlier enable still unresolved") !=
        std::string::npos, "successful false response was not consumed; not accepted debt scenario");
      row["before_rejection_probes"] = fixture.truth();
      need(row["before_rejection_probes"]["unresolved_enable_headers"].asUInt64() == 1 &&
        !row["before_rejection_probes"]["fake_backend_enabled"].asBool(), "legacy controlled order precondition");
      auto stop = command(row, "STOP_while_original_true_unresolved", *fixture.client, [&] {return fixture.client->stop();});
      auto reset = command(row, "RESET_while_original_true_unresolved", *fixture.client, [&] {return fixture.client->reset_with_result();});
      auto next = legacy_request(); next.request_id = "unknown_enable_second_start";
      auto restart = command(row, "START_again_while_original_true_unresolved", *fixture.client,
        [&] {return fixture.client->start(next);});
      row["after_rejection_probes"] = fixture.truth();
      row["explicit_health_feedback"] = observe(row, "existing_unknown_health_feedback", *fixture.client);
      fixture.late_first_enable();
      row["after_original_late_effect"] = fixture.truth();
      command(row, "STOP_after_original_late_effect", *fixture.client, [&] {return fixture.client->stop();});
      row["after_explicit_cleanup"] = fixture.truth();
      row["observed_debt_facts"]["stop_reported_success_while_unresolved"] = stop["result"]["success"];
      row["observed_debt_facts"]["reset_reported_success_while_unresolved"] = reset["result"]["success"];
      row["observed_debt_facts"]["restart_result"] = restart["result"];
      const bool atomic = first["api"].asString() == "atomic_return";
      row["known_legacy_defect_is_not_silently_corrected_by_fixture"] = !atomic;
      row["original_true_future_consumed"] = atomic ? Json::Value() : Json::Value(false);
      row["late_reply_scope"] = atomic ?
        "server apply/send_response only; retained original future get is not observed by fixture" :
        "original server apply/send_response; discarded local future is not consumed";
      if (atomic) {
        need(first["evidence"]["delivery"].asInt() == static_cast<int>(CommandDelivery::kUnknown) &&
          first["evidence"]["outcome"].asInt() == static_cast<int>(CommandOutcome::kUnknown) &&
          first["evidence"]["recovery_required"].asBool(), "atomic legacy START must retain original uncertainty");
        need(!stop["result"]["success"].asBool() && stop["evidence"]["recovery_required"].asBool() &&
          !reset["result"]["success"].asBool() && reset["evidence"]["recovery_required"].asBool(),
          "atomic legacy STOP/RESET cannot clear unresolved true responsibility");
        need(!restart["result"]["success"].asBool() &&
          restart["evidence"]["delivery"].asInt() == static_cast<int>(CommandDelivery::kNotSent) &&
          restart["evidence"]["outcome"].asInt() == static_cast<int>(CommandOutcome::kRejected) &&
          restart["evidence"]["recovery_required"].asBool(), "atomic legacy repeated START must be rejected before send");
      }
      // The old unsafe and future corrected paths differ in actual sends and
      // state. Keep both facts; do not score fewer forbidden requests as speedup.
      row["work_comparable_for_performance"] = false;
      row["work_comparability_reason"] = "correcting legacy debt changes actual configure/enable/disable trace";
    }
    stage.functional_complete = true;
  } catch (...) {
    failure = std::current_exception();
  }
  finish_owned_stage(stage, row["owned_stage"], {
    a2_callback::Site::LegacyConstruct, a2_callback::Site::LegacyDestroy,
    a2_callback::Site::LegacyConfigure, a2_callback::Site::LegacyStart,
    a2_callback::Site::LegacyStop, a2_callback::Site::LegacyResetResult,
    a2_callback::Site::LegacyJoint, a2_callback::Site::LegacyRobot,
    a2_callback::Site::LegacyWrench}, failure);
  row["tasks_after_quiescence"] = tasks();
}
void tool_receipt_case(Json::Value & row) {
  row["name"] = "tool_existing_pending_enable_defense_successful_false_readback";
  Trace trace; TraceSave save_trace{trace, row};
  row["tasks_before_backend"] = tasks();
  OwnedStage stage(a2_callback::Backend::Tool);
  std::exception_ptr failure;
  try {
    {
      ToolFixture fixture(trace, stage); row["tasks_with_real_backend_workers"] = tasks();
      auto configured = tool_command(row, "CONFIGURE", *fixture.client,
        [&](std::string & message) {return tool_configure(*fixture.client, message);});
      need(configured["success"].asBool(), "tool configure positive control failed");
      auto started = tool_command(row, "START_unknown", *fixture.client,
        [&](std::string & message) {return tool_start(*fixture.client, message);});
      need(!started["success"].asBool() && started["recovery_required_after"].asBool(),
        "existing tool pending debt lost after false reply/off readback");
      row["before_second_start"] = fixture.truth();
      need(!row["before_second_start"]["enabled"].asBool() &&
        row["before_second_start"]["unresolved_enable_headers"].asUInt64() == 1, "tool controlled order precondition");
      auto rejected = tool_command(row, "START_again_while_unknown", *fixture.client,
        [&](std::string & message) {return tool_start(*fixture.client, message);});
      need(!rejected["success"].asBool() && rejected["recovery_required_after"].asBool(), "tool existing rejection lost");
      row["after_second_start"] = fixture.truth();
      need(row["after_second_start"]["unresolved_enable_headers"].asUInt64() == 1, "tool sent another enable during debt");
      fixture.late_first_reply();
      auto stopped = tool_command(row, "explicit_STOP_after_original_reply", *fixture.client,
        [&](std::string & message) {return tool_stop(*fixture.client, message);});
      need(stopped["success"].asBool() && !stopped["recovery_required_after"].asBool(), "explicit tool settlement failed");
      row["after_explicit_cleanup"] = fixture.truth();
      need(!row["after_explicit_cleanup"]["enabled"].asBool(), "tool fake still enabled");
    }
    stage.functional_complete = true;
  } catch (...) {
    failure = std::current_exception();
  }
  finish_owned_stage(stage, row["owned_stage"], {
    a2_callback::Site::ToolConstruct, a2_callback::Site::ToolSetAxis,
    a2_callback::Site::ToolConfigure, a2_callback::Site::ToolStart,
    a2_callback::Site::ToolStop, a2_callback::Site::ToolState,
    a2_callback::Site::ToolVerify}, failure);
  row["tasks_after_quiescence"] = tasks();
  row["original_true_future_get_called"] = false;
  row["settlement_scope"] = "original stop waits original true readiness; get consumes its new false response";
  row["functional_status"] = "existing_tool_protection_retained_not_new_legacy_bug";
}
volatile std::uintptr_t sink;
__attribute__((noinline)) void escape(void * p) {
  sink = reinterpret_cast<std::uintptr_t>(p); asm volatile("" : : "r"(p) : "memory");
}
void calibrate(Json::Value & result) {
  result["scope"] = "same fixed caller/test-worker knownN controls on the owned observer; NOT production callback calibration";
  result["required_async_worker_coverage"] = false;
#ifdef STATE_BENCH_OBSERVER
  auto one = [&](const char * name, auto function, int allocations, unsigned locks, unsigned threads) {
    a2_owned::Measurement measurement;
    const auto token = measurement.begin(ns());
    need(bool(token), "calibration begin failed");
    reset_diagnostic();
    {
      a2_owned::Registration registration(measurement, token, a2_owned::Role::Caller,
        a2_owned::Binding::Callback);
      need(registration.bound(), "calibration caller registration failed");
      state_bench::Region wall(name);
      a2_owned::Region region(measurement, token);
      if (!region.entered()) {
        throw std::runtime_error("calibration caller Region failed");
      }
      function();
    }
    const bool closed = measurement.close(token, a2_owned::ExternalClosure{true});
    const auto snapshot = measurement.snapshot();
    auto row = diagnostic();
    row["name"] = name;
    row["observed"] = owned_counts(snapshot.counts);
    row["expected"]["allocations"] = allocations;
    row["expected"]["locks"] = locks;
    row["expected"]["threads"] = threads;
    row["status"] = "OBSERVED_BEFORE_ASSERT";
    result["checks"].append(row);
    const bool allocation_match = allocations < 0 ? snapshot.counts.allocations >= 1 :
      snapshot.counts.allocations == static_cast<unsigned>(allocations);
    need(closed && snapshot.core_valid && snapshot.quiescent && snapshot.errors == 0 &&
      !state_bench::measurement_invalid && allocation_match && snapshot.counts.locks == locks &&
      snapshot.counts.threads == threads, "caller knownN mismatch");
    result["checks"][result["checks"].size() - 1]["status"] = "PASSED_CALLER_ONLY";
  };
  using Allocate = void * (*)(std::size_t);
  Allocate volatile allocate = static_cast<Allocate>(&::operator new);
  one("one_empty_scope", [] {}, 0, 0, 0);
  one("actual_operator_new", [&] {void * p=allocate(37);escape(p);::operator delete(p);}, 1, 0, 0);
  one("actual_vector_reserve", [] {std::vector<int> v;v.reserve(23);escape(v.data());}, 1, 0, 0);
  using Malloc = void * (*)(std::size_t);
  Malloc volatile malloc_call = &std::malloc;
  one("actual_malloc", [&] {void *p=malloc_call(67);escape(p);std::free(p);}, 1, 0, 0);
  using Aligned = void * (*)(std::size_t,std::size_t);
  Aligned volatile aligned = &std::aligned_alloc;
  one("actual_aligned_alloc", [&] {
    void * pointer = aligned(64,128);
    need(pointer != nullptr, "aligned failed");
    escape(pointer);
    std::free(pointer);
  }, 1, 0, 0);
  one("actual_std_mutex", [] {std::mutex m;std::lock_guard<std::mutex> lock(m);}, 0, 1, 0);
  one("actual_std_thread", [] {std::thread t([]{});t.join();}, -1, 0, 1);
  one("Pause_discrimination", [&] {
    {
      state_bench::Pause wall_pause;
      a2_owned::Pause counter_pause;
      void * pointer = allocate(37);
      escape(pointer);
      ::operator delete(pointer);
    }
    void * pointer = allocate(41);
    escape(pointer);
    ::operator delete(pointer);
  }, 1, 0, 0);
  reset_diagnostic();
  const auto began = Clock::now();
  {
    state_bench::Region region("nested_pause");
    state_bench::Pause outer;
    {state_bench::Pause inner;}
  }
  auto nested = diagnostic();
  nested["name"] = "nested_Pause_union";
  const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-began).count();
  nested["wall_ns"] = Json::Int64(wall);
  result["checks"].append(nested);
  need(wall >= 0 && !state_bench::measurement_invalid &&
    state_bench::excluded_ns <= std::uint64_t(wall), "Pause union invalid");
  a2_owned::Measurement worker_measurement;
  const auto worker_token = worker_measurement.begin(ns());
  bool registered = false;
  bool entered = false;
  std::thread owned([&] {
    a2_owned::Registration registration(worker_measurement, worker_token, a2_owned::Role::Control);
    registered = registration.bound();
    if (registered) {
      a2_owned::Region region(worker_measurement, worker_token);
      entered = region.entered();
      void * pointer = allocate(43);
      escape(pointer);
      ::operator delete(pointer);
    }
  });
  owned.join();
  const bool closed = worker_measurement.close(worker_token, a2_owned::ExternalClosure{true});
  const auto snapshot = worker_measurement.snapshot();
  Json::Value worker;
  worker["name"] = "explicit_test_worker_known1";
  worker["observed"] = owned_counts(snapshot.counts);
  worker["coverage"] = "explicit joined test worker only, not actual production-worker calibration";
  result["checks"].append(worker);
  need(registered && entered && closed && snapshot.core_valid && snapshot.errors == 0 &&
    snapshot.counts.allocations == 1 && snapshot.used == 1 && snapshot.slots[0].entries == 1 &&
    snapshot.slots[0].exits == 1, "explicit test worker knownN mismatch");
  result["status"] = "CALLER_AND_EXPLICIT_TEST_WORKER_CALIBRATED_REQUIRED_PRODUCTION_WORKER_COVERAGE_OPEN";
#else
  need(false, "--calibrate requires separately linked observer executable");
#endif
}
std::map<std::string,std::string> file_records(const Json::Value & records) {
  need(records.isArray() && !records.empty(), "required file records empty");
  std::map<std::string,std::string> out;
  for (const auto & r : records) {
    need(r.isObject() && r["path"].isString() && r["sha256"].isString() &&
      (r["bytes"].type()==Json::intValue || r["bytes"].type()==Json::uintValue) && r["bytes"].isUInt64(), "file record type");
    const fs::path p(r["path"].asString()); const auto canonical = fs::canonical(p);
    need(canonical==p && fs::is_regular_file(p) &&
      r["bytes"].asUInt64()==fs::file_size(p) && r["sha256"]==hash(p) &&
      out.emplace(p.string(),r["sha256"].asString()).second, "file drift/noncanonical/duplicate");
  }
  return out;
}
Json::Value modules() {
  need(!state_bench::depth && !state_bench::pause_depth, "module capture inside measured scope");
  std::ifstream maps("/proc/self/maps"); need(bool(maps), "actual process maps unavailable");
  std::set<std::string> paths; std::string line;
  while (std::getline(maps,line)) {
    const auto slash = line.find('/'); if (slash==std::string::npos) continue;
    auto path = line.substr(slash); need(path.find(" (deleted)")==std::string::npos, "deleted mapping");
    paths.insert(path);
  }
  Json::Value out(Json::arrayValue);
  for (const auto & name : paths) {
    std::ifstream in(name,std::ios::binary);char magic[4]{};in.read(magic,4);
    if (in.gcount()!=4 || std::string(magic,4)!=std::string("\177ELF",4)) continue;
    const auto p = fs::canonical(name); Json::Value row; row["path"]=p.string();
    row["sha256"]=hash(p); row["bytes"]=Json::UInt64(fs::file_size(p));out.append(row);
  }
  need(!out.empty(),"no actual mapped file modules");return out;
}
struct Cold {
  fs::path root, build_receipt, runtime_receipt;
  std::map<std::string,std::string> applications;
  std::vector<fs::path> prefixes;
  void check_modules(const Json::Value & rows) const {
    for (const auto & row : rows) {
      const auto path=row["path"].asString(), name=fs::path(path).filename().string();
      need(name.rfind("libjakaAPI",0)!=0 && name.rfind("libJAKAZuRobot",0)!=0,"vendor SDK mapping forbidden");
      const bool project=name.rfind("libmassage_",0)==0 || name.rfind("libjaka_driver",0)==0 ||
        path.rfind(root.string()+"/",0)==0;
      if (!project) continue; // all external file identities still retained for independent runtime review
      need(applications.count(path) && applications.at(path)==row["sha256"].asString(),"unreceipted/foreign project module");
      bool own=false;for(const auto&p:prefixes)if(path.rfind(p.string()+"/",0)==0)own=true;
      need(own,"project module outside own artifact prefixes");
    }
  }
};
std::vector<fs::path> application_prefixes(const Json::Value & groups,const fs::path & root) {
  need(groups.isObject(),"application_prefixes: expected object");
  std::vector<fs::path> out;
  for(const auto & key:groups.getMemberNames()) {
    const auto group="application_prefixes["+key+"]";
    need(key=="PYTHONPATH" || key=="LD_LIBRARY_PATH" ||
      key=="AMENT_PREFIX_PATH" || key=="CMAKE_PREFIX_PATH",group+": unsupported group");
    const auto & paths=groups[key];
    need(paths.isArray(),group+": expected array");
    for(Json::ArrayIndex index=0;index<paths.size();++index) {
      const auto location=group+"["+std::to_string(index)+"]";
      const auto & value=paths[index];
      need(value.isString() && !value.asString().empty(),location+": expected nonempty string");
      std::error_code error;
      const auto path=fs::canonical(root/fs::path(value.asString()),error);
      need(!error,location+": cannot canonicalize directory: "+error.message());
      const bool directory=fs::is_directory(path,error);
      need(!error,location+": cannot inspect directory: "+error.message());
      need(directory,location+": expected existing directory");
      need(path==root || path.string().rfind(root.string()+"/",0)==0,
        location+": directory must remain inside own snapshot");
      out.push_back(path); // retain every array member's order and duplicates
    }
  }
  need(!out.empty(),"application_prefixes: at least one directory required");
  return out;
}
Cold cold_gate(const std::string & name,const fs::path & input,Json::Value & output) {
  Cold cold; cold.root=fs::canonical(A2_BENCH_ROOT);
  const auto self=fs::canonical("/proc/self/exe");
  cold.build_receipt=self.parent_path()/"compliance_refactor_benchmark.build.json";
  cold.runtime_receipt=cold.root/(".agents/state-refactor-20261020/a2/P0/benchmark_runtime_"+name+".json");
  const auto build=read(cold.build_receipt), runtime=read(cold.runtime_receipt);
  need(build["test_only"]==true && build["compiler"].isString() &&
    build["compiler_version"].isString() && !build["compiler_version"].asString().empty() && build["flags"].isArray(),
    "actual root build receipt required; cache/version text alone is not a build");
  const auto artifacts=file_records(build["artifacts"]);
  need(artifacts.count(self.string()) && artifacts.at(self.string())==hash(self), "self not bound to build receipt");
  const auto sources=file_records(build["source_records"]);
  const std::array<const char *,30> required{{
    "src/massage_jaka/test/compliance_refactor_benchmark.cpp","src/massage_jaka/CMakeLists.txt",
    "scripts/refactor/inputs/pending_mode.json","scripts/refactor/inputs/compliance_receipt.json",
    "src/massage_jaka/src/force/jaka_native_force_controller.cpp","src/massage_jaka/include/massage_jaka/jaka_native_force_controller.hpp",
    "src/massage_jaka/src/force/jaka_compliance_controller.cpp","src/massage_jaka/include/massage_jaka/jaka_compliance_controller.hpp",
    "src/massage_jaka/src/jaka_tool_drive_client.cpp","src/massage_jaka/include/massage_jaka/jaka_tool_drive_client.hpp",
    "src/massage_jaka/src/force/native_force_request.hpp","src/massage_motion/include/massage_motion/compliance_controller.hpp",
    "src/massage_motion/include/massage_motion/compliance_types.hpp","src/massage_motion/include/massage_motion/compliance_operation_evidence.hpp",
    "src/massage_motion/include/massage_motion/execution_callback_executor.hpp",
    "src/massage_motion/src/wrench_subscriber.cpp","src/massage_msgs/include/massage_msgs/feedback_timing_policy.hpp",
    "scripts/tests/isolated_ros_domain.hpp","src/jaka_driver/test/state_refactor/measurement.hpp",
    "src/jaka_driver/test/state_refactor/observer.cpp",
    "src/massage_jaka/test/compliance_callback/production_hooks.hpp",
    "src/massage_jaka/test/compliance_callback/production_hooks.cpp",
    "src/massage_jaka/test/compliance_callback/make_overlay.py",
    "src/massage_jaka/test/compliance_measurement/owned_measurement.hpp",
    "src/massage_jaka/test/compliance_measurement/owned_measurement.cpp",
    "src/massage_jaka/test/compliance_measurement/owned_interposer.cpp",
    "src/massage_jaka/test/compliance_measurement/known_n_dso.cpp",
    "src/massage_jaka/src/feedback_source_registry.cpp",
    "src/massage_jaka/src/force/jaka_compliance_guard.cpp",
    "src/massage_motion/src/compliance_validation.cpp"}};
  for (const char*relative:required) need(sources.count((cold.root/relative).string()),"required actual source pin absent");
  for (const auto & row:sources) need(row.first.rfind(cold.root.string()+"/",0)==0,"foreign source pin");
  const auto compiled = file_records(build["compiled_dependency_union"]); // actual root .d union, never synthesized here
  const auto overlay_path = fs::canonical(A2_OWNED_OVERLAY_MANIFEST);
  need(artifacts.count(overlay_path.string()) && artifacts.at(overlay_path.string()) == hash(overlay_path),
    "actual reversible owned overlay manifest not bound to build receipt");
  const auto overlay = read(overlay_path);
  need(overlay["test_only"] == true && overlay["root"] == cold.root.string() &&
    overlay["files"].isArray() && overlay["files"].size() == 5,
    "exact own five-source overlay required");
  const auto generator = cold.root/"src/massage_jaka/test/compliance_callback/make_overlay.py";
  need(overlay["generator_sha256"].isString() && overlay["generator_sha256"].asString() == hash(generator),
    "owned overlay generator drift");
  const std::set<std::string> wanted_overlay{
    (cold.root/"src/massage_jaka/src/force/jaka_native_force_controller.cpp").string(),
    (cold.root/"src/massage_jaka/src/force/jaka_compliance_controller.cpp").string(),
    (cold.root/"src/massage_jaka/src/jaka_tool_drive_client.cpp").string(),
    (cold.root/"src/massage_motion/src/wrench_subscriber.cpp").string(),
    (cold.root/"src/massage_motion/include/massage_motion/execution_callback_executor.hpp").string()};
  std::set<std::string> observed_overlay;
  for (const auto & file : overlay["files"]) {
    need(file["source"].isString() && file["output"].isString() &&
      file["source_sha256"].isString() && file["output_sha256"].isString() &&
      file["reverse_full_bytes_equal"] == true, "owned overlay file identity malformed");
    const auto original = fs::canonical(file["source"].asString());
    const auto generated = fs::canonical(file["output"].asString());
    need(wanted_overlay.count(original.string()) && observed_overlay.insert(original.string()).second &&
      sources.count(original.string()) && sources.at(original.string()) == file["source_sha256"].asString() &&
      hash(original) == file["source_sha256"].asString(), "owned overlay original source drift");
    need(generated.string().rfind(cold.root.string()+"/", 0) == 0 && compiled.count(generated.string()) &&
      compiled.at(generated.string()) == file["output_sha256"].asString() &&
      hash(generated) == file["output_sha256"].asString(), "owned overlay absent from actual compiler dependency union");
  }
  need(observed_overlay == wanted_overlay, "owned overlay exact source set drift");
  output["source_overlay"] = overlay;
  output["linkage"]["owned_overlay_sha256"] = hash(overlay_path);
  need(fs::canonical(input)==cold.root/"scripts/refactor/inputs"/(name+".json"),"input not exact own-snapshot case path");
  need(hash(A2_MEASUREMENT_SOURCE)==A2_MEASUREMENT_SHA && hash(A2_OBSERVER_SOURCE)==A2_OBSERVER_SHA,"shared observer drift");
  need(runtime["environment_receipt"].isString() && runtime["environment_sha256"].isString(),"external environment receipt absent");
  need(hash(runtime["environment_receipt"].asString())==runtime["environment_sha256"].asString(),"environment receipt drift");
  need(runtime["application_artifacts"].isObject() && !runtime["application_artifacts"].empty(),
    "runtime application_artifacts must be a nonempty object");
  for (const auto & relative:runtime["application_artifacts"].getMemberNames()) {
    const fs::path p=fs::canonical(cold.root/relative);
    need(runtime["application_artifacts"][relative].isString() &&
      p.string().rfind(cold.root.string()+"/",0)==0 &&
      hash(p)==runtime["application_artifacts"][relative].asString(),"application artifact drift");
    cold.applications.emplace(p.string(),runtime["application_artifacts"][relative].asString());
  }
  cold.prefixes=application_prefixes(runtime["application_prefixes"],cold.root);
  need(cold.applications.count(self.string()),"runtime self artifact absent");
  output["linkage"]["snapshot_root"]=cold.root.string();output["linkage"]["executable_path"]=self.string();
  output["linkage"]["executable_sha256"]=hash(self);output["linkage"]["input_sha256"]=hash(input);
  output["linkage"]["build_receipt_sha256"]=hash(cold.build_receipt);
  output["linkage"]["runtime_receipt_sha256"]=hash(cold.runtime_receipt);
  output["linkage"]["region_contract"]="a2-actual-service-backend-and-async-workers-required-v1";
  output["cold"]["mapped_before_ros_init"]=modules();cold.check_modules(output["cold"]["mapped_before_ros_init"]);
  output["cold"]["actual_compile_and_dependency_evidence_limit"] =
    "source/file membership hashes are checked; independent root review must bind actual verbose compile/link and actual .d union";
  return cold;
}
void validate(const std::string & name,const Json::Value & input) {
  need(input["schema_version"]==1 && input["case"]==name &&
    input["region_contract"]=="a2-actual-service-backend-and-async-workers-required-v1","wrong fixed case contract");
  need(input["native_state_response_wait_ns"]==Json::Int64(massage_msgs::FeedbackTimingPolicy::state_response_wait_ns) &&
    input["native_control_policy_ns"]==Json::Int64(massage_msgs::FeedbackTimingPolicy::control_ns),"original200ms policy drift");
  need(input["native_service_timeout_s"].asDouble()==.15 && input["native_feedback_override_s"].asDouble()==.1 &&
    input["native_state_timer_ms"].asInt()==20 && input["fake_feedback_timer_ms"].asInt()==10 &&
    input["old_STATE_hold_limit_ms"].asInt()==80 && input["post_release_observations"].asInt()==65 &&
    input["post_release_observation_interval_ms"].asInt()==1,"original native fixture values drift");
  need(input["legacy_service_timeout_s"].asDouble()==.5 && input["legacy_feedback_override_s"].asDouble()==.2 &&
    input["legacy_state_override_s"].asDouble()==.2 && input["legacy_monitor_period_s"].asDouble()==.005 &&
    input["tool_unknown_service_timeout_s"].asDouble()==.05,"original legacy/tool fixture overrides drift");
  const std::vector<std::string> wanted=name=="pending_mode" ?
    std::vector<std::string>{"same_session_old_STATE_across_begin_release"} :
    std::vector<std::string>{"native_original_START_unknown_successful_cleanup",
      "legacy_unresolved_enable_disable_reply_reset_restart_and_late_effect",
      "tool_existing_pending_enable_defense_successful_false_readback"};
  need(input["scenarios"]==array(wanted),"fixed scenario order/membership changed");
  if (name == "compliance_receipt") {
    const auto & phase = input["legacy_successful_monitor_subphase"];
    const bool exact_shape = phase.isObject() && phase.size() == 4;
    const auto exact_integer = [&](const char * key, int expected) {
      const auto & value = phase[key];
      const bool integer_type = value.type() == Json::intValue || value.type() == Json::uintValue;
      return integer_type && value == expected;
    };
    need(exact_shape && phase["name"].isString() && phase["name"] == "successful_monitor" &&
      exact_integer("health_wait_s", 1) && exact_integer("TF_receive_ms", 50) &&
      exact_integer("monitor_progress_wait_s", 1), "fixed successful-monitor subphase drift");
  }
}
void required_metrics_open(Json::Value & output) {
  for(const char*key:{"allocations","locks","threads"}) {
    output[key]=Json::Value();
    output["unmeasured_required"][key] = "closed named project-scope stage counters are separate; global full P0/parity/calibration acceptance remains open";
  }
  output["sdk_calls"]=output["sdk_reads"]=Json::Value();
  output["not_applicable"]["sdk_calls"]="pure service adapters plus fake services; no JAKAZuRobot leaf SDK boundary/link permitted";
  output["not_applicable"]["sdk_reads"]="actual service/native STATE read requests recorded separately, never converted to leaf SDK count";
  output["send_intervals_ns"]=Json::Value();
  output["not_applicable"]["send_intervals_ns"]="no periodic motion-send loop in these adapter scenarios; actual service receive/reply timestamps retained";
  output["measurement_gaps"].append(owned_observer_linked() ?
    "owned stages require their actual closure/reachable-entry verdict; core full production callback coverage remains false" :
    "raw shares the same hooks/body but no A/L/T interposer, so all counter metrics are unavailable");
  output["measurement_gaps"].append("Named project scopes exclude constructor initializers, TF/library/RMW/DDS and fake-executor causality");
  output["measurement_gaps"].append("Public-call wall diagnostics include actual async wait/fixture overhead; not summed worker CPU or physical latency");
  output["measurement_gaps"].append("Real20ms STATE scheduling and corrected legacy sends can make complete work traces non-comparable");
  output["measurement_gaps"].append("No same-side raw/observer full work parity has been executed or approved");
  output["status"] = "INCONCLUSIVE_FULL_A2_P0_AND_WHOLE_WORK_PARITY_OPEN";
  // Export closed application facts without promoting them to a formal sample.
  a2::output::export_measurements(output, owned_observer_linked());
}
} // namespace a2
int main(int argc,char **argv) {
  fs::path input_path,output_path; std::string name; bool calibration=false,writable=false;
  Json::Value output;
  try {
    for(int i=1;i<argc;++i) {
      const std::string arg=argv[i];
      if(arg=="--calibrate")calibration=true;
      else if(arg=="--case" && i+1<argc)name=argv[++i];
      else if(arg=="--input" && i+1<argc)input_path=fs::canonical(argv[++i]);
      else if(arg=="--output" && i+1<argc)output_path=fs::absolute(argv[++i]);
      else throw std::runtime_error("invalid A2 argument: "+arg);
    }
    a2::need((name=="pending_mode" || name=="compliance_receipt") &&
      !input_path.empty() && !output_path.empty(),"--case/--input/--output required");
    a2::need(!fs::exists(output_path),"refuse overwriting existing output");writable=true;
    const auto input=a2::read(input_path);a2::validate(name,input);
    output["case"]=name;output["input"]=input;
#ifdef STATE_BENCH_OBSERVER
    a2::need(a2_owned::prepare_interposer(), "owned observer initialization failed");
    output["instrumentation"] = "owned_project_method_callback_observer_full_P0_open";
#else
    output["instrumentation"] = "raw_same_owned_hooks_no_AL_T_interposer_caller_wall_only";
#endif
    const auto cold=a2::cold_gate(name,input_path,output);
    if(calibration) {
      a2::calibrate(output["calibration"]);
      a2::required_metrics_open(output);a2::save(output_path,output);
      return 2; // even successful caller-only knownN is not complete P0
    }
    // Existing root isolation wrapper owns the domain choice; no daemon/new runner/child is spawned.
    rclcpp::InitOptions options;options.set_domain_id(jaka::test::isolated_domain());
    rclcpp::init(0,nullptr,options);
    output["actual_process_tasks_before_scenarios"]=a2::tasks();
    const auto add=[&](auto function) {
      output["scenarios"].append(Json::Value(Json::objectValue));
      auto & row=output["scenarios"][output["scenarios"].size()-1];function(row);
    };
    if(name=="pending_mode")add(a2::pending_case);
    else {add(a2::native_receipt_case);add(a2::legacy_receipt_case);add(a2::tool_receipt_case);}
    output["actual_process_tasks_after_scenarios"]=a2::tasks();
    output["cold"]["mapped_after_real_backend_workers"]=a2::modules();
    cold.check_modules(output["cold"]["mapped_after_real_backend_workers"]);
    output["elapsed_scope"]="sum of actual caller public calls, no fixture waits/JSON outside those calls included; async work completeness OPEN";
    output["trace"] = output["scenarios"]; // full actual facts, not a normalized comparable subset
    a2::required_metrics_open(output);
    a2::need(output["measurement_export_complete"].asBool(),
      "application measurement export incomplete; see measurement_export_error");
    rclcpp::shutdown();a2::save(output_path,output);return 2;
  } catch(const std::exception & error) {
    a2::required_metrics_open(output);
    output["trace"] = output["scenarios"];
    output["status"]="FAILED_OR_INCONCLUSIVE_PRESERVE_REACHED_EVIDENCE";output["error"]=error.what();
    if(rclcpp::ok())rclcpp::shutdown();
    if(writable)try{a2::save(output_path,output);}catch(...){}
    std::cerr<<"A2 P0 source apparatus: "<<error.what()<<'\n';return 2;
  }
}
