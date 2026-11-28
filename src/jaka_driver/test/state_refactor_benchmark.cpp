// Test-only actual production servers + local SDK double. No libjakaAPI link.
// Raw and observer executables compile the same driver/harness/overlay sources.
#include "state_refactor/measurement.hpp"
#include "jaka_driver/follow_joint_trajectory_server.hpp"
#include "jaka_driver/native_cartesian_move_server.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include <jsoncpp/json/json.h>
#include <openssl/sha.h>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char ** environ;
using namespace std::chrono_literals;
namespace fs = std::filesystem;
using namespace jaka_driver;

namespace state_bench {
thread_local unsigned depth = 0;
thread_local std::uint64_t excluded_ns = 0;
thread_local unsigned pause_depth = 0;
bool measurement_invalid = false;
Counts counts;
std::uint64_t elapsed_ns = 0, regions = 0;
struct Event {const char * name; int a, b, c; bool measured, sdk_call, read;};
std::array<Event, 32768> events;
std::size_t event_count = 0;
bool overflow = false, held = false;
std::uint64_t injected_delay_ns = 0;
NativeCartesianMoveServer * cancel_server = nullptr;
bool cancel_on_hold = false, cancel_delivered = false;
void sdk(const char * name, bool read, int a, int b, int c) noexcept
{
  const bool measured = depth != 0;
  if (measured) {++counts.sdk_calls; if (read) ++counts.sdk_reads;}
  Pause recorder;
  if (event_count < events.size()) events[event_count++] = {name, a, b, c, measured, true, read};
  else overflow = true;
}
void decision(const char * name) noexcept
{
  Pause recorder;
  held = true;
  if (event_count < events.size()) events[event_count++] = {name, 0, 0, 0, false, false, false};
  else overflow = true;
}
void iteration() noexcept
{
  // This is fixture input delivery, outside the named decision region. No ROS
  // scheduling race is used to choose how many holds/reads occur before stop.
  if (held && cancel_on_hold && !cancel_delivered && cancel_server) {
    cancel_delivered = true;
    cancel_server->request_stop();
  }
}
void reset()
{
  if (depth || pause_depth) throw std::runtime_error("measurement scope leaked");
  counts = {}; elapsed_ns = regions = excluded_ns = 0;
  event_count = 0; overflow = held = cancel_delivered = false;
  cancel_server = nullptr; cancel_on_hold = false;
  injected_delay_ns = 0;
  measurement_invalid = false;
}
Json::Value trace()
{
  if (overflow) throw std::runtime_error("fixed trace buffer overflow; no truncated trace accepted");
  if (measurement_invalid) throw std::runtime_error("excluded measurement time exceeds scope; no unsigned underflow accepted");
  Json::Value result(Json::arrayValue);
  for (std::size_t i = 0; i < event_count; ++i) {
    const auto & e = events[i];
    Json::Value item(Json::arrayValue);
    item.append(e.name); item.append(e.a); item.append(e.b); item.append(e.c);
    item.append(e.measured); item.append(e.sdk_call); item.append(e.read); result.append(item);
  }
  return result;
}
}

namespace {
struct Fake {
  JointValue joints{};
  CartesianPose pose{};
  bool servo = false, edg = false, exited = false;
  int enable_error = 0, exit_error = 0, begin_error = 0, end_error = 0;
  int sends = 0, linear_sends = 0, aborts = 0;
  bool drift_on_hold = false, missing_on_hold = false, stale_on_hold = false;
  Json::Value stop_script{Json::arrayValue};
  std::size_t stop_index = 0;
  std::array<std::uint64_t, 512> sends_ns{};
  std::size_t stamps = 0;
} fake;
void need(bool value, const std::string & reason) {if (!value) throw std::runtime_error(reason);}
bool same_unsigned_count(const Json::Value & left, const Json::Value & right)
{
  const auto integer = [](const Json::Value & value) {
    return (value.type() == Json::intValue || value.type() == Json::uintValue) && value.isUInt64();
  };
  return integer(left) && integer(right) && left.asUInt64() == right.asUInt64();
}
void sent_stamp()
{
  state_bench::Pause recorder;
  need(fake.stamps < fake.sends_ns.size(), "fixed send buffer overflow");
  fake.sends_ns[fake.stamps++] = std::chrono::duration_cast<std::chrono::nanoseconds>(
    state_bench::Clock::now().time_since_epoch()).count();
}
class FakeEdg : public EdgTransport {
  std::uint64_t stamp = 0;
public:
  int begin(const std::string &) override {
    fake.edg = true; state_bench::sdk("edg_begin", false, fake.begin_error); return fake.begin_error;
  }
  int end() override {
    if (!fake.end_error) fake.edg = false;
    state_bench::sdk("edg_end", false, fake.end_error); return fake.end_error;
  }
  int read(EdgFeedback & value) override {
    value = {}; value.position = fake.joints; value.timestamp_ns = ++stamp * 8000000;
    state_bench::sdk("edg_read", true); return 0;
  }
  int send(const JointValue & value) override {
    fake.joints = value; ++fake.sends; sent_stamp();
    state_bench::sdk("edg_send", false); return 0;
  }
};
std::string hash(const fs::path & path)
{
  std::ifstream stream(path, std::ios::binary);
  need(bool(stream), "missing artifact: " + path.string());
  const std::string content((std::istreambuf_iterator<char>(stream)), {});
  unsigned char digest[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(content.data()), content.size(), digest);
  std::ostringstream out;
  for (auto byte : digest) out << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
  return out.str();
}
Json::Value read_json(const fs::path & path)
{
  std::ifstream in(path); need(bool(in), "missing JSON: " + path.string());
  Json::Value value; in >> value; return value;
}
void write_json(const fs::path & path, const Json::Value & value)
{
  std::ofstream out(path); need(bool(out), "cannot write: " + path.string());
  out << value << '\n'; need(bool(out), "JSON output failed");
}
template<class Future>
void ready(rclcpp::executors::SingleThreadedExecutor & executor, Future & future)
{
  need(executor.spin_until_future_complete(future, 8s) == rclcpp::FutureReturnCode::SUCCESS,
    "isolated action future timeout; no retry");
}
Json::Value counters()
{
  Json::Value value;
  value["allocations"] = Json::UInt64(state_bench::counts.allocations);
  value["sdk_calls"] = Json::UInt64(state_bench::counts.sdk_calls);
  value["sdk_reads"] = Json::UInt64(state_bench::counts.sdk_reads);
  value["threads"] = Json::UInt64(state_bench::counts.threads);
  value["locks"] = Json::UInt64(state_bench::counts.locks);
  value["elapsed_ns"] = Json::UInt64(state_bench::elapsed_ns);
  value["regions"] = Json::UInt64(state_bench::regions);
  value["injected_delay_ns"] = Json::UInt64(state_bench::injected_delay_ns);
  std::uint64_t all_calls = 0, all_reads = 0;
  for (std::size_t i = 0; i < state_bench::event_count; ++i) {
    all_calls += state_bench::events[i].sdk_call;
    all_reads += state_bench::events[i].read;
  }
  value["full_sdk_calls"] = Json::UInt64(all_calls);
  value["full_sdk_reads"] = Json::UInt64(all_reads);
#ifndef STATE_BENCH_OBSERVER
  for (const char * key : {"allocations", "threads", "locks"}) value[key] = Json::Value();
  value["unmeasured_reason"] = "raw executable has no intrusive observer; linked observer artifact owns these counts";
#endif
  return value;
}
Json::Value servo_case(const Json::Value & input)
{
  state_bench::reset(); fake = {};
  fake.enable_error = input.get("enable_error", 0).asInt();
  fake.exit_error = input.get("exit_error", 0).asInt();
  fake.begin_error = input.get("begin_error", 0).asInt();
  fake.end_error = input.get("end_error", 0).asInt();
  fake.stop_script = input.get("stop_script", Json::Value(Json::arrayValue));
  std::atomic<bool> logged{true}; std::atomic<ControlOwner> owner{ControlOwner::kIdle};
  std::mutex mutex; JAKAZuRobot robot;
  const bool edg = input.get("edg", false).asBool();
  auto node = std::make_shared<rclcpp::Node>("state_refactor_benchmark", rclcpp::NodeOptions().parameter_overrides({
    {"trajectory_stream_feedback", true}, {"trajectory_use_edg", edg},
    {"trajectory_edg_client_ip", edg ? "127.0.0.1" : ""},
    {"trajectory_host_timed_servo", edg},
    {"trajectory_servo_filter_mode", "none"}}));
  auto transport = std::make_shared<FakeEdg>();
  auto server = std::make_unique<FollowJointTrajectoryServer>(node, robot, logged, owner,
    mutex, "/bench_fjt", transport);
  rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(node);
  using A = FollowJointTrajectoryServer::Action;
  auto client = rclcpp_action::create_client<A>(node, "/bench_fjt");
  need(client->wait_for_action_server(2s), "missing benchmark FJT server");
  jaka::test::require_graph(node, {"state_refactor_benchmark"},
    {{"/bench_fjt/_action/send_goal", "state_refactor_benchmark"}});
  A::Goal goal;
  goal.trajectory.joint_names = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
  for (int i = 0; i != 2; ++i) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(6, i * 0.00005);
    point.time_from_start = rclcpp::Duration::from_seconds(i * .008);
    goal.trajectory.points.push_back(point);
  }
  auto accepted = client->async_send_goal(goal); ready(executor, accepted);
  need(bool(accepted.get()), "benchmark FJT goal rejected");
  auto future = client->async_get_result(accepted.get()); ready(executor, future);
  const auto result = future.get();
  need((result.code == rclcpp_action::ResultCode::SUCCEEDED) == input["success"].asBool(),
    "unexpected FJT terminal status in " + input["name"].asString());
  Json::Value boundary;
  boundary["before_retry_owner"] = control_owner_name(owner.load());
  if (input.get("retry", false).asBool()) {
    need(owner.load() == ControlOwner::kTrajectory, "cleanup failure lost trajectory owner");
    const int old_sends = fake.sends;
    fake.exit_error = fake.end_error = 0;
    need(server->request_stop() == 0, "explicit cleanup retry failed");
    need(fake.sends == old_sends, "cleanup retry replayed trajectory");
  }
  // Destruction joins the existing worker before reading trace/counters. No
  // timing/count report is read while production code can still write it.
  server.reset(); executor.remove_node(node);
  need(owner.load() == ControlOwner::kIdle, "benchmark ended with retained owner");
  need(fake.sends == input["sends"].asInt(), "unexpected FJT/EDG send count");
  boundary["owner"] = control_owner_name(owner.load());
  boundary["sends"] = fake.sends; boundary["aborts"] = fake.aborts;
  return boundary;
}
Json::Value linear_case(const Json::Value & input)
{
  state_bench::reset(); fake = {};
  fake.drift_on_hold = input.get("drift", false).asBool();
  fake.missing_on_hold = input.get("missing", false).asBool();
  fake.stale_on_hold = input.get("stale", false).asBool();
  std::atomic<bool> logged{true}; std::atomic<ControlOwner> owner{ControlOwner::kIdle};
  std::mutex mutex; JAKAZuRobot robot;
  auto node = std::make_shared<rclcpp::Node>("state_refactor_benchmark");
  auto server = std::make_unique<NativeCartesianMoveServer>(node, robot, logged, owner,
    mutex, "/bench_linear");
  state_bench::cancel_server = server.get();
  state_bench::cancel_on_hold = input.get("cancel", false).asBool();
  rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(node);
  using A = NativeCartesianMoveServer::Action;
  auto client = rclcpp_action::create_client<A>(node, "/bench_linear");
  need(client->wait_for_action_server(2s), "missing benchmark LIN server");
  jaka::test::require_graph(node, {"state_refactor_benchmark"},
    {{"/bench_linear/_action/send_goal", "state_refactor_benchmark"}});
  A::Goal goal;
  goal.request_id = input["name"].asString(); goal.motion_type = goal.LINEAR;
  goal.linear_cycle_count = input["cycles"].asUInt();
  goal.linear_hold_duration = input["hold_s"].asDouble();
  goal.target_pose = {0, 0, -4, 0, 0, 0};
  goal.speed = 20; goal.acceleration = 100;
  goal.orientation_speed = goal.orientation_acceleration = 1;
  goal.translation_tolerance = .5; goal.rotation_tolerance = .01; goal.timeout = 3;
  auto accepted = client->async_send_goal(goal); ready(executor, accepted);
  need(bool(accepted.get()), "benchmark LIN goal rejected");
  auto future = client->async_get_result(accepted.get()); ready(executor, future);
  const auto result = future.get();
  need(result.result->success == input["success"].asBool(), "unexpected LIN terminal outcome");
  need(result.result->stop_confirmed, "LIN terminal stop not confirmed");
  server.reset(); state_bench::cancel_server = nullptr; executor.remove_node(node);
  need(owner.load() == ControlOwner::kIdle, "LIN owner not released after worker join");
  need(fake.linear_sends == input["sends"].asInt(), "late/missing LIN return or cycle submission");
  Json::Value boundary;
  boundary["owner"] = control_owner_name(owner.load());
  boundary["sends"] = fake.linear_sends; boundary["aborts"] = fake.aborts;
  boundary["cancel_delivered"] = state_bench::cancel_delivered;
  return boundary;
}
}

// SDK boundary: every actually called symbol records invocation/order/returned
// fact. No login/connect/power/real SDK constructor or transport is linked.
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_joint_position(JointValue * value)
{*value = fake.joints; state_bench::sdk("joint_position", true); return 0;}
errno_t JAKAZuRobot::get_actual_joint_position(JointValue * value)
{*value = fake.joints; state_bench::sdk("actual_joint_position", true); return 0;}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * value)
{*value = {}; value->powered_on = value->enabled = TRUE; state_bench::sdk("status_simple", true); return 0;}
errno_t JAKAZuRobot::get_robot_status(RobotStatus * value)
{*value = {}; state_bench::sdk("status_full", true); return 0;}
errno_t JAKAZuRobot::is_in_pos(BOOL * value)
{*value = TRUE; state_bench::sdk("in_pos", true, *value); return 0;}
errno_t JAKAZuRobot::is_in_servomove(BOOL * value)
{*value = fake.servo; state_bench::sdk("servo_mode", true, *value); return 0;}
errno_t JAKAZuRobot::servo_move_enable(BOOL value)
{
  const int error = value ? fake.enable_error : fake.exit_error;
  if (value || !error) fake.servo = value;
  if (!value) fake.exited = true;
  state_bench::sdk("servo_enable", false, value, error); return error;
}
errno_t JAKAZuRobot::motion_abort()
{++fake.aborts; state_bench::sdk("abort"); return 0;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus * value)
{
  *value = {}; value->inpos = TRUE;
  if (fake.exited && fake.stop_index < fake.stop_script.size()) {
    const auto kind = fake.stop_script[Json::ArrayIndex(fake.stop_index++)].asString();
    if (kind == "missing") value->inpos = value->queue = value->active_queue = -1;
    else if (kind == "moving") {value->inpos = FALSE; value->queue = 1;}
    else if (kind == "stale") {
      state_bench::Pause injection; const auto before = state_bench::Clock::now();
      std::this_thread::sleep_for(210ms);
      state_bench::injected_delay_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(state_bench::Clock::now() - before).count();
    }
    else if (kind != "stopped") throw std::runtime_error("unknown stop script instruction");
  }
  state_bench::sdk("motion_status", true, value->inpos, value->queue, value->active_queue);
  return 0;
}
errno_t JAKAZuRobot::servo_j(const JointValue * value, MoveMode, unsigned int steps)
{
  fake.joints = *value; ++fake.sends; sent_stamp();
  state_bench::sdk("servo_send", false, int(steps));
  std::this_thread::sleep_for(std::chrono::milliseconds(steps * 8)); return 0;
}
errno_t JAKAZuRobot::servo_move_use_none_filter() {state_bench::sdk("filter_none"); return 0;}
errno_t JAKAZuRobot::servo_move_use_joint_LPF(double) {state_bench::sdk("filter_lpf"); return 0;}
errno_t JAKAZuRobot::servo_move_use_joint_NLF(double, double, double) {state_bench::sdk("filter_nlf"); return 0;}
errno_t JAKAZuRobot::servo_speed_foresight(int, double) {state_bench::sdk("filter_foresight"); return 0;}
errno_t JAKAZuRobot::set_errorcode_file_path(char *) {state_bench::sdk("errorcode_path"); return 0;}
errno_t JAKAZuRobot::get_last_error(ErrorCode * value)
{*value = {}; state_bench::sdk("last_error", true); return 0;}
errno_t JAKAZuRobot::get_program_state(ProgramState * value)
{*value = PROGRAM_IDLE; state_bench::sdk("program_state", true); return 0;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL * value)
{*value = FALSE; state_bench::sdk("drag_mode", true); return 0;}
errno_t JAKAZuRobot::get_rapidrate(double * value)
{*value = 1; state_bench::sdk("rapidrate", true); return 0;}
errno_t JAKAZuRobot::get_approach_speed_limit(double * speed, double * angular)
{*speed = 100; *angular = .5; state_bench::sdk("approach_limit", true); return 0;}
errno_t JAKAZuRobot::get_tcp_position(CartesianPose * value)
{
  if (state_bench::held && fake.stale_on_hold) {
    state_bench::Pause injection; const auto before = state_bench::Clock::now();
    fake.stale_on_hold = false; std::this_thread::sleep_for(300ms);
    state_bench::injected_delay_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(state_bench::Clock::now() - before).count();
  }
  *value = fake.pose;
  if (state_bench::held && fake.drift_on_hold) value->tran.z += 2;
  const int code = state_bench::held && fake.missing_on_hold ? -99 : 0;
  state_bench::sdk("tcp_position", true, int(value->tran.z), code); return code;
}
errno_t JAKAZuRobot::linear_move(const CartesianPose * value, MoveMode, BOOL,
  double, double, double tolerance, const OptionalCond *, double, double)
{
  fake.pose = *value; ++fake.linear_sends; sent_stamp();
  state_bench::sdk("linear_send", false, int(value->tran.z), int(tolerance * 1000)); return 0;
}
errno_t JAKAZuRobot::circular_move(const CartesianPose *, const CartesianPose *, MoveMode,
  BOOL, double, double, double, const OptionalCond *, double, int)
{state_bench::sdk("UNEXPECTED_circular_send"); return -999;}
errno_t JAKAZuRobot::drag_mode_enable(BOOL) {state_bench::sdk("UNEXPECTED_drag_enable"); return -999;}
errno_t JAKAZuRobot::enable_tool_drive(int) {state_bench::sdk("UNEXPECTED_tool_enable"); return -999;}
errno_t JAKAZuRobot::disable_force_control() {state_bench::sdk("UNEXPECTED_force_disable"); return -999;}
errno_t JAKAZuRobot::disable_robot() {state_bench::sdk("UNEXPECTED_robot_disable"); return -999;}
errno_t JAKAZuRobot::get_tool_drive_state(int *, int *) {state_bench::sdk("UNEXPECTED_tool_read"); return -999;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *) {state_bench::sdk("UNEXPECTED_force_read"); return -999;}

namespace {
#ifdef STATE_BENCH_OBSERVER
extern "C" std::size_t state_bench_dso_vector();
volatile std::uintptr_t allocation_sink;
Json::Value calibrate()
{
  Json::Value result(Json::arrayValue);
  auto one = [&](const char * name, auto operation, int allocations, unsigned locks, unsigned threads) {
    state_bench::reset();
    {state_bench::Region scope("calibration"); operation();}
    auto value = counters(); value["name"] = name;
    const bool allocation_match = allocations < 0 ? state_bench::counts.allocations >= 1 :
      state_bench::counts.allocations == static_cast<unsigned>(allocations);
    need(allocation_match, std::string("allocation calibration miss: ") + name);
    need(state_bench::counts.locks == locks, std::string("lock calibration miss: ") + name);
    need(state_bench::counts.threads == threads, std::string("thread calibration miss: ") + name);
    result.append(value);
  };
  one("operator_new", [] {void * p = ::operator new(37); allocation_sink = reinterpret_cast<std::uintptr_t>(p); ::operator delete(p);}, 1, 0, 0);
  one("vector_reserve", [] {std::vector<int> v; v.reserve(23); allocation_sink = reinterpret_cast<std::uintptr_t>(v.data());}, 1, 0, 0);
  one("malloc", [] {void * p = std::malloc(67); allocation_sink = reinterpret_cast<std::uintptr_t>(p); std::free(p);}, 1, 0, 0);
  one("aligned_alloc", [] {void * p = std::aligned_alloc(64, 128); allocation_sink = reinterpret_cast<std::uintptr_t>(p); std::free(p);}, 1, 0, 0);
  one("DSO_vector", [] {allocation_sink = state_bench_dso_vector();}, 1, 0, 0);
  // I1 regression: the actual successful stopped double must not allocate its
  // failure-only diagnostic. All fixture/JSON/robot setup is outside Region;
  // the existing one() helper measures the same method used by real servers.
  fake = {};
  fake.exited = true;
  fake.stop_script.append("stopped");
  JAKAZuRobot stopped_robot;
  MotionStatus stopped_motion{};
  int stopped_code = -1;
  one("actual_stopped_sdk_double", [&] {
    stopped_code = stopped_robot.get_motion_status(&stopped_motion);
  }, 0, 0, 0);
  need(stopped_code == 0 && stopped_motion.inpos == 1 && stopped_motion.queue == 0 &&
    stopped_motion.active_queue == 0 && state_bench::counts.sdk_calls == 1,
    "actual stopped SDK-double calibration did not produce the required stopped evidence");
  fake = {};
  one("std_mutex", [] {std::mutex mutex; std::lock_guard<std::mutex> lock(mutex);}, 0, 1, 0);
  // Exactly one actual pthread creation; retain every stdlib/libc allocation
  // including platform TLS bookkeeping (at least the owned C++ closure).
  one("std_thread", [] {std::thread worker([] {}); worker.join();}, -1, 0, 1);
  state_bench::reset();
  const auto before = state_bench::Clock::now();
  {
    state_bench::Region measured("nested_pause_calibration");
    state_bench::Pause outer;
    {state_bench::Pause inner; std::this_thread::sleep_for(1ms);}
  }
  const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(state_bench::Clock::now() - before).count();
  need(!state_bench::measurement_invalid && state_bench::excluded_ns <= static_cast<std::uint64_t>(wall),
    "nested pause calibration double-subtracted time");
  auto nested = counters(); nested["name"] = "nested_pause_union";
  nested["excluded_ns"] = Json::UInt64(state_bench::excluded_ns);
  nested["wall_ns"] = Json::UInt64(wall); result.append(nested);
  // Pure receipt-boundary calibration; no production Region is active here.
  // JsonCpp stores explicit UInt64 and parsed small integers differently, but
  // counts must compare numerically without accepting any real/null coercion.
  Json::Value comparisons, cases(Json::arrayValue);
  auto check_count = [&](const char * name, const Json::Value & left,
      const Json::Value & right, bool expected) {
    const bool actual = same_unsigned_count(left, right);
    need(actual == expected, std::string("strict counter comparison calibration miss: ") + name);
    Json::Value item;
    item["name"] = name; item["expected"] = expected; item["actual"] = actual;
    item["left_type"] = static_cast<int>(left.type());
    item["right_type"] = static_cast<int>(right.type()); cases.append(item);
  };
  const Json::Value explicit_count(Json::UInt64(132));
  Json::Value parsed_count;
  std::istringstream serialized_count(Json::writeString(Json::StreamWriterBuilder{}, explicit_count));
  serialized_count >> parsed_count;
  check_count("UInt64_serialized_parsed_small_integer", explicit_count, parsed_count, true);
  check_count("parsed_small_integer_UInt64", parsed_count, explicit_count, true);
  check_count("zero_signed_unsigned", Json::Value(Json::Int64(0)), Json::Value(Json::UInt64(0)), true);
  check_count("different_counts", explicit_count, Json::Value(Json::UInt64(133)), false);
  for (const auto & bad : std::array<Json::Value, 7>{Json::Value{}, Json::Value(-1),
      Json::Value(132.0), Json::Value(true), Json::Value("132"),
      Json::Value(Json::arrayValue), Json::Value(Json::objectValue)}) {
    check_count("reject_bad_left_type", bad, explicit_count, false);
    check_count("reject_bad_right_type", explicit_count, bad, false);
  }
  comparisons["name"] = "strict_unsigned_count_equality";
  comparisons["cases"] = cases; result.append(comparisons);
  return result;
}
#endif
Json::Value hook_overhead()
{
  state_bench::reset();
  const auto started = state_bench::Clock::now();
  for (unsigned i = 0; i != 1000; ++i) {state_bench::Region region("empty_hook");}
  auto output = counters();
  output["wall_ns"] = Json::UInt64(std::chrono::duration_cast<std::chrono::nanoseconds>(
    state_bench::Clock::now() - started).count());
  output["iterations"] = 1000; return output;
}
Json::Value run(const std::string & name, const Json::Value & input)
{
  need(input["schema_version"].asInt() == 1 && input["case"].asString() == name, "case/input mismatch");
  Json::Value result, trace(Json::arrayValue), intervals(Json::arrayValue), details(Json::arrayValue);
  state_bench::Counts sum; std::uint64_t elapsed = 0;
  for (const auto & scenario : input["scenarios"]) {
    auto boundary = name == "servo_cleanup" ? servo_case(scenario) : linear_case(scenario);
    Json::Value entry;
    entry["scenario"] = scenario["name"]; entry["boundary"] = boundary;
    entry["sdk_events"] = state_bench::trace();
    for (const auto & e : entry["sdk_events"])
      need(e[0].asString().rfind("UNEXPECTED_", 0) != 0, "unexpected SDK branch");
    trace.append(entry);
    auto detail = counters(); detail["scenario"] = scenario["name"]; details.append(detail);
    elapsed += state_bench::elapsed_ns;
    sum.allocations += state_bench::counts.allocations; sum.sdk_calls += state_bench::counts.sdk_calls;
    sum.sdk_reads += state_bench::counts.sdk_reads; sum.threads += state_bench::counts.threads;
    sum.locks += state_bench::counts.locks;
    for (std::size_t i = 1; i < fake.stamps; ++i)
      intervals.append(Json::UInt64(fake.sends_ns[i] - fake.sends_ns[i - 1]));
  }
  result["elapsed_ns"] = Json::UInt64(elapsed);
  result["allocations"] = Json::UInt64(sum.allocations); result["sdk_calls"] = Json::UInt64(sum.sdk_calls);
  result["sdk_reads"] = Json::UInt64(sum.sdk_reads); result["threads"] = Json::UInt64(sum.threads);
  result["locks"] = Json::UInt64(sum.locks); result["send_intervals_ns"] = intervals;
  result["trace"] = trace; result["regions"] = details; result["not_applicable"] = Json::Value(Json::objectValue);
#ifndef STATE_BENCH_OBSERVER
  for (const char * key : {"allocations", "threads", "locks"}) result[key] = Json::Value();
#endif
  return result;
}
}

#ifdef STATE_BENCH_OBSERVER
void state_bench_prepare_observer();
#endif
int main(int argc, char ** argv)
{
  try {
    std::string name; fs::path input_path, output_path;
    bool calibration_only = false;
    for (int i = 1; i < argc; ++i) {
      const std::string option = argv[i];
      if (option == "--calibrate") calibration_only = true;
      else if (option == "--case" && i + 1 < argc) name = argv[++i];
      else if (option == "--input" && i + 1 < argc) input_path = fs::canonical(argv[++i]);
      else if (option == "--output" && i + 1 < argc) output_path = fs::absolute(argv[++i]);
      else throw std::runtime_error("invalid benchmark argument: " + option);
    }
    need(!output_path.empty(), "--output required");
    Json::Value calibration;
#ifdef STATE_BENCH_OBSERVER
    state_bench_prepare_observer(); calibration = calibrate();
#else
    need(!calibration_only, "calibration requires the observer executable");
#endif
    if (calibration_only) {write_json(output_path, calibration); return 0;}
    need(name == "servo_cleanup" || name == "linear_cycle", "unknown benchmark case");
    const auto input = read_json(input_path);
    const auto root = input_path.parent_path().parent_path().parent_path().parent_path();
    const fs::path self = fs::canonical("/proc/self/exe");
    Json::Value linkage;
    linkage["snapshot_root"] = root.string(); linkage["case"] = name;
    linkage["input_sha256"] = hash(input_path);
    linkage["runtime_sha256"] = hash(root / ".agents/state-refactor-20261020/d1/benchmark_runtime.json");
    linkage["build_receipt_sha256"] = hash(self.parent_path() / "state_refactor_benchmark.build.json");
    linkage["source_overlay_sha256"] = hash(self.parent_path() / "state_refactor_overlay/source-overlay.json");
    linkage["executable_sha256"] = hash(self);
    linkage["region_contract"] = "d1-production-decision-scopes-v1";
    Json::Value observer;
#ifndef STATE_BENCH_OBSERVER
    // Execute counting in a separately linked process BEFORE initializing raw
    // ROS. No inherited active node/socket/thread shares this isolated domain.
    const auto child = self.parent_path() / "state_refactor_benchmark_observer";
    const auto child_output = fs::path(output_path.string() + ".observer.json");
    std::array<std::string, 7> arguments{child.string(), "--case", name, "--input", input_path.string(), "--output", child_output.string()};
    std::array<char *, 8> pointers{};
    for (std::size_t i = 0; i < arguments.size(); ++i) pointers[i] = arguments[i].data();
    pid_t pid;
    need(posix_spawn(&pid, child.c_str(), nullptr, nullptr, pointers.data(), environ) == 0, "owned observer spawn failed");
    int status;
    need(waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0,
      "observer/calibration failed; raw run not started");
    observer = read_json(child_output);
    linkage["observer_json"] = child_output.string(); linkage["observer_sha256"] = hash(child_output);
#endif
    // This must reject absent/mismatched/domain66 metadata before ROS init.
    rclcpp::InitOptions options; options.set_domain_id(jaka::test::isolated_domain());
    rclcpp::init(0, nullptr, options);
    const auto overhead = hook_overhead();
    auto result = run(name, input);
    rclcpp::shutdown();
    result["linkage"] = linkage; result["empty_hook_overhead"] = overhead;
#ifdef STATE_BENCH_OBSERVER
    result["instrumentation"] = "observer"; result["calibration"] = calibration;
#else
    result["instrumentation"] = "raw";
    // Retain the complete raw result even if matched-work validation rejects
    // it below. Exit 2 still blocks use by the B0 comparison protocol.
    result["status"] = "INCONCLUSIVE_pending_full_trace_and_linkage_checks";
    write_json(output_path, result);
    need(result["trace"] == observer["trace"], "raw/observer full SDK order/facts/decision trace differs; INCONCLUSIVE");
    need(same_unsigned_count(result["sdk_calls"], observer["sdk_calls"]) &&
      same_unsigned_count(result["sdk_reads"], observer["sdk_reads"]),
      "raw/observer measured SDK counts differ; INCONCLUSIVE");
    auto identity = observer["linkage"];
    for (const char * key : {"snapshot_root", "case", "input_sha256", "runtime_sha256", "build_receipt_sha256", "source_overlay_sha256", "region_contract"})
      need(linkage[key] == identity[key], std::string("observer linkage differs: ") + key);
    // Raw elapsed is never replaced by observer elapsed. Actual observer counts
    // remain linked to the complete observer artifact and the matched work.
    for (const char * key : {"allocations", "threads", "locks"}) result[key] = observer[key];
    result["observer_executable_sha256"] = identity["executable_sha256"];
#endif
    result["status"] = "sample_collected_not_performance_acceptance";
    write_json(output_path, result); return 0;
  } catch (const std::exception & error) {
    std::cerr << "state_refactor_benchmark: " << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 2;
  }
}

// Guarded-position support is linked for Cartesian ABI completeness only.
// This historical benchmark does not create that server or acquire its owner;
// any accidental sensor/identity read must fail explicitly in this fixture.
errno_t JAKAZuRobot::get_tool_id(int *) { return -1; }
errno_t JAKAZuRobot::get_tool_data(int, CartesianPose *) { return -1; }
errno_t JAKAZuRobot::get_user_frame_id(int *) { return -1; }
errno_t JAKAZuRobot::get_ft_ctrl_frame(FTFrameType *) { return -1; }
errno_t JAKAZuRobot::get_torque_ref_point(int *) { return -1; }
errno_t JAKAZuRobot::get_torque_sensor_data(int, TorqSensorData *) { return -1; }
