#include "manual/manual_session_state.hpp"
#include "manual/task_protocol_attempts.hpp"
#include "manual/manual_event_log.hpp"
#include <csignal>
#include <poll.h>
#include "massage_msgs/action/detail/execute_technique_task__traits.hpp"
#include "massage_msgs/srv/detail/get_technique_task_state__traits.hpp"
#include "manual/manual_segment_input.hpp"
#include "massage_task_client/press_hold_budget.hpp"
#include "massage_task_client/task_request_client.hpp"
#include "massage_msgs/current_technique_schedule.hpp"

#include <array>
#include <cctype>
#include <optional>
#include <algorithm>
#include <chrono>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{

using namespace std::chrono_literals;
using Action = massage_task_client::TaskRequestClient::Action;
using massage_task_client::manual::AttemptPhase;
using massage_task_client::manual::GoalContext;
using Segment = massage_msgs::msg::TechniqueSegment;
using massage_task_client::manual_input::parse_double;
using massage_task_client::manual_input::parse_uint64;
using massage_task_client::manual_input::parse_segment;
using massage_task_client::manual_input::parse_force_segment;
using massage_task_client::manual_input::parse_current_segment;

std::unique_ptr<manual_events::Journal> event_journal;
volatile std::sig_atomic_t interrupt_requested = 0;
bool interrupt_enabled = false;
using manual_events::value;
using manual_events::number;
void interrupt_handler(int) {interrupt_requested = 1;}
bool stop_requested()
{
  return (interrupt_enabled && interrupt_requested) || (event_journal && event_journal->failed());
}
void event(const char * name,
  std::initializer_list<std::pair<std::string, std::string>> fields = {})
{
  if (event_journal) event_journal->emit(name, fields);
}

struct Options
{
  massage_msgs::knead::Defaults knead_defaults;
  bool legacy_knead_overrides{false};
  std::string task_id{"manual_task"};
  std::uint64_t revision{1U};
  bool task_id_explicit{false};
  bool revision_explicit{false};
  std::vector<std::string> segment_specs;
  std::vector<std::string> current_segments;
  bool force_round_trip_press{false};
  std::uint8_t environment{Action::Goal::ENVIRONMENT_SIMULATION};
  bool contact{false};
  std::string force_profile, force_session, recovery_id;
  std::uint64_t force_profile_revision{0};
  std::vector<std::string> force_segments;
  bool execute{false};
  bool confirm_real_execution{false};
  bool dry_run{false};
  bool help{false};
  bool query_state{false};
  bool session{false};
  bool cancel_on_interrupt{false};
  std::string event_log;
  std::optional<double> cancel_after;
  std::size_t update_index{0U};
  bool has_update{false};
  std::string update_segment;
};

// 默认工作点无测量时戳；人工输入不能自动证明现场时效或接触成立。
void usage(const char * program)
{
  std::cout << "Usage: " << program << " [options]\n"
            << "  --cycle-segment ID,TECHNIQUE,X,Y,Z,CYCLES (repeatable)\n"
            << "  --current-segment ID,TECHNIQUE,X,Y,Z,FREQUENCY_PER_MIN,RUN_SECONDS,FORCE_N[,SIZE_MM] (repeatable)\n"
            << "     press has no size; push size=stroke_mm; knead size=radius_mm\n"
            << "     current: real --contact --dry-run; sending also needs --execute --confirm-real-execution\n"
            << "     force 0 selects server default; speed/radius remain mm/s and mm in the message\n"
            << "  --press-mode force-round-trip (required for current press; duration is per-cycle wall-clock budget)\n"
            << "  --knead-radius-mm R --knead-peak-speed-mm-s V --knead-ramp-s TAU\n"
            << "     defaults: 12.5 mm, 50 mm/s, first/last ramp each 0.2 s; one continuous N-circle action\n"
            << "     session startup defaults inherited by each line; line overrides affect only that request\n"
            << "  --task-id ID --revision N\n"
            << "  --environment simulation|real (default: simulation)\n"
            << "  --execute                 free-space execution in the selected environment\n"
            << "  --confirm-real-execution  required for real execution\n"
            << "  --cancel-after SECONDS    cancel an accepted Goal\n"
            << "  --update-index N --update-cycle-segment SPEC\n"
            << "  --contact --force-profile ID --force-profile-revision N\n"
            << "  --press-force-segment ID,X,Y,Z,FORCE_N,CYCLES,HOLD_SECONDS\n"
            << "  --recover-contact RECOVERY_ID --force-session ORIGINAL_SESSION\n"
            << "  --query-state             query the current task state\n"
            << "  --session                 reuse this node/client; one command per stdin line\n"
            << "  --cancel-on-interrupt      cancel the accepted task on SIGINT; retain UNKNOWN\n"
            << "  --event-log PATH           exclusive JSONL journal\n"
            << "  --dry-run                 validate and print without sending\n"
            << "  --help\n"
            << "TECHNIQUE is push, press, or knead. Press accepts optional seventh HOLD_SECONDS (0..5).\n";
}

std::string take_value(int & index, int argc, char ** argv)
{
  if (index + 1 >= argc)
    throw std::invalid_argument("missing option value");
  return argv[++index];
}

void validate_contact_options(const Options & options)
{
  if (options.force_round_trip_press && options.current_segments.empty())
    throw std::invalid_argument("press-mode applies only to current-segment requests");
  if (!options.contact)
  {
    if (!options.current_segments.empty())
      throw std::invalid_argument("current-segment requires --contact");
    if (!options.force_segments.empty())
      throw std::invalid_argument("press-force-segment requires --contact");
    if (!options.force_profile.empty())
      throw std::invalid_argument("force-profile requires --contact");
    if (options.force_profile_revision != 0)
      throw std::invalid_argument("force-profile-revision requires --contact");
    return;
  }
  if (!options.current_segments.empty())
  {
    if (options.environment != Action::Goal::ENVIRONMENT_REAL)
      throw std::invalid_argument("current-segment only supports real CONTACT mode; no simulation fallback");
    if (!options.segment_specs.empty() || !options.force_segments.empty())
      throw std::invalid_argument("current-segment cannot mix with cycle/press-force segments");
    if (!options.force_profile.empty() || options.force_profile_revision != 0U)
      throw std::invalid_argument("force-profile options are unused for current; use the server's configured current profile");
    if (options.legacy_knead_overrides)
      throw std::invalid_argument("legacy knead default options are unused for current; use current-segment fields");
    if (options.has_update || options.query_state)
      throw std::invalid_argument("current CLI does not accept legacy update/query options with a task");
    if (!options.execute && !options.dry_run)
      throw std::invalid_argument("current requires --execute with CONTACT mode; use --dry-run for an unconfirmed local draft");
    return;
  }
  if (options.force_profile.empty() || options.force_profile_revision == 0)
    throw std::invalid_argument("contact requires profile id/revision");
  if (options.has_update)
    throw std::invalid_argument("contact does not support update");
  if (!options.segment_specs.empty())
    throw std::invalid_argument("contact requires no geometric segments");
  if (options.force_segments.size() != 1)
    throw std::invalid_argument("contact requires exactly one press-force-segment");
  if (options.query_state)
    throw std::invalid_argument("query-state cannot be combined with contact");
}

void validate_recovery_options(const Options & options)
{
  if (options.recovery_id.empty())
  {
    if (!options.force_session.empty())
      throw std::invalid_argument("force-session requires recover-contact");
    return;
  }
  if (!options.execute || !options.confirm_real_execution)
    throw std::invalid_argument("recover-contact requires confirmed real execution");
  if (!options.task_id_explicit)
    throw std::invalid_argument("recover-contact requires explicit original --task-id");
  if (!options.revision_explicit)
    throw std::invalid_argument("recover-contact requires explicit original --revision");
  if (options.force_session.empty())
    throw std::invalid_argument("recover-contact requires original force-session");
  if (options.cancel_after)
    throw std::invalid_argument("recover-contact does not accept cancel-after");
  if (options.has_update)
    throw std::invalid_argument("recover-contact does not accept update");
  if (options.contact)
    throw std::invalid_argument("recover-contact cannot be combined with contact task");
  if (!options.segment_specs.empty() || !options.current_segments.empty())
    throw std::invalid_argument("recover-contact cannot be combined with segments");
  if (options.query_state)
    throw std::invalid_argument("recover-contact cannot be combined with query-state");
}

void validate_interrupt_policy(const Options &options)
{
  if(options.cancel_on_interrupt && !options.recovery_id.empty())
    throw std::invalid_argument("cancel-on-interrupt is not supported for explicit recovery; start a separate recovery session without this flag");
}

Options parse_options(int argc, char ** argv,
  std::uint8_t default_environment = Action::Goal::ENVIRONMENT_SIMULATION,
  massage_msgs::knead::Defaults knead_defaults = {})
{
  Options options;
  options.environment = default_environment;
  options.knead_defaults = knead_defaults;
  for (int index = 1; index < argc; ++index)
  {
    const std::string argument = argv[index];
    if (argument == "--help")
    {
      options.help = true;
      return options;
    }
    else if (argument == "--knead-radius-mm")
    {
      options.legacy_knead_overrides = true;
      options.knead_defaults.radius_m = parse_double(take_value(index, argc, argv), "knead radius mm") / 1000.0;
    }
    else if (argument == "--knead-peak-speed-mm-s")
    {
      options.legacy_knead_overrides = true;
      options.knead_defaults.peak_speed_m_s = parse_double(take_value(index, argc, argv), "knead peak mm/s") / 1000.0;
    }
    else if (argument == "--knead-ramp-s")
    {
      options.legacy_knead_overrides = true;
      options.knead_defaults.ramp_duration_s = parse_double(take_value(index, argc, argv), "knead ramp s");
    }
    else if (argument == "--task-id")
    {
      options.task_id = take_value(index, argc, argv);
      options.task_id_explicit = true;
    }
    else if (argument == "--revision")
    {
      options.revision = parse_uint64(take_value(index, argc, argv), "revision");
      options.revision_explicit = true;
    }
    else if (argument == "--segment")
    {
      // 旧整段重复与段内周期的运动边界不同，必须由调用方显式迁移。
      throw std::invalid_argument(
              "--segment has been retired; use --cycle-segment ID,TECHNIQUE,X,Y,Z,CYCLES; "
              "whole-segment repetitions are not converted automatically");
    }
    else if (argument == "--cycle-segment")
    {
      options.segment_specs.push_back(take_value(index, argc, argv));
    }
    else if (argument == "--current-segment")
    {
      options.current_segments.push_back(take_value(index, argc, argv));
    }
    else if (argument == "--press-mode")
    {
      if (take_value(index, argc, argv) != "force-round-trip")
        throw std::invalid_argument("press-mode must be force-round-trip");
      options.force_round_trip_press = true;
    }
    else if (argument == "--contact")
    {
      options.contact = true;
    }
    else if (argument == "--force-profile")
    {
      options.force_profile = take_value(index, argc, argv);
    }
    else if (argument == "--force-profile-revision")
    {
      options.force_profile_revision = parse_uint64(take_value(index, argc, argv), "profile revision");
    }
    else if (argument == "--press-force-segment")
    {
      options.force_segments.push_back(take_value(index, argc, argv));
    }
    else if (argument == "--recover-contact")
    {
      options.recovery_id = take_value(index, argc, argv);
    }
    else if (argument == "--force-session")
    {
      options.force_session = take_value(index, argc, argv);
    }
    else if (argument == "--environment")
    {
      const auto value = take_value(index, argc, argv);
      if (value == "simulation")
      {
        options.environment = Action::Goal::ENVIRONMENT_SIMULATION;
      }
      else if (value == "real")
      {
        options.environment = Action::Goal::ENVIRONMENT_REAL;
      }
      else
      {
        throw std::invalid_argument("environment must be simulation or real");
      }
    }
    else if (argument == "--execute")
    {
      options.execute = true;
    }
    else if (argument == "--confirm-real-execution")
    {
      options.confirm_real_execution = true;
    }
    else if (argument == "--cancel-after")
    {
      options.cancel_after = parse_double(take_value(index, argc, argv), "cancel-after");
    }
    else if (argument == "--update-index")
    {
      const auto value = parse_uint64(take_value(index, argc, argv), "update-index");
      if (value > std::numeric_limits<std::uint32_t>::max())
      {
        throw std::invalid_argument("update-index exceeds the message field range");
      }
      options.update_index = static_cast<std::size_t>(value);
      options.has_update = true;
    }
    else if (argument == "--update-segment")
    {
      throw std::invalid_argument(
              "--update-segment has been retired; use --update-cycle-segment; "
              "whole-segment repetitions are not converted automatically");
    }
    else if (argument == "--update-cycle-segment")
    {
      if (!options.update_segment.empty())
        throw std::invalid_argument("only one update segment is allowed");
      options.update_segment = take_value(index, argc, argv);
      options.has_update = true;
    }
    else if (argument == "--query-state")
    {
      options.query_state = true;
    }
    else if (argument == "--session")
    {
      options.session = true;
    }
    else if (argument == "--cancel-on-interrupt")
    {
      options.cancel_on_interrupt = true;
    }
    else if (argument == "--event-log")
    {
      options.event_log = take_value(index, argc, argv);
      if (options.event_log.empty()) throw std::invalid_argument("event-log path is empty");
    }
    else if (argument == "--dry-run")
    {
      options.dry_run = true;
    }
    else
    {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  // Validate first/last-circle ramp bounds without assuming this request has one circle.
  // Every actual segment is then checked with its own N, including N=1 overlap rejection.
  (void)massage_msgs::knead::make_profile(options.knead_defaults.radius_m,
    options.knead_defaults.peak_speed_m_s, options.knead_defaults.ramp_duration_s, 2U);
  validate_contact_options(options);
  validate_recovery_options(options);
  if (options.revision == 0U)
    throw std::invalid_argument("revision must be positive");
  if (options.cancel_after && (!std::isfinite(*options.cancel_after) || *options.cancel_after < 0.0 || *options.cancel_after > 86400.0))
    throw std::invalid_argument("cancel-after must be finite and within 0..86400 seconds");
  if (options.query_state && (!options.segment_specs.empty() || !options.current_segments.empty() || options.execute))
  {
    throw std::invalid_argument("query-state cannot be combined with a Goal");
  }
  if (options.query_state && options.dry_run)
  {
    throw std::invalid_argument("query-state cannot be combined with --dry-run");
  }
  if (options.query_state && options.has_update)
  {
    throw std::invalid_argument("query-state cannot be combined with an update");
  }
  if (options.has_update && options.update_segment.empty())
  {
    throw std::invalid_argument("update-segment is required with update options");
  }
  if (options.cancel_after.has_value() && !options.execute)
  {
    throw std::invalid_argument("cancel-after requires --execute");
  }
  if (options.environment == Action::Goal::ENVIRONMENT_REAL && options.execute &&
    !options.confirm_real_execution)
  {
    throw std::invalid_argument("real execution requires --confirm-real-execution");
  }
  if (options.confirm_real_execution &&
    (options.environment != Action::Goal::ENVIRONMENT_REAL || !options.execute))
  {
    throw std::invalid_argument("--confirm-real-execution requires real --execute");
  }
  validate_interrupt_policy(options);
  return options;
}

void require_ros_environment(std::uint8_t environment)
{
  const char * domain_value = std::getenv("ROS_DOMAIN_ID");
  const char * localhost_value = std::getenv("ROS_LOCALHOST_ONLY");
  if (domain_value == nullptr)
  {
    throw std::runtime_error("ROS_DOMAIN_ID must be set explicitly");
  }
  const auto domain = parse_uint64(domain_value, "ROS_DOMAIN_ID");
  if (environment == Action::Goal::ENVIRONMENT_REAL)
  {
    if (domain != 66U ||
      localhost_value == nullptr || std::string(localhost_value) != "0")
    {
      throw std::runtime_error("real requests require ROS_DOMAIN_ID=66 and ROS_LOCALHOST_ONLY=0");
    }
  }
  else if (domain == 0U || domain == 66U || domain > 232U ||
    localhost_value == nullptr || std::string(localhost_value) != "1")
  {
    throw std::runtime_error(
            "simulation requests require an explicit non-66 ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1");
  }
}

void require_task_endpoints(const rclcpp::Node::SharedPtr & node, std::uint8_t environment,
  std::chrono::milliseconds timeout = 3s, bool recovery = false)
{
  const auto graph = node->get_node_graph_interface();
  const std::string expected_owner = environment == Action::Goal::ENVIRONMENT_REAL ?
    "technique_task_real_node" : "technique_task_sim_node";
  std::vector<std::string> endpoints{
    "/massage_task/execute_technique_task/_action/send_goal",
    "/massage_task/execute_technique_task/_action/get_result",
    "/massage_task/execute_technique_task/_action/cancel_goal",
    "/massage_task/update_technique_task",
    "/massage_task/get_technique_task_state",
  };
  if (recovery)
  {
    for (const auto & suffix : {"send_goal", "get_result", "cancel_goal"})
      endpoints.push_back(std::string("/massage_task/recover_press_contact/_action/") + suffix);
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    if (!rclcpp::ok())
      throw std::runtime_error("ROS shutdown during endpoint discovery");
    std::string missing_endpoint;
    const auto nodes = graph->get_node_names_and_namespaces();
    for (const auto & endpoint : endpoints)
    {
      std::vector<std::pair<std::string, std::string> > owners;
      for (const auto & [name, name_space] : nodes)
      {
        const auto services = graph->get_service_names_and_types_by_node(name, name_space);
        if (services.find(endpoint) != services.end())
          owners.emplace_back(name, name_space);
      }
      if (owners.empty())
      {
        missing_endpoint = endpoint;
        continue;
      }
      if (owners.size() != 1U || owners.front() !=
        std::make_pair(expected_owner, std::string("/")))
      {
        std::ostringstream detail;
        detail << "task endpoint is duplicated or owned by another node: " << endpoint
               << " expected=/" << expected_owner << " owners=";
        for (const auto & owner : owners)
          detail << owner.second << owner.first << ',';
        throw std::runtime_error(detail.str());
      }
    }
    if (missing_endpoint.empty())
      return;
    if (std::chrono::steady_clock::now() >= deadline)
    {
      throw std::runtime_error("task endpoint is missing: " + missing_endpoint);
    }
    std::this_thread::sleep_for(50ms);
  }
}

void print_goal_profiles(const Action::Goal & goal)
{
  for (const auto & segment : goal.segments)
  {
    std::ostringstream profile;
    profile << std::fixed << std::setprecision(3)
            << "profile segment=" << segment.segment_id;
    if (segment.current.enabled)
    {
      const char *technique = segment.technique == Segment::TECHNIQUE_PUSH ? "push" :
          segment.technique == Segment::TECHNIQUE_PRESS ? "press" : "knead";
      profile << " technique=current_" << technique
              << " force=" << segment.current.force_n << "N";
      if (segment.current.force_n == 0.0)
        profile << "(configured_default)";
      if (massage_msgs::current_technique::cadence_requested(
          segment.current.frequency_per_min, segment.current.run_duration_s))
        profile << " frequency=" << segment.current.frequency_per_min << "/min"
                << " run_duration=" << segment.current.run_duration_s << "s"
                << " radius=" << segment.current.radius_mm << "mm"
                << " stroke=" << segment.current.stroke_mm << "mm";
      else
        profile << (segment.technique == Segment::TECHNIQUE_PRESS ? " cycle_wall_budget=" : " duration=") << segment.current.duration_s << "s"
              << " speed=" << segment.current.speed_mm_s << "mm/s"
              << " radius=" << segment.current.radius_mm << "mm";
    }
    else if (segment.technique == Segment::TECHNIQUE_PUSH)
    {
      profile << " technique=push length=" << segment.push_length * 1000.0
              << "mm speed=" << segment.push_speed * 1000.0
              << "mm/s max=" << segment.push_maximum_speed * 1000.0 << "mm/s";
    }
    else if (segment.technique == Segment::TECHNIQUE_PRESS && segment.press_force.enabled)
    {
      profile << " technique=force_press profile=" << segment.press_force.profile_id << '@' << segment.press_force.profile_revision
              << " target=" << segment.press_force.target_normal_force << "N";
    }
    else if (segment.technique == Segment::TECHNIQUE_PRESS)
    {
      profile << " technique=press stroke=" << segment.press_stroke * 1000.0
              << "mm speed=" << std::acos(-1.0) * segment.press_stroke /
        segment.press_cycle_duration * 1000.0
              << "mm/s max=" << segment.press_maximum_speed * 1000.0 << "mm/s";
    }
    else if (segment.technique == Segment::TECHNIQUE_KNEAD)
    {
      const auto knead = massage_msgs::knead::make_profile(segment.knead_radius,
        segment.knead_peak_speed_m_s, segment.knead_ramp_duration_s,
        segment.knead_cycles, segment.knead_maximum_speed);
      profile << " technique=knead radius=" << segment.knead_radius * 1000.0
              << "mm peak=" << segment.knead_peak_speed_m_s * 1000.0
              << "mm/s ramp=" << segment.knead_ramp_duration_s
              << "s total_distance=" << knead.total_distance_m * 1000.0
              << "mm total_duration=" << knead.total_duration_s << "s"
              << " max=" << segment.knead_maximum_speed * 1000.0 << "mm/s"
              << " profile_version=" << unsigned(segment.knead_profile_version)
              << " action=continuous_" << segment.knead_cycles << "_circles"
              << " ramps=first_start,last_end";
      for (std::uint32_t circle = 1U; circle < segment.knead_cycles; ++circle) {
        const auto t = knead.time_at_distance(circle * knead.circumference_m);
        profile << " circle_" << circle << "_pass=" << t << "s@"
                << knead.speed(t) * 1000.0 << "mm/s";
      }
    }
    const auto current_cycles = massage_msgs::current_technique::cadence_requested(
        segment.current.frequency_per_min, segment.current.run_duration_s) ?
        massage_msgs::current_technique::schedule(segment.current.frequency_per_min,
            segment.current.run_duration_s).cycles : segment.current.cycles;
    const auto cycles = segment.current.enabled ? current_cycles :
      segment.technique == Segment::TECHNIQUE_PUSH ?
      segment.push_cycles : segment.technique == Segment::TECHNIQUE_PRESS ?
      segment.press_cycles : segment.knead_cycles;
    profile << " repetitions=" << segment.repetitions
            << " cycles=" << cycles
            << " total_cycles=" << cycles;
    if (segment.technique == Segment::TECHNIQUE_PRESS && !segment.current.enabled)
      profile << " hold=" << segment.press_hold_duration << "s total_hold="
              << segment.press_cycles * segment.press_hold_duration
              << "s nominal_duration=" << segment.press_cycles *
        (segment.press_cycle_duration + segment.press_hold_duration) << "s";
    std::cout << profile.str() << '\n';
  }
}

// Machine-readable values come from the same frozen request and shared profile as the CLI.
// The demo runner consumes this block instead of reimplementing envelope formulas.
void print_dry_run_knead_profiles(const Action::Goal & goal)
{
  std::ostringstream out;
  out << std::setprecision(17) << '[';
  bool first = true;
  for (const auto & segment : goal.segments) {
    if (segment.current.enabled || segment.technique != Segment::TECHNIQUE_KNEAD) continue;
    const auto profile = massage_msgs::knead::make_profile(segment.knead_radius,
      segment.knead_peak_speed_m_s, segment.knead_ramp_duration_s,
      segment.knead_cycles, segment.knead_maximum_speed);
    if (!first) out << ',';
    first = false;
    out << "{\"segment_id\":" << value(segment.segment_id)
        << ",\"profile_version\":" << unsigned(segment.knead_profile_version)
        << ",\"cycles\":" << profile.cycles
        << ",\"radius_m\":" << profile.radius_m
        << ",\"peak_speed_m_s\":" << profile.peak_speed_m_s
        << ",\"ramp_duration_s\":" << profile.ramp_duration_s
        << ",\"circumference_m\":" << profile.circumference_m
        << ",\"total_distance_m\":" << profile.total_distance_m
        << ",\"total_duration_s\":" << profile.total_duration_s
        << ",\"circle_passages\":[";
    for (std::uint32_t circle = 1U; circle < profile.cycles; ++circle) {
      if (circle > 1U) out << ',';
      const auto t = profile.time_at_distance(circle * profile.circumference_m);
      out << "{\"circle\":" << circle << ",\"time_s\":" << t
          << ",\"speed_m_s\":" << profile.speed(t) << '}';
    }
    out << "]}";
  }
  out << ']';
  std::cout << "DRY_RUN_KNEAD_PROFILES_BEGIN\n" << out.str()
            << "\nDRY_RUN_KNEAD_PROFILES_END\n";
}

template<typename Future>
bool wait_future(
  rclcpp::executors::SingleThreadedExecutor & executor,
  Future & future,
  std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (future.wait_for(0ms) != std::future_status::ready) {
    if (!rclcpp::ok())
      throw std::runtime_error("ROS shutdown while waiting; outcome UNKNOWN");
    executor.spin_some();
    if (std::chrono::steady_clock::now() >= deadline)
      return false;
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

void print_feedback(const Action::Feedback & feedback)
{
  event("feedback", {{"phase", number(feedback.phase)},
    {"segment", value(feedback.current_segment_id)},
    {"ros_message_yaml", value(rosidl_generator_traits::to_yaml(feedback))}});
  std::cout << "feedback phase=" << static_cast<unsigned>(feedback.phase)
            << " segment=" << feedback.current_segment_id
            << " index=" << feedback.current_segment_index
            << " completed=" << feedback.completed_segments
            << " cycles=" << feedback.completed_cycles << "/" << feedback.total_cycles
            << " cycle_known=" << std::boolalpha << feedback.cycle_progress_known
            << " contact_stage=" << static_cast<unsigned>(feedback.contact.stage)
            << " force_session=" << feedback.contact.session_id
            << " normal_force=" << feedback.contact.normal_force
            << " effective_hold=" << feedback.contact.effective_hold_duration
            << " hold_wall=" << feedback.contact.hold_wall_duration
            << " force_age=" << feedback.contact.wrench_age
            << " tcp_age=" << feedback.contact.tcp_age << " mode_age=" << feedback.contact.mode_age
            << " message=" << feedback.message << '\n';
}

// 一个常驻入口只持有一个节点、请求库和 executor，不创建执行器或 SDK 会话。
struct Runtime
{
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<massage_task_client::TaskRequestClient> client;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::uint8_t environment;
  massage_task_client::manual::SessionState state;
  std::optional<GoalContext> goal;

  void poll_late()
  {
    executor->spin_some();
    if (!goal || !goal->late_pending()) return;
    auto & context = *goal;
    if (context.acceptance_pending() &&
      context.acceptance_future().wait_for(0s) == std::future_status::ready)
    {
      context.consume_acceptance();
      if (context.handle()) {
        const auto uuid = context.handle()->get_goal_id();
        event("late_goal_accepted", {{"goal_uuid", value(rclcpp_action::to_string(uuid))},
          {"original_task_id", value(context.identity().task_id)},
          {"original_revision", number(context.identity().revision)}});
        event("cancel_requested", {{"goal_uuid", value(rclcpp_action::to_string(uuid))}});
        context.cancel.prepare_send(uuid, massage_task_client::manual::ProtocolClock::now() + 15s);
        context.cancel.bind_future(client->async_cancel_goal(context.handle()));
        context.attach_result(client->async_get_result(context.handle()));
      } else event("late_goal_rejected");
    }
    if (context.cancel.ready()) {
      const auto response = context.cancel.consume();
      event("late_cancel_response", {{"ros_message_yaml", value(rosidl_generator_traits::to_yaml(*response))}});
    }
    if (context.result_ready()) {
      const auto wrapped = context.consume_result();
      if (wrapped.result) event("late_result", {{"ros_message_yaml", value(rosidl_generator_traits::to_yaml(*wrapped.result))},
          {"original_task_id", value(context.identity().task_id)},
          {"original_revision", number(context.identity().revision)}});
    }
    // Diagnostic replies never call a state-settlement method or replace goal.
  }

  explicit Runtime(std::uint8_t value) : environment(value)
  {
    require_ros_environment(environment);
    int argc = 0;
    if (!rclcpp::ok())
      rclcpp::init(argc, nullptr, rclcpp::InitOptions(),
        interrupt_enabled ? rclcpp::SignalHandlerOptions::None : rclcpp::SignalHandlerOptions::All);
    node = std::make_shared<rclcpp::Node>("manual_task_client");
    massage_task_client::TaskRequestClient::Config config;
    config.expected_environment = environment;
    client = std::make_unique<massage_task_client::TaskRequestClient>(node, config);
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
  }
};

void prepare_goal_channel(Runtime & runtime)
{
  const auto started = std::chrono::steady_clock::now();
  const auto deadline = started + 5s;
  for (unsigned attempt = 1U; attempt <= 3U &&
    std::chrono::steady_clock::now() < deadline; ++attempt)
  {
    const auto remaining_budget = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    require_task_endpoints(runtime.node, runtime.environment, std::min(3000ms, remaining_budget));
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (remaining <= 0ms)
      break;
    auto future = runtime.client->async_probe_goal_channel(runtime.environment);
    if (wait_future(*runtime.executor, future, std::min(1200ms, remaining)))
    {
      if (future.get())
      {
        runtime.client->invalidate_goal_channel();
        throw std::runtime_error("communication probe was accepted: protocol violation");
      }
      std::cout << "channel ready=true probe_attempts=" << attempt
                << " elapsed_ms=" << std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count()
                << " unanswered_probes=" << runtime.client->goal_channel_diagnostics().unanswered_probes
                << '\n';
      return;
    }
    runtime.client->invalidate_goal_channel();
    std::cout << "channel probe_reply_timeout attempt=" << attempt
              << " (only the side-effect-free probe may be retried)\n";
  }
  throw std::runtime_error("Goal channel preparation timed out; no task Goal sent");
}

massage_task_client::TaskRequestClient::Recovery::Goal make_recovery_goal(const Options & options)
{
  massage_task_client::TaskRequestClient::Recovery::Goal goal;
  goal.recovery_id = options.recovery_id;
  goal.task_id = options.task_id;
  goal.expected_revision = options.revision;
  goal.force_session_id = options.force_session;
  goal.execute = options.execute;
  goal.parameters_confirmed = options.confirm_real_execution;
  return goal;
}

int run_recovery(const Options & options, Runtime & runtime,
  const massage_task_client::TaskRequestClient::Recovery::Goal & goal)
{
  runtime.state.require_recovery(goal);
  auto & client = *runtime.client;
  auto & executor = *runtime.executor;
  require_task_endpoints(runtime.node, options.environment, 3s, true);
  if (!client.wait_for_recovery_server())
    throw std::runtime_error("recovery server missing");
  auto probe = client.async_probe_recovery_channel();
  if (!wait_future(executor, probe, 3s))
  {
    client.invalidate_recovery_channel();
    throw std::runtime_error("recovery probe timed out; no recovery sent");
  }
  if (probe.get())
  {
    client.invalidate_recovery_channel();
    throw std::runtime_error("recovery probe accepted: protocol violation; no recovery sent");
  }
  require_task_endpoints(runtime.node, options.environment, 3s, true);
  // 拒绝回复只恢复发送前的客户端状态；已接受请求必须依据完整恢复终态判断。
  const auto previous_state = runtime.state;
  runtime.state.begin_recovery_wait();
  auto sent = client.async_recover_contact(goal, [](const auto & feedback) {
        std::cout << "recovery stage=" << static_cast<unsigned>(feedback.contact.stage)
                  << " session=" << feedback.contact.session_id
                  << " force=" << feedback.contact.normal_force << "N gap="
                  << -feedback.contact.normal_displacement << "m message=" << feedback.message << '\n';
      });
  if (!wait_future(executor, sent, 10s))
    throw std::runtime_error("recovery acceptance UNKNOWN; never resend");
  const auto handle = sent.get();
  if (!handle)
  {
    runtime.state.restore_after_rejected_recovery(previous_state);
    std::cout << "recovery rejected task=" << goal.task_id << " revision=" << goal.expected_revision
              << " session=" << goal.force_session_id << '\n';
    return 3;
  }
  std::cout << "recovery_uuid=" << rclcpp_action::to_string(handle->get_goal_id()) << '\n';
  auto result = client.async_recovery_result(handle);
  if (!wait_future(executor, result, 120s))
    throw std::runtime_error("recovery result UNKNOWN; never resend");
  const auto wrapped = result.get();
  if (!wrapped.result)
    throw std::runtime_error("recovery empty result UNKNOWN");
  runtime.state.observe_recovery_result(wrapped, goal);
  std::cout << "recovery code=" << static_cast<int>(wrapped.code)
            << " success=" << std::boolalpha << wrapped.result->success
            << " required=" << wrapped.result->recovery_required
            << " stop_confirmed=" << wrapped.result->stop_confirmed
            << " recovery_confirmed=" << wrapped.result->recovery_confirmed
            << " separated=" << wrapped.result->contact.separated
            << " unloaded=" << wrapped.result->contact.unloaded
            << " configuration_restored=" << wrapped.result->contact.configuration_restored
            << " message=" << wrapped.result->message << '\n';
  return !runtime.state.unknown() && !runtime.state.recovery_required() ? 0 : 4;
}

int query_state(const Options & options, Runtime & runtime)
{
  auto & client = *runtime.client;
  if (!client.wait_for_servers())
    throw std::runtime_error("task services are not ready");
  require_task_endpoints(runtime.node, options.environment);
  auto request = std::make_shared<massage_task_client::TaskRequestClient::StateService::Request>();
  request->task_id = options.task_id;
  std::int64_t request_id;
  auto future = client.async_get_state(request, &request_id);
  try
  {
    if (!wait_future(*runtime.executor, future, 10s))
      throw std::runtime_error("state query timed out: task=" + options.task_id);
  } catch (...)
  {
    client.discard_state_request(request_id);
    throw;
  }
  const auto response = future.get();
  if (!response)
    throw std::runtime_error("state query response is empty");
  std::cout << "state active=" << std::boolalpha << response->active
            << " force_session=" << response->contact.session_id
            << " contact_stage=" << static_cast<unsigned>(response->contact.stage)
            << " profile=" << response->contact.profile_id << '@' << response->contact.profile_revision
            << " phase=" << static_cast<unsigned>(response->phase)
            << " task=" << response->task_id << " revision=" << response->task_revision
            << " segment=" << response->current_segment_id
            << " cycles=" << response->completed_cycles << "/" << response->total_cycles
            << " cycle_known=" << response->cycle_progress_known
            << " stop_confirmed=" << response->stop_confirmed
            << " recovery_confirmed=" << response->recovery_confirmed
            << " separated=" << response->contact.separated
            << " configuration_restored=" << response->contact.configuration_restored
            << " message=" << response->message << '\n';
  event("state", {{"active", value(response->active)},
    {"response_task_id", value(response->task_id)}, {"phase", number(response->phase)},
    {"stop_confirmed", value(response->stop_confirmed)},
    {"recovery_confirmed", value(response->recovery_confirmed)},
    {"ros_message_yaml", value(rosidl_generator_traits::to_yaml(*response))}});
  // 只读查询不改变会话状态，即使返回 active=false 也不能解除 UNKNOWN。
  return 0;
}

// One GoalContext owns acceptance/result and independent update/cancel attempts.
class TaskResultWait
{
public:
  using Client = massage_task_client::TaskRequestClient;
  using Clock = std::chrono::steady_clock;
  TaskResultWait(const Options & options, Runtime & runtime, GoalContext & context,
    std::shared_ptr<Client::UpdateService::Request> update,
    std::shared_ptr<std::atomic_bool> running, std::chrono::seconds timeout,
    std::function<void(const char *)> timing)
    : options_(options), runtime_(runtime), context_(context),
    update_(std::move(update)), running_(std::move(running)), timing_(std::move(timing))
  {
    context_.set_result_deadline(Clock::now() + timeout);
    if (options.cancel_after)
      context_.cancel.schedule(Clock::now() +
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(*options.cancel_after)));
  }
  ~TaskResultWait()
  {
    if (context_.update.pending()) {
      context_.mark_communication_anomaly(); runtime_.state.mark_unknown();
      try {runtime_.client->discard_update_request(context_.update.request_id());}
      catch (...) {context_.mark_communication_anomaly(); runtime_.state.mark_unknown();}
      context_.update.discard_future();
    }
    if (context_.cancel.pending()) context_.retain_late_diagnostics();
  }
  bool update_accepted() const {return !options_.has_update || context_.update.accepted();}
  bool cancel_rejected() const {return context_.cancel.rejected();}
  bool communication_anomaly() const {return context_.communication_anomaly();}
  void request_stop()
  {
    if (context_.cancel.phase() == AttemptPhase::NotStarted) send_cancel(Clock::now());
  }
  void run()
  {
    try {
      while (true) {
        if (!rclcpp::ok()) throw std::runtime_error("ROS shutdown while task active; outcome UNKNOWN");
        runtime_.executor->spin_some();
        const auto now = Clock::now();
        const bool terminal = context_.result_ready();
        if (!terminal) {
          start_cancel_if_due(now);
          start_update_if_ready(now);
        }
        poll_update(now);
        poll_cancel(now);
        if (terminal && !context_.update.waiting() && !context_.cancel.waiting()) break;
        if (!terminal && context_.result_expired(now))
          throw std::runtime_error("task result timed out; inspect server state before another Goal");
        std::this_thread::sleep_for(5ms);
      }
      if (options_.has_update && context_.update.phase() == AttemptPhase::NotStarted)
        std::cout << "update accepted=false message=任务未进入可更新窗口或已开始取消\n";
    } catch (...) {
      context_.mark_communication_anomaly();
      runtime_.state.mark_unknown();
      throw;
    }
  }
private:
  void send_cancel(Clock::time_point now)
  {
    const auto uuid = context_.handle()->get_goal_id();
    event("cancel_requested", {{"goal_uuid", value(rclcpp_action::to_string(uuid))}});
    timing_("cancel_send");
    context_.cancel.prepare_send(uuid, now + 15s);
    context_.cancel.bind_future(runtime_.client->async_cancel_goal(context_.handle()));
  }
  void start_cancel_if_due(Clock::time_point now)
  {
    if (context_.cancel.phase() != AttemptPhase::NotStarted) return;
    if (stop_requested() || context_.cancel.due(now)) send_cancel(now);
  }
  void start_update_if_ready(Clock::time_point now)
  {
    if (!options_.has_update) return;
    if (context_.update.phase() != AttemptPhase::NotStarted) return;
    if (context_.cancel.phase() != AttemptPhase::NotStarted) return;
    if (options_.execute && !running_->load()) return;
    context_.update.prepare_send(now + 15s);
    std::int64_t request_id;
    auto future = runtime_.client->async_update(update_, &request_id);
    context_.update.bind_future(std::move(future), request_id);
  }
  void poll_update(Clock::time_point now)
  {
    if (!context_.update.waiting()) return;
    if (!context_.update.ready()) {
      if (!context_.update.expire(now)) return;
      runtime_.client->discard_update_request(context_.update.request_id());
      context_.update.discard_future();
      report_anomaly("UPDATE", "task update timed out");
      return;
    }
    const auto response = context_.update.consume();
    std::cout << "update accepted=" << std::boolalpha << response->accepted
              << " revision=" << response->applied_revision << " message=" << response->message << '\n';
  }
  void poll_cancel(Clock::time_point now)
  {
    if (!context_.cancel.waiting()) return;
    if (!context_.cancel.ready()) {
      if (!context_.cancel.expire(now)) return;
      context_.retain_late_diagnostics();
      report_anomaly("CANCEL", "cancel timed out");
      return;
    }
    const auto response = context_.cancel.consume();
    const bool matches = context_.cancel.matched_goal();
    const bool accepted = context_.cancel.accepted();
    std::cout << "cancel accepted=" << std::boolalpha << accepted
              << " return_code=" << static_cast<unsigned>(response->return_code)
              << " matched_goal=" << matches << " goal_uuid="
              << rclcpp_action::to_string(context_.cancel.request_id()) << '\n';
    event("cancel_response", {{"accepted", value(accepted)},
      {"return_code", number(response->return_code)}, {"matched_goal", value(matches)},
      {"ros_message_yaml", value(rosidl_generator_traits::to_yaml(*response))}});
  }
  void report_anomaly(const char * stage, const char * message)
  {
    event("error", {{"stage", value(stage)}, {"message", value(message)}, {"state_unknown", value(true)}});
    context_.mark_communication_anomaly();
    runtime_.state.mark_unknown();
    std::cerr << "task=" << options_.task_id << " stage=" << stage
              << ' ' << message << "; outcome UNKNOWN\n";
  }
  const Options & options_;
  Runtime & runtime_;
  GoalContext & context_;
  std::shared_ptr<Client::UpdateService::Request> update_;
  std::shared_ptr<std::atomic_bool> running_;
  std::function<void(const char *)> timing_;
};

void wait_goal_acceptance(const Options & options, Runtime & runtime, GoalContext & context)
{
  while (context.acceptance_future().wait_for(0ms) != std::future_status::ready) {
    if (!rclcpp::ok()) {
      context.mark_communication_anomaly(); runtime.state.mark_unknown();
      throw std::runtime_error("ROS shutdown while waiting; outcome UNKNOWN");
    }
    runtime.executor->spin_some();
    if (std::chrono::steady_clock::now() >= context.acceptance_deadline()) {
      context.mark_communication_anomaly(); runtime.state.mark_unknown();
      if (options.cancel_on_interrupt) context.retain_late_diagnostics();
      throw std::runtime_error("Goal acceptance timed out; task state UNKNOWN; inspect state, never resend");
    }
    std::this_thread::sleep_for(5ms);
  }
  context.consume_acceptance();
}

// 一次业务请求先准备通道，再等待接受、处理更新/取消，最后判断终态。
int execute_task(const Options & options, Runtime & runtime, const Action::Goal & goal,
  const std::shared_ptr<massage_task_client::TaskRequestClient::UpdateService::Request> & update_request)
{
  auto & node = runtime.node;
  auto & client = *runtime.client;
  runtime.state.require_new_task();
  if (stop_requested()) throw std::runtime_error("interrupted or event journal failed; no task sent");

  const auto validation = massage_task_client::TaskRequestClient::validate_goal(
    goal, node->get_clock().get());
  std::cout << validation.message() << '\n';
  if (!validation.valid)
  {
    return 2;
  }
  const auto timing_started = std::chrono::steady_clock::now();
  const auto timing_event = [&](const char * event) {
    const auto now = std::chrono::steady_clock::now();
    ::event("timing", {{"stage", value(event)}, {"steady_ns", number(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count())}});
    std::cout << "CLIENT TIMING: task=" << goal.task_id << " event=" << event
              << " steady_ns=" << std::chrono::duration_cast<std::chrono::nanoseconds>(
      now.time_since_epoch()).count()
              << " elapsed_ms=" << std::chrono::duration<double, std::milli>(
      now - timing_started).count() << '\n' << std::flush;
  };
  timing_event("discovery_begin");
  if (!client.wait_for_servers())
    throw std::runtime_error("task endpoints are not ready");
  require_task_endpoints(node, options.environment);
  timing_event("discovery_ready");
  timing_event("channel_prepare_begin");
  prepare_goal_channel(runtime);
  // 通信准备后重新核对端点所有者；发送接口会再次校验工作点时效。
  require_task_endpoints(node, options.environment);
  timing_event("channel_ready");

  const double extra_hold = massage_task_client::press_hold_budget(goal.segments) +
    (update_request ? massage_task_client::press_hold_budget(update_request->replacement_segments) : 0.0);
  const auto base_timeout = options.environment == Action::Goal::ENVIRONMENT_REAL ? 900s : 300s;
  const long double extra_seconds = std::ceil(static_cast<long double>(extra_hold));
  if (!std::isfinite(extra_hold) || extra_seconds >
      static_cast<long double>(std::numeric_limits<std::int64_t>::max()) - base_timeout.count())
    throw std::invalid_argument("requested active duration exceeds the representable result-wait budget");
  const auto result_timeout = base_timeout +
    std::chrono::seconds(static_cast<std::int64_t>(extra_seconds));

  // 常驻会话会在超时后继续存活；迟到反馈只能捕获拥有生命周期的状态。
  auto running = std::make_shared<std::atomic_bool>(false);
  timing_event("goal_send");
  if (stop_requested()) throw std::runtime_error("interrupted before Goal; no task sent");
  event("goal_request", {{"ros_message_yaml", value(rosidl_generator_traits::to_yaml(goal))}});
  if (stop_requested()) throw std::runtime_error("event journal failed before Goal; no task sent");
  runtime.state.begin_task_wait();
  runtime.goal.emplace(goal.task_id, goal.revision);
  auto & context = *runtime.goal;
  context.begin_acceptance(client.async_send_goal(
    goal,
    [running](const std::shared_ptr<const Action::Feedback> & feedback) {
      running->store(feedback->phase == 4U || running->load());
      print_feedback(*feedback);
    }), std::chrono::steady_clock::now() + 15s);
  wait_goal_acceptance(options, runtime, context);
  const auto & goal_handle = context.handle();
  if (!goal_handle)
  {
    runtime.state.observe_goal_rejected();
    event("goal_rejected");
    throw std::runtime_error("Goal was rejected");
  }
  event("goal_accepted", {{"goal_uuid", value(rclcpp_action::to_string(goal_handle->get_goal_id()))}});
  std::cout << "goal_uuid=" << rclcpp_action::to_string(goal_handle->get_goal_id()) << '\n';
  timing_event("goal_accepted");
  context.attach_result(client.async_get_result(goal_handle));
  TaskResultWait wait(options, runtime, context, update_request,
    running, result_timeout, timing_event);
  try {
    wait.run();
  } catch (...) {
    if (options.cancel_on_interrupt) {
      context.retain_late_diagnostics();
      wait.request_stop();
    }
    throw;
  }
  const bool update_accepted = wait.update_accepted();
  const auto wrapped = context.consume_result();
  timing_event("result_received");
  if (!wrapped.result)
    throw std::runtime_error("task result is empty");
  std::cout << "result code=" << static_cast<int>(wrapped.code)
            << " success=" << std::boolalpha << wrapped.result->success
            << " phase=" << static_cast<unsigned>(wrapped.result->final_phase)
            << " completed_cycles=" << wrapped.result->completed_cycles
            << " planned_cycles=" << wrapped.result->planned_cycles
            << " stop_confirmed=" << wrapped.result->stop_confirmed
            << " recovery_confirmed=" << wrapped.result->recovery_confirmed
            << " recovery_required=" << wrapped.result->recovery_required
            << " message=" << wrapped.result->message << '\n';
  event("result", {{"result_code", number(static_cast<int>(wrapped.code))},
    {"success", value(wrapped.result->success)}, {"phase", number(wrapped.result->final_phase)},
    {"completed_cycles", number(wrapped.result->completed_cycles)},
    {"planned_cycles", number(wrapped.result->planned_cycles)},
    {"stop_confirmed", value(wrapped.result->stop_confirmed)},
    {"recovery_confirmed", value(wrapped.result->recovery_confirmed)},
    {"recovery_required", value(wrapped.result->recovery_required)},
    {"goal_uuid", value(rclcpp_action::to_string(goal_handle->get_goal_id()))},
    {"ros_message_yaml", value(rosidl_generator_traits::to_yaml(*wrapped.result))}});
  const bool succeeded = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
    wrapped.result->success;
  runtime.state.observe_task_result(wrapped);
  if (options.cancel_on_interrupt && !wrapped.result->recovery_required &&
    (!wrapped.result->stop_confirmed || !wrapped.result->recovery_confirmed))
    runtime.state.mark_unknown();
  // 超时后的迟到终态只能用于诊断，不能消除本次通信异常。
  if (wait.communication_anomaly() || (event_journal && event_journal->failed()))
    runtime.state.mark_unknown();
  if (wait.communication_anomaly())
    return 2;
  if (runtime.state.unknown())
    return 2;
  if (!succeeded || runtime.state.recovery_required())
    return 3;
  if (wait.cancel_rejected())
    return 5;
  return update_accepted ? 0 : 4;
}

int run(const Options & options, std::unique_ptr<Runtime> & runtime)
{
  if (!options.recovery_id.empty())
  {
    const auto goal = make_recovery_goal(options);
    const auto validation = massage_task_client::TaskRequestClient::validate_recovery(goal);
    if (!validation.valid)
      throw std::invalid_argument(validation.message());
    if (options.dry_run)
    {
      std::cout << "recovery identity validated; offline dry-run; server identity not checked\n";
      return 0;
    }
    require_ros_environment(options.environment);
    if (!runtime)
      runtime = std::make_unique<Runtime>(options.environment);
    try
    {
      return run_recovery(options, *runtime, goal);
    } catch (const std::exception & error)
    {
      throw std::runtime_error("task=" + goal.task_id + " revision=" + std::to_string(goal.expected_revision) +
              " recovery=" + goal.recovery_id + " session=" + goal.force_session_id + " stage=RECOVERY: " + error.what());
    }
  }
  if (!options.query_state && options.segment_specs.empty() && options.force_segments.empty() &&
      options.current_segments.empty())
  {
    throw std::invalid_argument("at least one --cycle-segment is required");
  }

  Action::Goal goal;
  std::shared_ptr<massage_task_client::TaskRequestClient::UpdateService::Request> update_request;
  if (!options.query_state)
  {
    goal.task_id = options.task_id;
    goal.revision = options.revision;
    goal.environment = options.environment;
    goal.execution_mode = !options.current_segments.empty() ? Action::Goal::EXECUTION_COMPLIANT_CONTACT :
      options.execute ? (options.contact ? Action::Goal::EXECUTION_COMPLIANT_CONTACT :
        Action::Goal::EXECUTION_FREE_SPACE) : Action::Goal::EXECUTION_PLAN_ONLY;
    goal.execute = options.execute;
    goal.parameters_confirmed = options.confirm_real_execution;
    for (const auto & specification : options.segment_specs)
    {
      goal.segments.push_back(parse_segment(specification, options.knead_defaults));
    }
    for (const auto & specification : options.force_segments)
      goal.segments.push_back(parse_force_segment(specification, options.force_profile, options.force_profile_revision));
    for (const auto &specification : options.current_segments)
    {
      auto segment = parse_current_segment(specification);
      if (segment.technique == Segment::TECHNIQUE_PRESS &&
          segment.current.frequency_per_min == 0.0 && segment.current.run_duration_s == 0.0)
      {
        if (!options.force_round_trip_press)
          throw std::invalid_argument("current press requires --press-mode force-round-trip; duration_s is a round-trip wall-clock budget, not legacy hold time");
        segment.current.press_mode = massage_msgs::msg::CurrentTechniqueParameters::PRESS_FORCE_ROUND_TRIP;
      }
      goal.segments.push_back(std::move(segment));
    }
    const auto offline_validation = massage_task_client::TaskRequestClient::validate_goal(goal, nullptr,
        options.dry_run && !options.current_segments.empty());
    if (options.has_update)
    {
      update_request = std::make_shared<
        massage_task_client::TaskRequestClient::UpdateService::Request>();
      update_request->task_id = options.task_id;
      update_request->expected_revision = options.revision;
      update_request->first_replaced_segment = static_cast<std::uint32_t>(options.update_index);
      update_request->replacement_segments.push_back(parse_segment(options.update_segment, options.knead_defaults));
      const auto update_validation =
        massage_task_client::TaskRequestClient::validate_update(*update_request);
      if (!update_validation.valid)
        throw std::invalid_argument(update_validation.message());
    }
    if (offline_validation.valid)
      print_goal_profiles(goal);
    if (options.dry_run)
    {
      std::cout << "DRY_RUN_GOAL_BEGIN\n" << massage_msgs::action::to_yaml(goal)
                << "DRY_RUN_GOAL_END\n";
      if (offline_validation.valid) print_dry_run_knead_profiles(goal);
      if (update_request) std::cout << "DRY_RUN_UPDATE_BEGIN\n"
        << massage_msgs::srv::to_yaml(*update_request) << "DRY_RUN_UPDATE_END\n";
      std::cout << offline_validation.message() << " (offline dry-run; no ROS endpoints checked)\n";
      return offline_validation.valid ? 0 : 2;
    }
    if (!offline_validation.valid)
      throw std::invalid_argument(offline_validation.message());
  }

  require_ros_environment(options.environment);
  if (!runtime)
    runtime = std::make_unique<Runtime>(options.environment);
  if (runtime->environment != options.environment)
  {
    throw std::invalid_argument("session environment cannot change");
  }
  if (options.query_state)
    return query_state(options, *runtime);

  try
  {
    return execute_task(options, *runtime, goal, update_request);
  } catch (const std::exception & error)
  {
    throw std::runtime_error("task=" + goal.task_id + " revision=" + std::to_string(goal.revision) +
            " stage=TASK: " + error.what());
  }
}

bool session_line(Runtime & runtime, const Options & options, std::string & line)
{
  if (!options.cancel_on_interrupt) return bool(std::getline(std::cin, line));
  line.clear();
  while (rclcpp::ok()) {
    runtime.poll_late();
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int ready = ::poll(&input, 1, 50);
    if (ready < 0 && errno != EINTR) throw std::runtime_error("session input poll failed");
    if (ready <= 0) continue;
    char c;
    const auto count = ::read(STDIN_FILENO, &c, 1);
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) {
      if (!runtime.state.unknown() && !runtime.state.recovery_required()) return false;
      std::this_thread::sleep_for(50ms);
      continue;
    }
    if (c == '\n') return true;
    line += c;
  }
  return false;
}

void print_session_status(Runtime & runtime, int exit_code)
{
    const auto diagnostics = runtime.client->goal_channel_diagnostics();
    std::cout << "session command_exit=" << exit_code
              << " state_unknown=" << std::boolalpha << runtime.state.unknown()
              << " recovery_required=" << runtime.state.recovery_required()
              << " recovery_unanswered_probes=" << runtime.client->recovery_channel_diagnostics().unanswered_probes
              << " unanswered_probes=" << diagnostics.unanswered_probes
              << " probes_started=" << diagnostics.probes_started
              << " probe_replies=" << diagnostics.probe_replies
              << " probe_limit_rejections=" << diagnostics.probe_limit_rejections
              << '\n' << std::flush;
}

int run_session(const Options & options, std::unique_ptr<Runtime> & runtime)
{
  const auto reject_option = [](bool provided, const char * option) {
    if (provided)
      throw std::invalid_argument(std::string("--session startup accepts environment and knead defaults; ") +
              option + " belongs on a command line inside the session");
  };
  reject_option(options.contact, "contact");
  reject_option(options.force_round_trip_press, "press-mode");
  reject_option(!options.force_segments.empty(), "press-force-segment");
  reject_option(!options.current_segments.empty(), "current-segment");
  reject_option(!options.recovery_id.empty(), "recover-contact");
  reject_option(!options.force_session.empty(), "force-session");
  reject_option(!options.force_profile.empty() || options.force_profile_revision != 0, "force-profile");
  reject_option(!options.segment_specs.empty(), "segment");
  reject_option(options.query_state, "query-state");
  reject_option(options.execute, "execute");
  reject_option(options.has_update, "update");
  reject_option(options.dry_run, "dry-run");
  reject_option(options.confirm_real_execution, "confirm-real-execution");
  reject_option(options.task_id_explicit, "task-id");
  reject_option(options.revision_explicit, "revision");
  reject_option(options.cancel_after.has_value(), "cancel-after");
  runtime = std::make_unique<Runtime>(options.environment);
  std::cout << "session ready (one command per line; help / quit; environment fixed)\n" << std::flush;
  event("session_ready");
  std::uint64_t command_id = 0;
  std::string line;
  int last_code = 0;
  while (rclcpp::ok() && session_line(*runtime, options, line)) {
    if (line == "quit") {
      if (options.cancel_on_interrupt && (runtime->state.unknown() || runtime->state.recovery_required())) {
        event("quit_refused", {{"state_unknown", value(runtime->state.unknown())},
          {"recovery_required", value(runtime->state.recovery_required())}});
        continue;
      }
      break;
    }
    if (line == "help")
    {
      usage("manual_task_client");
      continue;
    }
    if (line.empty())
      continue;
    ++command_id;
    event("command_started", {{"command_id", number(command_id)}, {"command", value(line)}});
    std::istringstream input(line);
    std::vector<std::string> arguments{"manual_task_client"};
    std::string word;
    while (input >> std::quoted(word)) arguments.push_back(word);
    std::vector<char *> argv;
    for (auto & value : arguments)
      argv.push_back(value.data());
    try
    {
      auto request = parse_options(static_cast<int>(argv.size()), argv.data(), options.environment, options.knead_defaults);
      if (!request.event_log.empty() || request.cancel_on_interrupt)
        throw std::invalid_argument("event-log/cancel-on-interrupt belong on session startup");
      request.cancel_on_interrupt = options.cancel_on_interrupt;
      validate_interrupt_policy(request);
      if (event_journal) event_journal->context(request.task_id, request.revision);
      if (request.session)
        throw std::invalid_argument("nested --session is not allowed");
      if (request.environment != options.environment)
      {
        throw std::invalid_argument("session environment cannot change");
      }
      if (request.help)
      {
        usage("manual_task_client");
        last_code = 0;
      }
      else
        last_code = run(request, runtime);
    } catch (const std::exception & error)
    {
      event("error", {{"message", value(error.what())}, {"command_id", number(command_id)},
        {"state_unknown", value(runtime->state.unknown())}});
      std::cerr << "manual_task_client: " << error.what() << '\n';
      last_code = 2;
    }
    event("command_complete", {{"command_id", number(command_id)}, {"exit_code", number(last_code)},
      {"state_unknown", value(runtime->state.unknown())},
      {"recovery_required", value(runtime->state.recovery_required())}});
    print_session_status(*runtime, last_code);
  }
  return last_code;
}

}  // 匿名命名空间

#ifndef MASSAGE_TASK_CLIENT_EMBEDDED_ENTRYPOINT
int main(int argc, char ** argv)
{
  try
  {
    std::unique_ptr<Runtime> runtime;
    const auto options = parse_options(argc, argv);
    if (options.help)
    {
      usage(argv[0]);
      return 0;
    }
    interrupt_enabled = options.cancel_on_interrupt;
    if (interrupt_enabled) {
      struct sigaction action{};
      action.sa_handler = interrupt_handler;
      sigemptyset(&action.sa_mask);
      action.sa_flags = SA_RESTART;
      if (sigaction(SIGINT, &action, nullptr) != 0) throw std::runtime_error("cannot install SIGINT handler");
    }
    if (!options.event_log.empty()) event_journal = std::make_unique<manual_events::Journal>(options.event_log);
    if (event_journal) event_journal->context(options.task_id, options.revision);
    const auto code = options.session ? run_session(options, runtime) : run(options, runtime);
    if (rclcpp::ok())
      rclcpp::shutdown();
    return code;
  } catch (const std::exception & exception)
  {
    event("error", {{"message", value(exception.what())}});
    std::cerr << "manual_task_client: " << exception.what() << '\n';
    if (rclcpp::ok())
      rclcpp::shutdown();
    return 2;
  }
}

#endif  // MASSAGE_TASK_CLIENT_EMBEDDED_ENTRYPOINT
