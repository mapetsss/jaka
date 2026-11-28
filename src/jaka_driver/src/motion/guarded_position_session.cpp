#include "jaka_driver/guarded_position_session.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace jaka_driver
{
namespace
{
bool positive(double x)
{
  return std::isfinite(x) && x > 0;
}
template <class T> bool finite(const T &v)
{
  return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
}
int64_t ns(double s)
{
  return static_cast<int64_t>(std::min(s, 1e9) * 1e9);
}
double angle(double a, double b)
{
  return std::abs(std::remainder(a - b, 6.283185307179586));
}
} // namespace
GuardedPositionSession::GuardedPositionSession(std::atomic<ControlOwner> &o, std::function<int()> a,
                                               std::function<int64_t()> n)
    : owner_(o), abort_(std::move(a)), now_(std::move(n))
{
}
bool GuardedPositionSession::same_configuration(const Batch &b) const
{
  return b.host_id == origin_.host_id && b.boot_id == origin_.boot_id &&
         b.reader_instance_id == origin_.reader_instance_id &&
         b.feedback_source == origin_.feedback_source && b.tool_id == origin_.tool_id &&
         b.user_frame_id == origin_.user_frame_id && b.force_frame == origin_.force_frame &&
         b.torque_reference == origin_.torque_reference &&
         b.tool_tcp_mm_rad == origin_.tool_tcp_mm_rad;
}
bool GuardedPositionSession::at_origin(const Batch &b) const
{
  double sum = 0;
  for (size_t i = 0; i < 3; ++i)
    sum += std::pow((b.tcp_raw_mm_rad[i] - origin_.tcp_raw_mm_rad[i]) * .001, 2);
  if (std::sqrt(sum) > settings_.position_tolerance_m)
    return false;
  for (size_t i = 3; i < 6; ++i)
    if (angle(b.tcp_raw_mm_rad[i], origin_.tcp_raw_mm_rad[i]) > settings_.rotation_tolerance_rad)
      return false;
  return true;
}
bool GuardedPositionSession::low(const std::array<double, 6> &w) const
{
  const double force = std::hypot(std::hypot(w[0], w[1]), w[2]);
  const double torque = std::hypot(std::hypot(w[3], w[4]), w[5]);
  return force <= settings_.release_force_threshold && torque <= settings_.release_torque_threshold;
}
std::string GuardedPositionSession::physical_problem(const Batch &b, const std::array<double, 6> &w,
                                                     bool initial) const
{
  if (!b.valid || !b.mode_valid || b.force_enabled || !b.session_id.empty())
    return "position guard requires confirmed FT OFF and canonical batch";
  if (!b.tool_valid || !b.joints_valid || !b.robot_state_valid || !b.robot_motion_allowed)
    return "robot/tool/joint evidence unavailable or unsafe";
  if (!b.sensor_health_available || !b.sensor_healthy || b.sensor_error_code)
    return "sensor health unknown or bad";
  if (b.host_id.empty() || b.boot_id.empty() || b.reader_instance_id.empty() ||
      b.feedback_source != "state_sdk" || !b.batch_id)
    return "canonical source identity missing";
  if (!same_configuration(b) || b.user_frame_id != 0 || b.tool_id != settings_.expected_tool_id ||
      b.torque_reference != 1)
    return "frozen tool/TCP/user/frame/reader changed";
  const auto now = now_();
  if (b.start_monotonic_ns <= 0 || b.end_monotonic_ns < b.start_monotonic_ns ||
      b.end_monotonic_ns > now || now - b.start_monotonic_ns > ns(settings_.feedback_timeout_s))
    return "physical batch stale or invalid interval";
  if (!initial &&
      (b.batch_id <= last_.batch_id || b.start_monotonic_ns <= last_.start_monotonic_ns))
    return "physical batch not independently new";
  if (!initial && last_end_ &&
      b.start_monotonic_ns - last_end_ > ns(settings_.maximum_feedback_gap_s))
    return "feedback gap exceeded";
  const auto size = b.signal_names.size();
  if (!size || b.signal_error_codes.size() != size || b.signal_start_monotonic_ns.size() != size ||
      b.signal_end_monotonic_ns.size() != size)
    return "signal evidence incomplete";
  for (const char *required :
       {"mode", "get_tcp_position", "get_joint_position", "get_ft_ctrl_frame",
        "get_torque_ref_point", "get_torque_sensor_data", "get_tool_id", "get_tool_data",
        "get_user_frame_id", "get_robot_status_simple", "get_motion_status", "get_program_state",
        "is_in_drag_mode"})
    if (std::find(b.signal_names.begin(), b.signal_names.end(), required) == b.signal_names.end())
      return "required physical signal absent";
  for (size_t i = 0; i < size; ++i)
    if (b.signal_error_codes[i] || b.signal_start_monotonic_ns[i] < b.start_monotonic_ns ||
        b.signal_end_monotonic_ns[i] < b.signal_start_monotonic_ns[i] ||
        b.signal_end_monotonic_ns[i] > b.end_monotonic_ns)
      return "physical SDK signal failed";
  if (!finite(w) || !finite(b.compensated_wrench_raw) || !finite(b.tcp_raw_mm_rad) ||
      !finite(b.tool_tcp_mm_rad) || !finite(b.joint_position_rad))
    return "nonfinite physical evidence";
  for (size_t i = 0; i < 6; ++i)
  {
    if (std::abs(w[i]) > settings_.maximum_world_wrench[i] ||
        std::abs(b.compensated_wrench_raw[i]) > settings_.maximum_sensor_wrench[i])
      return "six-axis force/torque limit exceeded";
    if (std::abs(b.joint_position_rad[i] - origin_.joint_position_rad[i]) >
        settings_.maximum_joint_displacement_rad)
      return "joint displacement limit exceeded";
  }
  const double x = b.tcp_raw_mm_rad[0] * .001, y = b.tcp_raw_mm_rad[1] * .001,
               z = b.tcp_raw_mm_rad[2] * .001;
  const double ox = origin_.tcp_raw_mm_rad[0] * .001, oy = origin_.tcp_raw_mm_rad[1] * .001,
               oz = origin_.tcp_raw_mm_rad[2] * .001;
  if (std::hypot(x - ox, y - oy) > settings_.position_tolerance_m ||
      std::hypot(x - settings_.surface_position_m[0], y - settings_.surface_position_m[1]) >
          settings_.maximum_lateral_displacement_m)
    return "lateral path bound exceeded";
  if (oz - z > settings_.maximum_down_distance_m + settings_.position_tolerance_m ||
      z - oz > settings_.position_tolerance_m ||
      settings_.surface_position_m[2] - z > settings_.maximum_press_depth_m ||
      std::hypot(std::hypot(x - ox, y - oy), z - oz) >
          settings_.maximum_linear_displacement_m + settings_.position_tolerance_m)
    return "depth/travel bound exceeded";
  for (size_t i = 3; i < 6; ++i)
    if (angle(b.tcp_raw_mm_rad[i], origin_.tcp_raw_mm_rad[i]) > settings_.rotation_tolerance_rad)
      return "frozen orientation changed";
  return {};
}
GuardedPositionSession::Result GuardedPositionSession::fail(const std::string &m, bool latch)
{
  if (latch && active())
  {
    fault_ = m;
    motion_fault_ = true;
    stopped_ = false;
    low_since_ = 0;
    stop_requested_ = now_();
    abort_();
  }
  return {false, m};
}
GuardedPositionSession::Result GuardedPositionSession::start(const Service::Request &r,
                                                             const Batch &b,
                                                             const std::array<double, 6> &w)
{
  if (active())
    return {false, "position responsibility already retained"};
  if (r.guard_id.empty() || r.task_id.empty() || !r.revision || !r.mode_switch_confirmed ||
      !r.sensor_frame_confirmed || r.expected_tool_id < 0 || !positive(r.contact_threshold_n) ||
      !positive(r.target_force_n) || r.target_force_n <= r.contact_threshold_n ||
      (r.compressive_force_sign != 1 && r.compressive_force_sign != -1))
    return {false, "missing identity or commissioning confirmations"};
  for (double x :
       {r.maximum_press_depth_m, r.maximum_lateral_displacement_m, r.maximum_linear_displacement_m,
        r.maximum_joint_displacement_rad, r.timeout_s, r.feedback_timeout_s,
        r.maximum_feedback_gap_s, r.maximum_down_distance_m, r.down_speed_m_s,
        r.down_acceleration_m_s2, r.return_speed_m_s, r.return_acceleration_m_s2,
        r.position_tolerance_m, r.rotation_tolerance_rad, r.release_force_threshold,
        r.release_torque_threshold, r.release_confirmation_duration_s, r.release_timeout_s,
        r.minimum_release_clearance_m})
    if (!positive(x) || x > 1e9)
      return {false, "position protection bounds must be finite and positive"};
  if (!finite(r.surface_position_m) || !std::isfinite(r.surface_uncertainty_m) ||
      r.surface_uncertainty_m < 0 || r.surface_uncertainty_m >= r.minimum_release_clearance_m ||
      r.maximum_down_distance_m > r.maximum_linear_displacement_m ||
      r.position_tolerance_m >= r.maximum_down_distance_m ||
      r.release_confirmation_duration_s >= r.release_timeout_s)
    return {false, "inconsistent geometry or confirmation bounds"};
  if (r.target_force_n >= r.maximum_world_wrench[2])
    return {false, "target must remain below independent world-Z hard limit"};
  for (size_t i = 0; i < 6; ++i)
    if (!positive(r.maximum_sensor_wrench[i]) || !positive(r.maximum_world_wrench[i]))
      return {false, "both raw/world six-axis limits required"};
  settings_ = r;
  origin_ = b;
  last_ = Batch{};
  last_end_ = 0;
  // Supplied origin must be the earlier canonical observation from this same reader.
  if (r.origin.reader_instance_id != b.reader_instance_id || r.origin.host_id != b.host_id ||
      r.origin.boot_id != b.boot_id || r.origin.batch_id >= b.batch_id ||
      r.origin.start_monotonic_ns >= b.start_monotonic_ns ||
      r.origin.tool_tcp_mm_rad != b.tool_tcp_mm_rad || r.origin.tool_id != b.tool_id ||
      r.origin.force_frame != b.force_frame || r.origin.user_frame_id != b.user_frame_id ||
      r.origin.torque_reference != b.torque_reference ||
      r.origin.feedback_source != b.feedback_source || !r.origin.valid)
    return {false, "START origin is foreign, stale or not independent"};
  if (now_() - r.origin.start_monotonic_ns > ns(r.feedback_timeout_s))
    return {false, "START origin expired"};
  for (size_t i = 0; i < 3; ++i)
    if (std::abs(r.origin.tcp_raw_mm_rad[i] - b.tcp_raw_mm_rad[i]) * .001 > r.position_tolerance_m)
      return {false, "START moved since supplied origin"};
  for (size_t i = 3; i < 6; ++i)
    if (angle(r.origin.tcp_raw_mm_rad[i], b.tcp_raw_mm_rad[i]) > r.rotation_tolerance_rad)
      return {false, "START orientation moved since supplied origin"};
  const auto problem = physical_problem(b, w, true);
  if (!problem.empty())
    return {false, problem};
  if (!b.robot_idle || !low(w) || w[2] * r.compressive_force_sign > r.contact_threshold_n ||
      b.tcp_raw_mm_rad[2] * .001 - r.surface_position_m[2] <
          r.minimum_release_clearance_m + r.surface_uncertainty_m)
    return {false, "START requires measured stopped, unloaded and separated p0"};
  if (!try_acquire_control(owner_, ControlOwner::kGuardedPosition))
    return {false, "driver has another owner"};
  id_ = r.guard_id;
  completed_.clear();
  fault_.clear();
  motion_commands_.clear();
  history_.clear();
  upper_ = Batch{};
  lower_ = Batch{};
  contact_candidate_ = Witness{};
  target_candidate_ = Witness{};
  moving_ = false;
  stop_pending_ = false;
  motion_fault_ = false;
  stopped_ = true;
  started_ = now_();
  stop_requested_ = b.start_monotonic_ns - 1;
  recovery_started_ = 0;
  last_ = b;
  world_ = w;
  last_end_ = b.end_monotonic_ns;
  history_.push_back({b, w});
  low_since_ = b.start_monotonic_ns;
  return {true, "guarded position owner acquired; FT remains OFF"};
}
GuardedPositionSession::Result GuardedPositionSession::observe(const Batch &b,
                                                               const std::array<double, 6> &w)
{
  if (!active())
  {
    last_ = b;
    world_ = w;
    return {true, "idle canonical read"};
  }
  const auto problem = physical_problem(b, w, false);
  // Preserve actual invalid evidence; never replace it with the previous good batch.
  last_ = b;
  world_ = w;
  last_end_ = b.end_monotonic_ns;
  if (!problem.empty())
    return fail(problem);
  history_.push_back({b, w});
  if (history_.size() > 256)
    history_.pop_front();
  if (moving_ && purpose_ == 0)
  {
    const double force = w[2] * settings_.compressive_force_sign;
    if (!contact_candidate_.batch.batch_id && force > settings_.contact_threshold_n)
      contact_candidate_ = {b, w};
    if (contact_candidate_.batch.batch_id && !target_candidate_.batch.batch_id &&
        force >= settings_.target_force_n &&
        contact_candidate_.batch.tcp_raw_mm_rad[2] - b.tcp_raw_mm_rad[2] >
            settings_.position_tolerance_m * 1000)
      target_candidate_ = {b, w};
  }
  if (owner_.load() != ControlOwner::kGuardedPosition)
    return fail("guard owner lost");
  if (now_() - started_ > ns(settings_.timeout_s) &&
      (!recovery_started_ || now_() - recovery_started_ > ns(settings_.release_timeout_s)))
  {
    const std::string reason = recovery_started_ ? "guard recovery deadline exceeded"
                                                 : "guarded position deadline exceeded";
    // A valid observation remains readable for explicit recovery. The latched
    // deadline stops motion and rejects PRESS; it does not fabricate bad sensing.
    if (fault_ != reason)
      fail(reason);
  }
  stopped_ = b.robot_idle && (!stop_requested_ || b.start_monotonic_ns > stop_requested_);
  const bool ready = stopped_ && at_origin(b) && low(w);
  if (ready)
  {
    if (!low_since_)
      low_since_ = b.start_monotonic_ns;
  }
  else
    low_since_ = 0;
  return {true, fault_.empty() ? "fresh guarded observation"
                               : "fresh observation; original fault retained: " + fault_};
}
GuardedPositionSession::Result GuardedPositionSession::stop(const std::string &id)
{
  if (id != id_ || !active())
    return {false, "foreign position guard"};
  stop_requested_ = now_();
  stop_pending_ = true;
  stopped_ = false;
  low_since_ = 0;
  const int e = abort_();
  if (e)
    return fail("motion_abort failed=" + std::to_string(e));
  return {true, "stop submitted; independent physical confirmation required"};
}
GuardedPositionSession::Result
GuardedPositionSession::register_endpoint(const std::string &id, bool upper, const Batch &witness)
{
  if (id != id_ || !active() || !fault_.empty())
    return {false, "endpoint registration requires original unfaulted guard"};
  const auto found = std::find_if(history_.begin(), history_.end(),
                                  [&](const Witness &v) { return v.batch == witness; });
  if (found == history_.end() || !witness.valid || !same_configuration(witness) ||
      now_() - witness.start_monotonic_ns > ns(settings_.feedback_timeout_s))
    return {false, "endpoint witness is foreign, modified or expired"};
  const auto &candidate = upper ? contact_candidate_ : target_candidate_;
  if (!candidate.batch.batch_id || candidate.batch.batch_id > witness.batch_id ||
      now_() - candidate.batch.start_monotonic_ns > ns(settings_.feedback_timeout_s))
    return {false, "first qualifying endpoint witness unavailable or expired"};
  if (upper)
  {
    if (upper_.batch_id || lower_.batch_id)
      return {false, "upper endpoint already frozen"};
    upper_ = candidate.batch;
    upper_world_ = candidate.world;
  }
  else
  {
    if (!upper_.batch_id || lower_.batch_id || candidate.batch.batch_id <= upper_.batch_id ||
        upper_.tcp_raw_mm_rad[2] - candidate.batch.tcp_raw_mm_rad[2] <=
            settings_.position_tolerance_m * 1000)
      return {false, "lower requires independent measured descent reaching target"};
    lower_ = candidate.batch;
    lower_world_ = candidate.world;
  }
  return {true, upper ? "first contact upper endpoint notarized"
                      : "first target lower endpoint notarized"};
}
GuardedPositionSession::Result
GuardedPositionSession::begin_motion(const std::string &id, uint8_t purpose,
                                     const std::string &command,
                                     const std::array<double, 6> &target, double speed,
                                     double accel, double rapid, double tol, double rot)
{
  if (id != id_ || !active() || owner_.load() != ControlOwner::kGuardedPosition)
    return {false, "foreign position guard"};
  if (purpose > 2 || moving_ || !stopped_ || !last_.robot_idle || !last_.valid ||
      now_() - last_.start_monotonic_ns > ns(settings_.feedback_timeout_s))
    return {false, "guard needs independent fresh stop before LIN"};
  if (command.empty() || motion_commands_.count(command))
    return {false, "guarded LIN command missing or replayed"};
  if (!finite(target) || !positive(rapid) || rapid > 1 || !positive(speed) || !positive(accel) ||
      !positive(tol) || !positive(rot) || tol > settings_.position_tolerance_m * 1000 ||
      rot > settings_.rotation_tolerance_rad)
    return {false, "guarded LIN numeric bounds invalid"};
  if (!fault_.empty() && purpose != 2)
    return {false, "faulted guard cannot replay PRESS"};
  if (now_() - started_ > ns(settings_.timeout_s) && purpose == 0)
    return fail("PRESS deadline expired");
  const double ds = purpose ? settings_.return_speed_m_s : settings_.down_speed_m_s,
               da = purpose ? settings_.return_acceleration_m_s2 : settings_.down_acceleration_m_s2;
  // Frozen profile limits are effective SI values. The Cartesian Action applies
  // SDK programmed caps independently and compensates for the read rapid rate.
  if (speed * rapid * .001 > ds || accel * rapid * .001 > da)
    return {false, "guarded LIN exceeds frozen speed/acceleration"};
  for (size_t i = 0; i < 2; ++i)
    if (std::abs(target[i] - origin_.tcp_raw_mm_rad[i]) * .001 > settings_.position_tolerance_m)
      return {false, "guarded LIN must reverse original world-Z path"};
  for (size_t i = 3; i < 6; ++i)
    if (angle(target[i], origin_.tcp_raw_mm_rad[i]) > settings_.rotation_tolerance_rad)
      return {false, "guarded LIN changes frozen orientation"};
  if (purpose == 2)
  {
    if (recovery_started_ && now_() - recovery_started_ > ns(settings_.release_timeout_s))
      return {false, "original bounded recovery deadline expired"};
    if (std::abs(target[2] - origin_.tcp_raw_mm_rad[2]) * .001 > settings_.position_tolerance_m ||
        target[2] < last_.tcp_raw_mm_rad[2])
      return {false, "final release restricted to original p0"};
    if (!recovery_started_ && !fault_.empty())
      recovery_started_ = now_();
  }
  else if (purpose == 1)
  {
    if (!upper_.batch_id || !lower_.batch_id || target[2] < last_.tcp_raw_mm_rad[2] ||
        std::abs(target[2] - upper_.tcp_raw_mm_rad[2]) * .001 > settings_.position_tolerance_m)
      return {false, "return restricted to notarized upper contact endpoint"};
  }
  else
  {
    if (target[2] >= last_.tcp_raw_mm_rad[2] ||
        target[2] < origin_.tcp_raw_mm_rad[2] - settings_.maximum_down_distance_m * 1000 ||
        settings_.surface_position_m[2] - target[2] * .001 > settings_.maximum_press_depth_m)
      return {false, "down target violates frozen travel/depth"};
    if (lower_.batch_id &&
        (std::abs(target[2] - lower_.tcp_raw_mm_rad[2]) * .001 > settings_.position_tolerance_m ||
         std::abs(last_.tcp_raw_mm_rad[2] - upper_.tcp_raw_mm_rad[2]) * .001 >
             settings_.position_tolerance_m))
      return {false, "subsequent down stroke restricted to notarized lower endpoint"};
  }
  motion_commands_.insert(command);
  motion_fault_ = false;
  stop_pending_ = false;
  moving_ = true;
  stopped_ = false;
  purpose_ = purpose;
  low_since_ = 0;
  return {true, "bounded guarded LIN admitted"};
}
GuardedPositionSession::Result GuardedPositionSession::check_motion(const std::string &id,
                                                                    uint8_t purpose) const
{
  if (id != id_ || !active() || !moving_ || purpose != purpose_ ||
      owner_.load() != ControlOwner::kGuardedPosition || motion_fault_ || stop_pending_ ||
      (!fault_.empty() && purpose != 2) ||
      now_() - last_.start_monotonic_ns > ns(settings_.feedback_timeout_s))
    return {false, "guarded motion responsibility unsafe"};
  return {true, "guard active"};
}
GuardedPositionSession::Result GuardedPositionSession::end_motion(const std::string &id)
{
  if (id != id_ || !active())
    return {false, "foreign position guard"};
  if (!stopped_)
    return {false, "LIN physical stop is still pending; owner retained"};
  moving_ = false;
  return {true, "LIN stopped; position owner retained"};
}
GuardedPositionSession::Result GuardedPositionSession::invalidate(const std::string &m)
{
  return fail(m);
}
GuardedPositionSession::Result GuardedPositionSession::complete(const std::string &id,
                                                                const Batch &b,
                                                                const std::array<double, 6> &w)
{
  if (id != id_ || !active())
    return {false, "foreign position guard"};
  const auto observed = observe(b, w);
  if (!observed.success)
    return observed;
  if (moving_ || !stopped_ || !at_origin(b) || !low(w) || !low_since_ ||
      b.start_monotonic_ns - low_since_ < ns(settings_.release_confirmation_duration_s) ||
      !same_configuration(b))
    return {false,
            "COMPLETE requires fresh p0, low six-axis stable, FT OFF and unchanged configuration"};
  completed_ = id_;
  completed_at_ = b.start_monotonic_ns;
  id_.clear();
  fault_.clear();
  release_control(owner_, ControlOwner::kGuardedPosition);
  return {true, "guard completion measured and owner returned"};
}
void GuardedPositionSession::fill(Service::Response &r) const
{
  r.active = active();
  r.guard_id = id_;
  r.completed_guard_id = completed_;
  r.motion_active = moving_;
  r.motion_stopped =
      last_.robot_idle && last_.valid && !last_.force_enabled && (!active() || stopped_);
  r.completion_confirmed = !active() && !completed_.empty() &&
                           last_.start_monotonic_ns >= completed_at_ && last_.valid &&
                           last_.robot_idle && !last_.force_enabled && same_configuration(last_) &&
                           at_origin(last_) && low(world_);
  r.faulted = !fault_.empty();
  r.upper_registered = upper_.batch_id > 0;
  r.lower_registered = lower_.batch_id > 0;
  // Publish first crossings before registration too. A watchdog peak can fall
  // between client polls; current force cannot erase the earlier physical event.
  // The registered flags above describe the separate notarization transaction.
  r.upper_witness = r.upper_registered ? upper_ : contact_candidate_.batch;
  r.lower_witness = r.lower_registered ? lower_ : target_candidate_.batch;
  r.upper_world_wrench = r.upper_registered ? upper_world_ : contact_candidate_.world;
  r.lower_world_wrench = r.lower_registered ? lower_world_ : target_candidate_.world;
  r.configuration_unchanged = origin_.batch_id && same_configuration(last_);
  r.unloaded = last_.valid && low(world_);
  r.separated =
      last_.valid && last_.tcp_raw_mm_rad[2] * .001 - settings_.surface_position_m[2] >=
                         settings_.minimum_release_clearance_m + settings_.surface_uncertainty_m;
  r.read_batch = last_;
  r.world_wrench = world_;
}
} // namespace jaka_driver
