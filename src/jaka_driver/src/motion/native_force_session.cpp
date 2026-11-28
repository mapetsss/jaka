#include "jaka_driver/native_force_session.hpp"

#include <cmath>
#include <utility>

namespace jaka_driver
{
namespace
{
bool same_config(const NativeForceConfig &a, const NativeForceConfig &b)
{
  if (a.frame != b.frame || a.axes != b.axes)
    return false;
  for (std::size_t i = 0; i < 6; ++i)
  {
    for (const auto &pair :
         {std::pair{a.damping[i], b.damping[i]}, std::pair{a.rebound[i], b.rebound[i]},
          std::pair{a.target[i], b.target[i]}})
    {
      if (!std::isfinite(pair.second) || std::abs(pair.first - pair.second) > 1e-6)
        return false;
    }
  }
  return true;
}
} // namespace

NativeForceSession::NativeForceSession(std::atomic<ControlOwner> &owner, NativeForceCalls calls,
                                       std::function<Clock::time_point()> now)
    : owner_(owner), calls_(std::move(calls)), now_(std::move(now))
{
}

NativeForceResult NativeForceSession::validate(const NativeForceConfig &c)
{
  if (c.commissioning && !c.require_release_confirmation)
    return {false,-2,"commissioning requires the strict recovery lease"};
  if (c.require_release_confirmation)
  {
    const auto &b = c.release;
    if (c.frame != 1 || !c.axes[2] || c.target[2] == 0)
      return {false, -2, "strict press requires a world Z force target"};
    for (double x : b.maximum_world_wrench)
      if (!std::isfinite(x) || x <= 0)
        return {false, -2, "strict world wrench limits required"};
    for (double x : b.surface_mm)
      if (!std::isfinite(x))
        return {false, -2, "invalid release surface"};
    for (double x : {b.clearance_mm, b.depth_mm, b.lateral_mm, b.distance_mm, b.speed_mm_s,
                     b.acceleration_mm_s2, b.force_threshold, b.torque_threshold, b.confirmation_s,
                     b.timeout_s, b.feedback_timeout_s})
      if (!std::isfinite(x) || x <= 0)
        return {false, -2, "invalid strict release bounds"};
    if (!std::isfinite(b.uncertainty_mm) || b.uncertainty_mm < 0 ||
        b.clearance_mm <= b.uncertainty_mm || b.confirmation_s >= b.timeout_s ||
        (b.compressive_sign != 1 && b.compressive_sign != -1))
      return {false, -2, "inconsistent strict release bounds"};
  }
  if (c.frame != 0 && c.frame != 1)
    return {false, -2, "force frame must be tool or world"};
  bool enabled = false;
  int enabled_count = 0;
  for (std::size_t i = 0; i < 6; ++i)
  {
    enabled |= c.axes[i];
    enabled_count += c.axes[i] ? 1 : 0;
    if (i >= 3 && c.axes[i])
      return {false, -2, "first-stage force control supports one translation axis"};
    if (!std::isfinite(c.damping[i]) || c.damping[i] < 0 || !std::isfinite(c.rebound[i]) ||
        c.rebound[i] < 0 || !std::isfinite(c.target[i]) || (c.axes[i] && c.damping[i] <= 0) ||
        (!c.axes[i] && c.target[i] != 0))
      return {false, -2, "invalid native force axis configuration"};
  }
  return enabled && enabled_count == 1
             ? NativeForceResult{true, 0, "valid"}
             : NativeForceResult{false, -2, "at least one force axis is required"};
}

bool NativeForceSession::owns(const std::string &id) const
{
  return !id.empty() && id == id_ && owner_.load() == ControlOwner::kNativeForceControl;
}

NativeForceResult NativeForceSession::fault(int code, const std::string &message)
{
  // Writes: closed window and latched fault only. In particular, preserve the
  // original owner/id, worker progress, controller and physical evidence.
  close_window();
  motion_.fault_latched = true;
  return {false, code ? code : -2, message};
}

void NativeForceSession::initialize_lease(const std::string &id, const NativeForceConfig &config)
{
  // Writes: identity/configs, closed window, motion/controller reset, inactive
  // release and invalid physical proofs. Generation/readbacks/history survive.
  id_ = id;
  config_ = config;
  initial_config_ = config;
  close_window();
  motion_ = {};
  controller_ = {};
  release_.active = false;
  release_.observation.valid = false;
  release_.observation.unloaded = false;
  release_.observation.separated = false;
  // Keep the last physical snapshot as history; valid=false prevents reuse
  // until observe_release receives a new sample for this lease.
}

NativeForceResult NativeForceSession::configure_only(const std::string &id,
                                                     const NativeForceConfig &config)
{
  const auto validation = validate(config);
  if (!validation.success)
    return validation;
  if (id.empty())
    return {false, -2, "force session id is required"};
  if (!id_.empty() || owner_.load() != ControlOwner::kIdle)
    return {false, -2, "control is already owned"};
  bool enabled = false;
  int ret = calls_.read_enabled(enabled);
  if (ret || enabled)
    return {false, ret ? ret : -2, "initial force mode is unknown or already enabled"};
  bool stopped = false;
  ret = calls_.read_stopped(stopped);
  if (ret || !stopped)
    return {false, ret ? ret : -2, "initial motion is not confirmed stopped"};
  if (!try_acquire_control(owner_, ControlOwner::kNativeForceControl))
    return {false, -2, "control was acquired by another backend"};

  initialize_lease(id, config);
  ret = calls_.configure(config);
  if (ret)
    return fault(ret, "native force configuration failed; lease retained for cleanup");
  NativeForceConfig actual;
  ret = calls_.read_config(actual);
  if (ret || !same_config(config, actual))
    return fault(ret, "native force configuration readback mismatch");
  ret = calls_.restore ? calls_.restore() : 0;
  if (ret)
    return fault(ret, "native force configuration restore failed; lease retained for cleanup");
  ret = calls_.read_enabled(enabled);
  if (ret || enabled)
    return fault(ret, "force mode changed during configure-only preflight");

  finish_configure_only();
  return {true, 0,
          "native force configuration readback and restore verified without enabling force"};
}

NativeForceResult NativeForceSession::start(const std::string &id, const NativeForceConfig &config)
{
  const auto validation = validate(config);
  if (!validation.success)
    return validation;
  if (id.empty())
    return {false, -2, "force session id is required"};
  if (!id_.empty() || owner_.load() != ControlOwner::kIdle)
    return {false, -2, "control is already owned"};
  bool enabled = false;
  int ret = calls_.read_enabled(enabled);
  if (ret || enabled)
    return {false, ret ? ret : -2, "initial force mode is unknown or already enabled"};
  bool stopped = false;
  ret = calls_.read_stopped(stopped);
  if (ret || !stopped)
    return {false, ret ? ret : -2, "initial motion is not confirmed stopped"};
  if (!try_acquire_control(owner_, ControlOwner::kNativeForceControl))
    return {false, -2, "control was acquired by another backend"};
  initialize_lease(id, config);
  ret = calls_.configure(config);
  if (ret)
    return fault(ret, "native force configuration failed; lease retained for cleanup");
  NativeForceConfig actual;
  ret = calls_.read_config(actual);
  if (ret || !same_config(config, actual))
    return fault(ret, "native force configuration readback mismatch");
  // A failing enable request may have reached the controller. Retain ownership
  // even on an error; only stop plus disabled readback can release it.
  ret = calls_.enable(true);
  if (ret)
    return fault(ret, "native force enable failed; controller state may have changed");
  ret = calls_.read_enabled(enabled);
  if (ret || !enabled)
    return fault(ret, "native force enable readback failed");
  return {true, 0, "native force enabled; contact force is not yet verified"};
}

NativeForceResult NativeForceSession::update_damping(const std::string &id, int axis, double value)
{
  if (damping_context_.window)
    return {false, -2, "bounded damping window owns parameter updates"};
  if (!can_continue(id) || axis < 0 || axis >= 3 || !config_.axes[axis] || !calls_.update_damping ||
      !std::isfinite(value) || value < initial_config_.damping[axis] * 0.8 ||
      value > initial_config_.damping[axis] * 1.2)
    return {false, -2, "invalid damping probe or inactive lease"};
  for (double target : config_.target)
    if (target != 0.0)
      return {false, -2, "damping probe requires zero target wrench"};
  bool enabled = false;
  int ret = calls_.read_enabled(enabled);
  if (ret || !enabled)
    return fault(ret, "force mode unavailable before damping write");
  auto requested = config_;
  requested.damping[axis] = value;
  ret = calls_.update_damping(axis, value);
  if (ret)
    return fault(ret, "damping write failed; cleanup required");
  NativeForceConfig actual;
  ret = calls_.read_config(actual);
  if (ret || !same_config(requested, actual))
    return fault(ret, "damping readback mismatch; cleanup required");
  ret = calls_.read_enabled(enabled);
  if (ret || !enabled)
    return fault(ret, "force mode lost during damping write");
  config_ = actual;
  return {true, 0, "damping readback changed without toggling force; physical effect unverified"};
}

NativeForceResult NativeForceSession::arm_damping(const std::string &id, int axis,
                                                  const NativeDampingBounds &b)
{
  if (config_.commissioning)
    return {false,-2,"commissioning does not permit online damping updates"};
  if (!can_continue(id) || axis < 0 || axis >= 3 || !config_.axes[axis] ||
      config_.target[axis] == 0 || !calls_.update_damping)
    return {false, -2, "requires an active nonzero-target translation force lease"};
  if (damping_context_.window)
  {
    if (!damping_context_.window->deadline().expired(now_()))
      return {false, -2, "damping window already armed; disarm before replacing"};
    close_window();
  }
  for (double v : {b.minimum, b.maximum, b.maximum_step, b.maximum_rate, b.minimum_interval_s,
                   b.window_duration_s, b.operation_timeout_s})
    if (!std::isfinite(v) || v <= 0)
      return {false, -2, "finite positive damping limits required"};
  // Retain the diagnostic envelope as an additional software ceiling, not a
  // claim that this range is physically safe for a particular contact.
  const double initial = initial_config_.damping[axis];
  if (b.minimum < initial * 0.8 || b.maximum > initial * 1.2 || b.minimum >= b.maximum ||
      b.minimum > config_.damping[axis] || b.maximum < config_.damping[axis] ||
      b.maximum_step > b.maximum - b.minimum || b.window_duration_s <= b.minimum_interval_s)
    return {false, -2, "damping window limits exceed initial envelope or exclude current value"};
  open_window(axis, b);
  return {true, 0, "bounded damping window armed; caller must verify contact phase"};
}

bool NativeForceSession::damping_window_matches(const std::string &id,
                                                const std::string &window) const
{
  return can_continue(id) && !window.empty() && window == damping_window_ &&
         damping_context_.window.has_value();
}

NativeForceResult NativeForceSession::disarm_damping(const std::string &id,
                                                     const std::string &window)
{
  if (!owns(id) || window.empty() || window != damping_window_ || !damping_context_.window)
    return {false, -2, "damping window does not belong to this lease"};
  close_window();
  return {true, 0, "damping window closed; force and last verified damping unchanged"};
}

NativeForceResult NativeForceSession::update_contact_damping(const std::string &id,
                                                             const std::string &window,
                                                             uint64_t revision, double value,
                                                             Clock::time_point deadline)
{
  if (!damping_window_matches(id, window) || revision != damping_context_.window->revision)
    return {false, -2, "foreign, closed or superseded damping request"};
  const auto began = now_();
  if (began >= deadline)
    return {false, -2, "damping request deadline expired"};
  if (!damping_context_.accepts(damping_context_.generation, revision, began))
  {
    close_window();
    return {false, -2, "damping window expired"};
  }
  const auto &active = *damping_context_.window;
  const auto &bounds = active.bounds;
  const double elapsed = std::chrono::duration<double>(began - active.last_updated_at).count();
  const double delta = std::abs(value - config_.damping[active.axis]);
  if (!std::isfinite(value) || value < bounds.minimum || value > bounds.maximum ||
      elapsed < bounds.minimum_interval_s || delta > bounds.maximum_step ||
      delta > bounds.maximum_rate * elapsed)
    return {false, -2, "damping value, step, rate or interval outside armed limits"};
  const auto within_time = [&]
  {
    const auto now = now_();
    return now < deadline &&
           std::chrono::duration<double>(now - began).count() <=
               bounds.operation_timeout_s &&
           damping_context_.accepts(damping_context_.generation, revision, now);
  };
  bool enabled = false;
  int ret = calls_.read_enabled(enabled);
  if (ret || !enabled || !within_time())
    return fault(ret, "force mode unavailable or read timed out");
  NativeForceConfig actual;
  ret = calls_.read_config(actual);
  if (ret || !same_config(config_, actual) || !within_time())
    return fault(ret, "configuration changed or pre-write read timed out");
  auto requested = config_;
  requested.damping[active.axis] = value;
  ret = calls_.update_damping(active.axis, value);
  if (ret || !within_time())
    return fault(ret, "damping write failed or timed out; outcome may have changed");
  ret = calls_.read_config(actual);
  if (ret || !same_config(requested, actual) || !within_time())
    return fault(ret, "damping readback mismatch or timeout");
  ret = calls_.read_enabled(enabled);
  if (ret || !enabled || !within_time())
    return fault(ret, "force mode lost or update timed out");
  commit_damping_readback(actual);
  return {true, 0, "damping readback verified without toggling force; physical effect unverified"};
}

NativeForceResult NativeForceSession::begin_motion(const std::string &id,
                                                   NativeForceMotionPurpose purpose)
{
  const bool release = purpose == NativeForceMotionPurpose::kOutwardRelease;
  if (!(release ? can_release(id) : can_continue(id)) || motion_.worker_active)
    return {false, -2, "force lease cannot accept this motion"};
  bool enabled = false;
  const int ret = calls_.read_enabled(enabled);
  if (ret || enabled == release)
    return fault(ret, "unexpected force mode before motion");
  claim_motion();
  return {true, 0, "force motion claimed"};
}

NativeForceResult NativeForceSession::end_motion(const std::string &id)
{
  if (!owns(id))
    return {false, -2, "force session does not own control"};
  // The reference worker has stopped issuing commands even if physical stop
  // cannot yet be proven. Retain the lease so cleanup can continue polling.
  worker_stopped_issuing();
  bool stopped = false;
  const int ret = calls_.read_stopped(stopped);
  if (ret || !stopped)
    return fault(ret, "motion stop not confirmed; force lease retained");
  observe_controller_stop();
  return {true, 0, "reference stopped; force lease retained"};
}

NativeForceResult NativeForceSession::stop(const std::string &id)
{
  if (!owns(id))
    return {false, -2, "force session does not own control"};
  request_stop();
  int ret = calls_.abort();
  if (ret)
    return fault(ret, "motion abort failed; force remains owned");
  bool stopped = false;
  ret = calls_.read_stopped(stopped);
  if (ret || !stopped)
    return fault(ret, "waiting for observed stop before force disable");
  observe_controller_stop();
  if (motion_.worker_active)
    return {false, -2, "waiting for motion worker to acknowledge stop"};
  ret = calls_.enable(false);
  if (ret)
    return fault(ret, "force disable failed; lease retained");
  bool enabled = true;
  ret = calls_.read_enabled(enabled);
  if (ret || enabled)
    return fault(ret, "force disabled state not confirmed; lease retained");
  observe_force_disabled();
  if (strict())
  {
    retain_strict_recovery();
    return {true, 0, "motion stopped and force disabled; physical recovery lease retained"};
  }
  if (calls_.restore && (ret = calls_.restore()) != 0)
    return fault(ret, "force disabled but original configuration restore failed; lease retained");
  finish_plain_stop();
  return {true, 0, "motion stopped and force disabled"};
}

NativeForceResult NativeForceSession::begin_release(const std::string &id)
{
  if (!owns(id) || !strict())
    return {false, -2, "no strict contact lease"};
  if (can_release(id))
    return {true, 0, "release already prepared"};
  if (!release_.observation.valid || release_.observation.sampled == Clock::time_point{} ||
      std::chrono::duration<double>(now_() - release_.observation.sampled).count() >
          config_.release.feedback_timeout_s)
    return {false, -2, "fresh physical release origin required"};
  const auto stopped = stop(id);
  if (!stopped.success)
    return stopped;
  prepare_outward_release();
  return {true, 0, "force disabled; outward release owns the retained lease"};
}

void NativeForceSession::observe_release(const std::array<double, 3> &tcp,
                                         const std::array<double, 6> &wrench, bool valid)
{
  observe_physical_release(tcp, wrench, valid);
}

void NativeForceSession::observe_physical_release(const std::array<double, 3> &tcp,
                                                  const std::array<double, 6> &wrench, bool valid)
{
  // Writes only physical observation fields. Keep each original conditional
  // clock read, including gap reset and the first sustained-separation sample.
  const auto &b = config_.release;
  if (release_.observation.sampled != Clock::time_point{} &&
      std::chrono::duration<double>(now_() - release_.observation.sampled).count() >
          b.feedback_timeout_s)
    release_.observation.separation_since = Clock::time_point{};
  for (double x : tcp)
    valid &= std::isfinite(x);
  for (double x : wrench)
    valid &= std::isfinite(x);
  release_.observation.valid = valid;
  release_.observation.tcp_mm = tcp;
  release_.observation.sampled = now_();
  release_.observation.unloaded =
      valid && std::hypot(std::hypot(wrench[0], wrench[1]), wrench[2]) <= b.force_threshold &&
      std::hypot(std::hypot(wrench[3], wrench[4]), wrench[5]) <= b.torque_threshold;
  release_.observation.separated =
      release_.observation.unloaded && tcp[2] - b.surface_mm[2] >= b.clearance_mm &&
      std::hypot(tcp[0] - b.surface_mm[0], tcp[1] - b.surface_mm[1]) <= b.lateral_mm;
  if (!release_.active || !release_.observation.separated)
    release_.observation.separation_since = Clock::time_point{};
  else if (release_.observation.separation_since == Clock::time_point{})
    release_.observation.separation_since = now_();
}

NativeForceResult NativeForceSession::complete_release(const std::string &id)
{
  if (!can_release(id) || motion_.worker_active || !release_.observation.valid ||
      !release_.observation.separated ||
      release_.observation.separation_since == Clock::time_point{} ||
      std::chrono::duration<double>(now_() - release_.observation.sampled).count() >
          config_.release.feedback_timeout_s ||
      std::chrono::duration<double>(now_() - release_.observation.separation_since).count() <
          config_.release.confirmation_s ||
      std::chrono::duration<double>(now_() - release_.started).count() > config_.release.timeout_s)
    return {false, -2, "fresh sustained unloading and separation not confirmed"};
  bool enabled = true, stopped = false;
  int ret = calls_.read_enabled(enabled);
  if (!ret)
    ret = calls_.read_stopped(stopped);
  if (ret || enabled || !stopped)
    return fault(ret, "release stop/mode unknown; lease retained");
  if (calls_.restore && (ret = calls_.restore()) != 0)
    return fault(ret, "configuration restore failed; recovery lease retained");
  finish_confirmed_release();
  return {true, 0, "unloading, separation and configuration restore confirmed"};
}

void NativeForceSession::open_window(int axis, const NativeDampingBounds &bounds)
{
  // Writes: active bounds/axis/times/revision, wire ID, generation and historical
  // axis/revision. No force/controller/physical facts or ownership are changed.
  // Retain the previous revision until the original post-token reset point.
  damping_context_.window.emplace(DampingWindowContext::Window{
      axis, bounds, last_damping_revision_, {}, {}});
  last_damping_axis_ = axis;
  auto &active = *damping_context_.window;
  active.opened_at = active.last_updated_at = now_();
  // Preserve the real clock/token expression and generation increment: the
  // injected opening clock is distinct, and reused lease labels get new IDs.
  damping_window_ = std::to_string(Clock::now().time_since_epoch().count()) + ":" +
                    std::to_string(++damping_context_.generation);
  active.revision = 0;
  last_damping_revision_ = 0;
}

void NativeForceSession::close_window() noexcept
{
  // Writes only the public wire string and optional authorization. Historical
  // readbacks/generation and all independent evidence remain untouched.
  damping_window_.clear();
  damping_context_.close();
}

void NativeForceSession::commit_damping_readback(const NativeForceConfig &actual)
{
  // Writes only verified config, last-update time and revision/readback. Keep
  // config assignment before the original clock read; failed writes never enter.
  config_ = actual;
  auto &active = *damping_context_.window;
  active.last_updated_at = now_();
  ++active.revision;
  last_damping_revision_ = active.revision;
}

void NativeForceSession::claim_motion() noexcept
{
  // Writes only worker activity and invalidates prior stop confirmation.
  motion_.worker_active = true;
  controller_.stop_confirmed = false;
}

void NativeForceSession::worker_stopped_issuing() noexcept
{
  // Worker completion is independent of the subsequent physical stop read.
  motion_.worker_active = false;
}

void NativeForceSession::observe_controller_stop() noexcept
{
  // Writes only successful stop readback; does not complete a worker/release.
  controller_.stop_confirmed = true;
}

void NativeForceSession::request_stop() noexcept
{
  // Writes stop intent and closes the window before abort; no proof is inferred.
  motion_.stop_requested = true;
  close_window();
}

void NativeForceSession::observe_force_disabled() noexcept
{
  // Writes only mode confirmation, after both disable and readback succeeded.
  controller_.force_disabled = true;
}

void NativeForceSession::retain_strict_recovery() noexcept
{
  // Writes release activity/proof validity and sustained-separation origin only.
  // Keep owner/id, motion/controller facts, last physical tcp/sample and debt.
  release_.active = false;
  release_.observation.valid = release_.observation.unloaded = release_.observation.separated =
      false;
  release_.observation.separation_since = Clock::time_point{};
}

void NativeForceSession::prepare_outward_release()
{
  // Writes motion fault/stop intent, release activity/origin/start and invalidates
  // physical proofs. Preserve the clock read after the original write prefix.
  motion_.fault_latched = motion_.stop_requested = false;
  release_.active = true;
  release_.origin_mm = release_.observation.tcp_mm;
  release_.started = now_();
  release_.observation.valid = release_.observation.unloaded = release_.observation.separated =
      false;
  release_.observation.separation_since = Clock::time_point{};
}

void NativeForceSession::finish_configure_only() noexcept
{
  // Writes only released ownership and cleared id. Do not infer restored=true.
  release_control(owner_, ControlOwner::kNativeForceControl);
  id_.clear();
}

void NativeForceSession::finish_plain_stop() noexcept
{
  // Writes owner/id, motion fault/stop intent and configuration confirmation.
  // Physical facts and worker state remain independent and unchanged.
  release_control(owner_, ControlOwner::kNativeForceControl);
  id_.clear();
  motion_.fault_latched = motion_.stop_requested = false;
  controller_.configuration_restored = true;
}

void NativeForceSession::finish_confirmed_release() noexcept
{
  // Writes confirmations, owner/id, release activity and motion fault/stop.
  // Existing physical proof is retained; this event never manufactures it.
  controller_.stop_confirmed = controller_.force_disabled = controller_.configuration_restored =
      true;
  release_control(owner_, ControlOwner::kNativeForceControl);
  id_.clear();
  release_.active = motion_.fault_latched = motion_.stop_requested = false;
}
} // namespace jaka_driver
