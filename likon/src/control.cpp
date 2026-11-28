#include "likon_native_force/control.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <ostream>
#include <sstream>

namespace likon_native_force
{
namespace
{
constexpr double kDistanceM = 0.040;
constexpr double kEventSeconds = 5.0;
constexpr double kPi = 3.14159265358979323846;

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

template <std::size_t N> bool finite(const std::array<double, N> &values)
{
  return std::all_of(values.begin(), values.end(), [](double value)
                     {
                       return std::isfinite(value);
                     });
}

double dot(const Vector3 &a, const Vector3 &b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double normal_step(const Vector3 &a, const Vector3 &b, const Vector3 &n)
{
  return (a[0] - b[0]) * n[0] + (a[1] - b[1]) * n[1] + (a[2] - b[2]) * n[2];
}

std::string quote(const std::string &value)
{
  std::string escaped = "\"";
  for (char character : value)
  {
    if (character == '"')
      escaped += '"';
    escaped += character;
  }
  return escaped + '"';
}
} // namespace

double target_force(const TargetProfile &profile, double elapsed_s)
{
  if (profile.transition_s > 0.0 && elapsed_s < profile.transition_s)
  {
    const double u = std::clamp(elapsed_s / profile.transition_s, 0.0, 1.0);
    const double blend = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
    return profile.contact_n + (profile.massage_n - profile.contact_n) * blend;
  }
  if (profile.amplitude_n == 0.0)
    return profile.massage_n;
  const double phase = std::max(0.0, elapsed_s - profile.transition_s);
  return profile.massage_n + 0.5 * profile.amplitude_n *
                                 (1.0 - std::cos(2.0 * kPi * phase / profile.period_s));
}

double cabinet_target(double compressive_n, double cabinet_sign)
{
  return cabinet_sign * compressive_n;
}

double cabinet_relative_target(double baseline_n, double relative_n, double cabinet_sign)
{
  return cabinet_target(baseline_n + relative_n, cabinet_sign);
}

Result validate(const Request &request)
{
  if (request.task_id.empty() || request.session_id.empty() || request.revision == 0U)
    return {false, "task_id/session_id and nonzero revision required"};
  if (request.clock_domain.empty() || request.force_reference.empty())
    return {false, "verified monotonic clock_domain and force_reference required"};
  if (!finite(request.inward_normal) || std::abs(dot(request.inward_normal, request.inward_normal) -
                                              1.0) > 1e-9)
    return {false, "inward_normal must be a fixed world unit vector"};
  const auto &target = request.target;
  const std::vector<std::pair<const char *, double>> required = {
      {"contact_n [N]", target.contact_n},
      {"massage_n [N]", target.massage_n},
      {"maximum_rate_n_s [N/s]", target.maximum_rate_n_s},
      {"speed_m_s [m/s] from current request", request.speed_m_s},
      {"massage_duration_s", request.massage_duration_s},
      {"wall_timeout_s", request.wall_timeout_s},
      {"stage_timeout_s", request.stage_timeout_s},
      {"feedback_timeout_s", request.feedback_timeout_s},
      {"contact_tolerance_n", request.contact_tolerance_n},
      {"contact_dwell_s", request.contact_dwell_s},
      {"loss_force_n", request.loss_force_n},
      {"regain_force_n", request.regain_force_n},
      {"loss_dwell_s", request.loss_dwell_s},
      {"deviation_n", request.deviation_n},
      {"deviation_dwell_s", request.deviation_dwell_s},
      {"reverse_n", request.reverse_n},
      {"reverse_hysteresis_n", request.reverse_hysteresis_n},
      {"reverse_dwell_s", request.reverse_dwell_s},
      {"release_force_n", request.release_force_n},
      {"release_clearance_m", request.release_clearance_m},
      {"release_distance_m", request.release_distance_m},
      {"release_dwell_s", request.release_dwell_s}};
  for (const auto &[name, value] : required)
    if (!positive(value))
      return {false, std::string(name) + " must be finite and positive; got " +
                         std::to_string(value)};
  for (double limit : request.maximum_wrench)
    if (!positive(limit))
      return {false, "all six maximum_wrench limits [N/N m] must be finite and positive"};
  if (!std::isfinite(target.transition_s) || target.transition_s < 0.0 ||
      !std::isfinite(target.amplitude_n) || target.amplitude_n < 0.0 ||
      !std::isfinite(target.period_s) || target.period_s < 0.0)
    return {false, "transition_s/amplitude_n/period_s must be finite and nonnegative"};
  if (target.contact_n != target.massage_n && !positive(target.transition_s))
    return {false, "different contact/massage forces require transition_s > 0"};
  if (target.amplitude_n > 0.0 && !positive(target.period_s))
    return {false, "period_s required for periodic force"};
  const double transition_rate = target.transition_s > 0.0 ?
      1.875 * std::abs(target.massage_n - target.contact_n) / target.transition_s : 0.0;
  const double rhythm_rate = target.amplitude_n > 0.0 ?
      kPi * target.amplitude_n / target.period_s : 0.0;
  if (std::max(transition_rate, rhythm_rate) > target.maximum_rate_n_s)
    return {false, "target curve exceeds maximum_rate_n_s"};
  const double minimum_target = std::min(target.contact_n, target.massage_n);
  const double maximum_target = std::max(target.contact_n, target.massage_n + target.amplitude_n);
  // Each component cap must include the target projected onto its world axis.
  for (std::size_t i = 0; i < 3U; ++i)
    if (maximum_target * std::abs(request.inward_normal[i]) >= request.maximum_wrench[i])
      return {false, "target projection reaches maximum_wrench; no supervisory margin"};
  if (request.loss_force_n >= request.regain_force_n ||
      request.regain_force_n >= minimum_target - request.contact_tolerance_n)
    return {false, "require loss < regain < minimum target - contact tolerance [N]"};
  if (request.reverse_hysteresis_n >= request.reverse_n ||
      request.deviation_n <= request.contact_tolerance_n)
    return {false, "require reverse_hysteresis < reverse and deviation > contact tolerance [N]"};
  if (request.release_force_n >= request.loss_force_n ||
      request.release_clearance_m >= request.release_distance_m)
    return {false, "release force must be below loss; clearance must be below release distance"};
  if (request.stage_timeout_s <= target.transition_s + request.contact_dwell_s ||
      request.stage_timeout_s <= request.release_dwell_s ||
      request.wall_timeout_s <= request.massage_duration_s + target.transition_s)
    return {false, "stage/wall timeout excludes required transition, dwell or massage duration"};
  return {true, "request valid; no physical performance implied"};
}

Result preflight(const Request &request, const Capabilities &capabilities)
{
  const auto validation = validate(request);
  if (!validation.success)
    return validation;
  std::string missing;
  const auto require = [&](bool available, const char *name) {
    if (!available)
      missing += std::string(missing.empty() ? "" : ", ") + name;
  };
  require(capabilities.native_lifecycle, "native lifecycle");
  require(capabilities.hold_trigger, "motion trigger/hold contract");
  require(capabilities.local_event_bounds, "cabinet 40 mm/5 s event bounds");
  require(capabilities.local_reverse_condition, "cabinet phase-aware reverse latch");
  require(capabilities.local_watchdog, "cabinet disconnect/blocked-host watchdog");
  require(capabilities.source_freshness, "verified acquisition freshness");
  require(capabilities.controlled_unload, "controlled unload");
  require(capabilities.guarded_retreat, "guarded retreat/separation");
  if (request.target.contact_n != request.target.massage_n || request.target.amplitude_n > 0.0)
    require(capabilities.local_target_schedule, "cabinet continuous target schedule");
  if (request.tangent_required)
    require(capabilities.tangent_motion, "joint native-force/tangent execution");
  if (!missing.empty())
    return {false, "unsupported/unbound: " + missing};
  return {true, "backend contract available; bench validation still required"};
}

Result EventBudget::begin(double now_s, const Vector3 &tcp_m, const Vector3 &normal)
{
  if (active_)
    return {false, "event already active; cannot reset budget"};
  if (!std::isfinite(now_s) || !finite(tcp_m) || !finite(normal) ||
      std::abs(dot(normal, normal) - 1.0) > 1e-9)
    return {false, "event requires finite time/TCP and unit normal"};
  if (distance_m_ >= kDistanceM || elapsed_s_ >= kEventSeconds)
    return {false, "cumulative event budget exhausted"};
  previous_s_ = now_s;
  previous_ = tcp_m;
  normal_ = normal;
  active_ = true;
  return {true, "event opened without resetting cumulative budget"};
}

Result EventBudget::update(double now_s, const Vector3 &tcp_m)
{
  if (!active_ || !std::isfinite(now_s) || now_s < previous_s_ || !finite(tcp_m))
    return {false, "inactive event or invalid/nonmonotonic time/TCP"};
  elapsed_s_ += now_s - previous_s_;
  distance_m_ += std::abs(normal_step(tcp_m, previous_, normal_));
  previous_s_ = now_s;
  previous_ = tcp_m;
  if (distance_m_ >= kDistanceM || elapsed_s_ >= kEventSeconds)
    return {false, "40 mm total normal path or 5 s cumulative event limit reached"};
  return {true, "within event budget (host observation only)"};
}

void EventBudget::close()
{
  active_ = false;
}

bool EventBudget::active() const
{
  return active_;
}

double EventBudget::distance_m() const
{
  return distance_m_;
}

double EventBudget::elapsed_s() const
{
  return elapsed_s_;
}

Supervisor::Supervisor(EventBudget &task_recovery_budget)
: recovery_(&task_recovery_budget)
{
}

Result Supervisor::check_observation(const Observation &observation, double now_s) const
{
  if (!std::isfinite(now_s) || now_s < last_now_s_)
    return {false, "supervisor time invalid or reversed"};
  if (!observation.valid || !observation.mode_valid || !observation.fixed_frame_confirmed ||
      !observation.velocity_valid || !finite(observation.tcp_m) ||
      !finite(observation.velocity_m_s) || !finite(observation.compensated_world_wrench))
    return {false, "force/mode/frame/TCP/velocity evidence invalid"};
  if (observation.session_id != request_.session_id ||
      observation.force_reference != request_.force_reference ||
      observation.clock_domain != request_.clock_domain || observation.reader_epoch.empty())
    return {false, "session, force reference or clock identity mismatch"};
  if (!observation.acquisition_verified || !observation.acquisition_s ||
      !std::isfinite(*observation.acquisition_s))
    return {false, "controller acquisition freshness unavailable; host read is not acquisition"};
  const double acquired = *observation.acquisition_s;
  if (!std::isfinite(observation.read_started_s) || !std::isfinite(observation.read_finished_s) ||
      !std::isfinite(observation.host_received_s) ||
      observation.read_started_s > observation.read_finished_s ||
      observation.read_finished_s > observation.host_received_s ||
      observation.host_received_s > now_s ||
      acquired > observation.read_finished_s || now_s - acquired > request_.feedback_timeout_s)
    return {false, "feedback time ordering or acquisition age invalid"};
  if (observation.batch_id == 0U)
    return {false, "missing physical batch identity"};
  return {true, "observation valid"};
}

Result Supervisor::start(const Request &request, const Capabilities &capabilities,
                         const Observation &observation, double now_s)
{
  if (used_)
    return {false, "supervisor is single-use; restart cannot clear a latched event/recovery debt"};
  if (recovery_->active())
    return {false, "task recovery event still active; previous contact must finish first"};
  if (recovery_->distance_m() >= kDistanceM || recovery_->elapsed_s() >= kEventSeconds)
    return {false, "task recovery budget exhausted; no new contact may start"};
  const auto ready = preflight(request, capabilities);
  if (!ready.success)
    return ready;
  request_ = request;
  last_now_s_ = now_s;
  const auto observed = check_observation(observation, now_s);
  if (!observed.success)
    return observed;
  if (observation.force_enabled || !observation.motion_stopped || !observation.unloaded ||
      !observation.separated || observation.cabinet_fault || observation.cabinet_reverse_latched)
    return {false, "preparation requires stopped, force off, unloaded, separated, "
                   "no cabinet event"};
  for (std::size_t i = 0; i < 6U; ++i)
    if (std::abs(observation.compensated_world_wrench[i]) >= request.maximum_wrench[i])
      return {false, "preparation maximum_wrench exceeded"};
  if (std::abs(compression(observation)) > request.release_force_n)
    return {false, "preparation requires measured unloaded contact reference"};
  used_ = true;
  started_s_ = now_s;
  stage_started_s_ = now_s;
  reader_epoch_ = observation.reader_epoch;
  last_batch_ = observation.batch_id;
  last_acquisition_s_ = *observation.acquisition_s;
  last_observation_ = observation;
  snapshot_.recovery_required = true;
  snapshot_.target_n = request.target.contact_n;
  issue(CommandKind::kStartNative, now_s);
  return {true, "task prepared; native start submitted only after caller dispatches command"};
}

void Supervisor::issue(CommandKind kind, double now_s)
{
  Command command;
  command.kind = kind;
  command.task_id = request_.task_id;
  command.revision = request_.revision;
  command.session_id = request_.session_id;
  command.sequence = ++sequence_;
  command.issued_s = now_s;
  command.deadline_s = now_s + request_.stage_timeout_s;
  if (!snapshot_.fault_latched && snapshot_.stage <= Stage::kRecovery)
    command.deadline_s = std::min(command.deadline_s, started_s_ + request_.wall_timeout_s);
  command.target_n = snapshot_.target_n;
  command.speed_m_s = request_.speed_m_s;
  command.schedule = request_.target;
  const auto &budget = kind == CommandKind::kRecover ? *recovery_ : approach_;
  if (kind == CommandKind::kApproach || kind == CommandKind::kRecover)
  {
    command.remaining_distance_m = std::max(0.0, kDistanceM - budget.distance_m());
    command.remaining_event_s = std::max(0.0, kEventSeconds - budget.elapsed_s());
    command.deadline_s = std::min(command.deadline_s, now_s + command.remaining_event_s);
  }
  pending_ = command;
  outgoing_ = command;
  accepted_ = false;
}

void Supervisor::ack(const Receipt &receipt)
{
  if (!pending_ || receipt.command.sequence != pending_->sequence ||
      receipt.command.session_id != request_.session_id ||
      receipt.command.task_id != request_.task_id ||
      receipt.command.revision != request_.revision ||
      receipt.command.kind != pending_->kind || accepted_)
    return;  // Foreign/late/duplicate receipts never authorize this phase.
  const bool timing_valid = std::isfinite(receipt.submitted_s) &&
                            std::isfinite(receipt.returned_s) &&
                            receipt.submitted_s >= pending_->issued_s &&
                            receipt.returned_s >= receipt.submitted_s &&
                            receipt.returned_s <= pending_->deadline_s;
  if (!timing_valid || receipt.outcome != Outcome::kAccepted)
  {
    const std::string reason = "command " + std::string(command_name(pending_->kind)) +
        " rejected/unknown/late; backend=" + std::to_string(receipt.backend_error) + " " +
        receipt.message;
    if (snapshot_.stage == Stage::kAbnormalStop)
      unknown(reason);
    else
      fail(reason, std::isfinite(receipt.returned_s) ?
          std::max(last_now_s_, receipt.returned_s) : last_now_s_);
    return;
  }
  accepted_ = true;
}

void Supervisor::enter(Stage stage, double now_s)
{
  snapshot_.stage = stage;
  stage_started_s_ = now_s;
  contact_since_.reset();
  deviation_since_.reset();
}

void Supervisor::unknown(const std::string &reason)
{
  snapshot_.stage = Stage::kUnknown;
  snapshot_.fault_latched = true;
  snapshot_.recovery_required = true;
  snapshot_.reason += "; " + reason;
  pending_.reset();
  outgoing_.reset();
}

void Supervisor::fail(const std::string &reason, double now_s)
{
  if (snapshot_.stage == Stage::kAbnormalStop || snapshot_.stage == Stage::kUnknown)
    return;
  snapshot_.fault_latched = true;
  snapshot_.reason = reason;
  approach_.close();
  recovery_->close();
  enter(Stage::kAbnormalStop, now_s);
  // Existing STOP may disable native force after confirming stop. No separate
  // concurrent SDK path is created. Physical stop still needs a new observation.
  issue(CommandKind::kStopNative, now_s);
}

bool Supervisor::dwell(bool condition, std::optional<double> &since, double duration_s,
                       double now_s)
{
  if (!condition)
  {
    since.reset();
    return false;
  }
  if (!since)
    since = now_s;
  return now_s - *since >= duration_s;
}

bool Supervisor::phase_done(const Observation &observation) const
{
  return accepted_ && pending_ && observation.phase_sequence == pending_->sequence &&
         observation.phase_complete && observation.acquisition_s &&
         *observation.acquisition_s > pending_->issued_s &&
         observation.read_started_s > pending_->issued_s;
}

double Supervisor::compression(const Observation &observation) const
{
  const auto &w = observation.compensated_world_wrench;
  return -dot(request_.inward_normal, {w[0], w[1], w[2]});
}

void Supervisor::step(const Observation &observation, double now_s)
{
  if (!used_ || snapshot_.stage == Stage::kUnknown || snapshot_.stage == Stage::kComplete)
    return;
  const auto observed = check_observation(observation, now_s);
  if (!observed.success)
  {
    if (snapshot_.stage == Stage::kAbnormalStop)
      unknown(observed.message + "; physical stop unconfirmed");
    else
      fail(observed.message, std::isfinite(now_s) ? std::max(now_s, last_now_s_) : last_now_s_);
    return;
  }
  last_now_s_ = now_s;
  if (observation.reader_epoch != reader_epoch_ || observation.batch_id < last_batch_)
  {
    fail("reader restarted or batch moved backwards; no automatic reconnection", now_s);
    return;
  }
  const bool stage_expired = snapshot_.stage != Stage::kMassage &&
                            now_s - stage_started_s_ >= request_.stage_timeout_s;
  const bool task_expired = !snapshot_.fault_latched &&
                           now_s - started_s_ >= request_.wall_timeout_s;
  if (stage_expired || task_expired ||
      (pending_ && !accepted_ && now_s >= pending_->deadline_s))
  {
    if (snapshot_.stage == Stage::kAbnormalStop)
      unknown("stop deadline exceeded; physical stop unconfirmed");
    else
      fail("stage/task/command deadline exceeded", now_s);
    return;
  }
  if (snapshot_.canceled && !snapshot_.fault_latched)
  {
    fail("cancel latched", now_s);
    return;
  }
  if (observation.batch_id == last_batch_)
  {
    // A transport re-delivery may have a new receive time, but the physical
    // batch and all evidence must remain immutable. Never accrue dwell/time.
    if (observation.acquisition_s != last_observation_.acquisition_s ||
        observation.read_started_s != last_observation_.read_started_s ||
        observation.read_finished_s != last_observation_.read_finished_s ||
        observation.compensated_world_wrench != last_observation_.compensated_world_wrench ||
        observation.tcp_m != last_observation_.tcp_m ||
        observation.phase_sequence != last_observation_.phase_sequence ||
        observation.phase_complete != last_observation_.phase_complete ||
        observation.force_enabled != last_observation_.force_enabled)
      fail("immutable physical batch was relabeled/modified", now_s);
    return;
  }
  if (*observation.acquisition_s <= last_acquisition_s_)
  {
    fail("new batch has no new acquisition evidence", now_s);
    return;
  }
  const double interval_s = *observation.acquisition_s - last_acquisition_s_;
  if (interval_s > request_.feedback_timeout_s)
  {
    fail("acquisition gap; continuity unknown", now_s);
    return;
  }
  const bool previous_massage_confirmed = phase_done(last_observation_) &&
      (!request_.tangent_required || last_observation_.tangent_active);
  last_batch_ = observation.batch_id;
  last_acquisition_s_ = *observation.acquisition_s;
  last_observation_ = observation;

  if (snapshot_.stage != Stage::kAbnormalStop)
  {
    for (std::size_t i = 0; i < 6U; ++i)
      if (std::abs(observation.compensated_world_wrench[i]) >= request_.maximum_wrench[i])
      {
        fail("absolute world TCP wrench limit axis=" + std::to_string(i), now_s);
        return;
      }
    const double speed = std::abs(dot(observation.velocity_m_s, request_.inward_normal));
    if (speed > request_.speed_m_s)
    {
      fail("actual normal speed exceeds current request [m/s]", now_s);
      return;
    }
  }
  if (observation.cabinet_reverse_latched && !snapshot_.reverse_latched)
  {
    snapshot_.reverse_latched = true;
    fail("cabinet reverse event latched", now_s);
    return;
  }
  if (observation.cabinet_fault && snapshot_.stage != Stage::kAbnormalStop)
  {
    fail("cabinet fault; recovery must be assessed before any retreat", now_s);
    return;
  }
  if (approach_.active())
  {
    const auto budget = approach_.update(now_s, observation.tcp_m);
    if (!budget.success)
    {
      fail(budget.message, now_s);
      return;
    }
  }
  if (recovery_->active())
  {
    const auto budget = recovery_->update(now_s, observation.tcp_m);
    if (!budget.success)
    {
      fail(budget.message, now_s);
      return;
    }
  }

  const double force_n = compression(observation);
  const double acquired_s = *observation.acquisition_s;
  const bool in_contact_control = snapshot_.stage == Stage::kTransition ||
      snapshot_.stage == Stage::kMassage || snapshot_.stage == Stage::kRecovery;
  if (in_contact_control)
  {
    if (!observation.force_enabled)
    {
      fail("native force mode lost during contact", now_s);
      return;
    }
    if (snapshot_.stage == Stage::kTransition)
      snapshot_.target_n = target_force(request_.target,
          std::min(request_.target.transition_s, acquired_s - transition_started_s_));
    else
      snapshot_.target_n = target_force(request_.target,
          request_.target.transition_s + snapshot_.effective_s);
    const double expected_reduction = std::min(0.0, snapshot_.target_n - *snapshot_.baseline_n);
    const double reverse_signal = force_n - *snapshot_.baseline_n - expected_reduction;
    if (reverse_signal < -request_.reverse_n)
    {
      if (dwell(true, reverse_since_, request_.reverse_dwell_s, acquired_s))
      {
        snapshot_.reverse_latched = true;
        fail("phase-adjusted relative reverse threshold latched", now_s);
        return;
      }
    }
    else if (reverse_signal >= -request_.reverse_n + request_.reverse_hysteresis_n)
      reverse_since_.reset();

    if (snapshot_.stage == Stage::kMassage && force_n < request_.regain_force_n &&
        (force_n < request_.loss_force_n || loss_since_))
    {
      if (!loss_since_)
      {
        loss_since_ = now_s;
        const auto budget = recovery_->begin(now_s, observation.tcp_m, request_.inward_normal);
        if (!budget.success)
        {
          fail(budget.message, now_s);
          return;
        }
      }
      if (now_s - *loss_since_ >= request_.loss_dwell_s)
      {
        enter(Stage::kRecovery, now_s);
        issue(CommandKind::kRecover, now_s);
        return;
      }
    }
    else if (snapshot_.stage == Stage::kMassage && force_n >= request_.regain_force_n)
    {
      // Hysteresis band does not reset the first-low timestamp or event origin.
      loss_since_.reset();
      recovery_->close();
    }
    const bool large_error = std::abs(force_n - snapshot_.target_n) > request_.deviation_n;
    if (snapshot_.stage != Stage::kRecovery &&
        dwell(large_error, deviation_since_, request_.deviation_dwell_s, acquired_s))
    {
      fail("persistent force deviation: native following capability insufficient", now_s);
      return;
    }
  }

  switch (snapshot_.stage)
  {
    case Stage::kPreparation:
      if (phase_done(observation) && observation.force_enabled)
      {
        const auto budget = approach_.begin(now_s, observation.tcp_m, request_.inward_normal);
        if (!budget.success)
        {
          fail(budget.message, now_s);
          return;
        }
        enter(Stage::kApproach, now_s);
        issue(CommandKind::kApproach, now_s);
      }
      break;
    case Stage::kApproach:
    case Stage::kContactConfirmation:
      if (!observation.force_enabled)
      {
        fail("native force mode absent during approach", now_s);
        break;
      }
      if (std::abs(force_n - request_.target.contact_n) <= request_.contact_tolerance_n)
      {
        snapshot_.stage = Stage::kContactConfirmation;
        if (dwell(true, contact_since_, request_.contact_dwell_s, acquired_s) &&
            phase_done(observation))
        {
          approach_.close();
          snapshot_.baseline_n = force_n;  // SOFTWARE baseline only, one time.
          enter(Stage::kTransition, now_s);
          transition_started_s_ = now_s;
          issue(CommandKind::kInstallSchedule, now_s);
        }
      }
      else
      {
        contact_since_.reset();
        snapshot_.stage = Stage::kApproach;
      }
      break;
    case Stage::kTransition:
      if (now_s - transition_started_s_ >= request_.target.transition_s &&
          dwell(std::abs(force_n - request_.target.massage_n) <= request_.contact_tolerance_n,
                contact_since_, request_.contact_dwell_s, acquired_s) && phase_done(observation))
      {
        enter(Stage::kMassage, now_s);
        massage_started_s_ = now_s;
        issue(CommandKind::kMassage, now_s);
      }
      break;
    case Stage::kMassage:
      if (previous_massage_confirmed && phase_done(observation) &&
          (!request_.tangent_required || observation.tangent_active))
      {
        // Ordinary force variation does not stop/reset the task clock. A
        // confirmed recovery pauses it; trace-based quality is reported apart.
        snapshot_.effective_s += std::min(interval_s, std::max(0.0, now_s - massage_started_s_));
        snapshot_.effective_s = std::min(snapshot_.effective_s, request_.massage_duration_s);
      }
      if (snapshot_.effective_s >= request_.massage_duration_s)
      {
        recovery_->close();
        snapshot_.target_n = target_force(request_.target,
            request_.target.transition_s + snapshot_.effective_s);
        enter(Stage::kStopping, now_s);
        issue(CommandKind::kStopMotion, now_s);
      }
      break;
    case Stage::kRecovery:
      if (dwell(force_n >= request_.regain_force_n &&
                std::abs(force_n - snapshot_.target_n) <= request_.contact_tolerance_n,
                contact_since_, request_.contact_dwell_s, acquired_s) && phase_done(observation))
      {
        recovery_->close();
        loss_since_.reset();
        enter(Stage::kMassage, now_s);
        massage_started_s_ = now_s;
        issue(CommandKind::kMassage, now_s);
      }
      break;
    case Stage::kStopping:
      if (phase_done(observation) && observation.motion_stopped)
      {
        snapshot_.target_n = 0.0;
        enter(Stage::kUnloading, now_s);
        issue(CommandKind::kUnload, now_s);
      }
      break;
    case Stage::kAbnormalStop:
      if (phase_done(observation) && observation.motion_stopped && !observation.force_enabled &&
          !observation.cabinet_fault)
      {
        snapshot_.target_n = 0.0;
        enter(Stage::kUnloading, now_s);
        issue(CommandKind::kUnload, now_s);
      }
      break;
    case Stage::kUnloading:
      // Intentional unload is excluded from the relative reverse test, but a
      // prior reverse event remains latched and absolute guards remain active.
      if (phase_done(observation) && observation.unloaded && observation.motion_stopped &&
          std::abs(force_n) <= request_.release_force_n)
      {
        enter(Stage::kDisabling, now_s);
        issue(CommandKind::kStopNative, now_s);
      }
      break;
    case Stage::kDisabling:
      if (phase_done(observation) && observation.motion_stopped && !observation.force_enabled)
      {
        if (!release_begun_)
        {
          release_begun_ = true;
          issue(CommandKind::kBeginRelease, now_s);
        }
        else
        {
          retreat_origin_ = observation.tcp_m;
          enter(Stage::kRetreat, now_s);
          issue(CommandKind::kRetreat, now_s);
        }
      }
      break;
    case Stage::kRetreat:
      if (observation.force_enabled)
      {
        fail("native massage force active during retreat", now_s);
        break;
      }
      if (std::abs(normal_step(observation.tcp_m, retreat_origin_, request_.inward_normal)) >=
          request_.release_distance_m)
      {
        fail("retreat distance limit reached", now_s);
        break;
      }
      if (phase_done(observation) && observation.motion_stopped)
        enter(Stage::kSeparationConfirmation, now_s);
      break;
    case Stage::kSeparationConfirmation:
    {
      const double outward_m =
          -normal_step(observation.tcp_m, retreat_origin_, request_.inward_normal);
      const bool released = !observation.force_enabled && observation.motion_stopped &&
          observation.unloaded && observation.separated &&
          std::abs(force_n) <= request_.release_force_n &&
          outward_m >= request_.release_clearance_m;
      if (!released)
        release_since_.reset();
      if (pending_ && pending_->kind == CommandKind::kCompleteRelease)
      {
        if (released && phase_done(observation) && observation.configuration_restored &&
            observation.control_released)
        {
          snapshot_.stage = Stage::kComplete;
          snapshot_.recovery_required = false;
          snapshot_.success = !snapshot_.fault_latched && !snapshot_.canceled;
        }
      }
      else if (dwell(released, release_since_, request_.release_dwell_s, acquired_s))
        issue(CommandKind::kCompleteRelease, now_s);
      break;
    }
    case Stage::kComplete:
    case Stage::kUnknown:
      break;
  }
}

void Supervisor::cancel()
{
  snapshot_.canceled = true;
}

std::optional<Command> Supervisor::take_command()
{
  auto command = outgoing_;
  outgoing_.reset();
  return command;
}

const Snapshot &Supervisor::snapshot() const
{
  return snapshot_;
}

const EventBudget &Supervisor::approach_budget() const
{
  return approach_;
}

const EventBudget &Supervisor::recovery_budget() const
{
  return *recovery_;
}

const char *stage_name(Stage stage)
{
  switch (stage)
  {
    case Stage::kPreparation:
      return "preparation";
    case Stage::kApproach:
      return "approach";
    case Stage::kContactConfirmation:
      return "contact_confirmation";
    case Stage::kTransition:
      return "transition";
    case Stage::kMassage:
      return "massage";
    case Stage::kRecovery:
      return "recovery";
    case Stage::kStopping:
      return "stopping";
    case Stage::kUnloading:
      return "unloading";
    case Stage::kDisabling:
      return "disabling";
    case Stage::kRetreat:
      return "retreat";
    case Stage::kSeparationConfirmation:
      return "separation_confirmation";
    case Stage::kComplete:
      return "complete";
    case Stage::kAbnormalStop:
      return "abnormal_stop";
    case Stage::kUnknown:
      return "unknown";
  }
  return "unknown";
}

const char *command_name(CommandKind kind)
{
  switch (kind)
  {
    case CommandKind::kStartNative:
      return "START_NATIVE";
    case CommandKind::kApproach:
      return "APPROACH";
    case CommandKind::kInstallSchedule:
      return "INSTALL_SCHEDULE";
    case CommandKind::kMassage:
      return "MASSAGE";
    case CommandKind::kRecover:
      return "RECOVER";
    case CommandKind::kStopMotion:
      return "STOP_MOTION";
    case CommandKind::kUnload:
      return "UNLOAD";
    case CommandKind::kStopNative:
      return "STOP_NATIVE";
    case CommandKind::kBeginRelease:
      return "BEGIN_RELEASE";
    case CommandKind::kRetreat:
      return "RETREAT";
    case CommandKind::kCompleteRelease:
      return "COMPLETE_RELEASE";
  }
  return "UNKNOWN";
}

void write_csv_header(std::ostream &stream)
{
  stream << "kind,task,revision,session,epoch,batch,clock,force_reference,acquisition_s,"
            "acquisition_verified,read_start_s,read_end_s,receive_s,used_s,raw_valid,"
            "raw_fx,raw_fy,raw_fz,raw_tx,raw_ty,raw_tz,fx,fy,fz,tx,ty,tz,"
            "baseline_n,planned_target_n,"
            "x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,mode_valid,force_on,stage,effective_s,"
            "recovery_required,motion_stopped,unloaded,separated,configuration_restored,"
            "control_released,phase_sequence,phase_complete,reverse_latched,event\n";
}

bool write_csv_sample(std::ostream &stream, const Request &request, const Observation &observation,
                      const Snapshot &snapshot, double used_s, const std::string &event)
{
  stream << std::setprecision(17) << "sample," << quote(request.task_id) << ',' << request.revision
         << ',' << quote(observation.session_id) << ',' << quote(observation.reader_epoch) << ','
         << observation.batch_id << ',' << quote(observation.clock_domain) << ','
         << quote(observation.force_reference) << ',';
  if (observation.acquisition_s)
    stream << *observation.acquisition_s;
  stream << ',' << observation.acquisition_verified << ',' << observation.read_started_s << ','
         << observation.read_finished_s << ',' << observation.host_received_s << ','
         << used_s << ','
         << observation.raw_wrench_valid;
  for (double value : observation.raw_wrench)
    stream << ',' << value;
  for (double value : observation.compensated_world_wrench)
    stream << ',' << value;
  stream << ',';
  if (snapshot.baseline_n)
    stream << *snapshot.baseline_n;
  stream << ',' << snapshot.target_n;
  for (double value : observation.tcp_m)
    stream << ',' << value;
  for (double value : observation.velocity_m_s)
    stream << ',' << value;
  stream << ',' << observation.mode_valid << ',' << observation.force_enabled << ','
         << stage_name(snapshot.stage) << ',' << snapshot.effective_s << ','
         << snapshot.recovery_required << ',' << observation.motion_stopped << ','
         << observation.unloaded << ',' << observation.separated << ','
         << observation.configuration_restored << ',' << observation.control_released << ','
         << observation.phase_sequence << ',' << observation.phase_complete << ','
         << snapshot.reverse_latched << ',' << quote(event) << '\n';
  return stream.good();
}

bool write_csv_receipt(std::ostream &stream, const Receipt &receipt)
{
  // A separate event stream/table avoids pretending command timings are samples.
  stream << std::setprecision(17) << "command," << quote(receipt.command.task_id) << ','
         << receipt.command.revision << ',' << quote(receipt.command.session_id) << ','
         << receipt.command.sequence << ',' << command_name(receipt.command.kind) << ','
         << receipt.command.issued_s << ',' << receipt.submitted_s << ','
         << receipt.returned_s << ','
         << static_cast<int>(receipt.outcome) << ',' << receipt.backend_error << ','
         << quote(receipt.message) << '\n';
  return stream.good();
}
} // namespace likon_native_force
