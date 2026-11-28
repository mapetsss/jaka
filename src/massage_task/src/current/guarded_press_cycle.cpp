#include "massage_task/guarded_press_cycle.hpp"
#include "adaptive_motion.hpp"
#include "massage_msgs/host_read_clock.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <thread>

namespace massage_task
{
namespace
{
using namespace massage_motion;
using Clock = std::chrono::steady_clock;
using Feedback = ComplianceFeedback;

bool positive(double value)
{
  return std::isfinite(value) && value > 0;
}
double norm3(const std::array<double, 6> &value, std::size_t offset)
{
  return std::hypot(std::hypot(value[offset], value[offset + 1]), value[offset + 2]);
}
geometry_msgs::msg::Quaternion rotation(const std::array<double, 6> &raw)
{
  const double cr = std::cos(raw[3] / 2), sr = std::sin(raw[3] / 2);
  const double cp = std::cos(raw[4] / 2), sp = std::sin(raw[4] / 2);
  const double cy = std::cos(raw[5] / 2), sy = std::sin(raw[5] / 2);
  geometry_msgs::msg::Quaternion q;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  q.w = cr * cp * cy + sr * sp * sy;
  return q;
}
double angle(const geometry_msgs::msg::Quaternion &a, const geometry_msgs::msg::Quaternion &b)
{
  return 2 * std::acos(std::clamp(std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w), 0., 1.));
}
geometry_msgs::msg::PoseStamped pose(const Feedback &f)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "world";
  p.pose.position.x = f.tcp_position[0];
  p.pose.position.y = f.tcp_position[1];
  p.pose.position.z = f.tcp_position[2];
  p.pose.orientation = rotation(f.read_batch.tcp_raw_mm_rad);
  return p;
}
double translation(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b)
{
  return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
}
// Bounded rest-to-rest speed/acceleration travel time; no default physical values.
double travel_time(double distance, double speed, double acceleration)
{
  return distance >= speed * speed / acceleration ? distance / speed + speed / acceleration
                                                  : 2 * std::sqrt(distance / acceleration);
}
bool acknowledged(const GuardedPositionOperation &op)
{
  return op.success && op.evidence.delivery == CommandDelivery::kReplyReceived &&
         op.evidence.outcome == CommandOutcome::kSucceeded;
}

class GuardedPressCycle final : public IGuardedPressCycle
{
public:
  GuardedPressCycle(std::shared_ptr<IGuardedPositionController> guard,
                    std::shared_ptr<IMotionPlanner> planner,
                    std::shared_ptr<IContactMotionExecutor> contact,
                    std::shared_ptr<IContactSceneManager> scene)
      : guard_(std::move(guard)), planner_(std::move(planner)), contact_(std::move(contact)),
        scene_(std::move(scene))
  {
  }

  std::string preflight(const CurrentTechniqueRequest &r, const CurrentTechniqueConfig &c,
                        const CurrentTechniquePlan &p) const override
  {
    if (!guard_ || !planner_ || !contact_ || !scene_)
      return "guarded press dependencies missing";
    if (r.technique != TechniquePathType::kPress || r.press_mode != 1)
      return "PRESS requires explicit PRESS_FORCE_ROUND_TRIP mode (1); legacy hold is rejected";
    if (r.task_id.empty() || !r.revision)
      return "press task/revision identity is missing";
    if (!positive(r.force_n) || !positive(r.duration_s) || !positive(r.speed_m_s))
      return "press target, cycle wall-clock budget and speed must be finite positive values";
    if (c.frame_id != "world" || !c.normal || (*c.normal) != std::array<double, 3>{0, 0, 1})
      return "guarded press supports only confirmed world +Z outward normal";
    if (!c.press_zero_bias_confirmed || !c.press_compensation_confirmed)
      return "press zero-bias/compensation evidence must be explicitly confirmed; this action "
             "never zeros";
    auto error = c.force_profile.validate(r.force_n);
    if (!error.empty())
      return error;
    for (double value : {c.press_maximum_travel_m, c.press_contact_threshold_n, c.return_speed_m_s,
                         c.acceleration_m_s2, c.maximum_feedback_age_s, c.translation_tolerance_m,
                         c.rotation_tolerance_rad, c.operation_timeout_s})
      if (!positive(value))
        return "guarded press travel/speed/acceleration/tolerance/deadline is unconfigured";
    const auto &profile = c.force_profile;
    if (c.press_maximum_travel_m <= c.translation_tolerance_m ||
        c.press_maximum_travel_m > profile.maximum_total_displacement ||
        c.press_maximum_travel_m > profile.maximum_release_distance)
      return "press maximum travel is outside the confirmed displacement/return budget";
    if (r.speed_m_s > profile.load_speed || c.acceleration_m_s2 > profile.load_acceleration ||
        c.return_speed_m_s > profile.release_speed ||
        c.acceleration_m_s2 > profile.release_acceleration)
      return "press speed/acceleration exceeds frozen profile";
    if (r.force_n <= c.press_contact_threshold_n || r.force_n >= profile.maximum_normal_force ||
        r.force_n >= profile.maximum_wrench[2])
      return "target must exceed contact threshold and remain below independent hard force "
             "protection";
    const double reserve =
        2 * travel_time(c.press_maximum_travel_m, c.return_speed_m_s, c.acceleration_m_s2) +
        profile.release_confirmation_duration +
        2 * std::min(profile.feedback_timeout, c.maximum_feedback_age_s);
    if (r.duration_s <= reserve || r.duration_s > c.operation_timeout_s ||
        r.duration_s > profile.session_timeout)
      return "cycle wall-clock budget cannot reserve upper return, outer p0 release and boundary "
             "confirmation";
    if (p.origin.valid &&
        (!p.origin.tcp || p.origin.tcp->header.frame_id != "world" || !p.origin.tool_valid ||
         p.origin.tool_id != profile.tool_id || p.origin.user_frame_id != 0))
      return "measured press origin tool/world identity is invalid";
    if (p.origin.valid && p.origin.tcp)
    {
      const auto &v = p.origin.tcp->pose.position;
      const auto &q = p.origin.tcp->pose.orientation;
      const double length = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
          !std::isfinite(length) || std::abs(length - 1) > 1e-6)
        return "measured press origin position/quaternion is invalid";
    }
    return {};
  }

  CurrentStageReceipt execute_cycle(const CurrentTechniqueRequest &r,
                                    const CurrentTechniqueConfig &c, const CurrentTechniquePlan &p,
                                    const std::shared_ptr<ExecutionCancellation> &token,
                                    Clock::time_point deadline) override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    began_ = Clock::now();
    auto issue = preflight(r, c, p);
    if (!issue.empty())
      return receipt(false, issue);
    if (pending_ && (faulted_ || complete_attempted_))
      return failure("press responsibility retained; explicit original-identity recovery required");
    if (pending_ && (r.task_id != request_.task_id || r.revision != request_.revision ||
                     r.force_n != request_.force_n || r.speed_m_s != request_.speed_m_s ||
                     r.duration_s != request_.duration_s ||
                     c.press_maximum_travel_m != config_.press_maximum_travel_m ||
                     c.press_contact_threshold_n != config_.press_contact_threshold_n ||
                     c.force_profile.id != config_.force_profile.id ||
                     c.force_profile.revision != config_.force_profile.revision ||
                     c.return_speed_m_s != config_.return_speed_m_s ||
                     c.acceleration_m_s2 != config_.acceleration_m_s2))
      return receipt(false, "press repetition changed frozen group request/profile identity");
    if (!pending_)
    {
      request_ = r;
      config_ = c;
      plan_ = p;
      if (!p.origin.valid || !p.origin.tcp || p.origin.state.joint_state.name.size() != 6 ||
          p.origin.state.joint_state.position.size() != 6)
        return failure("press requires measured six-joint origin before motion");
      latest_ = unavailable_compliance_feedback();
      last_batch_ = 0;
      last_read_ns_ = 0;
      guard_id_ = r.task_id + "/revision/" + std::to_string(r.revision) + "/position_press/" +
                  massage_msgs::host_clock::instance_id();
      scene_owned_ = false;
      start_attempted_ = false;
      known_not_sent_ = true;
      complete_attempted_ = false;
      complete_confirmed_ = false;
      returned_ = false;
      maximum_force_ = maximum_travel_ = 0;
      trigger_.reset();
      upper_.reset();
      lower_.reset();
      cycle_lower_.reset();
    }
    cancellation_ = token;
    fault_.clear();
    deadline_ = r.adaptive_motion ? deadline :
        std::min(deadline, began_ + std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(r.duration_s)));
    if (!pending_)
      group_deadline_ =
          began_ + std::chrono::duration_cast<Clock::duration>(
                       std::chrono::duration<double>(c.force_profile.session_timeout));
    deadline_ = std::min(deadline_, group_deadline_);
    if (interrupted())
      return failure("press canceled or deadline expired before motion");
    GuardedPositionState entry;
    if (!read(entry, false))
      return failure(fault_);
    if (!entry.motion_stopped || !entry.feedback.read_batch.robot_idle ||
        (!pending_ && !low(entry.feedback)))
      return failure("press entry lacks stopped boundary or initial low-force/no-contact evidence");
    if (!pending_)
    {
      if (entry.active || !entry.guard_id.empty())
        return failure("another position guard retains responsibility");
      const auto measured = pose(entry.feedback);
      if (translation(measured.pose.position, p.origin.tcp->pose.position) >
              c.translation_tolerance_m ||
          angle(measured.pose.orientation, p.origin.tcp->pose.orientation) >
              c.rotation_tolerance_rad)
        return failure("canonical press origin differs from measured task entry");
      if (!clearance(entry.feedback))
        return failure("measured press entry lacks confirmed no-contact clearance");
      plan_.origin = observation(entry.feedback);
      pending_ = scene_owned_ = true;
      publish_identity();
      if (!scene_call([&] { return scene_->prepare(); }))
        return failure("scene prepare failed/unknown; partial scene responsibility retained");
      if (!scene_call([&] { return scene_->allow_tool_contact(true); }))
        return failure("scene contact permission failed/unknown; original identity retained");
      auto start_request = guarded_request(entry.feedback);
      start_attempted_ = true;
      known_not_sent_ = false;
      GuardedPositionOperation started;
      try
      {
        started = guard_->start(start_request);
      }
      catch (...)
      {
        return failure("position guard START submission unknown; original identity retained");
      }
      known_not_sent_ = started.evidence.delivery == CommandDelivery::kNotSent ||
                        (started.evidence.delivery == CommandDelivery::kReplyReceived &&
                         started.evidence.outcome == CommandOutcome::kRejected &&
                         !started.evidence.recovery_required && !started.state.active &&
                         started.state.guard_id.empty());
      if (!acknowledged(started) || !started.state.active || started.state.guard_id != guard_id_)
        return failure(
            "position guard START rejected/unknown; explicit identity-bound recovery required");
      if (!consume(started.state, true))
        return failure(fault_);
      if (!at_origin(latest_) || !low(latest_) || !started.state.motion_stopped)
        return failure("position guard START lacks stopped no-contact original-p0 evidence");
    }
    else
    {
      if (!entry.active || entry.guard_id != guard_id_ || !upper_ ||
          !at_pose(latest_, pose(*upper_)))
        return failure(
            "press repetition did not begin at learned upper point with its original guard");
    }
    returned_ = false;
    cycle_lower_.reset();
    cycle_maximum_travel_ = 0;
    fault_.clear();
    const bool learning = !lower_;
    const double return_reserve =
        2 * travel_time(config_.press_maximum_travel_m, config_.return_speed_m_s,
                        config_.acceleration_m_s2) +
        config_.force_profile.release_confirmation_duration + 2 * feedback_gap();
    down_deadline_ = deadline_ - std::chrono::duration_cast<Clock::duration>(
                                     std::chrono::duration<double>(return_reserve));
    if (Clock::now() >= down_deadline_)
      return failure("planning/start consumed reserved return budget");
    auto down = learning ? *plan_.origin.tcp : pose(*lower_);
    if (learning)
      down.pose.position.z -= config_.press_maximum_travel_m;
    PlanResult motion;
    if (!plan_motion(down, GuardedPositionPurpose::kDown, motion))
      return failure(fault_);
    if (Clock::now() >= down_deadline_)
      return failure("down planning consumed reserved return budget");
    if (!execute_motion(motion, GuardedPositionPurpose::kDown))
      return failure(fault_);
    if (!lower_ || !upper_)
      return failure(
          "descent ended without both contact/target position witnesses; no ordinary return");
    if (learning && !trigger_)
      return failure("target force was not observed during initial position teaching");
    if (pose(*upper_).pose.position.z - pose(*lower_).pose.position.z <=
        config_.translation_tolerance_m)
      return failure("learned upper/lower points have no independent down displacement");
    if (!cycle_lower_ || !at_pose(*cycle_lower_, pose(*lower_)))
      return failure("cycle lower endpoint lacks a new measured physical batch");
    if (!return_to(pose(*upper_), GuardedPositionPurpose::kReturn, false))
      return failure(fault_);
    returned_ = true;
    faulted_ = false;
    return receipt(true,
                   "one measured learned upper/lower round trip complete; group guard retained");
  }

  CurrentStageReceipt wait_until(Clock::time_point boundary,
      const std::shared_ptr<ExecutionCancellation> &token, Clock::time_point deadline) override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    began_ = Clock::now();
    cancellation_ = token;
    deadline_ = std::min(deadline, group_deadline_);
    if (!pending_ || faulted_ || complete_attempted_ || !returned_ || !upper_)
      return failure("cadence wait requires original returned-upper position guard");
    if (boundary >= deadline_)
      return failure("cadence boundary exceeds position-guard deadline");
    while (!interrupted())
    {
      GuardedPositionState s;
      if (!read(s, true)) return failure(fault_);
      if (!s.motion_stopped || !s.feedback.read_batch.robot_idle ||
          !at_pose(latest_, pose(*upper_)))
        return failure("cadence wait lost stopped learned upper endpoint");
      if (Clock::now() >= boundary && observation(latest_).sampled_at >= boundary)
        return receipt(true, "cadence boundary covered by fresh position-guard feedback");
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return failure("cadence wait canceled or deadline expired");
  }

  CurrentStageReceipt finish(Clock::time_point deadline) override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!pending_)
      return released_receipt_;
    began_ = Clock::now();
    if (deadline != Clock::time_point::max())
      deadline_ = std::min(deadline, group_deadline_);
    if (faulted_ && !complete_attempted_)
      return failure("faulted press requires explicit original-identity recovery before finish");
    return finish_impl();
  }

  CurrentStageReceipt abort() override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!pending_)
      return receipt(false, "no active guarded press responsibility");
    faulted_ = true;
    contact_->cancel();
    if (!known_not_sent_ && !complete_confirmed_)
    {
      try
      {
        guard_->stop();
      }
      catch (...)
      {
      }
    }
    GuardedPositionState current;
    read(current, !known_not_sent_ && !complete_confirmed_, true);
    return receipt(false,
                   "press stopped/stop requested; original identity retained; no automatic return");
  }

  CurrentStageReceipt recover(const std::string &task_id, std::uint64_t revision,
                              const std::shared_ptr<ExecutionCancellation> &token,
                              Clock::time_point deadline) override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    began_ = Clock::now();
    if (!pending_ || task_id != request_.task_id || revision != request_.revision)
      return receipt(false,
                     "recovery requires the original press task/revision/position guard identity");
    cancellation_ = token;
    fault_.clear();
    recovering_ = true;
    allow_entry_gap_ = true;
    struct ResetRecovery
    {
      bool &value;
      bool &gap;
      ~ResetRecovery()
      {
        value = false;
        gap = false;
      }
    } reset{recovering_, allow_entry_gap_};
    deadline_ =
        std::min(deadline,
                 began_ + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(
                              config_.force_profile.release_timeout)));
    if (interrupted())
      return failure("press recovery canceled or expired");
    if (known_not_sent_)
    {
      GuardedPositionState current;
      if (!read(current, false) || current.active || !current.guard_id.empty() ||
          !current.motion_stopped || !at_origin(latest_) || !low(latest_) || !clearance(latest_))
        return failure("scene-only cleanup requires independently measured stopped no-contact p0");
      if (scene_owned_ && !scene_call([&] { return scene_->restore(); }))
        return failure("scene-only restoration failed/unknown");
      scene_owned_ = false;
      pending_ = false;
      faulted_ = false;
      publish_identity();
      auto done =
          receipt(true, "scene-only responsibility restored; guard START was known not sent");
      done.control_released = true;
      // Known no-write plus measured no-contact and restored scene proves this
      // episode never changed controller configuration. Keep the raw driver's
      // configuration/COMPLETE flags untouched in force_feedback.
      done.configuration_restored = true;
      done.recovery_required = done.actual.recovery_required = false;
      released_receipt_ = done;
      return done;
    }
    // COMPLETE unknown is reconciled before any new motion; never replay a completed press.
    GuardedPositionState current;
    if (!read(current, false))
      return failure(fault_);
    if (current.completion_confirmed && !current.active && current.guard_id.empty() &&
        current.completed_guard_id == guard_id_)
    {
      complete_confirmed_ = true;
      return finish_impl();
    }
    if (!current.active || current.guard_id != guard_id_)
      return failure("original position guard is unconfirmed; recovery cannot recreate START");
    GuardedPositionOperation stopped;
    try
    {
      stopped = guard_->stop();
    }
    catch (...)
    {
      return failure("explicit recovery STOP submission unknown");
    }
    if (!acknowledged(stopped))
      return failure("explicit recovery STOP unconfirmed");
    const auto after_stop = stopped.state.feedback.read_batch;
    if (!wait_new(after_stop.batch_id, after_stop.start_monotonic_ns, true,
                  [](const GuardedPositionState &s)
                  { return s.motion_stopped && s.feedback.read_batch.robot_idle; }))
      return failure(fault_);
    if (!return_to(*plan_.origin.tcp, GuardedPositionPurpose::kFinalRelease, true))
      return failure(fault_);
    returned_ = true;
    faulted_ = false;
    return finish_impl();
  }

  GuardedPressIdentity pending_identity() const override
  {
    std::lock_guard<std::mutex> lock(identity_mutex_);
    return identity_snapshot_;
  }
  void retain_recovery_identity() override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    // The Flow owner performs an independent exit read after finish. A failed
    // handoff read retains the already completed identity without any new START.
    if (pending_ || (!guard_id_.empty() &&
                     (complete_confirmed_ || (known_not_sent_ && released_receipt_.success))))
    {
      pending_ = true;
      faulted_ = true;
      publish_identity();
    }
  }

private:
  template <typename Operation> bool scene_call(Operation operation)
  {
    try
    {
      return operation();
    }
    catch (...)
    {
      return false;
    }
  }
  void record_measured_peak(const Feedback &sample)
  {
    maximum_force_ =
        std::max(maximum_force_, config_.force_profile.compressive_force_sign * sample.wrench[2]);
    if (plan_.origin.tcp)
      maximum_travel_ =
          std::max(maximum_travel_, plan_.origin.tcp->pose.position.z - sample.tcp_position[2]);
  }
  std::string candidate_error(const Feedback &candidate, const Feedback &before, double threshold,
                              bool strict) const
  {
    const auto error = sample_error(candidate);
    if (!error.empty())
      return error;
    const auto &batch = candidate.read_batch;
    if (batch.batch_id <= before.read_batch.batch_id ||
        batch.start_monotonic_ns <= before.read_batch.start_monotonic_ns ||
        batch.batch_id > latest_.read_batch.batch_id ||
        batch.start_monotonic_ns > latest_.read_batch.start_monotonic_ns)
      return "first candidate is outside this descent's canonical observation interval";
    const double force = config_.force_profile.compressive_force_sign * candidate.wrench[2];
    if (strict ? force <= threshold : force < threshold)
      return "first candidate does not prove its configured force threshold";
    return {};
  }
  bool interrupted() const
  {
    return (cancellation_ && cancellation_->canceled()) || Clock::now() >= deadline_;
  }
  void publish_identity()
  {
    std::lock_guard<std::mutex> lock(identity_mutex_);
    identity_snapshot_ = {pending_, request_.task_id, request_.revision, guard_id_};
  }
  double feedback_gap() const
  {
    return std::min(config_.force_profile.feedback_timeout, config_.maximum_feedback_age_s);
  }
  bool at_pose(const Feedback &f, const geometry_msgs::msg::PoseStamped &target) const
  {
    return translation(pose(f).pose.position, target.pose.position) <=
               config_.translation_tolerance_m &&
           angle(pose(f).pose.orientation, target.pose.orientation) <=
               config_.rotation_tolerance_rad;
  }
  bool at_origin(const Feedback &f) const
  {
    return plan_.origin.tcp && at_pose(f, *plan_.origin.tcp);
  }
  bool low(const Feedback &f) const
  {
    const auto &p = config_.force_profile;
    return norm3(f.wrench, 0) <= p.release_threshold &&
           norm3(f.wrench, 3) <= p.release_torque_threshold &&
           norm3(f.read_batch.compensated_wrench_raw, 0) <= p.release_threshold &&
           norm3(f.read_batch.compensated_wrench_raw, 3) <= p.release_torque_threshold;
  }
  bool clearance(const Feedback &f) const
  {
    const auto &p = config_.force_profile;
    return f.tcp_position[2] - p.surface[2] >=
           p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty;
  }
  std::string sample_error(const Feedback &f) const
  {
    const auto &b = f.read_batch;
    const auto &p = config_.force_profile;
    const auto now = massage_msgs::host_clock::monotonic_ns();
    if (f.stale || !b.valid || f.feedback_source != "state_sdk" || b.feedback_source != "state_sdk")
      return "canonical STATE invalid/stale/source unknown";
    if (b.host_id != massage_msgs::host_clock::host_id() ||
        b.boot_id != massage_msgs::host_clock::boot_id() || b.reader_instance_id.empty() ||
        !b.batch_id)
      return "STATE host/boot/reader/batch identity invalid";
    const auto prefix = b.host_id + "/" + b.boot_id + "/" + b.reader_instance_id + "/";
    if (plan_.origin.source.rfind(prefix, 0) != 0)
      return "STATE reader/source differs from frozen origin";
    if (b.start_monotonic_ns <= 0 || b.end_monotonic_ns < b.start_monotonic_ns ||
        b.end_monotonic_ns > now || (now - b.start_monotonic_ns) * 1e-9 > feedback_gap())
      return "STATE physical read interval expired/invalid";
    for (double age : {f.age, f.tcp_age, f.mode_age})
      if (!std::isfinite(age) || age < 0 || age > feedback_gap())
        return "STATE signal age invalid";
    if (!b.sensor_health_available || !b.sensor_healthy || b.sensor_error_code)
      return "STATE sensor health unknown/fault";
    if (!b.robot_state_valid || !b.robot_powered || !b.robot_enabled || !b.robot_motion_allowed)
      return "same-batch robot power/enable/motion permission unknown/fault";
    if (!f.mode_valid || !b.mode_valid || f.force_enabled || b.force_enabled || f.release_active ||
        !f.session_id.empty() || !b.session_id.empty() ||
        (!recovering_ && f.status == ComplianceStatus::kFault))
      return "native force must remain OFF with no native force/release session";
    if (!b.tool_valid || !b.joints_valid || b.tool_id != p.tool_id || b.user_frame_id != 0 ||
        b.tool_tcp_mm_rad != plan_.origin.tool_tcp_mm_rad || b.torque_reference != 1 ||
        (b.force_frame != 0 && b.force_frame != 1))
      return "frozen tool/world/TCP force reference changed/unknown";
    if (b.signal_names.empty() || b.signal_names.size() != b.signal_error_codes.size() ||
        b.signal_names.size() != b.signal_start_monotonic_ns.size() ||
        b.signal_names.size() != b.signal_end_monotonic_ns.size())
      return "aligned SDK signal result domains missing";
    for (std::size_t j = 0; j < b.signal_names.size(); ++j)
      if (b.signal_start_monotonic_ns[j] < b.start_monotonic_ns ||
          b.signal_end_monotonic_ns[j] < b.signal_start_monotonic_ns[j] ||
          b.signal_end_monotonic_ns[j] > b.end_monotonic_ns)
        return "SDK signal physical read intervals are outside canonical batch";
    for (const auto *name :
         {"mode", "get_tcp_position", "get_torque_sensor_data", "get_ft_ctrl_frame",
          "get_torque_ref_point", "get_joint_position", "get_tool_id", "get_tool_data",
          "get_user_frame_id", "get_robot_status_simple", "get_motion_status", "get_program_state",
          "is_in_drag_mode"})
      if (std::find(b.signal_names.begin(), b.signal_names.end(), name) == b.signal_names.end())
        return std::string("aligned SDK signal missing: ") + name;
    for (auto code : b.signal_error_codes)
      if (code)
        return "aligned SDK signal read failed";
    if (f.joint_names.size() != 6 || f.joint_positions.size() != 6)
      return "canonical STATE lacks six aligned joints";
    for (std::size_t j = 0; j < 6; ++j)
    {
      if (!std::isfinite(b.tool_tcp_mm_rad[j]) || !std::isfinite(b.tcp_raw_mm_rad[j]) ||
          !std::isfinite(b.joint_position_rad[j]) || !std::isfinite(f.joint_positions[j]) ||
          f.joint_names[j] != "joint_" + std::to_string(j + 1) ||
          std::abs(f.joint_positions[j] - b.joint_position_rad[j]) > 1e-9)
        return "STATE raw pose/joint/tool alignment invalid";
      const auto &initial = plan_.origin.state.joint_state;
      const auto it = std::find(initial.name.begin(), initial.name.end(), f.joint_names[j]);
      if (it == initial.name.end() ||
          std::size_t(it - initial.name.begin()) >= initial.position.size() ||
          !std::isfinite(initial.position[it - initial.name.begin()]) ||
          std::abs(initial.position[it - initial.name.begin()] - b.joint_position_rad[j]) >
              p.maximum_joint_displacement)
        return "STATE joint displacement exceeded frozen profile";
      if (!std::isfinite(f.wrench[j]) || !std::isfinite(b.compensated_wrench_raw[j]) ||
          std::abs(f.wrench[j]) >= p.maximum_wrench[j] ||
          std::abs(b.compensated_wrench_raw[j]) >= p.maximum_sensor_wrench[j])
        return "STATE world/raw six-axis force/torque protection exceeded";
    }
    // Independently verify the supplied world wrench against the cabinet frame, TCP reference and
    // raw batch.
    const auto q = rotation(b.tcp_raw_mm_rad);
    const double x = q.x, y = q.y, z = q.z, w = q.w;
    const std::array<double, 9> matrix{
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),
        2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)};
    for (std::size_t offset : {0u, 3u})
      for (std::size_t j = 0; j < 3; ++j)
      {
        double expected = b.compensated_wrench_raw[offset + j];
        if (b.force_frame == 0)
        {
          expected = 0;
          for (std::size_t k = 0; k < 3; ++k)
            expected += matrix[3 * j + k] * b.compensated_wrench_raw[offset + k];
        }
        if (std::abs(expected - f.wrench[offset + j]) > 1e-8)
          return "world wrench does not match raw same-batch TCP transform";
      }
    for (std::size_t j = 0; j < 3; ++j)
      if (!std::isfinite(f.tcp_position[j]) ||
          std::abs(f.tcp_position[j] - b.tcp_raw_mm_rad[j] * .001) > 1e-9)
        return "STATE world TCP differs from aligned raw batch";
    if (std::abs(f.wrench[2]) >= p.maximum_normal_force)
      return "hard maximum normal force exceeded";
    if (!plan_.origin.tcp ||
        angle(q, plan_.origin.tcp->pose.orientation) > config_.rotation_tolerance_rad)
      return "press orientation changed";
    const auto &origin = plan_.origin.tcp->pose.position;
    const double down = origin.z - f.tcp_position[2];
    if (down < -config_.translation_tolerance_m || down > config_.press_maximum_travel_m + 1e-12 ||
        std::hypot(f.tcp_position[0] - origin.x, f.tcp_position[1] - origin.y) >
            config_.translation_tolerance_m ||
        translation(pose(f).pose.position, origin) > p.maximum_total_displacement ||
        p.surface[2] - f.tcp_position[2] >
            p.maximum_depth + p.surface_uncertainty + p.tcp_uncertainty ||
        std::hypot(f.tcp_position[0] - p.surface[0], f.tcp_position[1] - p.surface[1]) >
            p.maximum_lateral)
      return "press down/lateral/depth/total displacement protection exceeded";
    return {};
  }

  bool consume(const GuardedPositionState &s, bool require_active)
  {
    const auto error = sample_error(s.feedback);
    if (!s.success || !error.empty())
    {
      fault_ = error.empty() ? "position guard STATE unavailable" : error;
      latest_ = s.feedback;
      return false;
    }
    if (require_active && (!s.active || s.guard_id != guard_id_))
    {
      fault_ = "original position guard identity lost";
      return false;
    }
    if (s.active && s.guard_id != guard_id_)
    {
      fault_ = "foreign position guard identity";
      return false;
    }
    const auto &b = s.feedback.read_batch;
    if (last_batch_ && (b.batch_id < last_batch_ || b.start_monotonic_ns < last_read_ns_))
    {
      fault_ = "STATE batch sequence/time regressed";
      return false;
    }
    if (last_batch_ && b.batch_id == last_batch_ &&
        (b != latest_.read_batch || s.feedback.wrench != latest_.wrench ||
         s.feedback.tcp_position != latest_.tcp_position))
    {
      fault_ = "duplicate STATE batch identity mutated";
      return false;
    }
    if (last_batch_ && b.batch_id > last_batch_ && b.start_monotonic_ns <= last_read_ns_)
    {
      fault_ = "new STATE batch did not advance physical read time";
      return false;
    }
    if (!allow_entry_gap_ && last_batch_ && b.batch_id > last_batch_ &&
        (b.start_monotonic_ns - last_read_ns_) * 1e-9 > feedback_gap())
    {
      fault_ = "STATE physical feedback gap exceeded";
      return false;
    }
    allow_entry_gap_ = false;
    latest_ = s.feedback;
    last_batch_ = b.batch_id;
    last_read_ns_ = b.start_monotonic_ns;
    record_measured_peak(latest_);
    if (plan_.origin.tcp)
    {
      const double travel = plan_.origin.tcp->pose.position.z - latest_.tcp_position[2];
      maximum_travel_ = std::max(maximum_travel_, travel);
      cycle_maximum_travel_ = std::max(cycle_maximum_travel_, travel);
    }
    return true;
  }
  bool read(GuardedPositionState &s, bool require_active, bool ignore_interrupt = false)
  {
    if (!ignore_interrupt && interrupted())
    {
      fault_ = "press canceled or wall-clock deadline expired";
      return false;
    }
    try
    {
      s = guard_->state();
    }
    catch (...)
    {
      fault_ = "position guard STATE exception/communication unknown";
      return false;
    }
    if (!ignore_interrupt && interrupted())
    {
      fault_ = "press canceled/deadline expired after STATE wait";
      return false;
    }
    return consume(s, require_active);
  }
  template <typename Predicate>
  bool wait_new(std::uint64_t batch, std::int64_t read_ns, bool active, Predicate predicate)
  {
    const auto limit =
        std::min(deadline_, Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                               std::chrono::duration<double>(feedback_gap())));
    while (Clock::now() < limit)
    {
      GuardedPositionState s;
      if (!read(s, active))
        return false;
      if (last_batch_ > batch && last_read_ns_ > read_ns && predicate(s))
        return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    fault_ = "independent new stopped physical STATE batch not observed";
    return false;
  }
  GuardedPositionRequest guarded_request(const Feedback &origin) const
  {
    const auto &p = config_.force_profile;
    GuardedPositionRequest q;
    q.target_force_n = request_.force_n;
    q.contact_threshold_n = config_.press_contact_threshold_n;
    q.guard_id = guard_id_;
    q.task_id = request_.task_id;
    q.revision = request_.revision;
    q.origin = origin;
    q.maximum_down_distance_m = config_.press_maximum_travel_m;
    q.down_speed_m_s = request_.speed_m_s;
    q.down_acceleration_m_s2 = config_.acceleration_m_s2;
    q.return_speed_m_s = config_.return_speed_m_s;
    q.return_acceleration_m_s2 = config_.acceleration_m_s2;
    q.position_tolerance_m = config_.translation_tolerance_m;
    q.rotation_tolerance_rad = config_.rotation_tolerance_rad;
    q.maximum_feedback_gap_s = feedback_gap();
    auto &s = q.protection;
    s.request_id = guard_id_;
    s.expected_tool_id = p.tool_id;
    s.mode_switch_confirmed = p.mode_switch_confirmed;
    s.sensor_frame_confirmed = p.sensor_frame_confirmed;
    s.surface_position = p.surface;
    s.surface_uncertainty = p.surface_uncertainty + p.tcp_uncertainty;
    s.minimum_release_clearance = p.minimum_clearance;
    s.maximum_press_depth = p.maximum_depth;
    s.maximum_lateral_displacement = p.maximum_lateral;
    s.maximum_release_distance = p.maximum_release_distance;
    s.release_speed = config_.return_speed_m_s;
    s.release_acceleration = config_.acceleration_m_s2;
    s.release_force_threshold = p.release_threshold;
    s.release_torque_threshold = p.release_torque_threshold;
    s.release_confirmation_duration = p.release_confirmation_duration;
    s.release_timeout = p.release_timeout;
    s.feedback_timeout = feedback_gap();
    s.compressive_force_sign = p.compressive_force_sign;
    s.maximum_sensor_wrench = p.maximum_sensor_wrench;
    s.max_absolute_wrench = p.maximum_wrench;
    s.max_absolute_wrench[2] = std::min(s.max_absolute_wrench[2], p.maximum_normal_force);
    s.max_joint_displacement = p.maximum_joint_displacement;
    s.max_linear_displacement = p.maximum_total_displacement;
    s.timeout = p.session_timeout;
    s.cancellation = cancellation_;
    s.require_release_confirmation = true;
    return q;
  }
  bool plan_motion(const geometry_msgs::msg::PoseStamped &target, GuardedPositionPurpose purpose,
                   PlanResult &result)
  {
    if (interrupted())
    {
      fault_ = "press canceled/deadline before planning";
      return false;
    }
    MotionRequest motion;
    motion.request_id = guard_id_ +
                        (purpose == GuardedPositionPurpose::kDown ? "/down/" : "/return/") +
                        std::to_string(++motion_count_);
    motion.motion_type = MotionType::kLin;
    motion.target = PoseTarget{target};
    motion.start_state = observation(latest_).state;
    // LIN speed is an absolute profile value; normalized planner bounds stay within their valid
    // range.
    motion.velocity_scale = 1;
    motion.acceleration_scale = 1;
    motion.planning_timeout = std::chrono::duration<double>(deadline_ - Clock::now()).count();
    if (!positive(motion.planning_timeout))
    {
      fault_ = "press planning budget exhausted";
      return false;
    }
    try
    {
      result = planner_->plan(motion);
    }
    catch (...)
    {
      fault_ = "press LIN planning exception";
      return false;
    }
    if (interrupted() || !result.success || result.trajectory.joint_trajectory.points.empty())
    {
      fault_ = "press LIN planning failed/expired/empty: " + result.message;
      return false;
    }
    if (result.execution_segments.empty())
    {
      PlannedMotionSegment s;
      s.request_id = motion.request_id;
      s.motion_type = MotionType::kLin;
      s.target = motion.target;
      s.trajectory = result.trajectory;
      s.planner_id = result.planner_id;
      s.velocity_scale = motion.velocity_scale;
      s.acceleration_scale = motion.acceleration_scale;
      result.execution_segments.push_back(std::move(s));
    }
    if (result.execution_segments.size() != 1 ||
        result.execution_segments[0].motion_type != MotionType::kLin ||
        !std::holds_alternative<PoseTarget>(result.execution_segments[0].target))
    {
      fault_ = "press planner did not retain one bounded LIN target";
      return false;
    }
    auto &segment = result.execution_segments[0];
    const auto &actual_target = std::get<PoseTarget>(segment.target);
    if (actual_target.linear_cycle_count || actual_target.linear_hold_duration != 0 ||
        actual_target.pose.header.frame_id != "world" ||
        translation(actual_target.pose.pose.position, target.pose.position) > 1e-9 ||
        angle(actual_target.pose.pose.orientation, target.pose.orientation) > 1e-6)
    {
      fault_ = "press planner changed LIN geometry or inserted a hold/cycle";
      return false;
    }
    segment.desired_cartesian_speed_m_s =
        purpose == GuardedPositionPurpose::kDown ? request_.speed_m_s : config_.return_speed_m_s;
    segment.desired_cartesian_acceleration_m_s2 = config_.acceleration_m_s2;
    segment.allow_motion_time_scaling = request_.adaptive_motion.has_value();
    if (segment.allow_motion_time_scaling)
      segment.execution_timeout_s = std::chrono::duration<double>(deadline_ - Clock::now()).count();
    if (request_.adaptive_motion && purpose != GuardedPositionPurpose::kFinalRelease)
    {
      const bool down = purpose == GuardedPositionPurpose::kDown;
      const auto &timing = *request_.adaptive_motion;
      const auto &p = config_.force_profile;
      const double limit_speed = down ? request_.speed_m_s :
          std::min(config_.return_speed_m_s, p.release_speed);
      const double limit_acceleration = std::min(config_.acceleration_m_s2,
          down ? p.load_acceleration : p.release_acceleration);
      const auto chosen = adaptive_motion::linear(
          translation(pose(latest_).pose.position, target.pose.position),
          down ? timing.press_down_s : timing.press_return_s,
          limit_speed, limit_acceleration);
      if (!positive(chosen.speed_m_s) || !positive(chosen.acceleration_m_s2))
      {
        fault_ = "adaptive press motion cannot select a finite positive bounded profile";
        return false;
      }
      segment.desired_cartesian_speed_m_s = chosen.speed_m_s;
      segment.desired_cartesian_acceleration_m_s2 = chosen.acceleration_m_s2;
    }
    return true;
  }
  bool execute_motion(const PlanResult &motion, GuardedPositionPurpose purpose)
  {
    guard_->set_motion_purpose(purpose);
    const auto identity = guard_->motion_identity();
    if (identity.first != guard_id_ || identity.second != static_cast<std::uint8_t>(purpose))
    {
      fault_ = "guarded LIN identity/purpose selector unavailable";
      return false;
    }
    GuardedPositionState before;
    if (!read(before, true))
      return false;
    if (!before.motion_stopped || !before.feedback.read_batch.robot_idle)
    {
      fault_ = "guarded LIN dispatch lacks measured stopped origin";
      return false;
    }
    bool turn_requested = false;
    double reverse_z = before.feedback.tcp_position[2];
    const auto monitor = [&]
    {
      GuardedPositionState s;
      if (!read(s, true))
        return ContactMotionDecision::kFault;
      double projected = config_.force_profile.compressive_force_sign * latest_.wrench[2];
      if (purpose != GuardedPositionPurpose::kDown)
      {
        if (latest_.tcp_position[2] < reverse_z - config_.translation_tolerance_m)
        {
          fault_ = "guarded reverse path moved deeper during return/release";
          return ContactMotionDecision::kFault;
        }
        reverse_z = std::max(reverse_z, latest_.tcp_position[2]);
      }
      if (purpose == GuardedPositionPurpose::kDown)
      {
        // Teaching records the first strict > contact threshold and continues down.
        // Subsequent cycles use immutable measured positions, with hard guards still active.
        if (!lower_ && last_batch_ > before.feedback.read_batch.batch_id)
        {
          const bool upper_candidate = s.upper_feedback.read_batch.batch_id > 0;
          if (!upper_ && upper_candidate)
          {
            const auto error = candidate_error(s.upper_feedback, before.feedback,
                                               config_.press_contact_threshold_n, true);
            if (!error.empty())
            {
              fault_ = "first upper candidate invalid/expired: " + error;
              return ContactMotionDecision::kFault;
            }
          }
          if (!upper_ && (upper_candidate || projected > config_.press_contact_threshold_n))
          {
            const auto witness = latest_;
            GuardedPositionOperation registered;
            try
            {
              registered = guard_->register_upper(witness);
            }
            catch (...)
            {
              fault_ = "upper position registration submission unknown";
              return ContactMotionDecision::kFault;
            }
            if (!acknowledged(registered))
            {
              fault_ = "upper canonical position registration failed/unknown";
              return ContactMotionDecision::kFault;
            }
            if (!registered.state.upper_registered ||
                !sample_error(registered.state.upper_feedback).empty() ||
                config_.force_profile.compressive_force_sign *
                        registered.state.upper_feedback.wrench[2] <=
                    config_.press_contact_threshold_n ||
                registered.state.upper_feedback.read_batch.batch_id > witness.read_batch.batch_id)
            {
              fault_ = "driver upper registration lacks exact canonical threshold witness";
              return ContactMotionDecision::kFault;
            }
            upper_ = registered.state.upper_feedback;
            record_measured_peak(*upper_);
            // The register reply can itself contain the first target event
            // captured while that command was in flight. Consume its newer
            // physical batch and inspect that event in this same monitor turn.
            if (!consume(registered.state, true))
              return ContactMotionDecision::kFault;
            s = registered.state;
            projected = config_.force_profile.compressive_force_sign * latest_.wrench[2];
          }
          const bool lower_candidate = s.lower_feedback.read_batch.batch_id > 0;
          if (lower_candidate)
          {
            const auto error =
                candidate_error(s.lower_feedback, before.feedback, request_.force_n, false);
            if (!error.empty())
            {
              fault_ = "first lower candidate invalid/expired: " + error;
              return ContactMotionDecision::kFault;
            }
          }
          if (lower_candidate || projected >= request_.force_n)
          {
            if (!upper_ || latest_.tcp_position[2] >=
                               upper_->tcp_position[2] - config_.translation_tolerance_m)
            {
              fault_ = "target reached without a distinct lower point below learned upper";
              return ContactMotionDecision::kFault;
            }
            const auto witness = latest_;
            GuardedPositionOperation registered;
            try
            {
              registered = guard_->register_lower(witness);
            }
            catch (...)
            {
              fault_ = "lower position registration submission unknown";
              return ContactMotionDecision::kFault;
            }
            if (!acknowledged(registered))
            {
              fault_ = "lower canonical position registration failed/unknown";
              return ContactMotionDecision::kFault;
            }
            if (!registered.state.lower_registered ||
                !sample_error(registered.state.lower_feedback).empty() ||
                config_.force_profile.compressive_force_sign *
                        registered.state.lower_feedback.wrench[2] <
                    request_.force_n ||
                registered.state.lower_feedback.read_batch.batch_id > witness.read_batch.batch_id ||
                registered.state.lower_feedback.read_batch.batch_id <=
                    upper_->read_batch.batch_id ||
                registered.state.lower_feedback.tcp_position[2] >=
                    upper_->tcp_position[2] - config_.translation_tolerance_m)
            {
              fault_ = "driver lower registration lacks distinct canonical target witness";
              return ContactMotionDecision::kFault;
            }
            lower_ = trigger_ = registered.state.lower_feedback;
            record_measured_peak(*lower_);
            cycle_lower_ = latest_;
            turn_requested = true;
            // This ends only the internal LIN boundary needed for a protected reversal.
            // There is no business stop/hold or post-target stability wait.
            return ContactMotionDecision::kStop;
          }
        }
        else if (lower_ && at_pose(latest_, pose(*lower_)))
        {
          cycle_lower_ = latest_;
          turn_requested = true;
          return ContactMotionDecision::kStop;
        }
        if (Clock::now() >= down_deadline_)
        {
          fault_ = "down deadline reached reserved return/release budget";
          return ContactMotionDecision::kFault;
        }
      }

      return ContactMotionDecision::kContinue;
    };
    ContactMotionResult executed;
    try
    {
      executed = contact_->execute(motion, monitor);
    }
    catch (...)
    {
      fault_ = "guarded LIN submission/execution unknown";
      return false;
    }
    if (!executed.stop_confirmed || executed.execution_evidence.stop != StopEvidence::Confirmed ||
        executed.execution_evidence.submission != MotionSubmission::Submitted ||
        executed.execution_responsibility != ExecutionResponsibility::None ||
        contact_->execution_responsibility() != ExecutionResponsibility::None)
    {
      fault_ = "guarded LIN submission/stop responsibility unconfirmed";
      return false;
    }
    const std::string prior = fault_;
    GuardedPositionOperation stopped;
    try
    {
      stopped = guard_->stop();
    }
    catch (...)
    {
      fault_ = "position guard STOP submission unknown";
      return false;
    }
    if (!acknowledged(stopped))
    {
      fault_ = "position guard STOP unconfirmed";
      return false;
    }
    const auto &b = stopped.state.feedback.read_batch;
    if (!wait_new(b.batch_id, b.start_monotonic_ns, true, [](const GuardedPositionState &s)
                  { return s.motion_stopped && s.feedback.read_batch.robot_idle; }))
      return false;
    if (!prior.empty())
    {
      fault_ = prior;
      return false;
    }
    if (!executed.success && !turn_requested)
    {
      fault_ = "guarded LIN execution failed: " + executed.message;
      return false;
    }
    if (purpose == GuardedPositionPurpose::kDown && lower_)
    {
      if (!at_pose(latest_, pose(*lower_)))
      {
        fault_ = "actual turnaround stopped beyond the learned lower endpoint tolerance";
        return false;
      }
      // A short LIN can finish before the executor's first monitor poll. The
      // independent post-stop batch still supplies this cycle's lower evidence.
      cycle_lower_ = latest_;
    }
    return true;
  }
  bool return_to(const geometry_msgs::msg::PoseStamped &target, GuardedPositionPurpose purpose,
                 bool recovery)
  {
    if (interrupted())
    {
      fault_ = "press return/recovery canceled or deadline expired";
      return false;
    }
    GuardedPositionState s;
    if (!read(s, true))
      return false;
    if (!s.motion_stopped || !s.feedback.read_batch.robot_idle)
    {
      fault_ = "return requires independent stopped state";
      return false;
    }
    const double start_down = plan_.origin.tcp->pose.position.z - latest_.tcp_position[2];
    if (start_down < -config_.translation_tolerance_m ||
        start_down > config_.press_maximum_travel_m + 1e-12)
    {
      fault_ = "return is outside frozen reverse path";
      return false;
    }
    if (!at_pose(latest_, target))
    {
      const double distance = translation(pose(latest_).pose.position, target.pose.position);
      const double reserve =
          travel_time(distance, config_.return_speed_m_s, config_.acceleration_m_s2) +
          config_.force_profile.release_confirmation_duration + feedback_gap();
      if (std::chrono::duration<double>(deadline_ - Clock::now()).count() <= reserve)
      {
        fault_ = "remaining wall-clock budget cannot cover guarded return";
        return false;
      }
      PlanResult motion;
      if (!plan_motion(target, purpose, motion))
        return false;
      if (!execute_motion(motion, purpose))
        return false;
    }
    else if (!recovery)
    {
      fault_ = "ordinary cycle return has no measured reverse displacement";
      return false;
    }
    // The cycle returns to taught contact upper; only FINAL_RELEASE requires low-force/no-contact
    // p0.
    const auto after_batch = last_batch_;
    const auto after_read = last_read_ns_;
    std::int64_t low_since = 0;
    while (!interrupted())
    {
      GuardedPositionState returned;
      if (!read(returned, true))
        return false;
      if (last_batch_ > after_batch && last_read_ns_ > after_read && returned.motion_stopped &&
          returned.feedback.read_batch.robot_idle && at_pose(latest_, target) &&
          (purpose != GuardedPositionPurpose::kFinalRelease ||
           (low(latest_) && clearance(latest_))))
      {
        if (!low_since)
          low_since = last_read_ns_;
        if (purpose != GuardedPositionPurpose::kFinalRelease ||
            (last_read_ns_ - low_since) * 1e-9 >=
                config_.force_profile.release_confirmation_duration)
          return true;
      }
      else
      {
        low_since = 0;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    fault_ = "return lacks independent stopped learned-upper/original-p0 evidence";
    return false;
  }
  CurrentStageReceipt finish_impl()
  {
    if (!returned_ && !complete_attempted_)
      return failure("finish requires completed learned-position cycle or explicit recovery");
    if (interrupted())
      return failure("press finish canceled or deadline expired");
    if (!complete_attempted_ && !complete_confirmed_ && !at_origin(latest_))
    {
      if (!return_to(*plan_.origin.tcp, GuardedPositionPurpose::kFinalRelease, true))
        return failure(fault_);
    }
    GuardedPositionState before;
    if (!read(before, false))
      return failure(fault_);
    if (!before.motion_stopped || !latest_.read_batch.robot_idle || !at_origin(latest_) ||
        !low(latest_) || !clearance(latest_))
      return failure("finish lacks new stopped, low-force, separated original-p0 evidence");
    if (!complete_confirmed_)
    {
      if (before.completion_confirmed && !before.active && before.guard_id.empty() &&
          before.completed_guard_id == guard_id_)
        complete_confirmed_ = true;
      else
      {
        if (complete_attempted_)
          return failure("COMPLETE outcome unknown; awaiting original completed guard identity");
        if (!before.active || before.guard_id != guard_id_)
          return failure("finish original active guard identity unknown");
        complete_attempted_ = true;
        GuardedPositionOperation completed;
        try
        {
          completed = guard_->complete();
        }
        catch (...)
        {
          return failure("position guard COMPLETE submission unknown; original identity retained");
        }
        const auto &b = completed.state.feedback.read_batch;
        // Even a positive reply must be checked with an independent physical STATE after
        // completion.
        if (!wait_new(b.batch_id, b.start_monotonic_ns, false,
                      [&](const GuardedPositionState &s)
                      {
                        return !s.active && s.guard_id.empty() && s.completion_confirmed &&
                               s.completed_guard_id == guard_id_ && s.motion_stopped &&
                               s.feedback.read_batch.robot_idle && at_origin(s.feedback) &&
                               low(s.feedback) && clearance(s.feedback);
                      }))
          return failure("COMPLETE not independently reconciled: " + fault_);
        complete_confirmed_ = true;
      }
    }
    if (scene_owned_ && !scene_call([&] { return scene_->restore(); }))
      return failure(
          "scene restoration failed/unknown after guard completion; original identity retained");
    scene_owned_ = false;
    pending_ = false;
    faulted_ = false;
    publish_identity();
    auto done = receipt(
        true,
        "guarded press group complete; original guard completion and scene restoration confirmed");
    done.control_released = done.configuration_restored = true;
    done.recovery_required = done.actual.recovery_required = false;
    released_receipt_ = done;
    return done;
  }
  FlowObservation observation(const Feedback &f) const
  {
    FlowObservation o;
    const auto &b = f.read_batch;
    o.valid = sample_error(f).empty();
    o.powered = b.robot_state_valid && b.robot_powered;
    o.enabled = b.robot_state_valid && b.robot_enabled;
    o.motion_allowed = b.robot_state_valid && b.robot_motion_allowed;
    o.idle = b.robot_state_valid && b.robot_idle;
    o.mode_valid = f.mode_valid && b.mode_valid;
    o.force_disabled = o.mode_valid && !f.force_enabled && !b.force_enabled;
    o.recovery_required = pending_;
    o.source = plan_.origin.source;
    o.sequence = b.batch_id;
    o.sampled_at = Clock::time_point(std::chrono::nanoseconds(b.start_monotonic_ns));
    o.tool_valid = b.tool_valid;
    o.tool_id = b.tool_id;
    o.user_frame_id = b.user_frame_id;
    o.tool_tcp_mm_rad = b.tool_tcp_mm_rad;
    o.state.is_diff = false;
    o.state.joint_state.name = f.joint_names;
    o.state.joint_state.position = f.joint_positions;
    o.tcp = pose(f);
    return o;
  }
  CurrentStageReceipt receipt(bool success, const std::string &message) const
  {
    CurrentStageReceipt r;
    r.message = message;
    r.position_guard_id = guard_id_;
    r.maximum_force_n = maximum_force_;
    r.maximum_travel_m = maximum_travel_;
    r.force_trigger_feedback = trigger_;
    r.press_positions_learned = upper_.has_value() && lower_.has_value();
    if (upper_)
      r.press_upper_pose = pose(*upper_);
    if (lower_)
      r.press_lower_pose = pose(*lower_);
    r.press_lower_feedback = cycle_lower_;
    r.actual_duration_s = std::chrono::duration<double>(Clock::now() - began_).count();
    r.actual = observation(latest_);
    r.feedback_valid = r.actual.valid;
    r.force_feedback = latest_;
    r.success = success && r.feedback_valid;
    r.force_target_confirmed = trigger_.has_value() && returned_;
    r.motion_ended = r.feedback_valid && r.actual.idle && contact_ &&
                     contact_->execution_responsibility() == ExecutionResponsibility::None;
    r.stop_confirmed = r.motion_ended && latest_.stop_confirmed;
    r.mode_exited = r.feedback_valid && r.actual.force_disabled;
    r.unloaded = r.feedback_valid && low(latest_);
    r.separated = r.unloaded && clearance(latest_) && at_origin(latest_);
    r.control_released = complete_confirmed_ && !pending_;
    r.configuration_restored = r.control_released && !scene_owned_;
    r.recovery_required = pending_;
    return r;
  }
  CurrentStageReceipt failure(const std::string &message)
  {
    if (pending_)
      faulted_ = true;
    // An unknown submit/cancellation still needs a stop request, while ownership
    // and all original identities remain intact. This never plans a return.
    if (pending_ && start_attempted_ && !known_not_sent_ && !complete_attempted_)
    {
      try
      {
        contact_->cancel();
      }
      catch (...)
      {
      }
      try
      {
        guard_->stop();
      }
      catch (...)
      {
      }
    }
    fault_ = message;
    return receipt(false, message);
  }

  std::shared_ptr<IGuardedPositionController> guard_;
  std::shared_ptr<IMotionPlanner> planner_;
  std::shared_ptr<IContactMotionExecutor> contact_;
  std::shared_ptr<IContactSceneManager> scene_;
  mutable std::recursive_mutex mutex_;
  mutable std::mutex identity_mutex_;
  GuardedPressIdentity identity_snapshot_;
  CurrentTechniqueRequest request_;
  CurrentTechniqueConfig config_;
  CurrentTechniquePlan plan_;
  Feedback latest_{unavailable_compliance_feedback()};
  std::optional<Feedback> trigger_, upper_, lower_, cycle_lower_;
  CurrentStageReceipt released_receipt_;
  std::shared_ptr<ExecutionCancellation> cancellation_;
  Clock::time_point began_{Clock::now()}, deadline_{}, down_deadline_{}, group_deadline_{};
  std::uint64_t last_batch_{0}, motion_count_{0};
  std::int64_t last_read_ns_{0};
  std::string guard_id_, fault_;
  bool recovering_{false}, allow_entry_gap_{false};
  bool pending_{false}, faulted_{false}, scene_owned_{false}, start_attempted_{false},
      known_not_sent_{true};
  bool complete_attempted_{false}, complete_confirmed_{false}, returned_{false};
  double maximum_force_{0}, maximum_travel_{0}, cycle_maximum_travel_{0};
};
} // namespace

std::shared_ptr<IGuardedPressCycle> make_guarded_press_cycle(
    std::shared_ptr<IGuardedPositionController> guard, std::shared_ptr<IMotionPlanner> planner,
    std::shared_ptr<IContactMotionExecutor> contact, std::shared_ptr<IContactSceneManager> scene)
{
  return std::make_shared<GuardedPressCycle>(std::move(guard), std::move(planner),
                                             std::move(contact), std::move(scene));
}
} // namespace massage_task
