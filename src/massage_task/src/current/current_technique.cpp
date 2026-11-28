#include "massage_task/current_technique.hpp"

#include <stdexcept>
#include <limits>
#include "current_technique_geometry.hpp"
#include "adaptive_motion.hpp"
#include "massage_motion/trajectory_endpoint_error.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/press_sample_checks.hpp"
#include "massage_msgs/current_technique_schedule.hpp"
#include "../validation_support.hpp"

namespace massage_task
{
namespace
{
using namespace current_detail;

void resolve_motion_timing(CurrentTechniqueRequest &request, const CurrentTechniqueConfig &config)
{
  const auto schedule = massage_msgs::current_technique::schedule(
      request.frequency_per_min, request.run_duration_s);
  if (!schedule.error.empty() || !request.parameter_error.empty()) return;
  const auto &p = config.force_profile;
  const bool press = request.technique == massage_motion::TechniquePathType::kPress;
  const double cap = press ? p.load_speed : p.compliance_speed;
  const double acceleration = press ? std::min(config.acceleration_m_s2, p.load_acceleration) :
      config.acceleration_m_s2;
  if (!positive(cap) || !positive(acceleration)) return;  // Named config validation follows.
  CurrentAdaptiveTiming timing;
  timing.requested_period_s = schedule.period_s;
  timing.speed_limit_m_s = cap;
  timing.acceleration_limit_m_s2 = acceleration;
  const double boundary = config.sample_period_s +
      2 * std::min(config.maximum_feedback_age_s, p.feedback_timeout);
  if (press)
  {
    const double d = config.press_maximum_travel_m;
    const double up_speed = std::min(config.return_speed_m_s, p.release_speed);
    const double up_acceleration = std::min(config.acceleration_m_s2, p.release_acceleration);
    const double down = adaptive_motion::linear_minimum_time(d, cap, acceleration);
    const double up = adaptive_motion::linear_minimum_time(d, up_speed, up_acceleration);
    if (!positive(down) || !positive(up)) return;
    const double overhead = boundary + p.release_confirmation_duration;
    timing.active_s = std::max(schedule.period_s - overhead, std::max(down + up, 2 * up));
    timing.period_s = timing.active_s + overhead;
    timing.press_down_s = timing.active_s * down / (down + up);
    timing.press_return_s = timing.active_s * up / (down + up);
    const auto selected = adaptive_motion::linear(d, timing.press_down_s, cap, acceleration);
    timing.speed_m_s = selected.speed_m_s;
    timing.acceleration_m_s2 = selected.acceleration_m_s2;
  }
  else
  {
    double first = 0, second = 0, overhead = boundary;
    double session_active_budget = std::numeric_limits<double>::infinity();
    if (request.technique == massage_motion::TechniquePathType::kPush)
    {
      first = push_length(request, config);
      const double return_cap = std::min({cap, config.return_speed_m_s, p.release_speed});
      const double release_acceleration = std::min(config.acceleration_m_s2, p.release_acceleration);
      if (!positive(return_cap) || !positive(release_acceleration) || !positive(config.lift_m)) return;
      const auto release = adaptive_motion::quintic(0, config.lift_m, 0, return_cap, release_acceleration);
      const auto back = adaptive_motion::quintic(0, first, 0,
          std::min(cap, config.return_speed_m_s), acceleration);
      const auto down = adaptive_motion::quintic(0, config.lift_m, 0,
          std::min(cap, config.return_speed_m_s), acceleration);
      const double contact_overhead = p.search_timeout + p.build_timeout +
          std::max(p.release_timeout, release.duration_s);
      overhead += contact_overhead;
      session_active_budget = p.session_timeout - contact_overhead - boundary;
      if (schedule.cycles > 1) overhead += back.duration_s + down.duration_s;
    }
    else
    {
      const auto bounds = adaptive_motion::spiral_bounds(request.radius_m, config.spiral_turns);
      first = bounds.first; second = bounds.second;
    }
    const auto selected = adaptive_motion::quintic(
        std::min(schedule.period_s - overhead, session_active_budget),
        first, second, cap, acceleration);
    if (!positive(selected.duration_s)) return;
    timing.active_s = selected.duration_s;
    timing.period_s = std::max(schedule.period_s, selected.duration_s + overhead);
    timing.speed_m_s = selected.speed_m_s;
    timing.acceleration_m_s2 = selected.acceleration_m_s2;
  }
  if (!positive(timing.period_s) || !positive(timing.speed_m_s)) return;
  timing.limited = timing.period_s > schedule.period_s + 1e-9;
  if (timing.limited) timing.reason = "speed_acceleration_or_transition_budget";
  const double tail = std::max(0.0, request.run_duration_s - schedule.cycles * schedule.period_s);
  timing.planned_duration_s = schedule.cycles * timing.period_s + tail;
  request.duration_s = timing.period_s;
  request.speed_m_s = timing.speed_m_s;
  request.adaptive_motion = timing;
}

bool valid_pose(const geometry_msgs::msg::PoseStamped &pose)
{
  const auto &p = pose.pose.position;
  const auto &q = pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return !pose.header.frame_id.empty() && std::isfinite(p.x) && std::isfinite(p.y) &&
      std::isfinite(p.z) && std::isfinite(norm) && std::abs(norm - 1.0) < 1e-6;
}

bool pose_matches(const geometry_msgs::msg::PoseStamped &a,
                  const geometry_msgs::msg::PoseStamped &b, const CurrentTechniqueConfig &config)
{
  if (!valid_pose(a) || !valid_pose(b) || a.header.frame_id != b.header.frame_id)
    return false;
  const auto &p = a.pose.position;
  const auto &r = b.pose.position;
  const auto &q = a.pose.orientation;
  const auto &s = b.pose.orientation;
  const double dot = std::min(1.0, std::abs(q.x * s.x + q.y * s.y + q.z * s.z + q.w * s.w));
  return std::hypot(std::hypot(p.x - r.x, p.y - r.y), p.z - r.z) <=
      config.translation_tolerance_m && 2.0 * std::acos(dot) <= config.rotation_tolerance_rad;
}

bool observation_valid(const FlowObservation &value, const CurrentTechniqueConfig &config)
{
  const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - value.sampled_at).count();
  return value.valid && value.powered && value.enabled && value.motion_allowed &&
      value.tool_valid && value.tool_id >= 0 && value.user_frame_id == 0 && value.tcp &&
      valid_pose(*value.tcp) && value.tcp->header.frame_id == config.frame_id &&
      !value.source.empty() && value.sequence > 0U && age >= 0.0 &&
      age <= config.maximum_feedback_age_s && !value.state.is_diff &&
      std::all_of(value.tool_tcp_mm_rad.begin(), value.tool_tcp_mm_rad.end(),
                  [](double x) { return std::isfinite(x); }) &&
      massage_motion::calculate_joint_target_error(value.state.joint_state.name,
          value.state.joint_state.position, value.state.joint_state).valid;
}

bool same_identity(const FlowObservation &a, const FlowObservation &b)
{
  return a.source == b.source && a.tool_id == b.tool_id &&
      a.user_frame_id == b.user_frame_id && a.tool_tcp_mm_rad == b.tool_tcp_mm_rad;
}

bool contact_endpoint_matches(const geometry_msgs::msg::PoseStamped &nominal,
    const FlowObservation &actual, const CurrentTechniqueConfig &config)
{
  // 法向由原生力控调节；验证切向终点、入口姿态及法向深度预算，不能把
  // 名义位置完全重合当成目标力受控。
  auto projected = *actual.tcp;
  const auto &p = nominal.pose.position;
  auto &a = projected.pose.position;
  const auto &n = *config.normal;
  const double normal_error = (a.x - p.x) * n[0] + (a.y - p.y) * n[1] + (a.z - p.z) * n[2];
  a.x -= normal_error * n[0];
  a.y -= normal_error * n[1];
  a.z -= normal_error * n[2];
  return std::abs(normal_error) <= config.force_profile.maximum_depth &&
      pose_matches(nominal, projected, config);
}

std::string config_error(const CurrentTechniqueConfig &config, bool press = false)
{
  if (config.frame_id != "world" || !config.normal || !config.tangent)
    return "缺少明确的 world 法向/切向配置，禁止默认沿世界 Z 轴";
  double nn = 0.0;
  double uu = 0.0;
  double nu = 0.0;
  for (std::size_t i = 0; i < 3U; ++i)
  {
    nn += (*config.normal)[i] * (*config.normal)[i];
    uu += (*config.tangent)[i] * (*config.tangent)[i];
    nu += (*config.normal)[i] * (*config.tangent)[i];
  }
  if (!std::isfinite(nn) || !std::isfinite(uu) || !std::isfinite(nu) ||
      std::abs(nn - 1.0) > 1e-6 || std::abs(uu - 1.0) > 1e-6 || std::abs(nu) > 1e-6)
    return "法向 n 和切向 u 必须是正交单位向量，v=n×u";
  struct RequiredValue { const char *name; double value; const char *unit; };
  const RequiredValue required[] = {
      {"current_technique.return_speed_mm_s", config.return_speed_m_s * 1000.0, "mm/s"},
      {"current_technique.acceleration_mm_s2", config.acceleration_m_s2 * 1000.0, "mm/s^2"},
      {"current_technique.sample_period_s", config.sample_period_s, "s"},
      {"current_technique.operation_timeout_s", config.operation_timeout_s, "s"},
      {"current_technique.maximum_feedback_age_s", config.maximum_feedback_age_s, "s"},
      {"translation_tolerance_m", config.translation_tolerance_m, "m"},
      {"rotation_tolerance_rad", config.rotation_tolerance_rad, "rad"},
      {"joint_tolerance_rad", config.joint_tolerance_rad, "rad"}};
  std::string missing;
  for (const auto &field : required)
  {
    const auto error = detail::positive_value_error(field.name, field.value, field.unit);
    if (!error.empty()) missing += (missing.empty() ? "" : "; ") + error;
  }
  if (!missing.empty()) return "contact_geometry.yaml: " + missing;
  if (press ? !positive(config.press_maximum_travel_m) : !positive(config.lift_m))
    return press ? detail::positive_value_error("current_technique.press_maximum_travel_mm",
        config.press_maximum_travel_m * 1000.0, "mm") :
        detail::positive_value_error("current_technique.lift_mm", config.lift_m * 1000.0, "mm");
  if (config.maximum_points < 3U || config.maximum_points > 1000000U)
    return "maximum_points 必须在 [3,1000000] 内";
  if (config.operation_timeout_s > massage_msgs::current_technique::kMaximumOperationDurationSeconds ||
      config.maximum_feedback_age_s > 60.0)
    return "operation_timeout_s 不得超过86400s，反馈期限不得超过60s";
  return {};
}

std::string upper_limit_error(const char *value_name, double value,
    const char *limit_name, double limit, const char *unit)
{
  auto error = detail::positive_value_error(limit_name, limit, unit);
  if (error.empty()) error = detail::positive_value_error(value_name, value, unit);
  if (!error.empty() || value <= limit) return error;
  const auto relation = std::string(value_name) + " <= " + limit_name;
  return detail::relation_error(relation.c_str(), value, limit, unit);
}

std::string technique_limit_error(const CurrentTechniqueRequest &request,
    const CurrentTechniqueConfig &config)
{
  const auto &limits = config.limits;
  using Type = massage_motion::TechniquePathType;
  if (request.technique == Type::kPress)
    return upper_limit_error("parameters.force_n", request.force_n,
        "current_technique.limits.press.maximum_force_n", limits.press_maximum_force_n, "N");

  if (request.technique == Type::kKnead)
  {
    auto error = upper_limit_error("parameters.force_n", request.force_n,
        "current_technique.limits.knead.maximum_force_n", limits.knead_maximum_force_n, "N");
    if (error.empty()) error = upper_limit_error("parameters.radius_mm", request.radius_m * 1000.0,
        "current_technique.limits.knead.maximum_radius_mm", limits.knead_maximum_radius_m * 1000.0, "mm");
    if (!error.empty()) return error;
    return upper_limit_error(cadence_requested(request) ? "parameters.run_duration_s" : "cycles * duration_s", requested_time(request),
        "current_technique.limits.knead.maximum_requested_duration_s",
        limits.knead_maximum_requested_duration_s, "s");
  }

  auto error = upper_limit_error("push_length_mm/stroke_mm", push_length(request, config) * 1000.0,
      "current_technique.limits.push.maximum_length_mm", limits.push_maximum_length_m * 1000.0, "mm");
  if (!error.empty()) return error;
  // One request is treated as one region. This is a requested contact-time cap,
  // separate from wall-clock deadlines and not a minimum treatment duration.
  return upper_limit_error(cadence_requested(request) ? "parameters.run_duration_s" : "cycles * duration_s", requested_time(request),
      "current_technique.limits.push.maximum_requested_duration_s",
      limits.push_maximum_requested_duration_s, "s");
}

bool released(const CurrentStageReceipt &receipt)
{
  return receipt.success && receipt.feedback_valid && receipt.motion_ended &&
      receipt.stop_confirmed && receipt.control_released &&
      receipt.mode_exited && receipt.configuration_restored &&
      receipt.unloaded && receipt.separated && !receipt.recovery_required;
}

bool force_confirmed(const CurrentStageReceipt &receipt, const CurrentTechniqueRequest &request,
                     const CurrentTechniqueConfig &config)
{
  if (!receipt.force_target_confirmed || !receipt.force_feedback)
    return false;
  if (receipt.actual.force_disabled || !receipt.actual.recovery_required)
    return false;
  auto sample = *receipt.force_feedback;
  const auto &batch = sample.read_batch;
  const auto now_ns = massage_msgs::host_clock::monotonic_ns();
  if (!batch.valid || batch.feedback_source != "state_sdk" ||
      sample.feedback_source != "state_sdk" ||
      batch.host_id != massage_msgs::host_clock::host_id() ||
      batch.boot_id != massage_msgs::host_clock::boot_id() || batch.reader_instance_id.empty() ||
      batch.start_monotonic_ns <= 0 || batch.end_monotonic_ns < batch.start_monotonic_ns ||
      batch.end_monotonic_ns > now_ns || batch.batch_id != receipt.actual.sequence ||
      sample.session_id.empty() || sample.session_id != batch.session_id ||
      !batch.mode_valid || !batch.force_enabled || !sample.force_enabled ||
      (batch.force_frame != 0 && batch.force_frame != 1) || batch.torque_reference != 1 ||
      sample.status != massage_motion::ComplianceStatus::kActive)
    return false;
  const auto sampled_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      receipt.actual.sampled_at.time_since_epoch()).count();
  if (batch.start_monotonic_ns != sampled_ns)
    return false;
  const std::string source = batch.host_id + "/" + batch.boot_id + "/" + batch.reader_instance_id;
  if (receipt.actual.source.rfind(source + "/", 0U) != 0U)
    return false;
  sample.age = sample.tcp_age = sample.mode_age = (now_ns - batch.start_monotonic_ns) * 1e-9;
  if (!press_detail::check_fresh(sample, config.force_profile))
    return false;
  const auto joints = massage_motion::calculate_joint_target_error(sample.joint_names,
      sample.joint_positions, receipt.actual.state.joint_state);
  if (!massage_motion::joint_target_reached(joints, config.joint_tolerance_rad))
    return false;
  const auto &tcp = receipt.actual.tcp->pose.position;
  if (std::hypot(std::hypot(sample.tcp_position[0] - tcp.x, sample.tcp_position[1] - tcp.y),
                 sample.tcp_position[2] - tcp.z) > config.translation_tolerance_m)
    return false;
  double force = 0.0;
  for (std::size_t axis = 0U; axis < 3U; ++axis)
    force += sample.wrench[axis] * (*config.normal)[axis];
  force *= config.force_profile.compressive_force_sign;
  for (std::size_t axis = 0U; axis < 6U; ++axis)
    if (std::abs(sample.wrench[axis]) > config.force_profile.maximum_wrench[axis] ||
        !std::isfinite(batch.compensated_wrench_raw[axis]) ||
        std::abs(batch.compensated_wrench_raw[axis]) >
            config.force_profile.maximum_sensor_wrench[axis])
      return false;
  return force <= config.force_profile.maximum_normal_force &&
      force >= request.force_n - config.force_profile.hold_tolerance;
}
// A position-guard receipt must preserve native force mode OFF and distinct
// acquisition identities. The cycle finishes at the learned upper point; only
// finish() releases responsibility and returns to the original entry.
bool round_trip_confirmed(const CurrentStageReceipt &r, const CurrentTechniqueRequest &q,
    const CurrentTechniqueConfig &c, const CurrentTechniquePlan &plan)
{
  const bool samples_present = r.actual.tcp && plan.origin.tcp &&
      r.force_trigger_feedback && r.press_lower_feedback && r.force_feedback;
  if (!samples_present) return false;
  const bool cycle_recorded = r.force_target_confirmed && r.press_positions_learned &&
      !r.position_guard_id.empty();
  if (!cycle_recorded) return false;
  const bool position_responsibility_retained = r.actual.force_disabled &&
      r.actual.recovery_required && r.recovery_required && !r.control_released;
  if (!position_responsibility_retained) return false;
  const bool peak_within_limits = std::isfinite(r.maximum_force_n) &&
      r.maximum_force_n >= q.force_n && r.maximum_force_n <= c.force_profile.maximum_normal_force;
  if (!peak_within_limits) return false;
  const bool measured_travel_within_limits = std::isfinite(r.maximum_travel_m) &&
      r.maximum_travel_m > c.translation_tolerance_m &&
      r.maximum_travel_m <= c.press_maximum_travel_m + c.translation_tolerance_m;
  if (!measured_travel_within_limits) return false;
  if (!pose_matches(r.press_upper_pose, *r.actual.tcp, c) || !valid_pose(r.press_lower_pose))
    return false;
  const auto &upper = r.press_upper_pose.pose.position;
  const auto &lower = r.press_lower_pose.pose.position;
  auto aligned = r.press_lower_pose;
  aligned.pose.position.z = upper.z;
  auto above = *plan.origin.tcp;
  above.pose.position.z = upper.z;
  if (upper.z - lower.z <= c.translation_tolerance_m ||
      !pose_matches(aligned, r.press_upper_pose, c) || !pose_matches(above, r.press_upper_pose, c) ||
      upper.z > plan.origin.tcp->pose.position.z + c.translation_tolerance_m ||
      plan.origin.tcp->pose.position.z - lower.z > c.press_maximum_travel_m + c.translation_tolerance_m)
    return false;
  const auto &trigger = *r.force_trigger_feedback;
  const auto &returned = *r.force_feedback;
  const auto &lower_sample = *r.press_lower_feedback;
  const auto &tb = trigger.read_batch;
  const auto &rb = returned.read_batch;
  const auto &lb = lower_sample.read_batch;
  const auto now = massage_msgs::host_clock::monotonic_ns();
  for (const auto *sample : {&trigger, &lower_sample, &returned})
  {
    const auto &b = sample->read_batch;
    const bool canonical_source = b.valid && b.feedback_source == "state_sdk" &&
        sample->feedback_source == "state_sdk" && !b.reader_instance_id.empty() && b.batch_id;
    if (!canonical_source) return false;
    const bool same_host_clock = b.host_id == massage_msgs::host_clock::host_id() &&
        b.boot_id == massage_msgs::host_clock::boot_id();
    if (!same_host_clock) return false;
    const bool bounded_read_interval = b.start_monotonic_ns > 0 &&
        b.end_monotonic_ns >= b.start_monotonic_ns && b.end_monotonic_ns <= now;
    if (!bounded_read_interval) return false;
    const bool native_force_off = b.mode_valid && sample->mode_valid && !sample->stale &&
        sample->status != massage_motion::ComplianceStatus::kFault &&
        !b.force_enabled && !sample->force_enabled && b.session_id.empty() && sample->session_id.empty();
    if (!native_force_off) return false;
    const bool robot_and_sensor_healthy = b.sensor_health_available && b.sensor_healthy &&
        b.robot_state_valid && b.robot_powered && b.robot_enabled && b.robot_motion_allowed;
    if (!robot_and_sensor_healthy) return false;
    const bool frozen_tool_and_reference = b.tool_valid && b.tool_id == c.force_profile.tool_id &&
        b.user_frame_id == 0 && b.tool_tcp_mm_rad == plan.origin.tool_tcp_mm_rad &&
        b.torque_reference == 1 && (b.force_frame == 0 || b.force_frame == 1);
    if (!frozen_tool_and_reference) return false;
    for (const auto code : b.signal_error_codes) if (code != 0) return false;
    for (std::size_t a = 0; a < 6; ++a)
      if (!std::isfinite(sample->wrench[a]) || !std::isfinite(b.compensated_wrench_raw[a]) ||
          std::abs(sample->wrench[a]) > c.force_profile.maximum_wrench[a] ||
          std::abs(b.compensated_wrench_raw[a]) > c.force_profile.maximum_sensor_wrench[a]) return false;
  }
  const auto same_reader = [&](const auto &batch) {
    return batch.host_id == rb.host_id && batch.boot_id == rb.boot_id &&
        batch.reader_instance_id == rb.reader_instance_id;
  };
  if (!same_reader(tb) || !same_reader(lb)) return false;
  const bool down_before_return = lb.batch_id < rb.batch_id &&
      lb.end_monotonic_ns < rb.start_monotonic_ns && tb.batch_id <= lb.batch_id &&
      tb.batch_id < rb.batch_id && tb.end_monotonic_ns < rb.start_monotonic_ns;
  if (!down_before_return) return false;
  const auto actual_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      r.actual.sampled_at.time_since_epoch()).count();
  const bool fresh_actual_return_batch = rb.batch_id == r.actual.sequence &&
      rb.start_monotonic_ns == actual_ns &&
      now - rb.start_monotonic_ns <= static_cast<int64_t>(c.maximum_feedback_age_s * 1e9);
  if (!fresh_actual_return_batch) return false;
  const auto source = rb.host_id + "/" + rb.boot_id + "/" + rb.reader_instance_id + "/";
  if (r.actual.source.rfind(source, 0) != 0) return false;
  const auto joints = massage_motion::calculate_joint_target_error(returned.joint_names,
      returned.joint_positions, r.actual.state.joint_state);
  if (!massage_motion::joint_target_reached(joints, c.joint_tolerance_rad)) return false;
  if (std::hypot(std::hypot(returned.tcp_position[0] - upper.x, returned.tcp_position[1] - upper.y),
      returned.tcp_position[2] - upper.z) > c.translation_tolerance_m) return false;
  if (std::hypot(std::hypot(lower_sample.tcp_position[0] - lower.x,
      lower_sample.tcp_position[1] - lower.y), lower_sample.tcp_position[2] - lower.z) >
      c.translation_tolerance_m) return false;
  return trigger.wrench[2] * c.force_profile.compressive_force_sign >= q.force_n &&
      std::hypot(std::hypot(trigger.tcp_position[0] - lower.x, trigger.tcp_position[1] - lower.y),
      trigger.tcp_position[2] - lower.z) <= c.translation_tolerance_m;
}
}  // namespace

CurrentTechniqueRequest current_request(const std::string &task_id, std::uint64_t revision,
    massage_motion::TechniquePathType technique,
    const massage_msgs::msg::CurrentTechniqueParameters &parameters)
{
  CurrentTechniqueRequest result{task_id, revision, technique, parameters.cycles, parameters.force_n,
          parameters.duration_s, parameters.speed_mm_s * 0.001, parameters.radius_mm * 0.001,
          parameters.press_mode};
  result.frequency_per_min = parameters.frequency_per_min;
  result.run_duration_s = parameters.run_duration_s;
  result.stroke_m = parameters.stroke_mm * .001;
  if (cadence_requested(result))
  {
    result.parameter_error = massage_msgs::current_technique::validate_cadence_parameters(
        parameters, static_cast<std::uint8_t>(technique));
    const auto schedule = massage_msgs::current_technique::schedule(
        result.frequency_per_min, result.run_duration_s);
    result.cycles = schedule.cycles;
    result.duration_s = schedule.period_s;
    result.press_mode = technique == massage_motion::TechniquePathType::kPress ? 1U : 0U;
  }
  else if (parameters.stroke_mm != 0.0)
    result.parameter_error = "stroke_mm requires frequency_per_min and run_duration_s";
  return result;
}

std::string validate_current_request(const CurrentTechniqueRequest &request, bool allow_default_force)
{
  if (!request.parameter_error.empty()) return request.parameter_error;
  if (cadence_requested(request))
  {
    const auto schedule = massage_msgs::current_technique::schedule(
        request.frequency_per_min, request.run_duration_s);
    if (!schedule.error.empty()) return schedule.error;
    const double period = request.adaptive_motion ? request.adaptive_motion->period_s : schedule.period_s;
    if (request.cycles != schedule.cycles || request.duration_s != period)
      return "internal cycles/period do not match frequency_per_min and run_duration_s";
    if (request.technique == massage_motion::TechniquePathType::kPush ?
        !positive(request.stroke_m) : request.stroke_m != 0.0)
      return "stroke_mm must be positive for PUSH and zero for PRESS/KNEAD";
  }
  if (request.task_id.empty() || request.revision == 0U)
    return "task_id 不能为空且 revision 必须为正数";
  if (request.technique != massage_motion::TechniquePathType::kPress &&
      request.technique != massage_motion::TechniquePathType::kPush &&
      request.technique != massage_motion::TechniquePathType::kKnead)
    return "未知手法";
  if (request.technique == massage_motion::TechniquePathType::kPress && request.press_mode != 1U)
    return "PRESS requires explicit press_mode=PRESS_FORCE_ROUND_TRIP (1); legacy hold rejected";
  if (request.technique != massage_motion::TechniquePathType::kPress && request.press_mode != 0U)
    return "press_mode must be 0 for PUSH/KNEAD";
  if (request.cycles == 0U || request.cycles > 256U)
    return "完整手法次数 cycles 必须在 [1,256] 内";
  const bool force_valid = positive(request.force_n) || (allow_default_force && request.force_n == 0.0);
  const bool speed_valid = positive(request.speed_m_s) ||
      (allow_default_force && cadence_requested(request) && request.speed_m_s == 0.0);
  if (!force_valid)
    return detail::positive_value_error("parameters.force_n", request.force_n, "N");
  if (!positive(request.duration_s))
    return detail::positive_value_error("parameters.duration_s", request.duration_s, "s");
  if (!speed_valid)
  {
    const char *field = cadence_requested(request) ?
        (request.technique == massage_motion::TechniquePathType::kPress ?
            "press_force.load_speed" : "press_force.compliance_speed") : "parameters.speed_m_s";
    return detail::positive_value_error(field, request.speed_m_s, "m/s");
  }
  if (!std::isfinite(request.duration_s * request.cycles))
    return "总有效施术时长溢出";
  if (request.technique == massage_motion::TechniquePathType::kKnead)
  {
    if (!positive(request.radius_m))
      return "揉法半径(m)必须为有限正数";
  }
  else if (request.radius_m != 0.0)
    return "仅揉法允许 radius_mm 非零";
  return {};
}

namespace
{
// 同一纯几何路径用于名义预检与实测准备；不写入任何观察有效性字段。
std::string prepare_reference_geometry(const CurrentTechniqueRequest &request,
    const CurrentTechniqueConfig &config, const FlowObservation &origin, CurrentTechniquePlan &plan)
{
  CurrentTechniquePlan candidate;
  candidate.origin = origin;
  std::string error;
  auto movement = request;
  const bool cadence = cadence_requested(request);
  const double boundary_reserve = config.sample_period_s +
      2.0 * std::min(config.maximum_feedback_age_s, config.force_profile.feedback_timeout);
  auto final_origin = *origin.tcp;
  if (request.technique == massage_motion::TechniquePathType::kPress)
  {
    error = prepare_press(request, config, candidate);
    candidate.final_release.stage = CurrentTechniqueStage::kFinalRelease;
  }
  else if (request.technique == massage_motion::TechniquePathType::kPush)
  {
    final_origin = offset(*origin.tcp, *config.tangent, push_length(request, config));
    CurrentStagePlan release;
    error = release_stage(request, config, final_origin, release, false);
    if (!error.empty()) return error;
    CurrentStagePlan back;
    back.stage = CurrentTechniqueStage::kReturnAbove;
    const auto above = offset(*origin.tcp, *config.normal, config.lift_m);
    error = line(back, config, release.references.back().pose, above,
                 std::min(request.adaptive_motion ? request.adaptive_motion->speed_limit_m_s :
                     request.speed_m_s, config.return_speed_m_s));
    if (!error.empty()) return error;
    CurrentStagePlan down;
    down.stage = CurrentTechniqueStage::kReturnOrigin;
    error = line(down, config, above, *origin.tcp,
                 std::min(request.adaptive_motion ? request.adaptive_motion->speed_limit_m_s :
                     request.speed_m_s, config.return_speed_m_s));
    if (!error.empty()) return error;
    if (cadence)
    {
      const auto &p = config.force_profile;
      const double load_budget = p.search_timeout + p.build_timeout;
      const double release_budget = std::max(p.release_timeout, release.requested_duration_s);
      const double reset_budget = request.cycles > 1U ?
          back.requested_duration_s + down.requested_duration_s : 0.0;
      movement.duration_s = request.adaptive_motion ? request.adaptive_motion->active_s :
          std::min(request.duration_s - load_budget - release_budget -
          reset_budget - boundary_reserve, p.session_timeout - load_budget - release_budget - boundary_reserve);
      if (!positive(movement.duration_s))
        return "cadence: cycle period cannot cover load, release and reset budgets; frequency_per_min=" +
            std::to_string(request.frequency_per_min);
    }
    error = prepare_push(movement, config, candidate);
    if (!error.empty()) return cadence ? "cadence push: " + error : error;
    candidate.cycle.insert(candidate.cycle.begin(), load(request));
    candidate.cycle.push_back(std::move(release));
    candidate.cycle.push_back(std::move(back));
    candidate.cycle.push_back(std::move(down));
  }
  else
  {
    if (cadence)
    {
      movement.duration_s = request.adaptive_motion ? request.adaptive_motion->active_s :
          movement.duration_s - boundary_reserve;
      if (!positive(movement.duration_s))
        return "cadence: knead period cannot cover feedback boundary budget";
    }
    error = prepare_spiral(movement, config, candidate);
    if (!error.empty()) return cadence ? "cadence knead: " + error : error;
    candidate.load_once = load(request);
  }
  if (!error.empty()) return error;
  if (request.technique != massage_motion::TechniquePathType::kPress)
    error = release_stage(request, config, final_origin, candidate.final_release, true);
  std::size_t points = candidate.final_release.references.size();
  if (candidate.load_once) points += candidate.load_once->references.size();
  for (const auto &stage : candidate.cycle)
    points += stage.references.size();
  if (error.empty() && points > config.maximum_points)
    error = "整周期路径超过 maximum_points 资源上限";
  if (!error.empty())
    return error;
  plan = std::move(candidate);
  return {};
}
} // namespace

std::string prepare_current(const CurrentTechniqueRequest &request,
    const CurrentTechniqueConfig &config, const FlowObservation &origin, CurrentTechniquePlan &plan)
{
  auto error = validate_current_request(request);
  if (error.empty())
    error = config_error(config, request.technique == massage_motion::TechniquePathType::kPress);
  if (error.empty()) error = technique_limit_error(request, config);
  if (!error.empty())
    return error;
  if (!observation_valid(origin, config))
    return "当前位置需要新鲜实测 TCP、完整关节、world 坐标系和工具身份";
  return prepare_reference_geometry(request, config, origin, plan);
}

const char *current_stage_name(CurrentTechniqueStage stage)
{
  switch (stage)
  {
    case CurrentTechniqueStage::kLoad: return "load";
    case CurrentTechniqueStage::kHold: return "hold";
    case CurrentTechniqueStage::kPressRoundTrip: return "press_force_round_trip";
    case CurrentTechniqueStage::kPush: return "push";
    case CurrentTechniqueStage::kSpiral: return "outward_inward_spiral";
    case CurrentTechniqueStage::kReleaseLift: return "unload_and_lift";
    case CurrentTechniqueStage::kReturnAbove: return "return_above_origin";
    case CurrentTechniqueStage::kReturnOrigin: return "return_origin";
    case CurrentTechniqueStage::kFinalRelease: return "final_release";
    case CurrentTechniqueStage::kCadenceWait: return "cadence_wait";
  }
  return "unknown";
}

ExistingNativeTechniqueBackend::ExistingNativeTechniqueBackend(
    std::shared_ptr<massage_motion::IComplianceController> compliance)
: compliance_(std::move(compliance))
{
}

std::string ExistingNativeTechniqueBackend::preflight(const CurrentTechniqueRequest &request,
    const CurrentTechniqueConfig &, const CurrentTechniquePlan &) const
{
  if (!compliance_ || !compliance_->capabilities().force_target_management)
    return "不支持：未装配具有目标力管理能力的厂商原生力控后端";
  if (request.technique == massage_motion::TechniquePathType::kPress)
    return "不支持：现有原生按压依赖配置预接触点并重设姿态，未提供当前位置加载/保持/释放合同";
  if (request.technique == massage_motion::TechniquePathType::kPush)
    return "不支持：现有原生 LIN 未提供切向运动期间法向力及请求有效时长的联合执行合同";
  return "不支持：现有原生 LIN/CIRC 未提供连续定时螺旋与法向力联合执行合同，禁止以 CIRC 代替";
}

CurrentStageReceipt ExistingNativeTechniqueBackend::execute(const CurrentTechniqueRequest &,
    const CurrentTechniqueConfig &, const CurrentTechniquePlan &, const CurrentStagePlan &,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &,
    std::chrono::steady_clock::time_point)
{
  CurrentStageReceipt receipt;
  receipt.message = "不支持的新入口不得提交运动";
  return receipt;
}

CurrentStageReceipt ExistingNativeTechniqueBackend::abort()
{
  // 本适配器从不提交，不能借用另一个旧会话的停止/释放证据。
  return CurrentStageReceipt();
}

CurrentTechniqueRunner::CurrentTechniqueRunner(std::shared_ptr<MotionFlow> flow,
    CurrentTechniqueConfig config, std::shared_ptr<ICurrentTechniqueBackend> backend)
: flow_(std::move(flow)), config_(std::move(config)), backend_(std::move(backend))
{
  if (!flow_ || !backend_)
    throw std::invalid_argument("当前位置手法缺少运动所有权或原生后端");
}

CurrentTechniqueRequest CurrentTechniqueRunner::resolve_request(CurrentTechniqueRequest request) const
{
  if (request.force_n == 0.0)
    request.force_n = config_.default_force_n;
  if (cadence_requested(request))
  {
    const auto schedule = massage_msgs::current_technique::schedule(
        request.frequency_per_min, request.run_duration_s);
    request.cycles = schedule.cycles;
    request.duration_s = schedule.period_s;
    request.press_mode = request.technique == massage_motion::TechniquePathType::kPress ? 1U : 0U;
    request.speed_m_s = request.technique == massage_motion::TechniquePathType::kPress ?
        config_.force_profile.load_speed : config_.force_profile.compliance_speed;
    request.adaptive_motion.reset();
    resolve_motion_timing(request, config_);
  }
  return request;
}

std::string CurrentTechniqueRunner::preflight(const CurrentTechniqueRequest &input) const
{
  const auto request = resolve_request(input);
  auto error = validate_current_request(request);
  if (error.empty())
    error = config_error(config_, request.technique == massage_motion::TechniquePathType::kPress);
  if (error.empty()) error = technique_limit_error(request, config_);
  if (error.empty())
    error = config_.force_profile.validate(request.force_n);
  if (error.empty() && request.technique == massage_motion::TechniquePathType::kPress &&
      (!config_.press_zero_bias_confirmed || !config_.press_compensation_confirmed))
    error = "按法需要明确确认零偏与载荷补偿；入口不自动清零";
  if (error.empty() && request.technique == massage_motion::TechniquePathType::kPress &&
      (!positive(config_.press_contact_threshold_n) ||
       request.force_n <= config_.press_contact_threshold_n))
    error = "目标力必须大于显式接触阈值 press_contact_threshold_n";
  if (error.empty() && request.cycles > config_.force_profile.maximum_cycles)
    error = "次数超过已确认力控 profile.maximum_cycles";
  if (error.empty() && cadence_requested(request))
  {
    const auto &p = config_.force_profile;
    const double load_budget = request.technique == massage_motion::TechniquePathType::kKnead ?
        p.search_timeout + p.build_timeout : 0.0;
    const double planned = request.adaptive_motion ? request.adaptive_motion->planned_duration_s :
        request.run_duration_s;
    if (planned + load_budget + p.release_timeout >= config_.operation_timeout_s)
      error = "planned_duration_s plus load/exit budgets exceeds current_technique.operation_timeout_s";
    if (error.empty() && request.technique != massage_motion::TechniquePathType::kPush &&
        planned + load_budget + p.release_timeout >= p.session_timeout)
      error = "planned_duration_s plus load/exit budgets exceeds profile.session_timeout";
    if (error.empty() && request.technique == massage_motion::TechniquePathType::kPush &&
        request.adaptive_motion)
    {
      const auto release = adaptive_motion::quintic(0, config_.lift_m, 0,
          std::min({p.compliance_speed, config_.return_speed_m_s, p.release_speed}),
          std::min(config_.acceleration_m_s2, p.release_acceleration));
      if (request.adaptive_motion->active_s + p.search_timeout + p.build_timeout +
          std::max(p.release_timeout, release.duration_s) >= p.session_timeout)
        error = "push active_duration_s plus load/exit budgets exceeds profile.session_timeout";
    }
  }
  if (error.empty() && request.technique != massage_motion::TechniquePathType::kPress && config_.lift_m < config_.force_profile.minimum_clearance +
      config_.force_profile.surface_uncertainty + config_.force_profile.tcp_uncertainty)
    error = "微抬升高度不足以满足力控 profile 的脱离净空与不确定度";
  const double extent = request.technique == massage_motion::TechniquePathType::kPush ?
      push_length(request, config_) : request.radius_m;
  if (error.empty() && request.technique == massage_motion::TechniquePathType::kPress &&
      config_.press_maximum_travel_m > config_.force_profile.maximum_total_displacement)
    error = "按法最大下行超过已确认位移预算";
  if (error.empty() && request.technique != massage_motion::TechniquePathType::kPress && (extent > config_.force_profile.maximum_lateral ||
      std::hypot(extent, config_.lift_m) > config_.force_profile.maximum_total_displacement ||
      config_.lift_m > config_.force_profile.maximum_release_distance))
    error = "切向范围或抬升超过已确认力控 profile 的位移/释放预算";
  if (error.empty())
  {
    const CurrentTechniquePlan pending;
    error = backend_->preflight(request, config_, pending);
  }
  return error;
}

std::string CurrentTechniqueRunner::preflight_at(const CurrentTechniqueRequest &input,
    const FlowObservation &nominal) const
{
  const auto request = resolve_request(input);
  auto error = preflight(request);
  if (!error.empty()) return error;
  if (!nominal.tcp || !valid_pose(*nominal.tcp) || nominal.tcp->header.frame_id != config_.frame_id)
    return "名义手法入口位姿缺失或坐标/四元数无效";
  CurrentTechniquePlan plan;
  error = prepare_reference_geometry(request, config_, nominal, plan);
  if (error.empty())
    error = backend_->preflight(request, config_, plan);
  return error;
}

bool CurrentTechniqueRunner::direction_matches(const geometry_msgs::msg::Vector3 &normal,
                                               const geometry_msgs::msg::Vector3 &tangent) const
{
  if (!config_.normal || !config_.tangent)
    return false;
  const std::array<double, 3> n{normal.x, normal.y, normal.z};
  const std::array<double, 3> u{tangent.x, tangent.y, tangent.z};
  for (std::size_t i = 0U; i < 3U; ++i)
    if (!std::isfinite(n[i]) || !std::isfinite(u[i]) ||
        std::abs(n[i] - (*config_.normal)[i]) > 1e-6 ||
        std::abs(u[i] - (*config_.tangent)[i]) > 1e-6)
      return false;
  return true;
}

CurrentTechniqueResult CurrentTechniqueRunner::run(const CurrentTechniqueRequest &request,
    std::shared_ptr<massage_motion::ExecutionCancellation> token, Progress progress)
{
  auto owner = flow_->acquire(false, std::move(token));
  if (!owner)
  {
    CurrentTechniqueResult result;
    result.error = FlowError::kBusy;
    result.recovery_required = flow_->blocked();
    result.message = "运动所有权冲突或停止/恢复未确认";
    return result;
  }
  return run_owned(request, *owner, "current", 0U, std::move(progress));
}

CurrentTechniqueResult CurrentTechniqueRunner::run_owned(const CurrentTechniqueRequest &input,
    MotionFlow::Session &owner, const std::string &segment_id, std::size_t repetition,
    Progress progress)
{
  const auto request = resolve_request(input);
  CurrentTechniqueResult result;
  result.requested_duration_s = requested_time(request);
  const bool cadence = cadence_requested(request);
  std::optional<std::chrono::steady_clock::time_point> cadence_began, cadence_ended, execution_began;
  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(positive(config_.operation_timeout_s) &&
              config_.operation_timeout_s <= massage_msgs::current_technique::kMaximumOperationDurationSeconds ?
                  config_.operation_timeout_s : 0.0));
  auto stage_deadline = deadline;
  bool submitted = false;
  std::optional<FlowObservation> submitted_from;
  const auto fail = [&](FlowError error, const std::string &message) {
    if (cadence_began)
      result.actual_run_duration_s = std::chrono::duration<double>(
          cadence_ended.value_or(std::chrono::steady_clock::now()) - *cadence_began).count();
    result.error = error;
    result.message = message;
    result.success = false;
    if (submitted)
    {
      const auto last = result.evidence.actual;
      try
      {
        result.evidence = backend_->abort();
      }
      catch (...)
      {
        result.evidence = CurrentStageReceipt();
      }
      // 异常停止/恢复只阻断后续普通运动，不自动回位。
      const auto &actual = result.evidence.actual;
      if (!released(result.evidence) || !observation_valid(actual, config_) ||
          !actual.idle || !actual.mode_valid || !actual.force_disabled ||
          actual.recovery_required ||
          !submitted_from || !same_identity(*submitted_from, actual) ||
          actual.sequence <= submitted_from->sequence ||
          actual.sampled_at <= submitted_from->sampled_at ||
          (last.valid && (actual.sequence <= last.sequence ||
                          actual.sampled_at <= last.sampled_at)))
        flow_->block();
    }
    result.recovery_required = flow_->blocked();
    if (cadence && execution_began)
      result.actual_duration_s = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - *execution_began).count();
    return result;
  };
  try
  {
    auto error = preflight(request);
    if (!error.empty())
      return fail(FlowError::kUnsupported, error);
    FlowObservation origin;
    auto checked = flow_->observe_entry(owner, origin);
    if (!checked.success)
      return fail(checked.error, checked.message);
    if (!observation_valid(origin, config_) || origin.tool_id != config_.force_profile.tool_id)
      return fail(FlowError::kFeedbackInvalid, "当前 TCP/工具身份不完整或与已确认 profile 不匹配");
    CurrentTechniquePlan plan;
    error = prepare_current(request, config_, origin, plan);
    if (error.empty())
      error = backend_->preflight(request, config_, plan);
    if (!error.empty())
      return fail(FlowError::kPrecondition, error);
    FlowObservation before;
    checked = flow_->observe_entry(owner, before);
    if (!checked.success)
      return fail(checked.error, checked.message);
    const auto joints = massage_motion::calculate_joint_target_error(
        origin.state.joint_state.name, origin.state.joint_state.position, before.state.joint_state);
    if (!observation_valid(before, config_) || !same_identity(origin, before) ||
        before.sequence <= origin.sequence || before.sampled_at <= origin.sampled_at ||
        !pose_matches(*origin.tcp, *before.tcp, config_) ||
        !massage_motion::joint_target_reached(joints, config_.joint_tolerance_rad))
      return fail(FlowError::kFeedbackInvalid, "提交前起点、姿态、关节或工具变化，拒绝运动");
    if (std::chrono::steady_clock::now() >= deadline)
      return fail(FlowError::kTimeout, "准备阶段已超过手法期限，未提交运动");
    auto previous = before;
    submitted_from = before;
    std::string force_session;
    std::optional<geometry_msgs::msg::PoseStamped> learned_upper, learned_lower;
    const auto execute = [&](const CurrentStagePlan &stage) -> std::string {
      if (owner.cancellation->canceled())
        return "手法已取消";
      if (std::chrono::steady_clock::now() >= stage_deadline)
        return cadence ? "cadence cycle deadline expired before stage" : "手法超时";
      if (progress)
        progress(result.completed_cycles, stage.stage);
      if (owner.cancellation->canceled())
        return "阶段提交前取消";
      submitted = true;  // 后端异常不证明没有提交。
      if (!execution_began) execution_began = std::chrono::steady_clock::now();
      result.motion_submitted = true;
      auto receipt = backend_->execute(request, config_, plan, stage, owner.cancellation, stage_deadline);
      result.evidence = receipt;
      if (!receipt.position_guard_id.empty())
      {
        if (!result.position_guard_id.empty() && result.position_guard_id != receipt.position_guard_id)
          return "position guard identity changed during current technique";
        result.position_guard_id = receipt.position_guard_id;
      }
      if (receipt.force_trigger_feedback)
      {
        result.force_trigger_feedback = receipt.force_trigger_feedback;
        const double trigger_force = receipt.force_trigger_feedback->wrench[2] *
            config_.force_profile.compressive_force_sign;
        if (std::isfinite(trigger_force)) result.trigger_force_n = trigger_force;
      }
      if (std::isfinite(receipt.maximum_force_n))
        result.maximum_force_n = std::max(result.maximum_force_n, receipt.maximum_force_n);
      if (std::isfinite(receipt.maximum_travel_m))
        result.maximum_travel_m = std::max(result.maximum_travel_m, receipt.maximum_travel_m);
      if (receipt.press_positions_learned)
      {
        result.press_positions_learned = true;
        result.press_upper_pose = receipt.press_upper_pose;
        result.press_lower_pose = receipt.press_lower_pose;
      }
      if (std::isfinite(receipt.actual_duration_s) && receipt.actual_duration_s >= 0.0)
        result.actual_duration_s += receipt.actual_duration_s;
      if (owner.cancellation->canceled())
        return "阶段执行期间取消";
      if (std::chrono::steady_clock::now() >= stage_deadline)
        return cadence ? "cadence cycle deadline missed; no catch-up motion" : "阶段执行超时";
      if (!receipt.success || !receipt.feedback_valid || !receipt.motion_ended ||
          !receipt.stop_confirmed ||
          !observation_valid(receipt.actual, config_) || !same_identity(origin, receipt.actual) ||
          receipt.actual.sequence <= previous.sequence ||
          receipt.actual.sampled_at <= previous.sampled_at || !receipt.actual.idle ||
          !receipt.actual.mode_valid)
        return "阶段缺少新鲜实测反馈、运动结束或同源工具证据: " + receipt.message;
      if (!std::isfinite(receipt.actual_duration_s) || receipt.actual_duration_s < 0.0 ||
          !std::isfinite(receipt.effective_duration_s) || receipt.effective_duration_s < 0.0 ||
          receipt.effective_duration_s > receipt.actual_duration_s + 1e-6)
        return "阶段实际/有效时长证据无效";
      if (stage.stage == CurrentTechniqueStage::kPressRoundTrip)
      {
        if (!round_trip_confirmed(receipt, request, config_, plan))
          return "按法缺少模式关闭、学习位置、目标力触发及实测往返证据";
        if (receipt.press_lower_feedback->read_batch.batch_id <= previous.sequence ||
            receipt.press_lower_feedback->read_batch.start_monotonic_ns <=
                std::chrono::duration_cast<std::chrono::nanoseconds>(previous.sampled_at.time_since_epoch()).count())
          return "按法本轮下点缺少提交后的独立新批次";
        if (!request.adaptive_motion &&
            receipt.actual_duration_s > request.duration_s + config_.sample_period_s)
          return "按法单次往返超过请求 wall-clock 预算";
        if (learned_upper && (!pose_matches(*learned_upper, receipt.press_upper_pose, config_) ||
            !pose_matches(*learned_lower, receipt.press_lower_pose, config_)))
          return "按法重复期间学习上下点发生变化";
        if (!learned_upper)
        {
          learned_upper = receipt.press_upper_pose;
          learned_lower = receipt.press_lower_pose;
        }
        result.force_trigger_valid = true;
      }
      const bool effective = stage.stage == CurrentTechniqueStage::kHold ||
          stage.stage == CurrentTechniqueStage::kPush ||
          stage.stage == CurrentTechniqueStage::kSpiral;
      if (stage.stage == CurrentTechniqueStage::kLoad || effective)
      {
        if (!force_confirmed(receipt, request, config_))
          return "目标法向力缺少有效原生批次与实测力依据";
        if (stage.stage == CurrentTechniqueStage::kLoad)
          force_session = receipt.force_feedback->session_id;
        else if (receipt.force_feedback->session_id != force_session)
          return "有效施术期间原生力控会话发生变化";
      }
      if (effective && (request.adaptive_motion ?
          receipt.effective_duration_s + config_.sample_period_s < stage.requested_duration_s :
          std::abs(receipt.effective_duration_s - stage.requested_duration_s) > config_.sample_period_s))
        return "有效施术时长与请求不一致";
      if (!effective && receipt.effective_duration_s != 0.0)
        return "接近、释放或回程不得计入有效施术时间";
      if (stage.stage == CurrentTechniqueStage::kCadenceWait)
      {
        if (!stage.cadence_until || receipt.actual.sampled_at < *stage.cadence_until)
          return "cadence wait lacks a physical read covering its scheduled boundary";
        if (request.technique == massage_motion::TechniquePathType::kPress)
        {
          if (receipt.position_guard_id != result.position_guard_id || receipt.control_released ||
              !receipt.actual.force_disabled || !learned_upper ||
              !pose_matches(*learned_upper, *receipt.actual.tcp, config_))
            return "cadence wait lost the learned upper point or original position guard";
        }
        else if (request.technique == massage_motion::TechniquePathType::kKnead)
        {
          if (!force_confirmed(receipt, request, config_) ||
              receipt.force_feedback->session_id != force_session)
            return "cadence wait lost the original contact feedback/session";
        }
        else if (!released(receipt))
          return "cadence wait requires measured push release and no-contact feedback";
      }
      if (!stage.references.empty())
      {
        const auto &endpoint = stage.references.back().pose;
        const bool contact_wait = stage.stage == CurrentTechniqueStage::kCadenceWait &&
            request.technique == massage_motion::TechniquePathType::kKnead;
        const bool reached = effective || contact_wait ?
            contact_endpoint_matches(endpoint, receipt.actual, config_) :
            pose_matches(endpoint, *receipt.actual.tcp, config_);
        if (!reached)
          return "阶段结束未实际到位";
      }
      if (stage.stage == CurrentTechniqueStage::kFinalRelease &&
          request.technique == massage_motion::TechniquePathType::kPress &&
          !pose_matches(*plan.origin.tcp, *receipt.actual.tcp, config_))
        return "按法最终释放未实测返回原始入口";
      if ((stage.stage == CurrentTechniqueStage::kReleaseLift ||
           stage.stage == CurrentTechniqueStage::kFinalRelease ||
           stage.stage == CurrentTechniqueStage::kReturnAbove) && !released(receipt))
        return "卸载、模式退出、脱离、配置恢复或控制权释放未分别确认";
      result.effective_duration_s += receipt.effective_duration_s;
      previous = receipt.actual;
      return {};
    };
    if (plan.load_once)
    {
      error = execute(*plan.load_once);
      if (!error.empty())
        return fail(owner.cancellation->canceled() ? FlowError::kCanceled :
            std::chrono::steady_clock::now() >= deadline ? FlowError::kTimeout :
            FlowError::kExecutionFailed, error);
    }
    const auto failed_stage = [&](const std::string &message) {
      return fail(owner.cancellation->canceled() ? FlowError::kCanceled :
          std::chrono::steady_clock::now() >= stage_deadline ? FlowError::kTimeout :
          FlowError::kExecutionFailed, message);
    };
    if (cadence) cadence_began = std::chrono::steady_clock::now();
    for (std::size_t cycle = 0U; cycle < request.cycles; ++cycle)
    {
      auto cycle_end = deadline;
      if (cadence)
      {
        cycle_end = request.adaptive_motion ? std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(request.duration_s)) :
            *cadence_began + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>((cycle + 1U) * request.duration_s));
        stage_deadline = request.adaptive_motion ? deadline : std::min(deadline, cycle_end +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(config_.sample_period_s)));
      }
      const bool final_push = request.technique == massage_motion::TechniquePathType::kPush &&
          cycle + 1U == request.cycles;
      for (const auto &stage : plan.cycle)
      {
        // 最后一次推行由独立最终释放收口，不强制回旧起点。
        if (final_push && (stage.stage == CurrentTechniqueStage::kReleaseLift ||
            stage.stage == CurrentTechniqueStage::kReturnAbove ||
            stage.stage == CurrentTechniqueStage::kReturnOrigin))
          continue;
        error = execute(stage);
        if (!error.empty())
          return failed_stage(error);
      }
      if (!final_push)
        ++result.completed_cycles;
      if (cadence && final_push)
      {
        error = execute(plan.final_release);
        if (!error.empty()) return failed_stage(error);
        ++result.completed_cycles;
      }
      if (cadence)
      {
        CurrentStagePlan wait;
        wait.stage = CurrentTechniqueStage::kCadenceWait;
        if (request.adaptive_motion)
        {
          wait.cadence_until = std::max(cycle_end, std::chrono::steady_clock::now());
          if (cycle + 1U == request.cycles)
          {
            const double tail = std::max(0.0, request.run_duration_s -
                request.cycles * request.adaptive_motion->requested_period_s);
            *wait.cadence_until += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(tail));
          }
        }
        else wait.cadence_until = cycle + 1U == request.cycles ?
            *cadence_began + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(request.run_duration_s)) : cycle_end;
        stage_deadline = request.adaptive_motion ? deadline : std::min(deadline, *wait.cadence_until +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(config_.sample_period_s)));
        wait.references.push_back({*previous.tcp, 0.0, 0.0});
        error = execute(wait);
        if (!error.empty()) return failed_stage(error);
      }
    }
    if (cadence_began)
    {
      cadence_ended = std::chrono::steady_clock::now();
      result.actual_run_duration_s = std::chrono::duration<double>(
          *cadence_ended - *cadence_began).count();
    }
    stage_deadline = deadline;
    error = cadence && request.technique == massage_motion::TechniquePathType::kPush ?
        std::string{} : execute(plan.final_release);
    if (!error.empty())
      return fail(owner.cancellation->canceled() ? FlowError::kCanceled :
          std::chrono::steady_clock::now() >= deadline ? FlowError::kTimeout :
          FlowError::kExecutionFailed, error);
    FlowObservation actual;
    checked = flow_->observe_entry(owner, actual);
    if (!checked.success || !observation_valid(actual, config_) ||
        !same_identity(origin, actual) || actual.sequence <= previous.sequence ||
        actual.sampled_at <= previous.sampled_at ||
        !pose_matches(*previous.tcp, *actual.tcp, config_))
      return fail(owner.cancellation->canceled() ? FlowError::kCanceled :
          FlowError::kFeedbackInvalid,
                  "最终释放后缺少独立新鲜出口确认: " + checked.message);
    if (std::chrono::steady_clock::now() >= deadline)
      return fail(FlowError::kTimeout, "最终实际出口确认超过手法期限");
    if (!cadence && request.technique == massage_motion::TechniquePathType::kPush)
      ++result.completed_cycles;
    result.evidence.actual = actual;
    TechniqueHandoff handoff;
    handoff.task_id = request.task_id;
    handoff.revision = request.revision;
    handoff.segment_id = segment_id;
    handoff.repetition = repetition;
    handoff.success = true;
    handoff.motion_ended = result.evidence.motion_ended;
    handoff.stop_confirmed = result.evidence.stop_confirmed;
    handoff.control_released = result.evidence.control_released;
    handoff.unloaded = result.evidence.unloaded;
    handoff.separated = result.evidence.separated;
    handoff.configuration_restored = result.evidence.configuration_restored;
    handoff.recovery_required = result.evidence.recovery_required;
    handoff.actual_exit = actual;
    result.handoff = handoff;
    result.success = true;
    if (cadence && execution_began)
      result.actual_duration_s = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - *execution_began).count();
    result.message = "完整周期与必要局部释放已确认，实际出口交接；未执行全局回位";
    if (request.adaptive_motion)
    {
      result.message += "; " + adaptive_motion::report(request);
      result.message += "; completed_cycles=" + std::to_string(result.completed_cycles) +
          " actual_run_duration_s=" + std::to_string(result.actual_run_duration_s) +
          " actual_duration_s=" + std::to_string(result.actual_duration_s);
      if (result.actual_run_duration_s > 0)
        result.message += "; actual_average_cycles_per_min=" +
            std::to_string(60 * result.completed_cycles / result.actual_run_duration_s);
      if (result.actual_run_duration_s > request.run_duration_s + config_.sample_period_s)
        result.message += "; performance_limited=true; cycles_preserved_time_extended";
    }
    return result;
  }
  catch (const std::exception &error)
  {
    return fail(FlowError::kExecutionFailed, error.what());
  }
  catch (...)
  {
    return fail(FlowError::kExecutionFailed, "手法后端异常，停止/恢复状态未知");
  }
}
}  // namespace massage_task
