#include "massage_task/current_native_backend.hpp"
#include "massage_task/guarded_press_cycle.hpp"
#include "adaptive_motion.hpp"
#include "../press/press_force_stages.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include "massage_msgs/current_technique_schedule.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_task/press_sample_checks.hpp"
#include <algorithm>
#include <cmath>
#include <thread>
#include <stdexcept>

namespace massage_task
{
namespace
{
using Clock = std::chrono::steady_clock;
using Feedback = massage_motion::ComplianceFeedback;
using namespace massage_motion;
double seconds(Clock::time_point start)
{
  return std::chrono::duration<double>(Clock::now() - start).count();
}
bool positive(double v)
{
  return std::isfinite(v) && v > 0;
}
geometry_msgs::msg::Quaternion rotation(double roll, double pitch, double yaw)
{
  geometry_msgs::msg::Quaternion q;
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2), cp = std::cos(pitch / 2),
               sp = std::sin(pitch / 2), cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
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
double distance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b)
{
  return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
}
std::string operation_error(const char *stage, const ComplianceOperationResult &r)
{
  return std::string(stage) + ": " + r.result.message +
         "; backend_code=" + std::to_string(r.result.backend_error_code) +
         "; delivery=" + std::to_string(static_cast<int>(r.evidence.delivery)) +
         "; outcome=" + std::to_string(static_cast<int>(r.evidence.outcome));
}
std::string batch_identity_error(const Feedback &f, const CurrentTechniqueConfig &config)
{
  const auto &b = f.read_batch;
  const auto now = massage_msgs::host_clock::monotonic_ns();
  if (!b.valid || b.feedback_source != "state_sdk" || f.feedback_source != "state_sdk")
    return "canonical STATE批次无效或来源错误";
  if (b.host_id != massage_msgs::host_clock::host_id() ||
      b.boot_id != massage_msgs::host_clock::boot_id() || b.reader_instance_id.empty() ||
      !b.batch_id)
    return "canonical STATE主机/启动/reader/batch身份无效";
  if (b.start_monotonic_ns <= 0 || b.end_monotonic_ns < b.start_monotonic_ns ||
      b.end_monotonic_ns > now)
    return "canonical STATE主机读取区间无效";
  const auto maximum_age =
      std::min(config.force_profile.feedback_timeout, config.maximum_feedback_age_s);
  if (now - b.start_monotonic_ns > massage_msgs::FeedbackTimingPolicy::nanoseconds(maximum_age))
    return "canonical STATE批次过期";
  for (auto code : b.signal_error_codes)
    if (code)
      return "STATE SDK read error=" + std::to_string(code);
  return {};
}
std::string sensor_health_error(const Feedback &f)
{
  const auto &b = f.read_batch;
  if (!b.sensor_health_available || !b.sensor_healthy)
    return "sensor health unknown/fault: " + b.sensor_health_reason +
           "; status=" + std::to_string(b.sensor_status) +
           "; sensor_error=" + std::to_string(b.sensor_error_code);
  return {};
}
std::string robot_state_error(const Feedback &f)
{
  const auto &b = f.read_batch;
  if (!b.robot_state_valid)
    return "同批机器人状态未知";
  if (!b.robot_powered || !b.robot_enabled)
    return "同批机器人未上电/使能";
  if (!b.robot_motion_allowed)
    return "同批机器人运动许可未知或故障";
  return {};
}
std::string tool_and_mode_error(const Feedback &f, const CurrentTechniqueConfig &config,
                                const FlowObservation &origin)
{
  const auto &b = f.read_batch;
  if (!b.mode_valid || !f.mode_valid || !b.joints_valid || !b.tool_valid)
    return "同批模式/关节/工具证据无效";
  if (b.tool_id != config.force_profile.tool_id || b.user_frame_id != 0 ||
      b.torque_reference != 1 || (b.force_frame != 0 && b.force_frame != 1))
    return "同批工具/力参考身份无效";
  const std::string prefix = b.host_id + "/" + b.boot_id + "/" + b.reader_instance_id + "/";
  if (origin.source.rfind(prefix, 0) != 0 || b.tool_tcp_mm_rad != origin.tool_tcp_mm_rad)
    return "STATE反馈源或冻结工具定义变化";
  if (f.session_id != b.session_id || f.force_enabled != b.force_enabled)
    return "同批会话/模式数据不一致";
  return {};
}
std::string wrench_and_geometry_error(const Feedback &f, const CurrentTechniqueConfig &config,
                                      const FlowObservation &origin)
{
  const auto &b = f.read_batch;
  const auto &p = config.force_profile;
  const auto fresh = press_detail::check_fresh(f, p);
  if (!fresh)
    return fresh.message();
  if (f.joint_names.size() != 6 || f.joint_positions.size() != 6)
    return "canonical STATE必须含六轴关节";
  for (size_t i = 0; i < 6; ++i)
  {
    if (!std::isfinite(b.tcp_raw_mm_rad[i]) || !std::isfinite(b.joint_position_rad[i]))
      return "STATE姿态/关节非有限; axis=" + std::to_string(i);
    if (f.joint_names[i] != "joint_" + std::to_string(i + 1) ||
        std::abs(f.joint_positions[i] - b.joint_position_rad[i]) > 1e-9)
      return "关节反馈与canonical STATE批次不一致";
    const auto &origin_joints = origin.state.joint_state;
    const auto original =
        std::find(origin_joints.name.begin(), origin_joints.name.end(), f.joint_names[i]);
    if (original == origin_joints.name.end() ||
        static_cast<size_t>(original - origin_joints.name.begin()) >= origin_joints.position.size())
      return "冻结入口缺少对应关节证据";
    const double joint_start = origin_joints.position[original - origin_joints.name.begin()];
    if (!std::isfinite(joint_start) ||
        std::abs(b.joint_position_rad[i] - joint_start) > p.maximum_joint_displacement)
      return "关节位移超过冻结profile; axis=" + std::to_string(i);
    if (!std::isfinite(b.compensated_wrench_raw[i]) ||
        std::abs(b.compensated_wrench_raw[i]) > p.maximum_sensor_wrench[i] ||
        !std::isfinite(f.wrench[i]) || std::abs(f.wrench[i]) > p.maximum_wrench[i])
      return "STATE六轴力/力矩保护超限; axis=" + std::to_string(i);
  }
  for (size_t i = 0; i < 3; ++i)
    if (std::abs(f.tcp_position[i] - b.tcp_raw_mm_rad[i] * .001) > 1e-9)
      return "TCP反馈与canonical STATE批次不一致";
  if (std::abs(f.wrench[2]) > p.maximum_normal_force)
    return "法向力超过保护上限";
  if (!origin.tcp)
    return "current缺少冻结实际入口";
  const auto q = rotation(b.tcp_raw_mm_rad[3], b.tcp_raw_mm_rad[4], b.tcp_raw_mm_rad[5]);
  if (angle(q, origin.tcp->pose.orientation) > config.rotation_tolerance_rad)
    return "current入口姿态发生变化";
  geometry_msgs::msg::Point actual;
  actual.x = b.tcp_raw_mm_rad[0] * .001;
  actual.y = b.tcp_raw_mm_rad[1] * .001;
  actual.z = b.tcp_raw_mm_rad[2] * .001;
  if (distance(actual, origin.tcp->pose.position) > p.maximum_total_displacement)
    return "current总位移超过冻结profile";
  if (p.surface[2] - actual.z > p.maximum_depth + p.surface_uncertainty + p.tcp_uncertainty)
    return "current压深超过冻结profile";
  if (std::hypot(actual.x - p.surface[0], actual.y - p.surface[1]) > p.maximum_lateral)
    return "current横向偏离超过冻结profile";
  return {};
}

ComplianceRequest force_request(const CurrentTechniqueRequest &r, const PressForceProfile &p,
                                uint64_t count)
{
  ComplianceRequest q;
  q.request_id = r.task_id + "/revision/" + std::to_string(r.revision) + "/current/load/" +
                 std::to_string(count);
  q.enabled_axes = {false, false, true, false, false, false};
  q.target_wrench = {0, 0, p.native_force_sign * r.force_n, 0, 0, 0};
  q.max_absolute_wrench = p.maximum_wrench;
  q.maximum_sensor_wrench = p.maximum_sensor_wrench;
  q.max_joint_displacement = p.maximum_joint_displacement;
  q.max_linear_displacement = p.maximum_total_displacement;
  q.timeout = p.session_timeout;
  q.require_release_confirmation = true;
  q.mode_switch_confirmed = p.mode_switch_confirmed;
  q.sensor_frame_confirmed = p.sensor_frame_confirmed;
  q.expected_tool_id = p.tool_id;
  q.surface_position = p.surface;
  q.surface_uncertainty = p.surface_uncertainty + p.tcp_uncertainty;
  q.minimum_release_clearance = p.minimum_clearance + q.surface_uncertainty;
  q.maximum_press_depth = p.maximum_depth;
  q.maximum_lateral_displacement = p.maximum_lateral;
  q.maximum_release_distance = p.maximum_release_distance;
  q.release_speed = p.release_speed;
  q.release_acceleration = p.release_acceleration;
  q.release_force_threshold = p.release_threshold;
  q.release_torque_threshold = p.release_torque_threshold;
  q.release_confirmation_duration = p.release_confirmation_duration;
  q.release_timeout = p.release_timeout;
  q.feedback_timeout = p.feedback_timeout;
  q.compressive_force_sign = p.compressive_force_sign;
  return q;
}
} // namespace
NativeCurrentTechniqueBackend::NativeCurrentTechniqueBackend(
    std::shared_ptr<IComplianceController> force, std::shared_ptr<IMotionPlanner> planner,
    std::shared_ptr<IContactMotionExecutor> contact, std::shared_ptr<ITrajectoryExecutor> free,
    std::shared_ptr<IContactSceneManager> scene, Observe observe)
    : compliance_(std::move(force)), planner_(std::move(planner)), contact_(std::move(contact)),
      free_executor_(std::move(free)), scene_(std::move(scene)), observe_(std::move(observe))
{
}
void NativeCurrentTechniqueBackend::set_guarded_press(std::shared_ptr<IGuardedPressCycle> press)
{
  if ((position_press_active_ && guarded_press_ && guarded_press_->pending_identity().pending) ||
      contact_possible_ || scene_owned_)
    throw std::logic_error("cannot replace guarded press while recovery responsibility is pending");
  guarded_press_ = std::move(press);
}
std::string NativeCurrentTechniqueBackend::preflight(const CurrentTechniqueRequest &r,
                                                     const CurrentTechniqueConfig &c,
                                                     const CurrentTechniquePlan &p) const
{
  if (r.technique == TechniquePathType::kPress)
  {
    auto error = validate_current_request(r);
    if (!error.empty()) return error;
    return guarded_press_ ? guarded_press_->preflight(r, c, p) :
        "PRESS_FORCE_ROUND_TRIP requires guarded-position backend; native hold rejected";
  }
  if (!compliance_ || !planner_ || !contact_ || !free_executor_ || !scene_ || !observe_)
    return "current原生后端依赖缺失";
  if (!compliance_->capabilities().force_target_management)
    return "current后端缺少原生目标力能力";
  if (c.frame_id != "world" || !c.normal || std::abs((*c.normal)[0]) > 1e-6 ||
      std::abs((*c.normal)[1]) > 1e-6 || std::abs((*c.normal)[2] - 1) > 1e-6 ||
      !std::all_of(c.normal->begin(), c.normal->end(), [](double v) { return std::isfinite(v); }))
    return "strict原生力轴仅已确认 world +Z 外法向";
  auto error = validate_current_request(r);
  if (!error.empty())
    return error;
  error = c.force_profile.validate(r.force_n);
  if (!error.empty())
    return error;
  for (double v : {c.lift_m, c.return_speed_m_s, c.acceleration_m_s2, c.sample_period_s,
                   c.maximum_feedback_age_s, c.translation_tolerance_m, c.rotation_tolerance_rad})
    if (!positive(v))
      return "current速度/几何/时效预算无效";
  if (p.origin.valid &&
      (!p.origin.tcp || !p.origin.tool_valid || p.origin.tool_id != c.force_profile.tool_id ||
       p.origin.user_frame_id != 0))
    return "current实测入口工具/坐标身份无效";
  return {};
}
bool NativeCurrentTechniqueBackend::interrupted() const
{
  return (cancellation_ && cancellation_->canceled()) || Clock::now() >= deadline_;
}
Feedback NativeCurrentTechniqueBackend::sample() const
{
  auto value = compliance_ ? compliance_->feedback() : unavailable_compliance_feedback();
  const double normal_force = config_.force_profile.compressive_force_sign * value.wrench[2];
  if (value.read_batch.valid && !value.stale && std::isfinite(normal_force))
    maximum_force_n_ = std::max(maximum_force_n_, normal_force);
  return value;
}
Feedback NativeCurrentTechniqueBackend::fresh_after(const Feedback &before,
                                                    int64_t not_before_ns) const
{
  auto current = sample();
  const auto limit =
      Clock::now() + std::chrono::duration_cast<Clock::duration>(
                         std::chrono::duration<double>(config_.force_profile.feedback_timeout));
  while (!interrupted() && Clock::now() < limit)
  {
    const auto &b = current.read_batch;
    if (b.batch_id > before.read_batch.batch_id &&
        b.start_monotonic_ns > before.read_batch.start_monotonic_ns &&
        b.start_monotonic_ns >= not_before_ns)
      return current;
    compliance_->wait_for_feedback(b.start_monotonic_ns, .005);
    current = sample();
  }
  // Keep the original batch identity/timestamps; mark only this decision unavailable.
  current.stale = true;
  return current;
}
std::string NativeCurrentTechniqueBackend::sample_error(const Feedback &f, bool force,
                                                        bool releasing) const
{
  for (const auto &error : {batch_identity_error(f, config_), sensor_health_error(f),
                            robot_state_error(f), tool_and_mode_error(f, config_, plan_.origin),
                            wrench_and_geometry_error(f, config_, plan_.origin)})
    if (!error.empty())
      return error;
  if (force &&
      (!f.force_enabled || f.session_id != force_session_ || f.status != ComplianceStatus::kActive))
    return "有效接触力控会话未确认或故障";
  if (releasing && (f.force_enabled || f.session_id != force_session_ || !f.release_active))
    return "受保护释放会话/模式未确认";
  return {};
}

FlowObservation NativeCurrentTechniqueBackend::observation(const Feedback &f) const
{
  FlowObservation o;
  const auto &b = f.read_batch;
  o.source = plan_.origin.source;
  o.sequence = b.batch_id;
  o.sampled_at = Clock::time_point(std::chrono::nanoseconds(b.start_monotonic_ns));
  o.valid = sample_error(f, false, false).empty();
  o.powered = b.robot_state_valid && b.robot_powered;
  o.enabled = b.robot_state_valid && b.robot_enabled;
  o.motion_allowed = b.robot_state_valid && b.robot_motion_allowed;
  o.idle = b.robot_state_valid && b.robot_idle;
  o.mode_valid = b.mode_valid;
  o.force_disabled = b.mode_valid && !b.force_enabled;
  o.recovery_required = contact_possible_ || scene_owned_;
  o.tool_valid = b.tool_valid;
  o.tool_id = b.tool_id;
  o.user_frame_id = b.user_frame_id;
  o.tool_tcp_mm_rad = b.tool_tcp_mm_rad;
  o.state.is_diff = false;
  for (size_t i = 0; i < 6; ++i)
  {
    o.state.joint_state.name.push_back("joint_" + std::to_string(i + 1));
    o.state.joint_state.position.push_back(b.joint_position_rad[i]);
  }
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.position.x = b.tcp_raw_mm_rad[0] * .001;
  pose.pose.position.y = b.tcp_raw_mm_rad[1] * .001;
  pose.pose.position.z = b.tcp_raw_mm_rad[2] * .001;
  pose.pose.orientation = rotation(b.tcp_raw_mm_rad[3], b.tcp_raw_mm_rad[4], b.tcp_raw_mm_rad[5]);
  o.tcp = pose;
  return o;
}
bool NativeCurrentTechniqueBackend::configuration_restoration_confirmed(const Feedback &f) const
{
  // A completed scene-only cleanup proves this episode never attempted START.
  // Keep that software fact separate from the driver's unchanged raw flag.
  return restored_ && (f.configuration_restored || scene_cleanup_measured_no_contact_);
}
CurrentStageReceipt NativeCurrentTechniqueBackend::receipt(const Feedback &f, bool success,
                                                           const std::string &message,
                                                           double elapsed, double effective) const
{
  CurrentStageReceipt r;
  r.actual = observation(f);
  r.feedback_valid = r.actual.valid;
  r.force_feedback = f;
  r.success = success && r.feedback_valid;
  r.message = message;
  r.motion_ended = r.actual.idle && contact_ && free_executor_ &&
                   contact_->execution_responsibility() == ExecutionResponsibility::None &&
                   free_executor_->execution_responsibility() == ExecutionResponsibility::None;
  r.stop_confirmed = r.motion_ended && (motion_stop_confirmed_ || f.stop_confirmed);
  r.mode_exited = r.actual.mode_valid && r.actual.force_disabled;
  // Scene-only recovery has a software proof that START/configuration was never attempted.
  r.configuration_restored = configuration_restoration_confirmed(f);
  r.unloaded = (physical_release_confirmed_ || scene_cleanup_measured_no_contact_) &&
               press_detail::norm(f.wrench, 0) <= config_.force_profile.release_threshold &&
               press_detail::norm(f.wrench, 3) <= config_.force_profile.release_torque_threshold;
  r.separated = r.unloaded && r.actual.tcp &&
                r.actual.tcp->pose.position.z - config_.force_profile.surface[2] >=
                    config_.force_profile.minimum_clearance +
                        config_.force_profile.surface_uncertainty +
                        config_.force_profile.tcp_uncertainty;
  r.control_released =
      !contact_possible_ && !scene_owned_ && force_session_.empty() && r.motion_ended;
  r.recovery_required = contact_possible_ || scene_owned_ || !r.motion_ended ||
                        recovery_phase_ != RecoveryPhase::kNone;
  r.actual.recovery_required = r.recovery_required;
  r.actual_duration_s = elapsed;
  r.effective_duration_s = effective;
  r.maximum_force_n = maximum_force_n_;
  r.force_target_confirmed = success && f.force_enabled && f.session_id == force_session_ &&
                             sample_error(f, true, false).empty() &&
                             config_.force_profile.compressive_force_sign * f.wrench[2] >=
                                      request_.force_n - config_.force_profile.hold_tolerance;
  return r;
}
PlanResult NativeCurrentTechniqueBackend::plan_line(const geometry_msgs::msg::PoseStamped &target,
                                                    const Feedback &f, double speed,
                                                    double acceleration,
                                                    const std::string &suffix) const
{
  PlanResult failed;
  auto error = sample_error(f, f.force_enabled, false);
  if (!error.empty())
  {
    failed.message = error;
    return failed;
  }
  if (interrupted() || !positive(speed) || !positive(acceleration))
  {
    failed.message = "LIN规划已取消/过期或速度加速度无效";
    return failed;
  }
  if (target.header.frame_id != "world" || !plan_.origin.tcp ||
      angle(target.pose.orientation, plan_.origin.tcp->pose.orientation) >
          config_.rotation_tolerance_rad)
  {
    failed.message = "LIN目标姿态/坐标偏离冻结入口";
    return failed;
  }
  MotionRequest q;
  q.request_id = request_.task_id + "/revision/" + std::to_string(request_.revision) + suffix;
  q.motion_type = MotionType::kLin;
  q.target = PoseTarget{target};
  q.avoid_collisions = true;
  q.planning_timeout =
      std::min(5., std::chrono::duration<double>(deadline_ - Clock::now()).count());
  q.start_state = observation(f).state;
  auto p = planner_->plan(q);
  if (interrupted())
  {
    p.success = false;
    p.message = "LIN规划完成时已取消/过期";
    return p;
  }
  auto &t = p.trajectory.joint_trajectory;
  if (!p.success || t.joint_names.empty() || t.points.empty())
  {
    p.success = false;
    p.message = "LIN规划失败/空轨迹: " + p.message;
    return p;
  }
  int64_t previous_time = -1;
  for (const auto &point : t.points)
  {
    const int64_t time_ns = static_cast<int64_t>(point.time_from_start.sec) * 1000000000LL +
                            point.time_from_start.nanosec;
    if (time_ns < 0 || time_ns <= previous_time)
    {
      p.success = false;
      p.message = "LIN轨迹时间必须严格递增且非负";
      return p;
    }
    previous_time = time_ns;
    if (point.positions.size() != t.joint_names.size() ||
        !std::all_of(point.positions.begin(), point.positions.end(),
                     [](double x) { return std::isfinite(x); }))
    {
      p.success = false;
      p.message = "LIN轨迹关节维数/数值无效";
      return p;
    }
  }
  for (size_t i = 0; i < t.joint_names.size(); ++i)
  {
    auto where = std::find(f.joint_names.begin(), f.joint_names.end(), t.joint_names[i]);
    if (where == f.joint_names.end() ||
        std::abs(t.points.front().positions[i] - f.joint_positions[where - f.joint_names.begin()]) >
            config_.joint_tolerance_rad)
    {
      p.success = false;
      p.message = "LIN规划关节起点不匹配同批实测";
      return p;
    }
  }
  PlannedMotionSegment segment;
  segment.request_id = q.request_id;
  segment.motion_type = MotionType::kLin;
  segment.target = q.target;
  segment.trajectory = p.trajectory;
  segment.velocity_scale = q.velocity_scale;
  segment.acceleration_scale = q.acceleration_scale;
  segment.planner_id = p.planner_id;
  segment.desired_cartesian_speed_m_s = speed;
  segment.desired_cartesian_acceleration_m_s2 = acceleration;
  segment.allow_motion_time_scaling = request_.adaptive_motion.has_value();
  if (segment.allow_motion_time_scaling)
    segment.execution_timeout_s = std::chrono::duration<double>(deadline_ - Clock::now()).count();
  p.execution_segments = {segment};
  return p;
}
CurrentStageReceipt NativeCurrentTechniqueBackend::execute(
    const CurrentTechniqueRequest &r, const CurrentTechniqueConfig &c,
    const CurrentTechniquePlan &p, const CurrentStagePlan &s,
    const std::shared_ptr<ExecutionCancellation> &token, Clock::time_point deadline)
{
  if (r.technique == TechniquePathType::kPress)
  {
    auto error = preflight(r, c, p);
    if (contact_possible_ || scene_owned_)
      error = "原生力控责任未释放，拒绝切换位置守护按法";
    if (!error.empty())
    {
      CurrentStageReceipt out;
      out.message = error;
      return out;
    }
    position_press_active_ = true;
    request_ = r;
    config_ = c;
    plan_ = p;
    if (s.stage == CurrentTechniqueStage::kPressRoundTrip)
      return guarded_press_->execute_cycle(r, c, p, token, deadline);
    if (s.stage == CurrentTechniqueStage::kCadenceWait && s.cadence_until)
      return guarded_press_->wait_until(*s.cadence_until, token, deadline);
    if (s.stage == CurrentTechniqueStage::kFinalRelease)
      return guarded_press_->finish(deadline);
    CurrentStageReceipt out;
    out.message = "位置守护按法拒绝 legacy hold/load/free stage";
    return out;
  }
  if (position_press_active_ && guarded_press_ && guarded_press_->pending_identity().pending)
  {
    CurrentStageReceipt out;
    out.message = "位置守护责任未释放，拒绝切换原生力控手法";
    return out;
  }
  position_press_active_ = false;
  const bool retained = contact_possible_ || scene_owned_;
  if (retained && (r.task_id != request_.task_id || r.revision != request_.revision ||
                   r.force_n != request_.force_n || r.duration_s != request_.duration_s ||
                   c.force_profile.id != config_.force_profile.id ||
                   c.force_profile.revision != config_.force_profile.revision))
    return receipt(sample(), false, "未解决原任务接触责任，拒绝替换冻结请求/profile", 0);
  if (!retained)
  {
    if (r.task_id != request_.task_id || r.revision != request_.revision)
      maximum_force_n_ = 0.0;
    request_ = r;
    config_ = c;
    plan_ = p;
  }
  cancellation_ = token;
  deadline_ = deadline;
  auto error = preflight(r, c, p);
  if (!error.empty())
    return receipt(sample(), false, error, 0);
  if (interrupted())
    return receipt(sample(), false, "current阶段提交前取消或超过deadline", 0);
  switch (s.stage)
  {
  case CurrentTechniqueStage::kLoad:
    return load();
  case CurrentTechniqueStage::kHold:
  case CurrentTechniqueStage::kPush:
  case CurrentTechniqueStage::kSpiral:
    return effective(s);
  case CurrentTechniqueStage::kCadenceWait:
    return cadence_wait(s);
  case CurrentTechniqueStage::kReleaseLift:
  case CurrentTechniqueStage::kFinalRelease:
    release_plan_ = s;
    return release(s);
  default:
    return free_move(s);
  }
}
CurrentStageReceipt NativeCurrentTechniqueBackend::load()
{
  const auto began = Clock::now();
  auto f = sample();
  auto error = sample_error(f, false, false);
  const auto &p = config_.force_profile;
  if (contact_possible_ || !force_session_.empty())
    return receipt(f, false, "current load已有未释放租约，不重放START", seconds(began));
  if (error.empty() && (!f.read_batch.robot_idle || f.force_enabled || !f.session_id.empty()))
    error = "load需要同批空闲且无旧力控租约";
  if (error.empty())
  {
    const auto checked = press_detail::check_no_contact(
        f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
    if (!checked)
      error = checked.message();
  }
  if (!error.empty())
    return receipt(f, false, "load预检: " + error, seconds(began));
  // A new contact episode cannot inherit old XY/release execution state.
  release_plan_ = CurrentStagePlan();
  recovery_phase_ = RecoveryPhase::kSceneOnly;
  scene_cleanup_measured_no_contact_ = false;
  episode_started_ = true;
  physical_release_confirmed_ = restored_ = false;
  scene_owned_ = true;
  publish_identity();
  if (!scene_->prepare() || !scene_->allow_tool_contact(true))
    return receipt(f, false, "load场景prepare/接触权限未确认；保留恢复责任", seconds(began));
  f = sample();
  error = sample_error(f, false, false);
  const auto no_contact = press_detail::check_no_contact(
      f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
  if (interrupted() || !error.empty() || !no_contact || !f.read_batch.robot_idle)
    return receipt(f, false, "scene准备后START门禁拒绝: " + error + no_contact.message(),
                   seconds(began));
  auto q = force_request(request_, p, ++load_count_);
  q.cancellation = cancellation_;
  contact_possible_ = true;
  recovery_phase_ = RecoveryPhase::kContact;
  publish_identity(); // START可已经到达；失败或异常绝不能抹掉这项责任。
  auto started = compliance_->start(q);
  force_session_ = compliance_->force_session_id();
  if (force_session_.empty())
    force_session_ = started.snapshot.session_id;
  publish_identity();
  if (!started.result.success || force_session_.empty())
    return receipt(started.snapshot, false, operation_error("load START", started), seconds(began));
  f = sample();
  error = sample_error(f, true, false);
  if (!error.empty())
    return receipt(f, false, "load START后: " + error, seconds(began));
  auto target = *observation(f).tcp;
  target.pose.position.z = p.surface[2] - p.maximum_depth;
  auto path = plan_line(target, f, request_.adaptive_motion ? p.load_speed :
                        std::min(request_.speed_m_s, p.load_speed),
                        std::min(config_.acceleration_m_s2, p.load_acceleration), "/search");
  if (!path.success)
    return receipt(f, false, path.message, seconds(began));
  press_detail::SearchBuildProgress progress(Clock::now());
  std::string reason;
  bool reached = false;
  const auto monitor = [&]
  {
    f = sample();
    reason = sample_error(f, true, false);
    if (interrupted())
    {
      reason = "load取消/deadline";
      return ContactMotionDecision::kFault;
    }
    if (!reason.empty())
      return ContactMotionDecision::kFault;
    const auto decision = press_detail::evaluate_search_build(progress, f, p, request_.force_n,
        force_session_, Clock::now(), false, press_detail::ForceTargetPolicy::kAllowTargetExcess);
    if (decision.action == press_detail::PressStageDecision::Action::kFail)
    {
      reason = decision.message;
      return ContactMotionDecision::kFault;
    }
    reached = decision.action == press_detail::PressStageDecision::Action::kComplete;
    return reached ? ContactMotionDecision::kStop : ContactMotionDecision::kContinue;
  };
  auto moved = contact_->execute(path, monitor);
  motion_stop_confirmed_ = moved.stop_confirmed;
  while (moved.success && moved.stop_confirmed && !reached)
  {
    const auto d = monitor();
    if (d == ContactMotionDecision::kFault)
      break;
    if (d == ContactMotionDecision::kStop)
      break;
    compliance_->wait_for_feedback(f.read_batch.start_monotonic_ns, .005);
  }
  f = fresh_after(f, massage_msgs::host_clock::monotonic_ns());
  error = sample_error(f, true, false);
  return receipt(f,
                 moved.success && moved.stop_confirmed && reached && reason.empty() &&
                     error.empty() && !interrupted(),
                 !reason.empty() ? reason : (!error.empty() ? error : moved.message),
                 seconds(began));
}
CurrentStageReceipt NativeCurrentTechniqueBackend::effective(const CurrentStagePlan &s)
{
  const auto began = Clock::now();
  auto f = sample();
  auto error = sample_error(f, true, false);
  const bool adaptive = request_.adaptive_motion.has_value() && s.stage != CurrentTechniqueStage::kHold;
  double target_duration = s.requested_duration_s;
  double reference_offset = 0.0;
  const bool cadence = massage_msgs::current_technique::cadence_requested(
      request_.frequency_per_min, request_.run_duration_s);
  if (!positive(s.requested_duration_s) || s.requested_duration_s > request_.duration_s + 1e-9 ||
      (!cadence && std::abs(s.requested_duration_s - request_.duration_s) > 1e-9))
    error = "有效阶段时长与冻结请求不一致";
  if (!error.empty())
    return receipt(f, false, error, seconds(began));
  // Keep the original wall clock for hold_wall_margin and the caller deadline.
  // Timed geometry starts only at a new physical read, so RPC acquisition time
  // is never represented as an already observed interval of effective force.
  auto reference_began = began;
  int64_t reference_start_read_ns = 0, reference_end_read_ns = 0;
  int64_t previous_evaluated_read_ns = 0, credited_window_ns = 0;
  press_detail::HoldProgress progress(began);
  if (s.stage != CurrentTechniqueStage::kHold)
  {
    const auto before = f;
    const auto read_after_ns = massage_msgs::host_clock::monotonic_ns();
    f = fresh_after(before, read_after_ns);
    error = sample_error(f, true, false);
    const auto &batch = f.read_batch;
    const bool independent = batch.batch_id > before.read_batch.batch_id &&
        batch.start_monotonic_ns > before.read_batch.start_monotonic_ns &&
        batch.start_monotonic_ns >= read_after_ns;
    if (interrupted())
      return receipt(f, false, "有效阶段取消/deadline", seconds(began));
    if (!error.empty() || !independent)
      return receipt(f, false, !error.empty() ? error : "推/揉缺少阶段开始后的独立新读批次",
          seconds(began));
    // kFirst does not accrue time. It must still establish the real force/error,
    // stability and original wall-budget state before any later interval counts.
    const auto seeded = press_detail::evaluate_hold(progress, f, config_.force_profile,
        request_.force_n, target_duration, force_session_, Clock::now(),
        press_detail::ForceTargetPolicy::kAllowTargetExcess);
    if (seeded.action == press_detail::PressStageDecision::Action::kFail)
      return receipt(f, false, seeded.message, seconds(began));
    reference_start_read_ns = previous_evaluated_read_ns = batch.start_monotonic_ns;
    // Physical read clocks have nanosecond resolution. Round the requested
    // endpoint upward by at most one tick instead of accepting an earlier read.
    reference_end_read_ns = reference_start_read_ns +
        static_cast<int64_t>(std::ceil(s.requested_duration_s * 1e9));
    reference_began = Clock::time_point(std::chrono::nanoseconds(reference_start_read_ns));
  }
  std::string reason;
  bool complete = false;
  const auto evaluate_current_sample = [&]
  {
    reason = sample_error(f, true, false);
    if (interrupted())
    {
      reason = "有效阶段取消/deadline";
      return ContactMotionDecision::kFault;
    }
    if (!reason.empty())
      return ContactMotionDecision::kFault;
    const double before_credit = progress.effective_duration;
    const auto d =
        press_detail::evaluate_hold(progress, f, config_.force_profile, request_.force_n,
                                    target_duration, force_session_, Clock::now(),
                                    press_detail::ForceTargetPolicy::kAllowTargetExcess);
    if (s.stage != CurrentTechniqueStage::kHold)
    {
      // Only an interval approved by the unchanged force/continuity evaluator
      // can earn credit. Intersect that actual read interval with the timed
      // reference window; a late closing read cannot replace earlier force loss.
      if (progress.effective_duration > before_credit)
      {
        const auto overlap_start = std::max(previous_evaluated_read_ns, reference_start_read_ns);
        const auto overlap_end = adaptive ? f.read_batch.start_monotonic_ns :
            std::min(f.read_batch.start_monotonic_ns, reference_end_read_ns);
        credited_window_ns += std::max(int64_t{0}, overlap_end - overlap_start);
      }
      previous_evaluated_read_ns = std::max(previous_evaluated_read_ns,
                                           f.read_batch.start_monotonic_ns);
      progress.effective_duration = std::min(credited_window_ns * 1e-9, target_duration);
    }
    if (d.action == press_detail::PressStageDecision::Action::kFail)
    {
      reason = d.message;
      return ContactMotionDecision::kFault;
    }
    complete = progress.effective_duration >= target_duration;
    return ContactMotionDecision::kContinue;
  };
  const auto monitor = [&]
  {
    f = sample();
    return evaluate_current_sample();
  };
  const auto wait_until = [&](double due)
  {
    while (seconds(reference_began) < due)
    {
      if (monitor() == ContactMotionDecision::kFault)
        return false;
      compliance_->wait_for_feedback(f.read_batch.start_monotonic_ns, .002);
    }
    return true;
  };
  const auto extend_reference = [&](double extension) {
    if (!(extension > 0)) return;
    reference_offset += extension;
    target_duration = s.requested_duration_s + reference_offset;
    reference_end_read_ns = reference_start_read_ns +
        static_cast<int64_t>(std::ceil(target_duration * 1e9));
  };
  if (s.stage == CurrentTechniqueStage::kHold)
  {
    while (!complete)
    {
      if (monitor() == ContactMotionDecision::kFault)
        break;
      compliance_->wait_for_feedback(f.read_batch.start_monotonic_ns, .002);
    }
  }
  else
  {
    if (s.references.size() < 2)
      return receipt(f, false, "推/揉缺少完整带时标LIN参考", seconds(began));
    if (std::abs(s.references.front().time_s) > 1e-9 ||
        std::abs(s.references.back().time_s - s.requested_duration_s) > 1e-9)
      return receipt(f, false, "推/揉参考时间端点与请求不一致", seconds(began));
    for (size_t i = 1; i < s.references.size(); ++i)
    {
      const auto &a = s.references[i - 1];
      const auto &b = s.references[i];
      const double dt = b.time_s - a.time_s;
      if (!positive(dt) || b.pose.header.frame_id != "world" ||
          angle(b.pose.pose.orientation, plan_.origin.tcp->pose.orientation) >
              config_.rotation_tolerance_rad)
      {
        reason = "推/揉参考时间倒退或姿态变化";
        break;
      }
      if (!wait_until(a.time_s + reference_offset))
        break;
      auto target = b.pose;
      f = sample();
      auto actual = observation(f);
      target.pose.position.z = actual.tcp->pose.position.z; // 法向由恒力调节；不重压旧Z。
      const double length = distance(target.pose.position, actual.tcp->pose.position);
      const double elapsed = seconds(reference_began);
      double due = b.time_s + reference_offset;
      const double remaining = due - elapsed;
      if (!adaptive && remaining <= 0)
      {
        reason = "推/揉参考规划开始已迟于时标";
        break;
      }
      double speed = remaining > 0 ? length / remaining : 0;
      double acceleration = config_.acceleration_m_s2;
      if (adaptive)
      {
        const auto &t = *request_.adaptive_motion;
        const auto selected = adaptive_motion::linear(length, std::max(0.0, remaining),
            std::min(s.speed_limit_m_s, t.speed_limit_m_s),
            std::min(config_.acceleration_m_s2, t.acceleration_limit_m_s2));
        speed = selected.speed_m_s;
        acceleration = selected.acceleration_m_s2;
        const double required_end = elapsed + selected.duration_s;
        if (required_end > due) extend_reference(required_end - due);
        due = b.time_s + reference_offset;
        if (length <= 1e-12)
        {
          if (!wait_until(due)) break;
          continue;
        }
      }
      const double request_cap = adaptive ? request_.adaptive_motion->speed_limit_m_s : request_.speed_m_s;
      if (!positive(speed) || speed > s.speed_limit_m_s + 1e-9 || speed > request_cap + 1e-9 ||
          !positive(acceleration))
      {
        reason = "推/揉LIN区间要求超过速度上限或零长度";
        break;
      }
      auto path =
          plan_line(target, f, speed, acceleration, "/reference/" + std::to_string(i));
      if (!path.success)
      {
        reason = path.message;
        break;
      }
      const auto moved = contact_->execute(path, monitor);
      motion_stop_confirmed_ = moved.stop_confirmed;
      if (!moved.success || !moved.stop_confirmed)
      {
        if (reason.empty())
          reason = moved.message;
        break;
      }
      f = fresh_after(f, massage_msgs::host_clock::monotonic_ns());
      const auto endpoint = observation(f);
      if (!endpoint.valid || distance(endpoint.tcp->pose.position, target.pose.position) >
                                 config_.translation_tolerance_m)
      {
        reason = "推/揉LIN参考未到实测切向终点";
        break;
      }
      const double completed_at = seconds(reference_began);
      if (adaptive && completed_at > due)
      {
        extend_reference(completed_at - due);
        due = b.time_s + reference_offset;
      }
      if (!adaptive && completed_at > b.time_s + config_.sample_period_s)
      {
        reason = "推/揉LIN执行迟于时标，拒绝伪造有效时长";
        break;
      }
      if (!wait_until(adaptive ? due : b.time_s))
        break;
    }
    if (reason.empty())
    {
      // Host time reaching the last reference does not make an older cached
      // physical read cover that boundary. Acquire one real closing batch;
      // never wait repeatedly to make up time lost to an earlier force fault.
      if (f.read_batch.start_monotonic_ns < reference_end_read_ns)
        f = fresh_after(f, reference_end_read_ns);
      if (interrupted())
        reason = "有效阶段取消/deadline";
      else if (f.read_batch.start_monotonic_ns < reference_end_read_ns)
        reason = "推/揉末端缺少覆盖参考时标的独立新读批次";
      else if (evaluate_current_sample() != ContactMotionDecision::kFault && !complete)
        reason = "推/揉结束时新批次有效达力时间不足";
    }
  }
  f = sample();
  return receipt(f, reason.empty() && complete && !interrupted(),
                 reason.empty() ? (adaptive && reference_offset > config_.sample_period_s ?
                     "有效达力阶段完成; performance_limited=true; reference_time_extended_s=" +
                         std::to_string(reference_offset) : "有效达力阶段完成") : reason, seconds(began),
                 progress.effective_duration);
}
CurrentStageReceipt NativeCurrentTechniqueBackend::cadence_wait(const CurrentStagePlan &stage)
{
  const auto began = Clock::now();
  auto f = sample();
  if (!stage.cadence_until || *stage.cadence_until >= deadline_)
    return receipt(f, false, "cadence boundary missing or beyond stage deadline", seconds(began));
  const bool contact = request_.technique == TechniquePathType::kKnead;
  const auto fixed = stage.references.empty() ? observation(f).tcp :
      std::optional<geometry_msgs::msg::PoseStamped>(stage.references.front().pose);
  if (!fixed)
    return receipt(f, false, "cadence wait lacks measured endpoint", seconds(began));
  press_detail::PressReadCursor reads;
  while (!interrupted())
  {
    f = sample();
    auto error = sample_error(f, contact, false);
    if (error.empty() && !f.read_batch.robot_idle)
      error = "cadence wait requires stopped motion";
    if (error.empty() && !contact)
    {
      const auto clear = press_detail::check_no_contact(f, config_.force_profile,
          config_.force_profile.minimum_clearance + config_.force_profile.surface_uncertainty +
          config_.force_profile.tcp_uncertainty);
      if (!clear || f.force_enabled || !f.session_id.empty() || contact_possible_ || scene_owned_)
        error = "cadence wait lost measured push release/no-contact: " + clear.message();
    }
    const auto actual = observation(f);
    if (error.empty())
    {
      auto measured = actual.tcp;
      if (contact && measured) measured->pose.position.z = fixed->pose.position.z;
      if (!measured || distance(measured->pose.position, fixed->pose.position) >
          config_.translation_tolerance_m || angle(measured->pose.orientation, fixed->pose.orientation) >
          config_.rotation_tolerance_rad)
        error = "cadence wait endpoint drifted";
    }
    const auto interval = reads.accept(f, std::min(config_.maximum_feedback_age_s,
                                                  config_.force_profile.feedback_timeout));
    if (error.empty() && (interval.continuity == press_detail::ReadContinuity::kInvalid ||
                         interval.continuity == press_detail::ReadContinuity::kGap))
      error = "cadence wait feedback continuity lost";
    if (!error.empty()) return receipt(f, false, error, seconds(began));
    if (Clock::now() >= *stage.cadence_until && actual.sampled_at >= *stage.cadence_until)
      return receipt(f, true, "cadence boundary covered by fresh feedback", seconds(began));
    compliance_->wait_for_feedback(f.read_batch.start_monotonic_ns, .002);
  }
  return receipt(f, false, "cadence wait canceled or deadline expired", seconds(began));
}

CurrentStageReceipt NativeCurrentTechniqueBackend::restore_scene_and_reset(const Feedback &sampled,
                                                                           Clock::time_point began)
{
  if (scene_owned_ && !scene_->restore())
    return receipt(sampled, false, "场景恢复未确认；原身份保留", seconds(began));
  scene_owned_ = false;
  const auto reset = compliance_->reset_with_result();
  if (!reset.result.success)
  {
    scene_owned_ = true;
    return receipt(sampled, false, operation_error("恢复软件状态RESET", reset), seconds(began));
  }
  recovery_phase_ = RecoveryPhase::kNone;
  publish_identity();
  return receipt(sampled, true, "同源实测无接触与配置/场景责任分别确认", seconds(began));
}
CurrentStageReceipt NativeCurrentTechniqueBackend::recover_scene_only()
{
  const auto began = Clock::now();
  if (contact_possible_ || !force_session_.empty())
    return receipt(sample(), false, "scene-only恢复不能接管可能已START的接触责任", 0);
  const auto &p = config_.force_profile;
  auto before = sample();
  auto f = fresh_after(before, massage_msgs::host_clock::monotonic_ns());
  press_detail::PressReadCursor cursor;
  std::optional<int64_t> since;
  while (!interrupted() && seconds(began) <= p.release_timeout)
  {
    const auto error = sample_error(f, false, false);
    const auto clear = press_detail::check_no_contact(
        f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
    if (!error.empty() || !clear || !f.read_batch.robot_idle || !f.session_id.empty())
      return receipt(f, false, "START前场景恢复要求新鲜无接触入口: " + error + clear.message(),
                     seconds(began));
    const auto interval = cursor.accept(f, p.feedback_timeout);
    if (interval.continuity == press_detail::ReadContinuity::kInvalid)
      return receipt(f, false, "START前场景恢复读取时序无效", seconds(began));
    if (interval.is_new())
    {
      if (!since || interval.continuity == press_detail::ReadContinuity::kGap)
        since = interval.read_ns;
      if (press_detail::read_seconds_since(*since, interval.read_ns) >=
          p.release_confirmation_duration)
        break;
    }
    compliance_->wait_for_feedback(f.read_batch.start_monotonic_ns, .005);
    f = sample();
  }
  if (interrupted() || !since || seconds(began) > p.release_timeout)
    return receipt(f, false, "START前场景恢复未完成持续无接触复核", seconds(began));
  // No START or motion was submitted in this episode. Configuration is unchanged,
  // while low wrench/separation are fresh measurements; no unloading motion is invented.
  scene_cleanup_measured_no_contact_ = true;
  restored_ = true;
  motion_stop_confirmed_ = true;
  return restore_scene_and_reset(f, began);
}
CurrentStageReceipt NativeCurrentTechniqueBackend::finish_completion()
{
  const auto began = Clock::now();
  auto f = fresh_after(completion_before_, completion_read_after_ns_);
  const auto error = sample_error(f, false, false);
  const auto &p = config_.force_profile;
  const auto clear = press_detail::check_no_contact(
      f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
  const bool completed_state = f.session_id.empty() && !f.force_enabled &&
                               f.configuration_restored && f.unloaded && f.separated &&
                               f.stop_confirmed && f.read_batch.robot_idle;
  if (interrupted() || !error.empty() || !clear || !completed_state)
    return receipt(f, false,
                   "COMPLETE_RELEASE已尝试，等待独立canonical STATE；不重放BEGIN/释放运动: " +
                       error + clear.message() + "; " + completion_operation_detail_,
                   seconds(began));
  force_session_.clear();
  contact_possible_ = false;
  physical_release_confirmed_ = true;
  restored_ = true;
  motion_stop_confirmed_ = true;
  return restore_scene_and_reset(f, began);
}
CurrentStageReceipt NativeCurrentTechniqueBackend::release(const CurrentStagePlan &s)
{
  const auto began = Clock::now();
  if (recovery_phase_ == RecoveryPhase::kAwaitingCompletionState)
    return finish_completion();
  auto f = sample();
  if (!contact_possible_ && physical_release_confirmed_)
    return free_move(s);
  if (!contact_possible_ || force_session_.empty())
    return receipt(f, false, "release缺少原会话身份，不能推定已卸力", seconds(began));
  const auto &p = config_.force_profile;
  auto error = sample_error(f, false, false);
  if (!error.empty())
    return receipt(f, false, "release原点: " + error, seconds(began));
  if (recovery_phase_ != RecoveryPhase::kReleaseMotionComplete)
  {
    const auto before_begin = f;
    const auto begun = compliance_->begin_release();
    if (!begun.result.success)
      return receipt(begun.snapshot, false, operation_error("BEGIN_RELEASE", begun),
                     seconds(began));
    f = fresh_after(before_begin, massage_msgs::host_clock::monotonic_ns());
    error = sample_error(f, false, true);
    if (!error.empty())
      return receipt(f, false, error, seconds(began));
    if (s.references.empty())
      return receipt(f, false, "release缺少显式终点", seconds(began));
    auto target = *observation(f).tcp;
    const auto &nominal = s.references.back().pose.pose.position;
    if (std::hypot(target.pose.position.x - nominal.x, target.pose.position.y - nominal.y) >
        config_.translation_tolerance_m)
      return receipt(f, false, "release拒绝追赶旧XY；需要当前切向出口", seconds(began));
    target.pose.position.z = std::max(target.pose.position.z, nominal.z);
    if (target.pose.position.z - f.tcp_position[2] > p.maximum_release_distance ||
        target.pose.position.z - p.surface[2] <
            p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty)
      return receipt(f, false, "release净空/最大距离门禁拒绝", seconds(began));
    const auto path = plan_line(
        target, f, std::min({request_.speed_m_s, p.release_speed, config_.return_speed_m_s}),
        std::min(config_.acceleration_m_s2, p.release_acceleration), "/release");
    if (!path.success)
      return receipt(f, false, path.message, seconds(began));
    std::string reason;
    const auto monitor = [&]
    {
      f = sample();
      reason = sample_error(f, false, true);
      if (interrupted())
        reason = "release取消/deadline";
      return reason.empty() ? ContactMotionDecision::kContinue : ContactMotionDecision::kFault;
    };
    const auto moved = contact_->execute_release(path, monitor);
    motion_stop_confirmed_ = moved.stop_confirmed;
    if (!moved.success || !moved.stop_confirmed)
      return receipt(sample(), false, reason.empty() ? moved.message : reason, seconds(began));
    // A successful motion result is not physical unloading evidence. It only
    // prevents a retry from dispatching the same already completed movement.
    recovery_phase_ = RecoveryPhase::kReleaseMotionComplete;
    publish_identity();
    f = fresh_after(f, massage_msgs::host_clock::monotonic_ns());
  }
  press_detail::PressReadCursor reads;
  std::optional<int64_t> since;
  while (!interrupted() && seconds(began) <= p.release_timeout)
  {
    error = sample_error(f, false, true);
    if (!error.empty())
      return receipt(f, false, error, seconds(began));
    const auto interval = reads.accept(f, p.feedback_timeout);
    if (interval.continuity == press_detail::ReadContinuity::kInvalid)
      return receipt(f, false, "release批次时序无效", seconds(began));
    const auto clear = press_detail::check_no_contact(
        f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
    if (interval.is_new())
    {
      if (clear && f.unloaded && f.separated && f.stop_confirmed && f.read_batch.robot_idle)
      {
        if (!since || interval.continuity == press_detail::ReadContinuity::kGap)
          since = interval.read_ns;
      }
      else
        since.reset();
    }
    if (since && press_detail::read_seconds_since(*since, interval.read_ns) >=
                     p.release_confirmation_duration)
      break;
    compliance_->wait_for_feedback(f.read_batch.start_monotonic_ns, .005);
    f = sample();
  }
  if (interrupted() || !since || seconds(began) > p.release_timeout)
    return receipt(f, false, "release未取得持续低力/低矩/离表/停稳证据", seconds(began));
  completion_before_ = f;
  recovery_phase_ = RecoveryPhase::kAwaitingCompletionState;
  publish_identity();
  const auto completed = compliance_->complete_release();
  completion_read_after_ns_ = massage_msgs::host_clock::monotonic_ns();
  completion_operation_detail_ = operation_error("COMPLETE_RELEASE", completed);
  // Operation caches are command receipts, never a replacement acquisition.
  return finish_completion();
}
CurrentStageReceipt NativeCurrentTechniqueBackend::free_move(const CurrentStagePlan &s)
{
  const auto began = Clock::now();
  auto f = sample();
  auto error = sample_error(f, false, false);
  const auto &p = config_.force_profile;
  if (contact_possible_ || !physical_release_confirmed_ || !restored_ || scene_owned_)
    error = "free move要求原会话已实测释放、配置/场景已恢复";
  if (error.empty())
  {
    auto safe = press_detail::check_no_contact(
        f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
    if (!safe)
      error = safe.message();
  }
  if (!error.empty() || !f.read_batch.robot_idle)
    return receipt(f, false, error.empty() ? "free move原点未停稳" : error, seconds(began));
  if (s.references.empty())
    return receipt(f, false, "free move缺少完整参考终点", seconds(began));
  const auto target = s.references.back().pose;
  if (target.pose.position.z - p.surface[2] <
      p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty)
    return receipt(f, false, "free move终点无接触净空不足", seconds(began));
  auto path = plan_line(target, f, std::min(request_.speed_m_s, config_.return_speed_m_s),
                        config_.acceleration_m_s2, "/free");
  if (!path.success)
    return receipt(f, false, path.message, seconds(began));
  const auto &segment = path.execution_segments.front();
  ExecutionRequest q;
  q.request_id = segment.request_id;
  q.robot_trajectory = path.trajectory;
  q.has_motion_semantics = true;
  q.motion_type = MotionType::kLin;
  q.motion_target = segment.target;
  q.velocity_scale = segment.velocity_scale;
  q.acceleration_scale = segment.acceleration_scale;
  q.planner_id = segment.planner_id;
  q.desired_cartesian_speed_m_s = segment.desired_cartesian_speed_m_s;
  q.desired_cartesian_acceleration_m_s2 = segment.desired_cartesian_acceleration_m_s2;
  q.allow_motion_time_scaling = segment.allow_motion_time_scaling;
  q.maximum_cartesian_speed_m_s = q.desired_cartesian_speed_m_s;
  q.maximum_cartesian_acceleration_m_s2 = q.desired_cartesian_acceleration_m_s2;
  q.cancellation = cancellation_;
  q.timeout = std::chrono::duration<double>(deadline_ - Clock::now()).count();
  const auto result = free_executor_->execute(q);
  motion_stop_confirmed_ = result.stop_confirmed();
  f = fresh_after(f, massage_msgs::host_clock::monotonic_ns());
  error = sample_error(f, false, false);
  const bool reached =
      observation(f).tcp && distance(observation(f).tcp->pose.position, target.pose.position) <=
                                config_.translation_tolerance_m;
  return receipt(f,
                 result.success && result.stop_confirmed() &&
                     result.responsibility == ExecutionResponsibility::None && error.empty() &&
                     reached && !interrupted(),
                 !error.empty() ? error : result.message, seconds(began));
}
CurrentStageReceipt NativeCurrentTechniqueBackend::abort()
{
  if (position_press_active_ && guarded_press_)
  {
    // A successful core finish is followed by an independent Flow exit read.
    // If that read fails, preserve the original identity without replaying motion.
    guarded_press_->retain_recovery_identity();
    return guarded_press_->abort();
  }
  const auto began = Clock::now();
  if (!compliance_ || !contact_ || !free_executor_)
    return CurrentStageReceipt();
  contact_->cancel();
  if (free_executor_->execution_responsibility() == ExecutionResponsibility::Pending)
    free_executor_->request_cancel();
  if (contact_possible_)
  {
    if (force_session_.empty())
      force_session_ = compliance_->force_session_id();
    publish_identity();
    auto stopped = compliance_->stop();
    motion_stop_confirmed_ = stopped.result.success && stopped.snapshot.stop_confirmed;
    return receipt(stopped.snapshot, false,
                   operation_error("abort STOP; no ordinary return", stopped), seconds(began));
  }
  if (episode_started_)
  {
    if (physical_release_confirmed_ || scene_cleanup_measured_no_contact_)
      recovery_phase_ = RecoveryPhase::kHandoffVerification;
    publish_identity();
  }
  return receipt(sample(), false, "abort保留原任务最终交接责任；不自动回位", seconds(began));
}
NativeCurrentTechniqueBackend::PendingIdentity
NativeCurrentTechniqueBackend::pending_identity() const
{
  if (position_press_active_ && guarded_press_)
  {
    const auto p = guarded_press_->pending_identity();
    return {p.pending, p.task_id, p.revision, "", 1U, p.position_guard_id};
  }
  std::lock_guard<std::mutex> lock(identity_mutex_);
  return pending_identity_;
}
void NativeCurrentTechniqueBackend::retain_recovery_identity()
{
  if (position_press_active_ && guarded_press_)
  {
    guarded_press_->retain_recovery_identity();
    return;
  }
  std::lock_guard<std::mutex> lock(identity_mutex_);
  pending_identity_.pending = true;
}
void NativeCurrentTechniqueBackend::publish_identity()
{
  std::lock_guard<std::mutex> lock(identity_mutex_);
  pending_identity_.pending =
      contact_possible_ || scene_owned_ || recovery_phase_ != RecoveryPhase::kNone;
  pending_identity_.control_kind = 0U;
  pending_identity_.position_guard_id.clear();
  pending_identity_.task_id = request_.task_id;
  pending_identity_.revision = request_.revision;
  // Keep the original force identity through scene cleanup after COMPLETE_RELEASE.
  if (!force_session_.empty() || recovery_phase_ == RecoveryPhase::kSceneOnly)
    pending_identity_.force_session_id = force_session_;
}
CurrentStageReceipt
NativeCurrentTechniqueBackend::recover(const std::string &id, uint64_t revision,
                                       const std::shared_ptr<ExecutionCancellation> &token,
                                       Clock::time_point deadline)
{
  if (position_press_active_ && guarded_press_)
    return guarded_press_->recover(id, revision, token, deadline);
  if (id != request_.task_id || revision != request_.revision)
    return receipt(sample(), false, "recover必须匹配原task/revision；不重放手法", 0);
  cancellation_ = token;
  deadline_ = deadline;
  if (recovery_phase_ == RecoveryPhase::kSceneOnly)
    return recover_scene_only();
  if (recovery_phase_ == RecoveryPhase::kAwaitingCompletionState)
    return finish_completion();
  if (!contact_possible_ && (physical_release_confirmed_ || scene_cleanup_measured_no_contact_) &&
      !scene_owned_)
  {
    auto before = sample();
    auto f = fresh_after(before, massage_msgs::host_clock::monotonic_ns());
    auto error = sample_error(f, false, false);
    const auto &p = config_.force_profile;
    const auto clear = press_detail::check_no_contact(
        f, p, p.minimum_clearance + p.surface_uncertainty + p.tcp_uncertainty);
    if (interrupted() || !error.empty() || !clear || !f.read_batch.robot_idle ||
        !configuration_restoration_confirmed(f))
      return receipt(f, false, "原释放完成后的Flow交接复核失败: " + error + clear.message(), 0);
    recovery_phase_ = RecoveryPhase::kNone;
    publish_identity();
    return receipt(f, true, "原会话已确认无接触，仅重新核验Flow交接；未重放动作", 0);
  }
  if (!contact_possible_ && physical_release_confirmed_ && scene_owned_)
  {
    auto f = sample();
    if (!scene_->restore())
      return receipt(f, false, "recover场景恢复仍失败", 0);
    scene_owned_ = false;
    auto reset = compliance_->reset_with_result();
    if (!reset.result.success)
    {
      scene_owned_ = true;
      return receipt(reset.snapshot, false, operation_error("recover RESET", reset), 0);
    }
    publish_identity();
    return receipt(f, true, "原会话释放后场景恢复确认", 0);
  }
  auto s = release_plan_;
  // Recovery before a confirmed release motion always starts at the current
  // measured XY. Never reuse a previous cycle's nominal release coordinates.
  if (recovery_phase_ != RecoveryPhase::kReleaseMotionComplete)
    s = CurrentStagePlan();
  if (s.references.empty())
  {
    auto f = sample();
    auto actual = observation(f);
    if (!actual.valid || !actual.tcp)
      return receipt(f, false, "recover缺少新鲜实际释放原点", 0);
    s.stage = CurrentTechniqueStage::kReleaseLift;
    auto end = *actual.tcp;
    end.pose.position.z += config_.lift_m;
    s.references = {
        {*actual.tcp, 0, config_.force_profile.release_speed},
        {end, config_.force_profile.release_timeout, config_.force_profile.release_speed}};
  }
  return release(s);
}
} // namespace massage_task
