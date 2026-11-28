#include "sdk_io.hpp"
#include "jaka_driver/native_force_geometry.hpp"
#include <algorithm>
#include <sstream>

namespace jaka_driver::cabinet
{
namespace
{
bool same(double a, double b)
{
  return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= 1e-6;
}
void require(int result, const char *call)
{
  if (result != 0)
    throw std::runtime_error(std::string(call) + " SDK error=" + std::to_string(result));
}
std::array<double, 6> pose_array(const CartesianPose &p)
{
  return {p.tran.x, p.tran.y, p.tran.z, p.rpy.rx, p.rpy.ry, p.rpy.rz};
}
CartesianPose pose(const std::array<double, 6> &p)
{
  return {{p[0], p[1], p[2]}, {p[3], p[4], p[5]}};
}
}
std::unique_ptr<IO> make_device(const std::string &ip)
{
  return std::make_unique<SdkIO>(ip);
}
Json::Value SdkIO::prepare(double force, const Profile &profile, const std::function<bool()> &cancel,
                           const std::function<void(const Sample &)> &publish)
{
  const auto r = descend(force, profile, cancel, publish);
  Json::Value result;
  result["success"] = r.success; result["error_code"] = r.error_code;
  result["message"] = r.message; result["target_reached"] = r.target_reached;
  result["stop_confirmed"] = r.stop_confirmed; result["recovery_required"] = r.recovery_required;
  result["initial_pose_valid"] = r.initial_pose_valid; result["actual_pose_valid"] = r.actual_pose_valid;
  result["initial_pose"] = array(r.initial_pose_mm_rad);
  result["initial_force_n"] = r.initial_force_n; result["observed_force_n"] = r.observed_force_n;
  result["peak_force_n"] = r.peak_force_n; result["elapsed_s"] = r.elapsed_s; result["travel_mm"] = r.travel_mm;
  result["initial_batch_id"] = Json::UInt64(preparation_initial_.sequence);
  result["preparation_actual"] = sample_json(preparation_actual_);
  result["actual"] = result["preparation_actual"];
  return result;
}
SdkIO::SdkIO(const std::string &ip)
{
  require(sdk_compat::login_in(robot_, ip.c_str(), false), "login_in");
  source_ = "cabinet/" + std::to_string(::getpid()) + "/" + std::to_string(now_ns());
}
SdkIO::~SdkIO()
{
  if (touched_ || servo_debt_)
    finish();
  robot_.login_out();
}
std::int64_t SdkIO::now_ns() const
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
void SdkIO::wait_until(std::int64_t at)
{
  std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(at)));
}
Sample SdkIO::observe()
{
  Sample s;
  s.start_ns = now_ns();
  s.source = source_;
  s.sequence = ++sequence_;
  try
  {
    RobotStatus status{};
    MotionStatus motion{};
    TorqSensorData force{};
    CartesianPose tcp{}, tool{};
    JointValue joints{};
    BOOL ft = FALSE, servo = FALSE;
    FTFrameType frame = FTFrame_Tool;
    ProgramState program{};
    require(robot_.get_robot_status(&status), "get_robot_status");
    s.controller_code = status.errcode;
    require(robot_.get_motion_status(&motion), "get_motion_status");
    require(robot_.get_program_state(&program), "get_program_state");
    require(robot_.get_tcp_position(&tcp), "get_tcp_position");
    require(robot_.get_joint_position(&joints), "get_joint_position");
    require(robot_.get_tool_id(&s.tool_id), "get_tool_id");
    require(robot_.get_tool_data(s.tool_id, &tool), "get_tool_data");
    require(robot_.get_user_frame_id(&s.user_frame_id), "get_user_frame_id");
    require(robot_.get_ft_ctrl_mode(&ft), "get_ft_ctrl_mode");
    require(sdk_compat::is_in_servomove(robot_, &servo), "is_in_servomove");
    require(robot_.get_ft_ctrl_frame(&frame), "get_ft_ctrl_frame");
    require(robot_.get_torque_ref_point(&s.torque_reference), "get_torque_ref_point");
    require(robot_.get_torque_sensor_data(3, &force), "get_torque_sensor_data");
    if (force.status != 1 || force.errorCode != 0)
      throw std::runtime_error("force sensor unhealthy; expected configured status=1/error=0");
    s.pose = pose_array(tcp); s.tool = pose_array(tool);
    std::copy(std::begin(joints.jVal), std::end(joints.jVal), s.joints.begin());
    s.raw_wrench = {force.data.fx, force.data.fy, force.data.fz, force.data.tx, force.data.ty, force.data.tz};
    s.force_frame = static_cast<int>(frame);
    const auto world = configured_wrench_at_tcp(tcp, s.raw_wrench, s.force_frame, s.torque_reference);
    if (!world)
      throw std::runtime_error("force frame invalid or TCP torque reference unavailable");
    s.wrench = *world;
    for (const auto &values : {s.pose, s.tool, s.joints, s.wrench})
      for (const auto value : values)
        if (!std::isfinite(value))
          throw std::runtime_error("non-finite SDK feedback");
    s.powered = status.powered_on == 1; s.enabled = status.enabled == 1;
    s.motion_allowed = status.errcode == 0 && !status.protective_stop && !status.emergency_stop &&
        !status.on_soft_limit && !status.drag_status && program == PROGRAM_IDLE &&
        !motion.isOnLimit && !motion.isInEstop && !motion.isInCollision && !motion.paused;
    s.collision_state = status.protective_stop || motion.isInCollision ? 1 : 0;
    if (!s.motion_allowed)
      s.error = "controller_code=" + std::to_string(status.errcode) +
          "; program=" + std::to_string(static_cast<int>(program)) +
          "; estop=" + std::to_string(motion.isInEstop) + "; collision=" + std::to_string(s.collision_state);
    s.idle = motion.inpos && motion.queue == 0 && motion.active_queue == 0;
    s.mode_valid = (ft == TRUE || ft == FALSE) && (servo == TRUE || servo == FALSE);
    s.force_enabled = ft == TRUE; s.servo_enabled = servo == TRUE;
    s.valid = true;
  }
  catch (const std::exception &e)
  {
    s.error = e.what();
  }
  s.end_ns = now_ns();
  last_observation_ = s;
  return s;
}
void SdkIO::begin(const Profile &p)
{
  if (servo_debt_ || touched_)
    throw std::runtime_error("previous cabinet SDK cleanup is unresolved");
  feedback_timeout_s_ = p.feedback_timeout_s;
  if (p.force_enabled)
  {
    require(robot_.get_ft_ctrl_config(&axes_), "save force axes");
    require(robot_.get_ft_ctrl_frame(&frame_), "save force frame");
    require(robot_.get_compliant_speed_limit(&compliance_speed_, &compliance_angular_), "save compliance limits");
    require(robot_.get_approach_speed_limit(&approach_speed_, &approach_angular_), "save approach limits");
    require(robot_.get_torque_sensor_soft_limit(&soft_limits_), "save wrench limits");
    // All snapshot reads succeeded; from here every partial write needs restoration.
    touched_ = true;
    require(robot_.set_ft_ctrl_frame(FTFrame_World), "set force frame");
    for (unsigned i = 0; i < 6; ++i)
    {
      AdmitCtrlType axis{};
      axis.axis = i; axis.opt = i == 2 ? 1 : 0;
      axis.ft_user = i == 2 ? p.damping : 0;
      axis.ft_constant = i == 2 ? p.native_force_sign * p.target_force_n : 0;
      require(robot_.set_ft_ctrl_config(axis), "configure force axis");
    }
    require(robot_.set_compliant_speed_limit(p.compliance_speed_mm_s, compliance_angular_), "set compliance speed");
    require(robot_.set_approach_speed_limit(p.approach_speed_mm_s, approach_angular_), "set approach speed");
    const auto &w = p.maximum_sensor_wrench;
    require(robot_.set_torque_sensor_soft_limit({w[0], w[1], w[2], w[3], w[4], w[5]}), "set wrench limits");
    RobotAdmitCtrl configured{};
    require(robot_.get_ft_ctrl_config(&configured), "verify configured constant force axes");
    for (unsigned i = 0; i < 6; ++i)
    {
      const auto &axis = configured.admit_ctrl[i];
      if (axis.opt != (i == 2 ? 1 : 0) || !same(axis.ft_constant, i == 2 ? p.native_force_sign * p.target_force_n : 0) ||
          !same(axis.ft_user, i == 2 ? p.damping : 0) || !same(axis.ft_rebound, 0) || axis.ft_normal_track != 0)
        throw std::runtime_error("constant force configuration readback mismatch");
    }
  }
  double linear = 0, angular = 0, rapid = 0;
  require(robot_.get_approach_speed_limit(&linear, &angular), "read effective approach speed");
  require(robot_.get_rapidrate(&rapid), "read effective rapid rate");
  if (!std::isfinite(linear) || linear <= 0 || !std::isfinite(rapid) || rapid <= 0 || rapid > 1)
    throw std::runtime_error("invalid effective approach speed/rapid rate");
  linear_limit_mm_s_ = std::min(3000., linear) * rapid;
  reference_ = last_observation_.pose;
  servo_debt_ = true;
  require(sdk_compat::servo_move_enable(robot_, TRUE), "enter servo");
  if (p.force_enabled)
    require(robot_.set_ft_ctrl_mode(TRUE), "enable constant force");
}
void SdkIO::send(const std::array<double, 6> &value)
{
  if (!servo_debt_ || !last_observation_.valid || std::hypot(std::hypot(value[0] - reference_[0], value[1] - reference_[1]),
                                    value[2] - reference_[2]) > linear_limit_mm_s_ * .008 + 1e-9)
    throw std::runtime_error("SDK_REFERENCE_SPEED_LIMIT_EXCEEDED");
  const auto target = pose(value);
  require(sdk_compat::servo_p(robot_, &target, MoveMode::ABS, 1), "servo_p ABS step=1");
  reference_ = value;
}
Outcome SdkIO::finish()
{
  Outcome r;
  try
  {
    require(robot_.motion_abort(), "motion_abort");
    require(sdk_compat::servo_move_enable(robot_, FALSE), "exit servo before force disable");
    servo_debt_ = false;
    require(robot_.set_ft_ctrl_mode(FALSE), "disable force");
    if (touched_)
    {
      require(robot_.set_ft_ctrl_frame(frame_), "restore frame");
      for (const auto &axis : axes_.admit_ctrl)
        require(robot_.set_ft_ctrl_config(axis), "restore axis");
      require(robot_.set_compliant_speed_limit(compliance_speed_, compliance_angular_), "restore compliance speed");
      require(robot_.set_approach_speed_limit(approach_speed_, approach_angular_), "restore approach speed");
      require(robot_.set_torque_sensor_soft_limit(soft_limits_), "restore wrench limits");
      RobotAdmitCtrl read{};
      require(robot_.get_ft_ctrl_config(&read), "verify restored axes");
      for (unsigned i = 0; i < 6; ++i)
      {
        const auto &a = axes_.admit_ctrl[i], &b = read.admit_ctrl[i];
        if (a.opt != b.opt || !same(a.ft_user, b.ft_user) || !same(a.ft_constant, b.ft_constant) ||
            !same(a.ft_rebound, b.ft_rebound) || b.ft_normal_track != a.ft_normal_track)
          throw std::runtime_error("force configuration readback mismatch");
      }
      FTFrameType restored_frame = FTFrame_Tool;
      FTxyz restored_limits{};
      double cs = 0, ca = 0, as = 0, aa = 0;
      require(robot_.get_ft_ctrl_frame(&restored_frame), "verify restored frame");
      require(robot_.get_torque_sensor_soft_limit(&restored_limits), "verify restored wrench limits");
      require(robot_.get_compliant_speed_limit(&cs, &ca), "verify restored compliance speed");
      require(robot_.get_approach_speed_limit(&as, &aa), "verify restored approach speed");
      if (restored_frame != frame_ || !same(cs, compliance_speed_) || !same(ca, compliance_angular_) ||
          !same(as, approach_speed_) || !same(aa, approach_angular_) ||
          !same(restored_limits.fx, soft_limits_.fx) || !same(restored_limits.fy, soft_limits_.fy) ||
          !same(restored_limits.fz, soft_limits_.fz) || !same(restored_limits.tx, soft_limits_.tx) ||
          !same(restored_limits.ty, soft_limits_.ty) || !same(restored_limits.tz, soft_limits_.tz))
        throw std::runtime_error("force settings restoration readback mismatch");
      touched_ = false;
    }
    r.configuration_restored = true;
    const auto deadline = now_ns() + 2000000000LL;
    do
    {
      r.actual = observe();
      r.stop_confirmed = r.actual.valid && r.actual.idle && !r.actual.servo_enabled &&
          now_ns() - r.actual.start_ns <= feedback_timeout_s_ * 1e9;
      r.force_disabled = r.actual.mode_valid && !r.actual.force_enabled;
      if (r.stop_confirmed && r.force_disabled)
        break;
      wait_until(now_ns() + kPeriodNs);
    } while (now_ns() < deadline);
    r.control_released = r.stop_confirmed && r.force_disabled && r.configuration_restored;
    r.recovery_required = !r.control_released;
  }
  catch (const std::exception &e)
  {
    r.message = e.what(); r.recovery_required = true;
  }
  return r;
}
Json::Value SdkIO::rapid_rate()
{
  Json::Value v;
  double rate{}, linear{}, angular{};
  require(robot_.get_rapidrate(&rate), "get rapid rate");
  require(robot_.get_approach_speed_limit(&linear, &angular), "get approach limits");
  v["rapid_rate"] = rate; v["linear"] = linear; v["angular"] = angular;
  return v;
}
Outcome SdkIO::move(const Json::Value &request, const Profile &profile,
                    const std::function<bool()> &cancel, const std::function<void(const Sample &)> &publish)
{
  Outcome result;
  feedback_timeout_s_ = profile.feedback_timeout_s;
  const auto target = six(request["target"]);
  const auto speed = positive(request, "speed");
  const auto acceleration = positive(request, "acceleration");
  const auto timeout = positive(request, "timeout");
  const auto tolerance = positive(request, "translation_tolerance");
  const auto angular_tolerance = positive(request, "rotation_tolerance");
  auto initial = observe();
  if (!initial.valid || !initial.idle || initial.force_enabled || initial.servo_enabled ||
      !initial.powered || !initial.enabled || !initial.motion_allowed || cancel())
    throw std::runtime_error("preparation LIN needs fresh idle position mode");
  const auto destination = pose(target);
  try
  {
    require(robot_.linear_move(&destination, MoveMode::ABS, FALSE, speed, acceleration, 0, nullptr), "preparation linear_move");
    const auto deadline = now_ns() + static_cast<std::int64_t>(timeout * 1e9);
    do
    {
      if (cancel())
        throw std::runtime_error("CANCELED");
      auto actual = observe();
      publish(actual);
      if (!actual.valid || !actual.powered || !actual.enabled || !actual.motion_allowed ||
          actual.tool_id != initial.tool_id || actual.tool != initial.tool)
        throw std::runtime_error("preparation LIN feedback invalid");
      for (unsigned i = 0; i < 6; ++i)
        if (std::abs(actual.wrench[i]) > profile.maximum_wrench[i])
          throw std::runtime_error("preparation LIN wrench limit");
      bool orientation_matches = true;
      for (unsigned i = 3; i < 6; ++i)
        orientation_matches = orientation_matches &&
            std::abs(std::remainder(actual.pose[i] - target[i], 2 * M_PI)) <= angular_tolerance;
      if (actual.idle && orientation_matches && std::hypot(std::hypot(actual.pose[0] - target[0], actual.pose[1] - target[1]),
                                    actual.pose[2] - target[2]) <= tolerance)
      {
        result.success = true;
        break;
      }
      wait_until(now_ns() + kPeriodNs);
    } while (now_ns() < deadline);
    if (!result.success)
      result.error = "PREPARATION_LIN_TIMEOUT";
  }
  catch (const std::exception &e) { result.error = e.what(); }
  const auto cleanup = finish();
  result.stop_confirmed = cleanup.stop_confirmed; result.force_disabled = cleanup.force_disabled;
  result.configuration_restored = cleanup.configuration_restored;
  result.control_released = cleanup.control_released; result.recovery_required = cleanup.recovery_required;
  result.actual = cleanup.actual;
  result.success = result.success && result.control_released;
  return result;
}
ForceDescentResult SdkIO::descend(double force, const Profile &profile, const std::function<bool()> &cancel,
                                  const std::function<void(const Sample &)> &publish)
{
  if (!std::isfinite(profile.acceleration_mm_s2) || profile.acceleration_mm_s2 <= 0)
    throw std::runtime_error("explicit preparation acceleration_mm_s2 required");
  class Adapter final : public ForceDescentIO
  {
  public:
    Adapter(SdkIO &sdk, const Profile &p, const std::function<void(const Sample &)> &publish)
        : sdk_(sdk), profile_(p), publish_(publish) {}
    ForceDescentObservation observe() override
    {
      if (next_)
        sdk_.wait_until(next_);
      const auto s = sdk_.observe();
      last_ = s;
      publish_(s);
      bool valid = s.valid && s.mode_valid && !s.force_enabled && s.powered && s.enabled && s.motion_allowed && s.servo_enabled == moving_ &&
          s.end_ns - s.start_ns <= profile_.feedback_timeout_s * 1e9;
      for (unsigned i = 0; i < 6; ++i)
        valid = valid && std::abs(s.wrench[i]) <= profile_.maximum_wrench[i];
      if (origin_)
        valid = valid && s.source == origin_->source && s.tool_id == origin_->tool_id &&
            s.tool == origin_->tool && s.user_frame_id == origin_->user_frame_id &&
            std::abs(s.pose[2] - origin_->pose[2]) <= profile_.maximum_displacement_mm &&
            std::hypot(s.pose[0] - origin_->pose[0], s.pose[1] - origin_->pose[1]) <= .5;
      else
      {
        origin_ = s;
        sdk_.preparation_initial_ = s;
      }
      sdk_.preparation_actual_ = s;
      for (unsigned i = 3; i < 6; ++i)
        valid = valid && std::abs(std::remainder(s.pose[i] - origin_->pose[i], 2 * M_PI)) <= .01;
      ForceDescentObservation o;
      o.valid = valid; o.idle = s.idle; o.error = s.error.empty() ? "preparation feedback/bound invalid" : s.error;
      o.source = s.source; o.sequence = s.sequence; o.force_n = s.wrench[2]; o.pose_mm_rad = s.pose;
      next_ = sdk_.now_ns() + kPeriodNs;
      return o;
    }
    bool move_reference(double velocity, const ForceDescentObservation &origin,
        const ForceDescentObservation &current, std::optional<double> maximum_z_mm) override
    {
      if (!moving_)
      {
        Profile p = profile_; p.force_enabled = false;
        sdk_.begin(p); moving_ = true;
        target_ = current.pose_mm_rad;
      }
      double linear = 0, angular = 0, rapid = 0;
      if (sdk_.robot_.get_approach_speed_limit(&linear, &angular) ||
          sdk_.robot_.get_rapidrate(&rapid) || !std::isfinite(linear) || linear <= 0 ||
          !std::isfinite(rapid) || rapid <= 0 || rapid > 1 || std::abs(velocity) > linear)
        return false;
      const double acceleration = profile_.acceleration_mm_s2;
      const double lateral = std::hypot(origin.pose_mm_rad[0] - current.pose_mm_rad[0],
                                        origin.pose_mm_rad[1] - current.pose_mm_rad[1]);
      const double maximum_step = linear * .008;
      if (lateral > maximum_step)
        return false;
      const double direction = std::copysign(1., velocity);
      const double lead = direction * (target_[2] - current.pose_mm_rad[2]);
      const double remaining = std::sqrt(std::max(0., maximum_step * maximum_step - lateral * lateral)) - lead;
      if (remaining < 0)
        return false;
      double limited = std::clamp(velocity, previous_velocity_ - acceleration * .008,
                                  previous_velocity_ + acceleration * .008);
      const double step = acceleration * .008;
      const double tracking_speed = 2 * acceleration * remaining /
          (std::sqrt(step * step + 2 * acceleration * remaining) + step);
      limited = direction * std::min(std::abs(limited), tracking_speed);
      auto desired = target_;
      desired[0] = origin.pose_mm_rad[0]; desired[1] = origin.pose_mm_rad[1];
      desired[2] += limited * .008;
      if (maximum_z_mm)
        desired[2] = std::min(desired[2], *maximum_z_mm);
      if (std::abs(desired[2] - current.pose_mm_rad[2]) > profile_.maximum_reference_lead_mm)
        return false;
      JointValue seed{}, solution{};
      std::copy(last_.joints.begin(), last_.joints.end(), seed.jVal);
      const auto cart = pose(desired);
      if (sdk_.robot_.kine_inverse(&seed, &cart, &solution))
        return false;
      for (unsigned i = 0; i < 6; ++i)
        if (!std::isfinite(solution.jVal[i]) || std::abs(solution.jVal[i] - seed.jVal[i]) > 3.14 * .008)
          return false;
      previous_velocity_ = (desired[2] - target_[2]) / .008;
      sdk_.send(desired); target_ = desired;
      return true;
    }
    bool stop() override
    {
      const auto r = sdk_.finish(); moving_ = false; previous_velocity_ = 0;
      return r.stop_confirmed && r.force_disabled && r.control_released;
    }
    Sample last_;
  private:
    SdkIO &sdk_;
    const Profile &profile_;
    std::function<void(const Sample &)> publish_;
    bool moving_{false};
    double previous_velocity_{0};
    std::int64_t next_{0};
    std::optional<Sample> origin_;
    std::array<double, 6> target_{};
  } adapter(*this, profile, publish);
  preparation_initial_ = {};
  preparation_actual_ = {};
  ForceDescentRunner runner(adapter);
  return runner.run(force, cancel);
}
}  // namespace jaka_driver::cabinet
