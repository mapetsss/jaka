#include "jaka_driver/native_force_control_server.hpp"
#include "jaka_driver/native_force_geometry.hpp"
#include "jaka_driver/sensor_health.hpp"
#include "jaka_driver/native_force_commissioning.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include <cmath>
#include <thread>
#include <limits>
#include <stdexcept>
#include <algorithm>

namespace jaka_driver
{
namespace {
struct ForceValidation {
  bool valid{true};
  std::string reason;
  void check(bool condition,const std::string & detail) {
    valid &= condition;  // Every input is evaluated, including after an earlier failure.
    if(!condition && reason.empty())reason=detail;
  }
};
ForceValidation validate_force_parameters(const NativeForceControlServer::Service::Request & r,bool commissioning) {
  ForceValidation out;
  if(commissioning)out.check(commissioning_limits_valid(r),"commissioning bounds or release contract invalid");
  const std::array<std::pair<const char *,double>,6> positive{{
    {"compliance_speed_mm_s",r.compliance_speed_mm_s},{"compliance_angular_speed_rad_s",r.compliance_angular_speed_rad_s},
    {"approach_speed_mm_s",r.approach_speed_mm_s},{"approach_angular_speed_rad_s",r.approach_angular_speed_rad_s},
    {"maximum_displacement_mm",r.maximum_displacement_mm},{"timeout",r.timeout}}};
  for(const auto & value:positive)
    out.check(std::isfinite(value.second) && value.second>0,std::string(value.first)+" must be finite and positive");
  for(std::size_t i=0;i<6;++i)
    out.check(std::isfinite(r.maximum_absolute_wrench[i]) &&
      r.maximum_absolute_wrench[i]>std::abs(r.target_wrench[i]),
      "maximum_absolute_wrench["+std::to_string(i)+"] must be finite and exceed absolute target");
  return out;
}
std::string force_robot_rejection(int ret,const RobotStatus_simple & status,const MotionStatus & motion,
  ProgramState program,BOOL drag) {
  if(ret)return "force preflight SDK read failed; sdk_return="+std::to_string(ret);
  if(!status.powered_on)return "force preflight robot not powered";
  if(!status.enabled)return "force preflight robot not enabled";
  if(status.errcode)return "force preflight controller fault; controller_code="+std::to_string(status.errcode);
  if(program!=PROGRAM_IDLE)return "force preflight program not idle";
  if(drag)return "force preflight drag mode active";
  if(motion.isInCollision)return "force preflight collision active";
  if(motion.isInEstop)return "force preflight emergency stop active";
  if(motion.isOnLimit)return "force preflight joint limit active";
  if(!motion.inpos || motion.queue || motion.active_queue)return "force preflight motion not stopped or queues not empty";
  return {};
}
}
NativeForceControlServer::NativeForceControlServer(
  const rclcpp::Node::SharedPtr & node, JAKAZuRobot & robot,
  std::atomic<bool> & logged, std::atomic<ControlOwner> & owner, std::mutex & mutex,
  std::shared_ptr<DriverReadIdentity> read_identity)
: robot_(robot), logged_(logged), owner_(owner), mutex_(mutex)
{
  healthy_status_codes_=node->has_parameter("ft_healthy_status_codes") ?
    node->get_parameter("ft_healthy_status_codes").as_integer_array() :
    node->declare_parameter<std::vector<int64_t>>("ft_healthy_status_codes",std::vector<int64_t>{});
  read_identity_ = read_identity ? std::move(read_identity) : std::make_shared<DriverReadIdentity>();
  session_ = std::make_shared<NativeForceSession>(owner, NativeForceCalls{
    [this](bool & value) {BOOL state = FALSE; const int ret = robot_.get_ft_ctrl_mode(&state);
      value = state != FALSE; return ret;},
    [this](const NativeForceConfig & config) {return configure(config);},
    [this](NativeForceConfig & config) {return read_config(config);},
    [this](bool value) {
      // A cached physical batch cannot describe the mode after this write.
      read_batch_.valid = false;
      return robot_.set_ft_ctrl_mode(value ? TRUE : FALSE);
    },
    [this]() {return robot_.motion_abort();},
    [this](bool & stopped) {return read_stopped(stopped);},
    [this]() {return restore_configuration();},
    [this](int index, double value) {
      const auto & c = session_->config();
      AdmitCtrlType axis{};
      axis.axis=index; axis.opt=1; axis.ft_user=value;
      axis.ft_constant=c.target[index]; axis.ft_rebound=c.rebound[index];
      return robot_.set_ft_ctrl_config(axis);
    }});
  damping_probe_enabled_ = node->declare_parameter<bool>("native_force_damping_probe_enabled", false);
  online_damping_enabled_ = node->declare_parameter<bool>("native_force_online_damping_enabled", false);
  damping_request_max_age_s_ = node->declare_parameter<double>(
    "native_force_damping_request_max_age_s", 0.2);
  damping_operation_timeout_s_ = node->declare_parameter<double>(
    "native_force_damping_operation_timeout_s", 0.2);
  for (double limit : {damping_request_max_age_s_, damping_operation_timeout_s_})
    if (!std::isfinite(limit) || limit <= 0)
      throw std::invalid_argument("native damping time limits must be finite and positive");
  damping_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto damping_qos = rmw_qos_profile_services_default;
  damping_qos.depth = 1;
  online_damping_service_ = node->create_service<massage_msgs::srv::NativeForceDampingUpdate>(
    "/jaka_driver/native_force_damping_update",
    [this](std::shared_ptr<massage_msgs::srv::NativeForceDampingUpdate::Request> req,
      std::shared_ptr<massage_msgs::srv::NativeForceDampingUpdate::Response> res) {
      damping_callback(req, res);
    }, damping_qos, damping_group_);
  using Damping = massage_msgs::srv::NativeForceDamping;
  damping_service_ = node->create_service<Damping>("/jaka_driver/native_force_damping",
    [this](std::shared_ptr<Damping::Request> req, std::shared_ptr<Damping::Response> res) {
      const auto received = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock(mutex_);
      const auto locked = std::chrono::steady_clock::now();
      const auto result = damping_probe_enabled_ && logged_.load() ?
        session_->update_damping(req->session_id, req->axis, req->damping) :
        NativeForceResult{false, -2, "damping probe disabled or SDK not logged in"};
      res->success=result.success; res->error_code=result.code; res->message=result.message;
      res->damping_readback=std::numeric_limits<double>::quiet_NaN();
      if (result.success) res->damping_readback=session_->config().damping[req->axis];
      BOOL mode=FALSE;
      res->mode_valid=logged_.load() && robot_.get_ft_ctrl_mode(&mode)==0;
      res->force_control_enabled=mode!=FALSE; res->motion_active=session_->motion_active();
      if (res->success && (!res->mode_valid || !res->force_control_enabled)) {
        res->success=false; res->error_code=-2; res->message="final force mode not confirmed";
      }
      res->lock_wait_ms=std::chrono::duration<double,std::milli>(locked-received).count();
      res->operation_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-locked).count();
    });
  command_group_=node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  monitor_group_=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  service_ = node->create_service<Service>("/jaka_driver/native_force_control",
    [this](std::shared_ptr<Service::Request> request,
      std::shared_ptr<Service::Response> response) {callback(request, response);},rmw_qos_profile_services_default,command_group_);
  // SDK sampling can exceed 20 ms. A fixed-rate timer then remains ready and
  // repeatedly occupies the shared callback group ahead of STOP/Action calls.
  // Schedule the next sample from completion, leaving a genuine service gap.
  // This is a 20 ms minimum idle interval, not a promised 50 Hz monitor.
  timer_ = node->create_wall_timer(std::chrono::milliseconds(20), [this]() {
    timer_->cancel();
    monitor();
    timer_->reset();
  },monitor_group_);
}

int NativeForceControlServer::read_stopped(bool & stopped)
{
  MotionStatus status{};
  const int ret = robot_.get_motion_status(&status);
  stopped = !ret && status.inpos && !status.queue && !status.active_queue;
  return ret;
}

NativeForceControlServer::~NativeForceControlServer()
{
  timer_->cancel();
  // The driver destroys the Cartesian worker first. No new reference can race
  // this final same-session cleanup, even after the ROS context has stopped.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  do {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (session_->id().empty()) return;
      if (logged_.load()) {
        session_->stop(session_->id());
        if (session_->id().empty()) return;
        if (session_->strict() && session_->force_disabled()) break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  } while (std::chrono::steady_clock::now() < deadline);
  RCLCPP_ERROR(rclcpp::get_logger("native_force_control"),
    "Shutdown could not confirm native force cleanup; cabinet/operator stop required");
}

int NativeForceControlServer::request_stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!logged_.load() || session_->id().empty()) return -1;
  const auto result = session_->stop(session_->id());
  return result.success ? 0 : result.code;
}

void NativeForceControlServer::record_stop_move_response(bool success)
{
  std::lock_guard<std::mutex> lock(mutex_);
  stop_move_response_ns_ = success ? massage_msgs::host_clock::monotonic_ns() : 0;
}

void NativeForceControlServer::damping_callback(
  const std::shared_ptr<massage_msgs::srv::NativeForceDampingUpdate::Request> req,
  std::shared_ptr<massage_msgs::srv::NativeForceDampingUpdate::Response> res)
{
  using Update = massage_msgs::srv::NativeForceDampingUpdate;
  const auto began = std::chrono::steady_clock::now();
  res->damping_readback = std::numeric_limits<double>::quiet_NaN();
  res->error_code = -2;
  // Reject instead of accumulating updates behind an SDK operation or STOP.
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {res->message = "SDK session busy; update was not queued"; return;}
  const auto fresh = [&] {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    const long double age = (static_cast<long double>(ns)-req->issued_at_unix_ns)*1e-9L;
    return req->issued_at_unix_ns > 0 && age >= 0 && age <= damping_request_max_age_s_;
  };
  const auto elapsed = [&] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
  };
  const auto finish = [&](const NativeForceResult & result) {
    res->success = result.success; res->error_code = result.code; res->message = result.message;
    if (session_->owns(req->session_id)) {
      res->window_id = session_->damping_window();
      res->revision = session_->damping_revision();
      res->cleanup_required = session_->faulted() || session_->stopping();
      if (result.success && session_->damping_axis() >= 0)
        res->damping_readback = session_->config().damping[session_->damping_axis()];
    }
    res->operation_ms = elapsed()*1000;
  };
  if (!online_damping_enabled_ || !logged_.load()) {
    finish({false, -2, "online damping disabled or SDK not logged in"}); return;
  }
  if (!fresh()) {finish({false, -2, "missing, future or stale system-time request"}); return;}
  if (!session_->can_continue(req->session_id)) {
    finish({false, -2, "force lease is foreign, stopped or faulted"}); return;
  }
  if (req->command == Update::Request::DISARM) {
    finish(session_->disarm_damping(req->session_id, req->window_id)); return;
  }
  if (req->command != Update::Request::ARM && req->command != Update::Request::UPDATE) {
    finish({false, -2, "unknown damping command"}); return;
  }
  if (req->command == Update::Request::UPDATE &&
    (!session_->damping_window_matches(req->session_id, req->window_id) ||
    req->expected_revision != session_->damping_revision()))
  {
    finish({false, -2, "foreign or superseded damping request"}); return;
  }
  // Re-read the original session's robot/force/displacement guards immediately
  // before allowing an update; never rely on a ROS timer's last sample.
  if (!check_force_guard_locked(damping_operation_timeout_s_, began)) {
    finish({false, -2, "fresh force-session guard rejected damping command"}); return;
  }
  if (!fresh() || elapsed() >= damping_operation_timeout_s_) {
    finish({false, -2, "damping command expired before parameter access"}); return;
  }
  NativeForceResult result;
  if (req->command == Update::Request::ARM) {
    const NativeDampingBounds bounds{req->minimum_damping, req->maximum_damping,
      req->maximum_step, req->maximum_rate, req->minimum_interval_s,
      req->window_duration_s, damping_operation_timeout_s_};
    result = session_->arm_damping(req->session_id, req->axis, bounds);
  } else {
    const auto system_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    const double request_remaining = damping_request_max_age_s_ - static_cast<double>(
      (static_cast<long double>(system_ns)-req->issued_at_unix_ns)*1e-9L);
    const auto after = [](auto point, double seconds) {
      return point + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(seconds));
    };
    const auto deadline = std::min({after(began, damping_operation_timeout_s_),
      after(std::chrono::steady_clock::now(), request_remaining), after(started_, settings_.timeout)});
    result = session_->update_contact_damping(
      req->session_id, req->window_id, req->expected_revision, req->damping, deadline);
  }
  if (elapsed() > damping_operation_timeout_s_ && !session_->faulted())
    result = session_->invalidate("damping operation exceeded time budget; outcome requires cleanup");
  if (session_->faulted() && session_->owns(req->session_id))
    session_->stop(req->session_id);  // Failure keeps ownership; monitor retries cleanup.
  finish(result);
}

int NativeForceControlServer::configure(const NativeForceConfig & config)
{
  restore_needed_ = true;
  int ret = robot_.set_ft_ctrl_frame(static_cast<FTFrameType>(config.frame));
  for (std::size_t i = 0; !ret && i < 6; ++i) {
    AdmitCtrlType axis{};
    axis.axis = static_cast<int>(i); axis.opt = config.axes[i] ? 1 : 0;
    axis.ft_user = config.damping[i]; axis.ft_constant = config.target[i];
    axis.ft_rebound = config.rebound[i]; axis.ft_normal_track = 0;
    ret = robot_.set_ft_ctrl_config(axis);
  }
  if (!ret) ret = robot_.set_compliant_speed_limit(
    settings_.compliance_speed_mm_s, settings_.compliance_angular_speed_rad_s);
  if (!ret) ret = robot_.set_approach_speed_limit(
    settings_.approach_speed_mm_s, settings_.approach_angular_speed_rad_s);
  const auto & w = settings_.maximum_absolute_wrench;
  if (!ret) ret = robot_.set_torque_sensor_soft_limit(FTxyz{w[0], w[1], w[2], w[3], w[4], w[5]});
  return ret;
}

int NativeForceControlServer::save_configuration()
{
  RobotAdmitCtrl axes{};
  FTFrameType frame = FTFrame_Tool;
  FTxyz limits{};
  int ret = robot_.get_ft_ctrl_config(&axes);
  if (!ret) ret = robot_.get_ft_ctrl_frame(&frame);
  if (!ret) ret = robot_.get_compliant_speed_limit(
    &saved_settings_.compliance_speed_mm_s, &saved_settings_.compliance_angular_speed_rad_s);
  if (!ret) ret = robot_.get_approach_speed_limit(
    &saved_settings_.approach_speed_mm_s, &saved_settings_.approach_angular_speed_rad_s);
  if (!ret) ret = robot_.get_torque_sensor_soft_limit(&limits);
  if (ret) return ret;
  saved_config_.frame = frame;
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & axis = axes.admit_ctrl[i];
    if (axis.ft_normal_track != 0 || (axis.opt != 0 && axis.opt != 1) ||
      !std::isfinite(axis.ft_user) || !std::isfinite(axis.ft_constant) ||
      !std::isfinite(axis.ft_rebound)) return -2;
    saved_config_.axes[i] = axis.opt != 0;
    saved_config_.damping[i] = axis.ft_user;
    saved_config_.target[i] = axis.ft_constant;
    saved_config_.rebound[i] = axis.ft_rebound;
  }
  saved_settings_.maximum_absolute_wrench = {limits.fx, limits.fy, limits.fz, limits.tx, limits.ty, limits.tz};
  for (double value : saved_settings_.maximum_absolute_wrench)
    if (!std::isfinite(value) || value < 0) return -2;
  for (double value : {saved_settings_.compliance_speed_mm_s,
    saved_settings_.compliance_angular_speed_rad_s, saved_settings_.approach_speed_mm_s,
    saved_settings_.approach_angular_speed_rad_s})
    if (!std::isfinite(value) || value < 0) return -2;
  restore_needed_ = false;
  return 0;
}

int NativeForceControlServer::restore_configuration()
{
  if (!restore_needed_) return 0;
  // Use the same SDK mapping for restoration and verify every affected field.
  // The session keeps exclusive ownership until this readback succeeds.
  const auto requested_settings = settings_;
  settings_ = saved_settings_;
  int ret = configure(saved_config_);
  NativeForceConfig actual;
  if (!ret) ret = read_config(actual);
  if (!ret) {
    if (actual.frame != saved_config_.frame || actual.axes != saved_config_.axes) ret = -2;
    for (std::size_t i = 0; i < 6; ++i) {
      if (std::abs(actual.damping[i]-saved_config_.damping[i]) > 1e-6 ||
        std::abs(actual.target[i]-saved_config_.target[i]) > 1e-6 ||
        std::abs(actual.rebound[i]-saved_config_.rebound[i]) > 1e-6) ret = -2;
    }
  }
  settings_ = requested_settings;
  if (!ret) restore_needed_ = false;
  return ret;
}

int NativeForceControlServer::read_config(NativeForceConfig & config)
{
  RobotAdmitCtrl actual{};
  FTFrameType frame = FTFrame_Tool;
  int ret = robot_.get_ft_ctrl_config(&actual);
  if (!ret) ret = robot_.get_ft_ctrl_frame(&frame);
  if (ret) return ret;
  config.frame = static_cast<int>(frame);
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & axis = actual.admit_ctrl[i];
    if (axis.axis != static_cast<int>(i) || axis.ft_normal_track != 0 ||
      (axis.opt != 0 && axis.opt != 1) || !std::isfinite(axis.ft_user) ||
      !std::isfinite(axis.ft_constant) || !std::isfinite(axis.ft_rebound)) return -2;
    config.axes[i] = axis.opt != 0; config.damping[i] = axis.ft_user;
    config.rebound[i] = axis.ft_rebound; config.target[i] = axis.ft_constant;
  }
  double linear = 0, angular = 0, approach = 0, approach_angular = 0;
  FTxyz limits{};
  ret = robot_.get_compliant_speed_limit(&linear, &angular);
  if (!ret) ret = robot_.get_approach_speed_limit(&approach, &approach_angular);
  if (!ret) ret = robot_.get_torque_sensor_soft_limit(&limits);
  if (ret) return ret;
  const auto match = [](double a, double b) {return std::isfinite(a) && std::abs(a-b) <= 1e-6;};
  if (!match(linear, settings_.compliance_speed_mm_s) ||
    !match(angular, settings_.compliance_angular_speed_rad_s) ||
    !match(approach, settings_.approach_speed_mm_s) ||
    !match(approach_angular, settings_.approach_angular_speed_rad_s)) return -2;
  const std::array<double, 6> values{limits.fx, limits.fy, limits.fz, limits.tx, limits.ty, limits.tz};
  for (std::size_t i = 0; i < 6; ++i)
    if (!match(values[i], settings_.maximum_absolute_wrench[i])) return -2;
  return 0;
}

void NativeForceControlServer::callback(const std::shared_ptr<Service::Request> request,
  std::shared_ptr<Service::Response> response)
{
  const auto entered=massage_msgs::host_clock::monotonic_ns();
  std::lock_guard<std::mutex> lock(mutex_);
  const auto locked=massage_msgs::host_clock::monotonic_ns();
  if(request->command!=Service::Request::STATE)idle_state_cached_=false;
  NativeForceResult result{false, -1, "SDK not logged in"};
  if (logged_.load()) {
    if (request->command == Service::Request::START ||
      request->command == Service::Request::CONFIGURE ||
      request->command == Service::Request::COMMISSION) {
      const bool commissioning=request->command==Service::Request::COMMISSION;
      auto validation=validate_force_parameters(*request,commissioning);
      bool valid=validation.valid;
      RobotStatus_simple status{};
      MotionStatus motion{};
      ProgramState program = PROGRAM_IDLE;
      BOOL drag = FALSE;
      int ret = robot_.get_robot_status_simple(&status);
      if (!ret) ret = robot_.get_motion_status(&motion);
      if (!ret) ret = robot_.get_program_state(&program);
      if (!ret) ret = robot_.is_in_drag_mode(&drag);
      CartesianPose origin{};
      if (!ret) ret = robot_.get_tcp_position(&origin);
      if (!ret && request->require_release_confirmation) {
        int tool=-1, world=-1;
        ret=robot_.get_tool_id(&tool);
        if (!ret) ret=robot_.get_user_frame_id(&world);
        if (!ret) ret=robot_.get_tool_data(tool,&strict_tool_);
        if (!ret) ret=robot_.get_torque_ref_point(&strict_torque_reference_);
        ForceValidation permissions;
        permissions.check(commissioning || request->mode_switch_confirmed,"force mode switch not confirmed");
        permissions.check(request->sensor_frame_confirmed,"sensor force frame not confirmed");
        ForceValidation geometry;
        geometry.check(tool==request->expected_tool_id,"unexpected active tool id");
        geometry.check(world==0,"force TCP must use world user frame 0");
        geometry.check(strict_torque_reference_==1,"force torque reference must be TCP (1)");
        geometry.check(request->feedback_timeout>0 && request->feedback_timeout<=1,
          "feedback_timeout must be in (0, 1] seconds");
        valid &= permissions.valid;
        valid &= geometry.valid;
        if(validation.reason.empty())validation.reason=permissions.reason.empty()?geometry.reason:permissions.reason;
      }
      if (!ret && commissioning && session_->id().empty() && valid) {
        read_observation_locked(locked-entered);
        valid=commissioning_origin_valid(*request,read_batch_,last_world_wrench_,
          massage_msgs::host_clock::monotonic_ns());
        if(!valid && validation.reason.empty())validation.reason="commissioning origin evidence or geometry invalid";
      }
      if(!ret && request->require_release_confirmation && !commissioning && session_->id().empty() && valid)
        read_observation_locked(locked-entered);
      if(!ret && request->require_release_confirmation && session_->id().empty() && valid) {
        ForceValidation evidence;
        evidence.check(read_batch_.sensor_health_available && read_batch_.sensor_healthy,
          "sensor health rejects strict force: "+read_batch_.sensor_health_reason);
        const auto span=read_batch_.end_monotonic_ns-read_batch_.start_monotonic_ns;
        evidence.check(read_batch_.valid && read_batch_.robot_state_valid && read_batch_.robot_idle &&
          span>=0 && span<=massage_msgs::FeedbackTimingPolicy::nanoseconds(request->feedback_timeout),
          "strict force preflight requires a fresh complete physical batch with stopped robot state");
        valid &= evidence.valid;
        if(validation.reason.empty())validation.reason=evidence.reason;
      }
      const auto robot_rejection=force_robot_rejection(ret,status,motion,program,drag);
      if (!valid || !robot_rejection.empty())
        result = {false, ret ? ret : -2, !robot_rejection.empty() ? robot_rejection : validation.reason};
      else if (!session_->id().empty())
        result = {false, -2, "force session already exists"};
      else {
        ret = save_configuration();
        if (ret) result = {false, ret, "cannot save original force configuration"};
        else {
          settings_ = *request; origin_ = origin; monitor_fault_.clear();
          commissioning_=commissioning;
          commissioning_initial_joints_=read_batch_.joint_position_rad;
          started_ = std::chrono::steady_clock::now();
          NativeForceConfig config{
            request->frame, request->enabled_axes, request->damping,
            request->rebound, request->target_wrench,false,{}};
          config.require_release_confirmation=request->require_release_confirmation;
          config.commissioning=commissioning;
          config.release={request->surface_position_mm,request->surface_uncertainty_mm,
            request->minimum_release_clearance_mm,request->maximum_press_depth_mm,
            request->maximum_lateral_displacement_mm,request->maximum_release_distance_mm,
            request->release_speed_mm_s,request->release_acceleration_mm_s2,
            request->release_force_threshold,request->release_torque_threshold,
            request->release_confirmation_duration,request->release_timeout,
            request->feedback_timeout,request->compressive_force_sign};
          config.release.maximum_world_wrench=request->maximum_world_wrench;
          result = request->command != Service::Request::CONFIGURE ?
            session_->start(request->session_id, config) :
            session_->configure_only(request->session_id, config);
        }
      }
    } else if (request->command == Service::Request::STOP) {
      result = session_->stop(request->session_id);
    } else if (request->command == Service::Request::BEGIN_RELEASE ||
      request->command == Service::Request::COMPLETE_RELEASE) {
      if (!session_->owns(request->session_id) || !session_->strict())
        result={false,-2,"strict release session mismatch"};
      else if (!check_force_guard_locked(settings_.feedback_timeout,std::chrono::steady_clock::now()))
        result={false,-2,"fresh physical guards reject release"};
      else if (request->command==Service::Request::BEGIN_RELEASE) {
        result=session_->begin_release(request->session_id);
        if (result.success) {
          monitor_fault_.clear();
          if (!check_force_guard_locked(settings_.feedback_timeout, std::chrono::steady_clock::now()))
            result={false,-2,"post-release physical guard failed; recovery retained"};
        }
      } else result=session_->complete_release(request->session_id);
    } else if (request->command == Service::Request::STATE) {
      result = {true, 0, "native force state read"};
      // STATE never writes robot parameters or initiates STOP. The independent
      // driver watchdog owns guards; expose its timestamped physical snapshot.
      const auto now_ns=massage_msgs::host_clock::monotonic_ns();
      if (session_->strict() && !session_->id().empty() &&
        (!read_batch_.valid || now_ns<read_batch_.start_monotonic_ns ||
         now_ns-read_batch_.start_monotonic_ns>massage_msgs::FeedbackTimingPolicy::nanoseconds(settings_.feedback_timeout)))
        result={false,-2,"strict physical snapshot stale or unknown"};
    } else result = {false, -2, "unknown native force command"};
    if (result.success && (request->command==Service::Request::START ||
      request->command==Service::Request::COMMISSION) && session_->strict() &&
      !check_force_guard_locked(settings_.feedback_timeout,std::chrono::steady_clock::now()))
      result={false,-2,"START physical guard failed; recovery retained"};
    BOOL enabled = FALSE;
    // STATE is a cached read. Command confirmation is a separate SDK read;
    // strict consumers use read_batch.mode_* with its physical evidence.
    const bool cached_state=request->command==Service::Request::STATE &&
      session_->strict() && !session_->id().empty();
    const auto idle_age=massage_msgs::host_clock::monotonic_ns()-read_batch_.start_monotonic_ns;
    const bool cached_idle=idle_state_cached_ && request->command==Service::Request::STATE && session_->id().empty() &&
      read_batch_.valid && read_batch_.session_id.empty() && idle_age>=0 && idle_age<=50000000LL &&
      read_batch_.reader_instance_id==read_identity_->measurement_instance_id();
    // Repeated idle STATEs may reuse the SAME physical batch for <=50ms. Its
    // timestamps/id never change; consumers cannot count it as a new sample.
    if(!cached_state && !cached_idle && (!session_->strict() || session_->id().empty()))
      read_observation_locked(locked-entered);
    idle_state_cached_=request->command==Service::Request::STATE && session_->id().empty();
    const bool aligned_observation=cached_state || !session_->strict() || session_->id().empty();
    const int ret = aligned_observation ?
      (read_batch_.mode_valid ? 0 : -2) : robot_.get_ft_ctrl_mode(&enabled);
    if (aligned_observation)
      enabled = read_batch_.force_enabled ? TRUE : FALSE;
    response->mode_valid = ret == 0;
    response->force_control_enabled = enabled != FALSE;
    if (ret && result.success) result = {false, ret, "force mode read failed"};
  }
  response->success = result.success; response->error_code = result.code;
  response->message = result.message;
  if (!monitor_fault_.empty()) response->message += "; monitor: " + monitor_fault_;
  response->session_id = session_->id(); response->motion_active = session_->motion_active();
  response->faulted = session_->faulted() || !monitor_fault_.empty();
  response->stopping = session_->stopping();
  response->release_active=session_->release_active();
  response->recovery_required=session_->strict() && !session_->id().empty();
  response->stop_confirmed=session_->stop_confirmed();
  response->force_disabled=response->mode_valid && !response->force_control_enabled;
  response->configuration_restored=session_->configuration_restored();
  response->unloaded=session_->unloaded(); response->separated=session_->separated();
  response->sampled_at_unix_ns=last_sample_ns_;
  response->read_batch=read_batch_;
  response->stop_move_response_monotonic_ns = stop_move_response_ns_;
  response->control_released = owner_.load() == ControlOwner::kIdle;
  response->tcp_position_mm=last_tcp_mm_; response->world_wrench=last_world_wrench_;
  response->response_send_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
  response->response_send_unix_ns=massage_msgs::host_clock::unix_ns();
}

void NativeForceControlServer::read_observation_locked(int64_t lock_wait_ns)
{
  // Before contact and after ownership return, STATE produces a new complete
  // observation. It never re-labels a previous strict batch with a new mode.
  auto &b=read_batch_;b=massage_msgs::msg::FeedbackReadBatch{};
  b.host_id=massage_msgs::host_clock::host_id();b.boot_id=massage_msgs::host_clock::boot_id();
  b.reader_instance_id=read_identity_->measurement_instance_id();b.feedback_source="state_sdk";b.session_id=session_->id();
  b.batch_id=++read_identity_->next_batch;b.start_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
  b.start_unix_ns=massage_msgs::host_clock::unix_ns();b.sensor_clock_domain="unknown";
  b.lock_wait_ns=lock_wait_ns;
  const auto read=[&](const char *name,auto operation) {
    b.signal_names.emplace_back(name);b.signal_start_monotonic_ns.push_back(massage_msgs::host_clock::monotonic_ns());
    const int ret=operation();b.signal_end_monotonic_ns.push_back(massage_msgs::host_clock::monotonic_ns());
    b.signal_error_codes.push_back(ret);return ret;
  };
  BOOL enabled=FALSE;CartesianPose pose{};JointValue joints{};TorqSensorData wrench{};
  int tool_before=-1,tool_after=-1,world_after=-1;
  CartesianPose tool_data{},tool_after_data{};
  FTFrameType before=FTFrame_Tool,after=FTFrame_Tool;int reference=-1,reference_after=-1,world=-1;
  int ret=read("mode",[&]{return robot_.get_ft_ctrl_mode(&enabled);});
  b.mode_valid=ret==0;b.force_enabled=enabled!=FALSE;
  if(!ret)ret=read("get_tool_id",[&]{return robot_.get_tool_id(&tool_before);});
  if(!ret)ret=read("get_tool_data",[&]{return robot_.get_tool_data(tool_before,&tool_data);});
  if(!ret)ret=read("get_user_frame_id",[&]{return robot_.get_user_frame_id(&world);});
  if(!ret)ret=read("get_tcp_position",[&]{return robot_.get_tcp_position(&pose);});
  if(!ret) {ret=read("get_joint_position",[&]{return robot_.get_joint_position(&joints);});b.joints_valid=ret==0;}
  if(!ret)ret=read("get_ft_ctrl_frame",[&]{return robot_.get_ft_ctrl_frame(&before);});
  if(!ret)ret=read("get_torque_ref_point",[&]{return robot_.get_torque_ref_point(&reference);});
  if(!ret) {
    ret=read("get_torque_sensor_data",[&]{return robot_.get_torque_sensor_data(3,&wrench);});
    set_sensor_health(b,sensor_health(ret,wrench.status,wrench.errorCode,healthy_status_codes_));
  }
  if(!ret)ret=read("get_ft_ctrl_frame",[&]{return robot_.get_ft_ctrl_frame(&after);});
  if(!ret)ret=read("get_torque_ref_point",[&]{return robot_.get_torque_ref_point(&reference_after);});
  if(!ret)ret=read("get_tool_id_after",[&]{return robot_.get_tool_id(&tool_after);});
  if(!ret)ret=read("get_tool_data_after",[&]{return robot_.get_tool_data(tool_after,&tool_after_data);});
  if(!ret)ret=read("get_user_frame_id_after",[&]{return robot_.get_user_frame_id(&world_after);});
  RobotStatus_simple status{};MotionStatus motion{};ProgramState program=PROGRAM_IDLE;BOOL drag=FALSE;
  int state_ret=read("get_robot_status_simple",[&]{return robot_.get_robot_status_simple(&status);});
  if(!state_ret)state_ret=read("get_motion_status",[&]{return robot_.get_motion_status(&motion);});
  if(!state_ret)state_ret=read("get_program_state",[&]{return robot_.get_program_state(&program);});
  if(!state_ret)state_ret=read("is_in_drag_mode",[&]{return robot_.is_in_drag_mode(&drag);});
  b.robot_state_valid=state_ret==0;
  b.robot_powered=b.robot_state_valid && status.powered_on;
  b.robot_enabled=b.robot_state_valid && status.enabled;
  b.robot_motion_allowed=b.robot_powered && b.robot_enabled && !status.errcode &&
    program==PROGRAM_IDLE && !drag && !motion.isInCollision && !motion.isInEstop && !motion.isOnLimit;
  b.robot_idle=b.robot_motion_allowed && motion.inpos && !motion.queue && !motion.active_queue;
  b.end_monotonic_ns=massage_msgs::host_clock::monotonic_ns();b.end_unix_ns=massage_msgs::host_clock::unix_ns();
  b.force_frame=static_cast<int>(after);b.torque_reference=reference;
  b.tcp_raw_mm_rad={pose.tran.x,pose.tran.y,pose.tran.z,pose.rpy.rx,pose.rpy.ry,pose.rpy.rz};
  b.tool_id=tool_before;b.user_frame_id=world;
  b.tool_tcp_mm_rad={tool_data.tran.x,tool_data.tran.y,tool_data.tran.z,
                    tool_data.rpy.rx,tool_data.rpy.ry,tool_data.rpy.rz};
  const std::array<double,6> after_tcp={tool_after_data.tran.x,tool_after_data.tran.y,
      tool_after_data.tran.z,tool_after_data.rpy.rx,tool_after_data.rpy.ry,tool_after_data.rpy.rz};
  b.tool_valid=!ret && tool_before>=0 && tool_before==tool_after && world==world_after &&
      b.tool_tcp_mm_rad==after_tcp && std::all_of(b.tool_tcp_mm_rad.begin(),
      b.tool_tcp_mm_rad.end(),[](double value){return std::isfinite(value);});
  b.compensated_wrench_raw={wrench.data.fx,wrench.data.fy,wrench.data.fz,wrench.data.tx,wrench.data.ty,wrench.data.tz};
  for(std::size_t i=0;i<6;++i)b.joint_position_rad[i]=joints.jVal[i];
  const auto converted=configured_wrench_at_tcp(pose,b.compensated_wrench_raw,static_cast<int>(after),reference);
  b.valid=!ret && b.tool_valid && world==0 && before==after &&
      reference==reference_after && converted.has_value();
  last_tcp_mm_={pose.tran.x,pose.tran.y,pose.tran.z};
  if(b.valid)last_world_wrench_=*converted;
  else last_world_wrench_.fill(std::numeric_limits<double>::quiet_NaN());
  last_sample_ns_=b.valid ? b.start_unix_ns : 0;
}

NativeForceControlServer::Service::Response NativeForceControlServer::position_observation_locked()
{
  read_observation_locked(0);
  Service::Response r;
  r.success=read_batch_.valid && session_->id().empty() && !read_batch_.force_enabled &&
    !session_->faulted() && !session_->stopping() && !session_->release_active() && monitor_fault_.empty();
  r.read_batch=read_batch_;r.world_wrench=last_world_wrench_;
  return r;
}

void NativeForceControlServer::monitor()
{
  const auto entered = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  if (session_->id().empty() || !logged_.load()) return;
  check_force_guard_locked(0.0, entered);
}

bool NativeForceControlServer::check_force_guard_locked(double maximum_sample_s,
  std::chrono::steady_clock::time_point entered)
{
  const auto locked = std::chrono::steady_clock::now();
  const auto first_read_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  auto &batch = read_batch_;
  batch = massage_msgs::msg::FeedbackReadBatch{};
  batch.host_id=massage_msgs::host_clock::host_id();
  batch.boot_id=massage_msgs::host_clock::boot_id();
  batch.reader_instance_id=read_identity_->measurement_instance_id();
  batch.feedback_source="state_sdk";
  batch.session_id=session_->id();
  batch.batch_id=++read_identity_->next_batch;
  batch.start_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
  batch.start_unix_ns=first_read_ns;
  batch.lock_wait_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(locked-entered).count();
  batch.sensor_clock_domain="unknown";
  const auto read = [&](const char *name, auto operation) {
    batch.signal_names.emplace_back(name);
    batch.signal_start_monotonic_ns.push_back(massage_msgs::host_clock::monotonic_ns());
    const int error=operation();
    batch.signal_end_monotonic_ns.push_back(massage_msgs::host_clock::monotonic_ns());
    batch.signal_error_codes.push_back(error);
    return error;
  };
  BOOL enabled = FALSE;
  RobotStatus_simple status{};
  MotionStatus motion{};
  CartesianPose pose{};
  JointValue joints{};
  TorqSensorData wrench{};
  ProgramState program = PROGRAM_IDLE;
  BOOL drag = FALSE;
  const bool strict=session_->strict();
  FTFrameType frame_before=FTFrame_Tool,frame_after=FTFrame_Tool;
  int reference_before=-1;
  int ret = read("mode", [&] {return robot_.get_ft_ctrl_mode(&enabled);});
  batch.mode_valid=ret==0;
  batch.force_enabled=enabled!=FALSE;
  if (!ret) ret = read("get_robot_status_simple", [&] {return robot_.get_robot_status_simple(&status);});
  if (!ret) ret = read("get_motion_status", [&] {return robot_.get_motion_status(&motion);});
  if (!ret) ret = read("get_tcp_position", [&] {return robot_.get_tcp_position(&pose);});
  if (!ret && strict) {
    ret=read("get_joint_position", [&] {return robot_.get_joint_position(&joints);});
    batch.joints_valid=ret==0;
    for (std::size_t i=0;i<6;++i) batch.joint_position_rad[i]=joints.jVal[i];
  }
  if (!ret && strict) ret=read("get_ft_ctrl_frame", [&] {return robot_.get_ft_ctrl_frame(&frame_before);});
  if (!ret && strict) ret=read("get_torque_ref_point", [&] {return robot_.get_torque_ref_point(&reference_before);});
  if (!ret) {
    ret = read("get_torque_sensor_data", [&] {return robot_.get_torque_sensor_data(3, &wrench);});
    set_sensor_health(batch,sensor_health(ret,wrench.status,wrench.errorCode,healthy_status_codes_));
  }
  if (maximum_sample_s > 0 || strict) {
    if (!ret) ret = read("get_program_state", [&] {return robot_.get_program_state(&program);});
    if (!ret) ret = read("is_in_drag_mode", [&] {return robot_.is_in_drag_mode(&drag);});
  }
  if (!ret && strict) {
    int tool=-1,world=-1,reference=-1;
    ret=read("get_tool_id", [&] {return robot_.get_tool_id(&tool);});
    if (!ret) ret=read("get_user_frame_id", [&] {return robot_.get_user_frame_id(&world);});
    if (!ret) ret=read("get_torque_ref_point", [&] {return robot_.get_torque_ref_point(&reference);});
    if (!ret) ret=read("get_ft_ctrl_frame", [&] {return robot_.get_ft_ctrl_frame(&frame_after);});
    CartesianPose tool_data{};
    if (!ret) ret=read("get_tool_data", [&] {return robot_.get_tool_data(tool,&tool_data);});
    if (!ret && (tool!=settings_.expected_tool_id || world!=0 || reference!=1 ||
      reference!=strict_torque_reference_ || reference!=reference_before ||
      frame_before!=frame_after || static_cast<int>(frame_after)!=session_->config().frame ||
      std::abs(tool_data.tran.x-strict_tool_.tran.x)>1e-6 ||
      std::abs(tool_data.tran.y-strict_tool_.tran.y)>1e-6 ||
      std::abs(tool_data.tran.z-strict_tool_.tran.z)>1e-6 ||
      std::abs(tool_data.rpy.rx-strict_tool_.rpy.rx)>1e-6 ||
      std::abs(tool_data.rpy.ry-strict_tool_.rpy.ry)>1e-6 ||
      std::abs(tool_data.rpy.rz-strict_tool_.rpy.rz)>1e-6)) ret=-2;
    batch.tool_valid=!ret;
    batch.tool_id=tool;batch.user_frame_id=world;
    batch.tool_tcp_mm_rad={tool_data.tran.x,tool_data.tran.y,tool_data.tran.z,
                          tool_data.rpy.rx,tool_data.rpy.ry,tool_data.rpy.rz};
  }
  batch.robot_state_valid=!ret && (maximum_sample_s>0 || strict);
  batch.robot_powered=batch.robot_state_valid && status.powered_on;
  batch.robot_enabled=batch.robot_state_valid && status.enabled;
  batch.robot_motion_allowed=batch.robot_powered && batch.robot_enabled && !status.errcode &&
    program==PROGRAM_IDLE && !drag && !motion.isInCollision && !motion.isInEstop && !motion.isOnLimit;
  batch.robot_idle=batch.robot_motion_allowed && motion.inpos && !motion.queue && !motion.active_queue;
  const auto sampled = std::chrono::steady_clock::now();
  batch.end_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
  batch.end_unix_ns=massage_msgs::host_clock::unix_ns();
  batch.force_frame=static_cast<int>(frame_after);
  batch.torque_reference=reference_before;
  batch.tcp_raw_mm_rad={pose.tran.x,pose.tran.y,pose.tran.z,pose.rpy.rx,pose.rpy.ry,pose.rpy.rz};
  if (damping_probe_enabled_ || strict) {
    RCLCPP_INFO(rclcpp::get_logger("native_force_timing"),
      "MONITOR start_ns=%lld lock_wait_ms=%.3f sdk_ms=%.3f",
      static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(entered.time_since_epoch()).count()),
      std::chrono::duration<double,std::milli>(locked-entered).count(),
      std::chrono::duration<double,std::milli>(sampled-locked).count());
  }
  const auto & w = wrench.data;
  const std::array<double, 6> values{w.fx, w.fy, w.fz, w.tx, w.ty, w.tz};
  batch.compensated_wrench_raw=values;
  bool over_force = false;
  for (std::size_t i = 0; i < 6; ++i)
    over_force |= !std::isfinite(values[i]) || std::abs(values[i]) > settings_.maximum_absolute_wrench[i];
  const double distance = std::hypot(std::hypot(pose.tran.x-origin_.tran.x,
    pose.tran.y-origin_.tran.y), pose.tran.z-origin_.tran.z);
  const double elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now()-started_).count();
  const double sample_limit=strict ? settings_.feedback_timeout : maximum_sample_s;
  const bool sample_timeout = sample_limit > 0 &&
    std::chrono::duration_cast<std::chrono::nanoseconds>(sampled-entered).count() >
      massage_msgs::FeedbackTimingPolicy::nanoseconds(sample_limit);
  const bool sensor_fault=!batch.sensor_health_available || !batch.sensor_healthy;
  bool geometry_fault=false;
  if (commissioning_) for (std::size_t i=0;i<6;++i)
    geometry_fault |= !std::isfinite(joints.jVal[i]) ||
      std::abs(joints.jVal[i]-commissioning_initial_joints_[i])>.04;
  if (strict) {
    last_tcp_mm_={pose.tran.x,pose.tran.y,pose.tran.z};
    const auto world_wrench=configured_wrench_at_tcp(pose,values,static_cast<int>(frame_after),strict_torque_reference_);
    if (!ret && world_wrench) last_world_wrench_=*world_wrench;
    else {
      last_world_wrench_.fill(std::numeric_limits<double>::quiet_NaN());
      if (!ret) ret=-2;
    }
    const auto & b=session_->config().release;
    const double lateral=std::hypot(pose.tran.x-b.surface_mm[0],pose.tran.y-b.surface_mm[1]);
    geometry_fault |= lateral>b.lateral_mm || b.surface_mm[2]-pose.tran.z>b.depth_mm+b.uncertainty_mm;
    for (std::size_t i=0;i<6;++i) geometry_fault |= !std::isfinite(last_world_wrench_[i]) ||
      std::abs(last_world_wrench_[i])>b.maximum_world_wrench[i];
    session_->observe_release(last_tcp_mm_,last_world_wrench_,!ret && !sample_timeout && !geometry_fault && !sensor_fault);
  }
  batch.valid=!ret && !sample_timeout && !geometry_fault && !sensor_fault;
  if (batch.valid) last_sample_ns_=first_read_ns;
  else if (strict) last_sample_ns_=0;
  if (strict && batch.valid) RCLCPP_INFO(rclcpp::get_logger("press_sdk_sample"),
    "PRESS_SDK session=%s sample_ns=%lld data_type=3 force_frame=%d torque_ref=%d compensated_source=[%.6f %.6f %.6f %.6f %.6f %.6f] world_tcp=[%.6f %.6f %.6f %.6f %.6f %.6f] tcp_mm=[%.6f %.6f %.6f]",
    session_->id().c_str(),static_cast<long long>(last_sample_ns_),static_cast<int>(frame_after),strict_torque_reference_,
    values[0],values[1],values[2],values[3],values[4],values[5],
    last_world_wrench_[0],last_world_wrench_[1],last_world_wrench_[2],last_world_wrench_[3],last_world_wrench_[4],last_world_wrench_[5],
    last_tcp_mm_[0],last_tcp_mm_[1],last_tcp_mm_[2]);
  const bool disabled_recovery=strict && session_->force_disabled();
  const bool bad_mode=disabled_recovery ? enabled : !enabled;
  const bool bad_lease=(session_->faulted() || session_->stopping()) && !disabled_recovery;
  const bool expired=disabled_recovery ? session_->release_expired() : elapsed>settings_.timeout;
  if (ret || bad_mode || !status.powered_on || !status.enabled || status.errcode ||
    motion.isInCollision || motion.isInEstop || motion.isOnLimit ||
    over_force || !std::isfinite(distance) || distance > settings_.maximum_displacement_mm ||
    expired || bad_lease || geometry_fault || sensor_fault ||
    sample_timeout || program != PROGRAM_IDLE || drag)
  {
    if (monitor_fault_.empty()) monitor_fault_ = "force session guard requested stop (sdk=" +
      std::to_string(ret) + ", distance_mm=" + std::to_string(distance) +
      ", sensor_health=" + batch.sensor_health_reason + ", over_force=" + std::to_string(over_force) + ", elapsed=" + std::to_string(elapsed) + ")";
    session_->stop(session_->id());
    return false;
  }
  return true;
}
}
