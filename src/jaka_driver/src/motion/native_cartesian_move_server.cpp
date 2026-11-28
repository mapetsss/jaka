#include "jaka_driver/stop_control.hpp"
#include "jaka_driver/linear_cycle_progress.hpp"
#include "jaka_driver/circular_progress.hpp"
#include "massage_msgs/action/detail/execute_cartesian_move__traits.hpp"
#include "massage_msgs/knead_profile.hpp"
#include "massage_msgs/device_motion_capabilities.hpp"
#include "jaka_driver/sdk_diagnostic.hpp"
#include "jaka_driver/native_cartesian_move_server.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <sstream>
#include <utility>

#include "jaka_driver/native_joint_move_utils.hpp"

namespace jaka_driver
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

CartesianPose sdk_pose(const std::array<double, 6> & values)
{
  CartesianPose pose{};
  pose.tran.x = values[0];
  pose.tran.y = values[1];
  pose.tran.z = values[2];
  pose.rpy.rx = values[3];
  pose.rpy.ry = values[4];
  pose.rpy.rz = values[5];
  return pose;
}

bool finite_pose(const std::array<double, 6> & values)
{
  return std::all_of(
    values.begin(), values.end(),
    [](double value) {return std::isfinite(value);});
}

double wrapped_error(double target, double actual)
{
  return std::abs(std::remainder(target - actual, 2.0 * kPi));
}

std::pair<double, double> pose_error(
  const CartesianPose & target, const CartesianPose & actual)
{
  const double dx = target.tran.x - actual.tran.x;
  const double dy = target.tran.y - actual.tran.y;
  const double dz = target.tran.z - actual.tran.z;
  const double translation = std::sqrt(dx * dx + dy * dy + dz * dz);
  const double rotation = std::max({
      wrapped_error(target.rpy.rx, actual.rpy.rx),
      wrapped_error(target.rpy.ry, actual.rpy.ry),
      wrapped_error(target.rpy.rz, actual.rpy.rz)});
  return {translation, rotation};
}

bool commissioning_motion_valid(
  const massage_msgs::action::ExecuteCartesianMove::Goal &g,
  const CartesianPose &actual,double rapid)
{
  const bool release=g.reference_purpose==g.REFERENCE_RELEASE;
  return g.motion_type==g.LINEAR && g.linear_cycle_count==0 &&
    g.speed*rapid<=(release?8.0:2.0) && g.acceleration*rapid<=60.0 &&
    g.orientation_speed<=.01 && g.orientation_acceleration<=.06 &&
    g.translation_tolerance<=.5 && g.rotation_tolerance<=.01 &&
    pose_error(sdk_pose(g.target_pose),actual).second<=.001 &&
    std::hypot(g.target_pose[0]-actual.tran.x,g.target_pose[1]-actual.tran.y)<=1e-4 &&
    (release?g.target_pose[2]>actual.tran.z:g.target_pose[2]<=actual.tran.z);
}

bool valid_goal(
  const massage_msgs::action::ExecuteCartesianMove::Goal & goal,
  std::string & error,double acceleration_limit)
{
  if ((!goal.guarded_position_id.empty() && (!goal.force_session_id.empty() ||
    goal.guarded_position_purpose > goal.GUARDED_FINAL_RELEASE || goal.motion_type != goal.LINEAR ||
    goal.linear_cycle_count != 0 || goal.linear_hold_duration != 0 ||
    goal.reference_purpose != goal.REFERENCE_NORMAL || goal.profile_version != 0)) ||
    (goal.guarded_position_id.empty() && goal.guarded_position_purpose != goal.GUARDED_DOWN)) {
    error="position guard requires one bounded LIN and independent identity/purpose"; return false;
  }
  if (goal.reference_purpose > goal.REFERENCE_RELEASE ||
    (goal.reference_purpose == goal.REFERENCE_RELEASE &&
    (goal.force_session_id.empty() || goal.motion_type != goal.LINEAR ||
    goal.linear_cycle_count != 0 || goal.linear_hold_duration != 0))) {
    error="release requires a retained lease and one outward LIN"; return false;
  }
  const bool linear = goal.motion_type == goal.LINEAR;
  const bool circular = goal.motion_type == goal.CIRCULAR;
  if (!linear && !circular)
  {
    error = "motion_type 必须为 LINEAR 或 CIRCULAR";
    return false;
  }
  if (!std::isfinite(goal.circle_count) || goal.circle_count < 0.0 ||
    goal.circle_count > 20.0 || std::floor(goal.circle_count) != goal.circle_count || goal.circle_mode > 3 ||
    (goal.circle_count > 0.0 && goal.circle_mode != 0) ||
    (linear && (goal.circle_count != 0.0 || goal.circle_mode != 0)))
  {
    error = "圆弧圈数必须为0至20的整数；整圈仅验证模式0；直线不接受圆弧参数";
    return false;
  }
  if (goal.linear_cycle_count > 20U || (circular && goal.linear_cycle_count != 0U))
  {
    error = "LIN往返次数必须在0至20之间，CIRC不接受LIN往返参数";
    return false;
  }
  if (!std::isfinite(goal.linear_hold_duration) || goal.linear_hold_duration < 0.0 ||
    goal.linear_hold_duration > 5.0 ||
    (goal.linear_hold_duration > 0.0 &&
    (!linear || goal.linear_cycle_count == 0U || !goal.force_session_id.empty())))
  {
    error = "保持时长必须0至5秒，仅支持自由空间LIN周期";
    return false;
  }
  if (!finite_pose(goal.target_pose) ||
    (circular && (!goal.has_midpoint || !finite_pose(goal.midpoint_pose))))
  {
    error = "笛卡尔目标或圆弧中间点无效";
    return false;
  }
  if (goal.profile_version != massage_msgs::knead::kUniform ||
    goal.profile_ramp_duration_s != 0.0 || goal.expected_rapid_rate != 0.0) {
    if (goal.profile_version != massage_msgs::knead::kWholeAction ||
      !std::isfinite(goal.profile_ramp_duration_s) || goal.profile_ramp_duration_s <= 0.0 ||
      !std::isfinite(goal.expected_rapid_rate) || goal.expected_rapid_rate <= 0.0 ||
      goal.expected_rapid_rate > 1.0 || goal.motion_type != goal.CIRCULAR || goal.circle_count < 1.0 ||
      !std::isfinite(goal.speed) || goal.speed <= 0.0 ||
      !std::isfinite(goal.acceleration) || goal.acceleration <= 0.0 ||
      std::abs(goal.speed / goal.acceleration - goal.profile_ramp_duration_s) > 1e-9)
    {error = "profile requires explicit whole-action version2, one 1..20-circle CIRC, finite ramp and unchanged rapid rate"; return false;}
  }
  if (!std::isfinite(goal.speed) || goal.speed <= 0.0 || goal.speed > massage_msgs::device::s5_tcp_maximum_mm_s ||
    !std::isfinite(goal.acceleration) || goal.acceleration <= 0.0 ||
    goal.acceleration > acceleration_limit ||
    !std::isfinite(goal.orientation_speed) ||
    goal.orientation_speed <= 0.0 || goal.orientation_speed > kPi ||
    !std::isfinite(goal.orientation_acceleration) ||
    goal.orientation_acceleration <= 0.0 ||
    goal.orientation_acceleration > 4.0 * kPi ||
    !std::isfinite(goal.translation_tolerance) ||
    goal.translation_tolerance <= 0.0 ||
    !std::isfinite(goal.rotation_tolerance) ||
    goal.rotation_tolerance <= 0.0 || !std::isfinite(goal.timeout) ||
    goal.timeout <= 0.0)
  {
    error = "原生笛卡尔参数无效；速度设备上限="+
      std::to_string(massage_msgs::device::s5_tcp_maximum_mm_s)+" mm/s，加速度有效上限="+
      std::to_string(acceleration_limit)+" mm/s^2（来源见驱动设备配置）";
    return false;
  }
  return true;
}

}  // namespace

NativeCartesianMoveServer::NativeCartesianMoveServer(
  const rclcpp::Node::SharedPtr & node, JAKAZuRobot & robot,
  std::atomic<bool> & sdk_logged_in,
  std::atomic<ControlOwner> & control_owner,
  std::mutex & session_mutex, std::string action_name,
  std::shared_ptr<NativeForceSession> force_session,
  std::shared_ptr<GuardedPositionControlServer> position_guard)
: node_(node), robot_(robot), sdk_logged_in_(sdk_logged_in),
  control_owner_(control_owner), session_mutex_(session_mutex),
  force_session_(std::move(force_session)), position_guard_(std::move(position_guard))
{
  const std::string acceleration_key="device_cartesian_max_acceleration_mm_s2";
  const std::string source_key="device_cartesian_acceleration_source";
  if(!node_->has_parameter(acceleration_key))node_->declare_parameter<double>(acceleration_key,2000.0);
  if(!node_->has_parameter(source_key))node_->declare_parameter<std::string>(source_key,"");
  programmed_acceleration_limit_mm_s2_=node_->get_parameter(acceleration_key).as_double();
  const auto source=node_->get_parameter(source_key).as_string();
  if(!std::isfinite(programmed_acceleration_limit_mm_s2_) || programmed_acceleration_limit_mm_s2_<=0 ||
    (programmed_acceleration_limit_mm_s2_>2000.0 && source.empty()))
    throw std::invalid_argument("device acceleration bound requires a finite value and evidence source when replacing the legacy cap");
  feedback_period_ = node_->declare_parameter<double>(
    "native_cartesian_move_feedback_period", 0.05);
  progress_timeout_ = node_->declare_parameter<double>(
    "native_cartesian_move_progress_timeout", 10.0);
  translation_progress_epsilon_ = node_->declare_parameter<double>(
    "native_cartesian_move_translation_progress_epsilon", 0.001);
  rotation_progress_epsilon_ = node_->declare_parameter<double>(
    "native_cartesian_move_rotation_progress_epsilon", 1.0e-5);
  endpoint_settle_timeout_ = node_->declare_parameter<double>(
    "native_cartesian_move_endpoint_settle_timeout", 2.0);
  status_log_period_ = node_->declare_parameter<double>(
    "native_cartesian_move_status_log_period", 1.0);
  if (!std::isfinite(feedback_period_) || feedback_period_ <= 0.0 ||
    !std::isfinite(progress_timeout_) || progress_timeout_ <= 0.0 ||
    !std::isfinite(translation_progress_epsilon_) ||
    translation_progress_epsilon_ <= 0.0 ||
    !std::isfinite(rotation_progress_epsilon_) ||
    rotation_progress_epsilon_ <= 0.0 ||
    !std::isfinite(endpoint_settle_timeout_) ||
    endpoint_settle_timeout_ <= 0.0 ||
    !std::isfinite(status_log_period_) || status_log_period_ <= 0.0)
  {
    throw std::invalid_argument(
            "原生笛卡尔运动监控参数必须为有限正数");
  }
  server_ = rclcpp_action::create_server<Action>(
    node_, action_name,
    std::bind(
      &NativeCartesianMoveServer::handle_goal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(
      &NativeCartesianMoveServer::handle_cancel, this,
      std::placeholders::_1),
    std::bind(
      &NativeCartesianMoveServer::handle_accepted, this,
      std::placeholders::_1));
}

NativeCartesianMoveServer::~NativeCartesianMoveServer()
{
  shutting_down_.store(true);
  if (goal_active_.load()) request_stop();
  std::lock_guard<std::mutex> lock(worker_mutex_);
  if (worker_.joinable()) worker_.join();
}

bool NativeCartesianMoveServer::robot_ready(std::string & error)
{
  std::lock_guard<std::mutex> lock(session_mutex_);
  if (!sdk_logged_in_.load())
  {
    error = "JAKA SDK 尚未登录";
    return false;
  }
  RobotStatus_simple status{};
  MotionStatus motion{};
  ProgramState program = PROGRAM_IDLE;
  BOOL drag = FALSE;
  const int status_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_robot_status_simple(&status));
  const int motion_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_motion_status(&motion));
  const int program_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_program_state(&program));
  const int drag_ret = JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.is_in_drag_mode(&drag));
  if (status_ret != 0 || motion_ret != 0 || program_ret != 0 || drag_ret != 0)
  {
    error = "读取机器人状态失败";
    return false;
  }
  const NativeMotionReadiness readiness{
    static_cast<bool>(status.powered_on), static_cast<bool>(status.enabled),
    status.errcode, program == PROGRAM_IDLE, motion.queue,
    motion.active_queue, static_cast<bool>(motion.paused),
    static_cast<bool>(motion.isOnLimit), static_cast<bool>(motion.isInEstop),
    static_cast<bool>(motion.isInCollision), static_cast<bool>(drag)};
  if (!validate_native_motion_readiness(readiness, error)) return false;
  return true;
}

rclcpp_action::GoalResponse NativeCartesianMoveServer::handle_goal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const Action::Goal> goal)
{
  bool expected = false;
  if (!goal_active_.compare_exchange_strong(expected, true))
  {
    return rclcpp_action::GoalResponse::REJECT;
  }
  std::string error;
  bool acquired = false;
  if (valid_goal(*goal, error,programmed_acceleration_limit_mm_s2_) && robot_ready(error)) {
    if (!goal->guarded_position_id.empty()) {
      std::lock_guard<std::mutex> lock(session_mutex_);
      double rapid=0;
      const bool read=JAKA_SDK_CALL(node_->get_logger(), "guarded_position", robot_.get_rapidrate(&rapid))==0;
      const auto claim=position_guard_ && read ? position_guard_->begin_motion_locked(
        goal->guarded_position_id,goal->guarded_position_purpose,goal->request_id,
        goal->target_pose,goal->speed,goal->acceleration,rapid,goal->translation_tolerance,
        goal->rotation_tolerance) : GuardedPositionSession::Result{false,"position guard unavailable"};
      acquired=claim.success;error=claim.message;
    } else if (goal->force_session_id.empty()) {
      std::lock_guard<std::mutex> lock(session_mutex_);
      acquired = try_acquire_control(control_owner_, ControlOwner::kNativeCartesianMotion);
      if (acquired) abort_code_ = 0;
    } else if (force_session_) {
      std::lock_guard<std::mutex> lock(session_mutex_);
      bool safe=true;
      if (force_session_->strict()) {
        CartesianPose actual{}; double rapid=0;
        safe=goal->motion_type==goal->LINEAR && goal->linear_cycle_count==0 &&
          JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_tcp_position(&actual))==0 && JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.get_rapidrate(&rapid))==0 &&
          std::isfinite(rapid) && rapid>0 && rapid<=1;
        const auto & b=force_session_->config().release;
        if (force_session_->config().commissioning)
          safe &= commissioning_motion_valid(*goal,actual,rapid);
        safe &= std::hypot(goal->target_pose[0]-b.surface_mm[0],
          goal->target_pose[1]-b.surface_mm[1])<=b.lateral_mm &&
          goal->target_pose[2]>=b.surface_mm[2]-b.depth_mm &&
          pose_error(sdk_pose(goal->target_pose),actual).second<=goal->rotation_tolerance;
        if (goal->reference_purpose==goal->REFERENCE_RELEASE) {
          safe &= goal->target_pose[2] > actual.tran.z &&
                  goal->target_pose[2] - force_session_->release_origin_mm()[2] <= b.distance_mm &&
                  std::hypot(goal->target_pose[0] - actual.tran.x,
                             goal->target_pose[1] - actual.tran.y) <= 1e-4 &&
                  goal->speed * rapid <= b.speed_mm_s + 1e-9 &&
                  goal->acceleration * rapid <= b.acceleration_mm_s2 + 1e-9;
        }
      }
      const auto claim =
          safe ? force_session_->begin_motion(goal->force_session_id,
                                              goal->reference_purpose == goal->REFERENCE_RELEASE
                                                  ? NativeForceMotionPurpose::kOutwardRelease
                                                  : NativeForceMotionPurpose::kContactReference)
               : NativeForceResult{false, -2, "strict contact geometry or release limits rejected"};
      acquired = claim.success;
      if (!acquired)
        error = claim.message;
    }
  }
  if (!acquired)
  {
    RCLCPP_ERROR(node_->get_logger(), "拒绝原生笛卡尔 Goal: %s; owner=%s", error.c_str(),
                 control_owner_name(control_owner_.load()));
    goal_active_.store(false);
    return rclcpp_action::GoalResponse::REJECT;
  }
  cancel_requested_.store(false);
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse NativeCartesianMoveServer::handle_cancel(
  const std::shared_ptr<GoalHandle>)
{
  return goal_active_.load() ? rclcpp_action::CancelResponse::ACCEPT :
         rclcpp_action::CancelResponse::REJECT;
}

void NativeCartesianMoveServer::handle_accepted(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  std::lock_guard<std::mutex> lock(worker_mutex_);
  if (worker_.joinable()) worker_.join();
  worker_ = std::thread(
    &NativeCartesianMoveServer::execute, this, goal_handle);
}

int NativeCartesianMoveServer::abort_motion()
{
  cancel_requested_.store(true);
  std::lock_guard<std::mutex> lock(session_mutex_);
  abort_code_ = sdk_logged_in_.load() ?
    JAKA_SDK_CALL(node_->get_logger(), "native_motion", robot_.motion_abort()) : -10001;
  return abort_code_;
}

int NativeCartesianMoveServer::request_stop()
{
  const int ret = abort_motion();
  if (ret) return ret;
  std::lock_guard<std::mutex> lock(session_mutex_);
  if (!sdk_logged_in_.load()) return -10001;
  const auto stopped = read_stopped_locked(robot_);
  return stopped.confirmed ? 0 : stopped.code;
}

void NativeCartesianMoveServer::execute(
  const std::shared_ptr<GoalHandle> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(node_->get_logger(), "JAKA_NATIVE_GOAL request=%s goal_uuid=%s ros_message_yaml=%s",
    goal->request_id.c_str(), rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(),
    massage_msgs::action::to_yaml(*goal).c_str());
  NativeForceConfig force_config;
  if (!goal->force_session_id.empty() && force_session_) {
    std::lock_guard<std::mutex> lock(session_mutex_);
    force_config = force_session_->config();
  }
  auto result = std::make_shared<Action::Result>();
  const auto terminal_result = [&](const char * terminal) {
    RCLCPP_INFO(node_->get_logger(), "JAKA_NATIVE_RESULT request=%s goal_uuid=%s terminal=%s ros_message_yaml=%s",
      goal->request_id.c_str(), rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), terminal,
      massage_msgs::action::to_yaml(*result).c_str());
    return result;
  };
  result->translation_error = std::numeric_limits<double>::infinity();
  result->rotation_error = std::numeric_limits<double>::infinity();
  const auto finish = [&]() {
      bool stopped = true;
      if (!goal->guarded_position_id.empty() && position_guard_) {
        stopped=false;
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        do {
          {
            std::lock_guard<std::mutex> lock(session_mutex_);
            stopped=position_guard_->end_motion_locked(goal->guarded_position_id).success;
          }
          if(stopped)break;
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }while(std::chrono::steady_clock::now()<deadline);
        if(!stopped){
          std::lock_guard<std::mutex> lock(session_mutex_);
          position_guard_->invalidate_locked("guarded LIN stop deadline expired; original owner retained");
        }
      } else if (!goal->force_session_id.empty() && force_session_) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        stopped = false;
        do {
          {
            std::lock_guard<std::mutex> lock(session_mutex_);
            MotionStatus motion{};
            if (!JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_motion_status(&motion)) && motion.inpos &&
              !motion.queue && !motion.active_queue) {
              stopped = force_session_->end_motion(goal->force_session_id).success;
              break;
            }
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        } while (std::chrono::steady_clock::now() < deadline);
        if (!stopped) {
          // Mark the retained lease faulted. A later explicit cleanup may retry
          // stop, but no next reference or free-space motion can run meanwhile.
          std::lock_guard<std::mutex> lock(session_mutex_);
          force_session_->end_motion(goal->force_session_id);
        }
      } else {
        stopped = false;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        do {
          {
            std::lock_guard<std::mutex> lock(session_mutex_);
            if (sdk_logged_in_.load() && !abort_code_ && read_stopped_locked(robot_).confirmed) {
              stopped = true;
              release_control(control_owner_, ControlOwner::kNativeCartesianMotion);
              break;
            }
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        } while (std::chrono::steady_clock::now() < deadline);
      }
      result->stop_confirmed = stopped;
      goal_active_.store(false);
      return stopped;
    };
  const auto fail = [&](int code, const std::string & message) {
      result->success = false;
      result->sdk_error_code = code;
      result->message = message;
      RCLCPP_ERROR(node_->get_logger(), "NATIVE CARTESIAN FAIL: request=%s mixed_origin_code=%d message=%s source=%s:%d",
        goal->request_id.c_str(), code, message.c_str(), __FILE__, __LINE__);
      if (!goal->force_session_id.empty() || !goal->guarded_position_id.empty()) abort_motion();
      if (!goal->guarded_position_id.empty() && position_guard_) {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if(!position_guard_->intentional_stop_locked())position_guard_->invalidate_locked(message);
      }
      if (!finish()) result->message += "; stop unconfirmed; force lease retained";
      goal_handle->abort(terminal_result("abort"));
    };

  const CartesianPose target = sdk_pose(goal->target_pose);
  const CartesianPose midpoint = sdk_pose(goal->midpoint_pose);
  CartesianPose expected_endpoint = target;
  double rapid_rate = 0.0;
  double approach_linear_speed = std::numeric_limits<double>::quiet_NaN();
  double approach_angular_speed = std::numeric_limits<double>::quiet_NaN();
  int command_ret = 0;
  bool command_attempted = false;
  std::unique_ptr<CircularProgress> circle_progress;
  std::chrono::steady_clock::time_point circle_started;
  std::string circle_error;
  {
    std::lock_guard<std::mutex> lock(session_mutex_);
    command_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_rapidrate(&rapid_rate));
    if (!command_ret && !goal->force_session_id.empty()) {
      CartesianPose start{};
      command_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_tcp_position(&start));
      if (!command_ret && (pose_error(start, target).second > goal->rotation_tolerance ||
        (goal->motion_type == goal->CIRCULAR &&
        pose_error(start, midpoint).second > goal->rotation_tolerance))) command_ret = -2;
    }
    if (!command_ret && goal->linear_cycle_count > 0U) {
      command_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_tcp_position(&expected_endpoint));
      if (!command_ret && (pose_error(expected_endpoint, target).second > 0.001 ||
          pose_error(expected_endpoint, target).first <= goal->translation_tolerance))
        command_ret = -2;
    }
    if (!command_ret && goal->circle_count > 0.0) {
      // Integer circles finish at the actual starting pose. target/midpoint
      // define the circle and are not the final position (verified on 1.7.2).
      command_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_tcp_position(&expected_endpoint));
      if (!command_ret && (pose_error(expected_endpoint, target).second > 0.001 ||
          pose_error(expected_endpoint, midpoint).second > 0.001)) command_ret = -2;
      // New ordinary-position modules have no compliant axes or legacy profile.
      // Require observed winding as well as a stopped queue and the same endpoint.
      if(!command_ret && goal->force_session_id.empty() && goal->profile_version==massage_msgs::knead::kUniform)
      {
        const auto xyz=[](const CartesianPose &p){return CircularProgress::Point{p.tran.x,p.tran.y,p.tran.z};};
        try
        {
          circle_progress=std::make_unique<CircularProgress>(xyz(expected_endpoint),xyz(midpoint),xyz(target),
            goal->circle_count,goal->speed,goal->translation_tolerance,translation_progress_epsilon_);
          circle_started=std::chrono::steady_clock::now();
        }
        catch(const std::exception &e){circle_error=e.what();command_ret=-2;}
      }
    }
    if (command_ret == 0 && (!std::isfinite(rapid_rate) ||
      rapid_rate <= 0.0 || rapid_rate > 1.0))
    {
      command_ret = -2;
    }
    if (command_ret == 0 && JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_approach_speed_limit(
        &approach_linear_speed, &approach_angular_speed)) != 0)
    {
      approach_linear_speed = std::numeric_limits<double>::quiet_NaN();
      approach_angular_speed = std::numeric_limits<double>::quiet_NaN();
    }
    if (command_ret == 0 && goal->profile_ramp_duration_s > 0.0 &&
      (std::abs(rapid_rate - goal->expected_rapid_rate) > 1e-9 ||
       !std::isfinite(approach_linear_speed) || approach_linear_speed + 1e-6 < goal->speed * rapid_rate))
      command_ret = -2;  // refuse altered/unprovable effective profile before circular_move
    if (command_ret == 0 &&
        (cancel_requested_.load() || goal_handle->is_canceling() || shutting_down_.load()))
      command_ret = -2;
    if (command_ret == 0 && !goal->force_session_id.empty() &&
      (!force_session_ || !(goal->reference_purpose==goal->REFERENCE_RELEASE ? force_session_->can_release(goal->force_session_id) : force_session_->can_continue(goal->force_session_id))))
      command_ret = -2;
    if (command_ret==0 && !goal->force_session_id.empty() && force_session_ &&
        force_session_->owns(goal->force_session_id) && force_session_->strict()) {
      const auto & b=force_session_->config().release;
      CartesianPose current{};
      if (JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_tcp_position(&current))!=0 ||
        std::hypot(current.tran.x-b.surface_mm[0],current.tran.y-b.surface_mm[1])>b.lateral_mm ||
        b.surface_mm[2]-current.tran.z>b.depth_mm ||
        (goal->reference_purpose==goal->REFERENCE_RELEASE &&
        (goal->speed*rapid_rate>b.speed_mm_s || goal->acceleration*rapid_rate>b.acceleration_mm_s2 ||
        target.tran.z<current.tran.z || target.tran.z-force_session_->release_origin_mm()[2]>b.distance_mm ||
        std::hypot(target.tran.x-current.tran.x,target.tran.y-current.tran.y)>0.01))) command_ret=-2;
      if (!command_ret && force_session_->config().commissioning &&
        !commissioning_motion_valid(*goal,current,rapid_rate)) command_ret=-2;
    }
    if(command_ret==0&&!goal->guarded_position_id.empty() &&
      (!position_guard_ || !position_guard_->check_motion_locked(goal->guarded_position_id,
        goal->guarded_position_purpose).success))command_ret=-2;
    if (command_ret == 0 && goal->motion_type == goal->LINEAR)
    {
      command_attempted = true;
      command_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.linear_move(
        &target, MoveMode::ABS, FALSE, goal->speed, goal->acceleration,
        0.0, nullptr, goal->orientation_speed,
        goal->orientation_acceleration));
    }
    else if (command_ret == 0)
    {
      command_attempted = true;
      if(circle_progress)circle_started=std::chrono::steady_clock::now();
      command_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.circular_move(
        &target, &midpoint, MoveMode::ABS, FALSE, goal->speed,
        goal->acceleration, 0.0, nullptr, goal->circle_count, goal->circle_mode));
    }
  }
  if (command_ret != 0)
  {
    if (!command_attempted && goal_handle->is_canceling()) {
      result->sdk_error_code = 0;
      result->message = "原生笛卡尔运动在 SDK 下发前已取消";
      if (finish()) goal_handle->canceled(terminal_result("canceled"));
      else {
        result->sdk_error_code = -2;
        result->message += "; stop unconfirmed; force lease retained";
        goal_handle->abort(terminal_result("abort"));
      }
      return;
    }
    if (goal->linear_cycle_count > 0U) abort_motion();
    fail(command_ret, "JAKA 原生 linear_move/circular_move 下发失败 "+circle_error);
    return;
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "NATIVE CARTESIAN START: request=%s, type=%s, programmed_speed=%.3f mm/s, rapid_rate=%.3f, nominal_effective_speed=%.3f mm/s, acceleration=%.3f mm/s^2, approach_limits=[%.3f mm/s %.6f rad/s], timeout=%.3f s",
    goal->request_id.c_str(),
    goal->motion_type == goal->LINEAR ? "LIN" : "CIRC",
    goal->speed, rapid_rate, goal->speed * rapid_rate,
    goal->acceleration, approach_linear_speed, approach_angular_speed,
    goal->timeout);
  const double nominal_effective_speed = goal->speed * rapid_rate;
  if (std::isfinite(approach_linear_speed) &&
    approach_linear_speed + 1.0e-6 < nominal_effective_speed)
  {
    RCLCPP_WARN(
      node_->get_logger(),
      "NATIVE CARTESIAN SPEED LIMITED: request=%s, nominal=%.3f mm/s exceeds controller approach limit %.3f mm/s",
      goal->request_id.c_str(), nominal_effective_speed,
      approach_linear_speed);
  }

  LinearCycleProgress cycle(goal->linear_cycle_count, goal->linear_hold_duration);
  const auto started = std::chrono::steady_clock::now();
  auto last_progress = started;
  auto next_status_log = started +
    std::chrono::duration<double>(status_log_period_);
  bool reference_timeout_reported = false;
  std::optional<CartesianPose> previous_pose;
  std::optional<std::chrono::steady_clock::time_point> stopped_since;
  const auto period = std::chrono::duration<double>(circle_progress ?
    std::min(feedback_period_,circle_progress->maximum_sample_period_s()):feedback_period_);
  while (rclcpp::ok() && !shutting_down_.load())
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - started).count();
    if (goal_handle->is_canceling())
    {
      const int ret = abort_motion();
      result->sdk_error_code = ret;
      result->message = "原生笛卡尔运动已取消";
      const bool stopped = finish();
      if (ret == 0 && stopped) goal_handle->canceled(terminal_result("canceled"));
      else {
        result->message = "cancel stop failed; force lease retained";
        goal_handle->abort(terminal_result("abort"));
      }
      return;
    }
    if (cancel_requested_.load())
    {
      fail(0, "原生笛卡尔运动被外部停止");
      return;
    }
    if(!goal->guarded_position_id.empty()) {
      bool valid=false;
      {std::lock_guard<std::mutex> lock(session_mutex_);
        valid=position_guard_&&position_guard_->check_motion_locked(goal->guarded_position_id,goal->guarded_position_purpose).success;}
      if(!valid){fail(-2,"position guard watchdog rejected motion");return;}
      if(elapsed>=goal->timeout){fail(-2,"guarded LIN wall-clock deadline exceeded");return;}
    }
    if (!goal->force_session_id.empty()) {
      bool valid = false;
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        valid = force_session_ && (goal->reference_purpose==goal->REFERENCE_RELEASE ? force_session_->can_release(goal->force_session_id) : force_session_->can_continue(goal->force_session_id));
      }
      if (!valid) {fail(-2, "force session requested stop or faulted"); return;}
    }
    RobotStatus_simple status{};
    MotionStatus motion{};
    CartesianPose actual{};
    int status_ret;
    int motion_ret;
    int pose_ret;
    const auto sample_started = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(session_mutex_);
      status_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_robot_status_simple(&status));
      motion_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_motion_status(&motion));
      pose_ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.get_tcp_position(&actual));
    }
    if (status_ret != 0 || motion_ret != 0 || pose_ret != 0)
    {
      abort_motion();
      fail(
        status_ret != 0 ? status_ret :
        (motion_ret != 0 ? motion_ret : pose_ret),
        "原生笛卡尔运动状态读取失败");
      return;
    }
    if(circle_progress)
    {
      const auto error=circle_progress->observe({actual.tran.x,actual.tran.y,actual.tran.z},
        std::chrono::duration<double>(std::chrono::steady_clock::now()-circle_started).count());
      if(!error.empty()){abort_motion();fail(-2,error);return;}
    }
    if (cycle.hold_cycles() &&
      (std::chrono::duration<double>(std::chrono::steady_clock::now() - sample_started).count() >
        std::max(0.25, 4.0 * feedback_period_) ||
      !finite_pose({actual.tran.x, actual.tran.y, actual.tran.z,
          actual.rpy.rx, actual.rpy.ry, actual.rpy.rz})))
    {
      abort_motion(); fail(-2, "保持周期反馈过期或非有限"); return;
    }
    const auto & current_endpoint = cycle.hold_cycles() && cycle.submitted_commands() % 2U == 1U ? target : expected_endpoint;
    const auto errors = pose_error(current_endpoint, actual);
    double reference_translation_error = errors.first;
    if (!goal->force_session_id.empty() && goal->reference_purpose==goal->REFERENCE_NORMAL) {
      double dx = expected_endpoint.tran.x - actual.tran.x;
      double dy = expected_endpoint.tran.y - actual.tran.y;
      double dz = expected_endpoint.tran.z - actual.tran.z;
      if (force_config.frame == 0) {
        // Express endpoint error in the fixed target tool orientation. Rotations
        // remain position-controlled; only the configured normal is compliant.
        const auto & r = expected_endpoint.rpy;
        const double cx=std::cos(r.rx), sx=std::sin(r.rx);
        const double cy=std::cos(r.ry), sy=std::sin(r.ry);
        const double cz=std::cos(r.rz), sz=std::sin(r.rz);
        const double x=cz*cy*dx + sz*cy*dy - sy*dz;
        const double y=(cz*sy*sx-sz*cx)*dx + (sz*sy*sx+cz*cx)*dy + cy*sx*dz;
        const double z=(cz*sy*cx+sz*sx)*dx + (sz*sy*cx-cz*sx)*dy + cy*cx*dz;
        dx=x; dy=y; dz=z;
      }
      if (force_config.axes[0]) dx=0;
      if (force_config.axes[1]) dy=0;
      if (force_config.axes[2]) dz=0;
      reference_translation_error=std::hypot(std::hypot(dx,dy),dz);
    }
    result->translation_error = errors.first;
    result->rotation_error = errors.second;
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->phase = cycle.holding() ? feedback->PHASE_HOLDING : feedback->PHASE_MOVING;
    feedback->current_cycle = cycle.hold_cycles() ?
      static_cast<unsigned int>((cycle.submitted_commands() + 1U) / 2U) : 0U;
    feedback->hold_elapsed = cycle.holding() ?
      std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle.hold_started()).count() : 0.0;
    feedback->elapsed = elapsed;
    feedback->in_position = motion.inpos;
    feedback->queue_depth = motion.queue;
    feedback->translation_error = errors.first;
    feedback->rotation_error = errors.second;
    feedback->powered = status.powered_on;
    feedback->enabled = status.enabled;
    feedback->controller_error_code = status.errcode;
    JAKA_CONTROLLER_ERROR(node_->get_logger(), goal->request_id.c_str(), status.errcode);
    goal_handle->publish_feedback(feedback);

    // paused can remain set while SDK motion runs (also observed by the PTP
    // server). Use actual pose progress below to detect a stalled motion.
    if (!status.powered_on || !status.enabled || status.errcode != 0 ||
      motion.isInCollision || motion.isInEstop ||
      (goal->linear_cycle_count > 0U &&
      (motion.isOnLimit || motion.err_add_line)))
    {
      std::ostringstream reason;
      reason << "原生笛卡尔运动期间机器人状态异常: powered=" << status.powered_on
             << ", enabled=" << status.enabled << ", errcode=" << status.errcode
             << ", collision=" << motion.isInCollision << ", estop=" << motion.isInEstop
             << ", paused=" << motion.paused << ", on_limit=" << motion.isOnLimit
             << ", err_add_line=" << motion.err_add_line << ", inpos=" << motion.inpos
             << ", queue=" << motion.queue << ", active_queue=" << motion.active_queue
             << ", submitted=" << cycle.submitted_commands() << "/" << cycle.total_commands();
      RCLCPP_ERROR(node_->get_logger(), "%s", reason.str().c_str());
      abort_motion();
      fail(status.errcode, reason.str());
      return;
    }

    if (previous_pose.has_value())
    {
      const auto movement = pose_error(*previous_pose, actual);
      if (movement.first >= translation_progress_epsilon_ ||
        movement.second >= rotation_progress_epsilon_) last_progress = now;
    }
    previous_pose = actual;

    // Positive hold is a queue barrier inside this one Goal. All checks above
    // run on every sample; only short SDK calls take the shared session lock.
    if (cycle.hold_cycles())
    {
      const bool idle = motion.inpos && motion.queue == 0 && motion.active_queue == 0;
      const bool arrived = idle && errors.first <= goal->translation_tolerance &&
        errors.second <= goal->rotation_tolerance;
      if (cycle.holding())
      {
        if (!arrived)
        {
          abort_motion(); fail(-2, "保持期间位姿漂移或运动队列异常"); return;
        }
        last_progress = std::chrono::steady_clock::now();
      }
      if (cycle.needs_hold_timestamp(arrived))
      {
        // Keep the original clock acquisition at the actual two-arrival hold
        // boundary, rather than backdating it to the monitor's sample start.
        cycle.observe_arrival(arrived, std::chrono::steady_clock::now());
        last_progress = cycle.hold_started();
        RCLCPP_INFO(node_->get_logger(),
          "NATIVE PRESS HOLD BEGIN: request=%s uuid=%s cycle=%zu configured=%.6f steady_ns=%lld",
          goal->request_id.c_str(), rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(),
          (cycle.submitted_commands() + 1U) / 2U, goal->linear_hold_duration,
          static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(cycle.hold_started().time_since_epoch()).count()));
      }
      else cycle.observe_arrival(arrived, now);
      if (cycle.submitted_commands() < cycle.total_commands() &&
        (cycle.holding() || cycle.arrival_samples() >= 2U))
      {
        const auto checked_at = cycle.holding() ? std::chrono::steady_clock::now() : now;
        const double held = cycle.holding() ?
          std::chrono::duration<double>(checked_at - cycle.hold_started()).count() : 0.0;
        if (cycle.return_ready(checked_at) || cycle.advance_ready())
        {
          const CartesianPose next = cycle.submitted_commands() % 2U == 0U ? target : expected_endpoint;
          int ret;
          {
            std::lock_guard<std::mutex> lock(session_mutex_);
            if (cancel_requested_.load() || goal_handle->is_canceling() || shutting_down_.load())
              continue;
            ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.linear_move(&next, MoveMode::ABS, FALSE, goal->speed,
              goal->acceleration, 0.0, nullptr, goal->orientation_speed,
              goal->orientation_acceleration));
          }
          if (ret) {abort_motion(); fail(ret, "保持周期LIN下发失败"); return;}
          if (cycle.holding())
            RCLCPP_INFO(node_->get_logger(),
              "NATIVE PRESS HOLD END: request=%s uuid=%s cycle=%zu actual=%.6f steady_ns=%lld",
              goal->request_id.c_str(), rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(),
              (cycle.submitted_commands() + 1U) / 2U, held,
              static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()));
          // The SDK succeeded. Commit only that acknowledged command; failed
          // delivery/cancellation above cannot move the value context ahead.
          const bool committed = cycle.submitted_commands() % 2U == 1U ?
            cycle.record_return_submitted(checked_at) : cycle.record_next_target_submitted();
          if (!committed) {abort_motion(); fail(-2, "LIN周期提交状态不一致"); return;}
          previous_pose.reset(); stopped_since.reset();
          last_progress = std::chrono::steady_clock::now();
          std::this_thread::sleep_for(period);
          continue;
        }
      }
    }

    // Keep a small look-ahead queue. Every command uses tol=0: exact reversal
    // points are retained; only the host's per-segment Action/readiness waits go away.
    if (!cycle.hold_cycles() && cycle.submitted_commands() < cycle.total_commands() && !motion.queue_full &&
      motion.queue + motion.active_queue < 4)
    {
      const CartesianPose next = cycle.submitted_commands() % 2U == 0U ? target : expected_endpoint;
      int ret;
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (cancel_requested_.load() || goal_handle->is_canceling() || shutting_down_.load())
          continue;
        if (!goal->force_session_id.empty() &&
          (!force_session_ || !(goal->reference_purpose==goal->REFERENCE_RELEASE ? force_session_->can_release(goal->force_session_id) : force_session_->can_continue(goal->force_session_id))))
          continue;
        ret = JAKA_SDK_CALL(node_->get_logger(), goal->request_id.c_str(), robot_.linear_move(&next, MoveMode::ABS, FALSE, goal->speed,
          goal->acceleration, 0.0, nullptr, goal->orientation_speed,
          goal->orientation_acceleration));
      }
      if (ret != 0)
      {
        abort_motion();
        fail(ret, "LIN队列下发失败，已中止剩余往返");
        return;
      }
      const bool committed = cycle.submitted_commands() % 2U == 1U ?
        cycle.record_return_submitted(now) : cycle.record_next_target_submitted();
      if (!committed) {abort_motion(); fail(-2, "LIN周期提交状态不一致"); return;}
      RCLCPP_INFO(node_->get_logger(),
        "NATIVE LIN QUEUED: request=%s, submitted=%zu/%zu, queue=%d, active_queue=%d",
        goal->request_id.c_str(), cycle.submitted_commands(), cycle.total_commands(),
        motion.queue, motion.active_queue);
      // Do not use a status sampled before this submission to declare completion.
      stopped_since.reset();
      continue;
    }

    const bool final_arrived = motion.inpos && motion.queue == 0 && motion.active_queue == 0 &&
      reference_translation_error <= goal->translation_tolerance &&
      errors.second <= goal->rotation_tolerance;
    if(final_arrived && circle_progress && !circle_progress->complete())
    {
      abort_motion();
      fail(-2,"CIRCLE_PROGRESS_INCOMPLETE: stopped at the start without the complete observed winding; angle_rad="+
        std::to_string(circle_progress->angle_rad()));
      return;
    }
    if (!cycle.hold_cycles() && cycle.submitted_commands() == cycle.total_commands())
      cycle.observe_arrival(final_arrived, now);
    if (cycle.phase() == LinearCyclePhase::Completed && final_arrived)
    {
      result->success = true;
      result->sdk_error_code = 0;
      result->message = "JAKA 原生笛卡尔运动成功";
      RCLCPP_INFO(
        node_->get_logger(),
        "NATIVE CARTESIAN PASS: request=%s, elapsed=%.3f s, translation_error=%.6f mm, rotation_error=%.6f rad",
        goal->request_id.c_str(), elapsed, errors.first, errors.second);
      if (finish()) goal_handle->succeed(terminal_result("succeed"));
      else {
        result->success = false;
        result->sdk_error_code = -2;
        result->message = "reference ended but stop unconfirmed; force lease retained";
        goal_handle->abort(terminal_result("abort"));
      }
      return;
    }
    const bool stopped = (cycle.hold_cycles() || cycle.submitted_commands() == cycle.total_commands()) &&
      motion.inpos && motion.queue == 0 &&
      motion.active_queue == 0;
    if (stopped && !cycle.holding() &&
      (reference_translation_error > goal->translation_tolerance || errors.second > goal->rotation_tolerance))
    {
      if (!stopped_since.has_value()) stopped_since = now;
      if (std::chrono::duration<double>(now - *stopped_since).count() >=
        endpoint_settle_timeout_)
      {
        fail(
          0, "原生笛卡尔运动已停止但终点未进入容差: translation_error=" +
          std::to_string(errors.first) + " mm, rotation_error=" +
          std::to_string(errors.second) + " rad");
        return;
      }
    }
    else
    {
      stopped_since.reset();
    }

    const double no_progress =
      std::chrono::duration<double>(now - last_progress).count();
    if (!cycle.holding() && !stopped && no_progress >= progress_timeout_)
    {
      const int ret = abort_motion();
      fail(
        ret, "原生笛卡尔运动长时间没有实际位姿进展: no_progress=" +
        std::to_string(no_progress) + " s");
      return;
    }
    if (!reference_timeout_reported && elapsed >= goal->timeout)
    {
      reference_timeout_reported = true;
      RCLCPP_WARN(
        node_->get_logger(),
        "NATIVE CARTESIAN REFERENCE TIME EXCEEDED: request=%s, elapsed=%.3f s, reference=%.3f s; robot healthy and moving, continue monitoring",
        goal->request_id.c_str(), elapsed, goal->timeout);
    }
    if (now >= next_status_log)
    {
      RCLCPP_INFO(
        node_->get_logger(),
        "NATIVE CARTESIAN PROGRESS: request=%s, elapsed=%.3f s, translation_error=%.6f mm, rotation_error=%.6f rad, no_progress=%.3f s, inpos=%d, queue=%d, active_queue=%d",
        goal->request_id.c_str(), elapsed, errors.first, errors.second,
        no_progress, motion.inpos, motion.queue, motion.active_queue);
      next_status_log = now +
        std::chrono::duration<double>(status_log_period_);
    }
    std::this_thread::sleep_for(period);
  }
  abort_motion();
  fail(0, "原生笛卡尔运动因 ROS 关闭而终止");
}

}  // namespace jaka_driver
