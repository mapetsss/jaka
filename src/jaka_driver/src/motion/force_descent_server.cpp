#include "jaka_driver/force_descent_server.hpp"
#include "jaka_driver/force_descent_runner.hpp"
#include "jaka_driver/native_force_control_server.hpp"
#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/stop_control.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <optional>

namespace jaka_driver
{
namespace
{
constexpr double reference_period_s=.008; // SDK servo_p step_num=1, documented 8 ms.
constexpr double feedback_age_s=.15; // existing fixed-phantom observation policy
constexpr double stop_settle_s=2.; // existing native endpoint settling deadline
class DriverIO final:public ForceDescentIO
{
public:
  DriverIO(ForceDescentResources &c,std::function<bool()> canceled,bool force_cleanup=false):c_(c),canceled_(std::move(canceled)),servo_debt_(force_cleanup){}
  ForceDescentObservation observe() override
  {
    // Wait before sampling, never between a force observation and its reference.
    // Count SDK call time within the period; never add a second full wait to
    // a blocking call. A late cycle still gets only one SDK 8 ms reference.
    if(next_observation_at_!=std::chrono::steady_clock::time_point{})
      std::this_thread::sleep_until(next_observation_at_);
    std::lock_guard<std::mutex> lock(c_.session_mutex);
    ForceDescentObservation o;
    if(!c_.sdk_logged_in.load() || c_.control_owner.load()!=ControlOwner::kForceDescent)
      return invalid(o,"SDK_OR_OWNERSHIP_UNAVAILABLE");
    BOOL servo=FALSE;
    unresolved_mode_=true; // an exception or failed read leaves mode unknown
    if(sdk_compat::is_in_servomove(c_.robot,&servo) || (servo!=TRUE && servo!=FALSE))
    {unresolved_mode_=true;return invalid(o,"SERVO_MODE_UNKNOWN");}
    if(bool(servo)!=servo_debt_)
    {unresolved_mode_=true;return invalid(o,"UNEXPECTED_SERVO_MODE");}
    unresolved_mode_=false;
    const auto r=c_.native_force_server->position_observation_locked();const auto &b=r.read_batch;
    const auto now=massage_msgs::host_clock::monotonic_ns();
    if(!r.success || !b.valid || !b.mode_valid || b.force_enabled || !b.session_id.empty() ||
      !b.tool_valid || !b.joints_valid || b.user_frame_id!=0 || b.torque_reference!=1 ||
      !b.robot_state_valid || !b.robot_powered || !b.robot_enabled || !b.robot_motion_allowed)
      return invalid(o,"POSITION_FORCE_STATE_INVALID");
    if(!b.sensor_health_available)return invalid(o,"SENSOR_HEALTH_UNKNOWN: ft_healthy_status_codes has no verified policy");
    if(!b.sensor_healthy || b.sensor_error_code)return invalid(o,"SENSOR_FAULT: "+b.sensor_health_reason);
    if(b.host_id!=massage_msgs::host_clock::host_id() || b.boot_id!=massage_msgs::host_clock::boot_id() ||
      b.reader_instance_id.empty() || b.feedback_source!="state_sdk" || !b.batch_id ||
      b.start_monotonic_ns<=0 || b.end_monotonic_ns<b.start_monotonic_ns || b.end_monotonic_ns>now ||
      now-b.start_monotonic_ns>int64_t(feedback_age_s*1e9) ||
      (last_end_ && b.start_monotonic_ns-last_end_>int64_t(feedback_age_s*1e9)))
      return invalid(o,"FEEDBACK_AGE_OR_GAP_EXCEEDED");
    const std::array<double,6> bound{5,5,13,1,1,1}; // retained candidate, not a physical rating
    for(std::size_t i=0;i<6;++i)
      if(!std::isfinite(r.world_wrench[i]) || std::abs(r.world_wrench[i])>bound[i] ||
        !std::isfinite(b.tcp_raw_mm_rad[i]) || !std::isfinite(b.joint_position_rad[i]) ||
        !std::isfinite(b.tool_tcp_mm_rad[i]))return invalid(o,"WRENCH_OR_POSE_BOUND_EXCEEDED");
    if(bound_ && (b.tool_id!=binding_.tool_id || b.user_frame_id!=binding_.user_frame_id ||
      b.tool_tcp_mm_rad!=binding_.tool_tcp_mm_rad || b.force_frame!=binding_.force_frame ||
      b.torque_reference!=binding_.torque_reference || b.reader_instance_id!=binding_.reader_instance_id))
      return invalid(o,"TOOL_FRAME_OR_READER_CHANGED");
    // Check every measured frame, including target crossing and the final
    // stopped pose, even when there will be no subsequent movement dispatch.
    if(bound_)
    {
      if(std::hypot(b.tcp_raw_mm_rad[0]-binding_.tcp_raw_mm_rad[0],
          b.tcp_raw_mm_rad[1]-binding_.tcp_raw_mm_rad[1])>.5)
        return invalid(o,"LATERAL_DRIFT_EXCEEDED");
      for(std::size_t i=3;i<6;++i)
        if(std::abs(std::remainder(b.tcp_raw_mm_rad[i]-binding_.tcp_raw_mm_rad[i],2*M_PI))>.01)
          return invalid(o,"ORIENTATION_CHANGED");
    }
    if(!bound_){binding_=b;bound_=true;}
    last_batch_=b;last_end_=b.end_monotonic_ns;
    o.valid=true;o.idle=b.robot_idle;o.force_n=r.world_wrench[2];o.pose_mm_rad=b.tcp_raw_mm_rad;
    o.source=b.host_id+"/"+b.boot_id+"/"+b.reader_instance_id;o.sequence=b.batch_id;return o;
  }
  bool move_reference(double velocity,const ForceDescentObservation &origin,
      const ForceDescentObservation &current,std::optional<double> maximum_z_mm) override
  {
    std::lock_guard<std::mutex> lock(c_.session_mutex);
    const auto fail=[&](const std::string &s){last_error=s;return false;};
    if(canceled_() || !c_.sdk_logged_in.load() || c_.control_owner.load()!=ControlOwner::kForceDescent)
      return fail("CANCELED_OR_OWNER_CHANGED_BEFORE_DISPATCH");
    if(std::hypot(current.pose_mm_rad[0]-origin.pose_mm_rad[0],current.pose_mm_rad[1]-origin.pose_mm_rad[1])>.5)
      return fail("LATERAL_DRIFT_EXCEEDED");
    for(std::size_t i=3;i<6;++i)
      if(std::abs(std::remainder(current.pose_mm_rad[i]-origin.pose_mm_rad[i],2*M_PI))>.01)
        return fail("ORIENTATION_CHANGED");
    double linear=0,angular=0,rapid=0;
    if(c_.robot.get_approach_speed_limit(&linear,&angular) || c_.robot.get_rapidrate(&rapid) ||
      !std::isfinite(linear) || linear<=0 || !std::isfinite(rapid) || rapid<=0 || rapid>1)
      return fail("CONTROLLER_CAPABILITY_UNAVAILABLE");
    if(std::abs(velocity)>linear)return fail("CONTROLLER_APPROACH_SPEED_LIMIT: requested="+
      std::to_string(std::abs(velocity))+" available="+std::to_string(linear)+" mm/s");
    const double acceleration=c_.node->get_parameter("device_cartesian_max_acceleration_mm_s2").as_double();
    if(!std::isfinite(acceleration) || acceleration<=0)return fail("INVALID_EXISTING_ACCELERATION_BOUND");
    double command_velocity=std::clamp(velocity,previous_velocity_-acceleration*reference_period_s,
      previous_velocity_+acceleration*reference_period_s);
    CartesianPose target{};target.tran.x=origin.pose_mm_rad[0];target.tran.y=origin.pose_mm_rad[1];
    // Absolute references advance from the last accepted reference. A delayed
    // TCP sample must not turn a downward deceleration into an upward target.
    const double from_z=reference_z_.value_or(current.pose_mm_rad[2]);
    const double lateral_gap_mm = std::hypot(target.tran.x - current.pose_mm_rad[0],
                                             target.tran.y - current.pose_mm_rad[1]);
    const double maximum_step_mm = linear * reference_period_s;
    const double direction = std::copysign(1.0, velocity);
    const double reference_lead_mm = direction * (from_z - current.pose_mm_rad[2]);
    const auto speed_failure = [&]
    {
      return fail("CARTESIAN_REFERENCE_SPEED_EXCEEDED: lateral_gap_mm=" +
          std::to_string(lateral_gap_mm) + " reference_lead_mm=" +
          std::to_string(reference_lead_mm) + " requested_velocity_mm_s=" +
          std::to_string(velocity) + " controller_limit_mm_s=" + std::to_string(linear));
    };
    if (lateral_gap_mm > maximum_step_mm)
      return speed_failure();
    const double maximum_z_step_mm = std::sqrt(std::max(
        0.0, maximum_step_mm * maximum_step_mm - lateral_gap_mm * lateral_gap_mm));
    const double remaining_mm = maximum_z_step_mm - reference_lead_mm;
    if (remaining_mm < 0.0)
      return speed_failure();
    // Reserve room to decelerate before the measured TCP-to-reference speed
    // bound is reached, even if the TCP stops following. Solve
    // v*dt + v*v/(2*a) <= remaining. Tracking lag slows reference progression;
    // it must never increase the speed bound or reverse an accepted reference.
    const double acceleration_step = acceleration * reference_period_s;
    const double tracking_speed_mm_s = 2.0 * acceleration * remaining_mm /
        (std::sqrt(acceleration_step * acceleration_step +
                   2.0 * acceleration * remaining_mm) + acceleration_step);
    if (std::abs(command_velocity) > tracking_speed_mm_s)
    {
      command_velocity = direction * tracking_speed_mm_s;
      RCLCPP_WARN_THROTTLE(c_.node->get_logger(), *c_.node->get_clock(), 1000,
          "FORCE_DESCENT_REFERENCE_LIMITED: requested_mm_s=%.6f reference_mm_s=%.6f "
          "reference_lead_mm=%.6f controller_limit_mm_s=%.6f",
          velocity, command_velocity, reference_lead_mm, linear);
    }
    target.tran.z=from_z+command_velocity*reference_period_s;
    if(maximum_z_mm)
    {
      if(!std::isfinite(*maximum_z_mm) || velocity<=0 || *maximum_z_mm<from_z)
        return fail("INVALID_RETREAT_ENDPOINT");
      target.tran.z=std::min(target.tran.z,*maximum_z_mm);
      command_velocity=(target.tran.z-from_z)/reference_period_s;
    }
    target.rpy.rx=origin.pose_mm_rad[3];target.rpy.ry=origin.pose_mm_rad[4];target.rpy.rz=origin.pose_mm_rad[5];
    const std::array<double,3> delta{target.tran.x-current.pose_mm_rad[0],target.tran.y-current.pose_mm_rad[1],target.tran.z-current.pose_mm_rad[2]};
    if(std::hypot(std::hypot(delta[0],delta[1]),delta[2])/reference_period_s>linear+1e-9)
      return speed_failure();
    tf2::Quaternion from,to;from.setRPY(current.pose_mm_rad[3],current.pose_mm_rad[4],current.pose_mm_rad[5]);
    to.setRPY(target.rpy.rx,target.rpy.ry,target.rpy.rz);
    const double turn=from.angleShortestPath(to)/reference_period_s;
    if(!std::isfinite(angular) || angular<0 || turn>angular+1e-9)
      return fail("CARTESIAN_REFERENCE_ANGULAR_SPEED_EXCEEDED");
    // Acceleration belongs to the generated reference sequence. The measured
    // TCP-to-target delta above also includes tracking lag; differentiating it
    // as another 8 ms reference would count that lag as extra acceleration.
    // XY is frozen between accepted references. At first dispatch (including
    // after a confirmed stop), retain any measured XY correction in the check.
    const std::array<double,3> reference_velocity{
      reference_z_ ? 0.0 : delta[0]/reference_period_s,
      reference_z_ ? 0.0 : delta[1]/reference_period_s,command_velocity};
    const double reference_acceleration=std::hypot(std::hypot(
      reference_velocity[0]-previous_xyz_velocity_[0],reference_velocity[1]-previous_xyz_velocity_[1]),
      reference_velocity[2]-previous_xyz_velocity_[2])/reference_period_s;
    if(reference_acceleration>acceleration+1e-9)
      return fail("CARTESIAN_REFERENCE_ACCELERATION_EXCEEDED: reference_acceleration_mm_s2="+
        std::to_string(reference_acceleration)+" configured_bound_mm_s2="+std::to_string(acceleration)+
        " measured_target_gap_mm="+std::to_string(std::hypot(std::hypot(delta[0],delta[1]),delta[2])));
    JointValue joints{},solution{};
    for(std::size_t i=0;i<6;++i)joints.jVal[i]=last_batch_.joint_position_rad[i];
    const int ik=c_.robot.kine_inverse(&joints,&target,&solution);
    if(ik)return fail("SDK_IK_FAILED="+std::to_string(ik));
    // The real model's existing joint velocity bound is 3.14 rad/s, not 1.57.
    for(std::size_t i=0;i<6;++i)
      if(!std::isfinite(solution.jVal[i]) || std::abs(solution.jVal[i]-joints.jVal[i])>3.14*reference_period_s)
        return fail("JOINT_REFERENCE_SPEED_EXCEEDED: joint="+std::to_string(i+1));
    if(!servo_debt_)
    {
      servo_debt_=true; // failed/throwing enable may already have reached controller
      const int enabled=sdk_compat::servo_move_enable(c_.robot,TRUE);
      if(enabled)return fail("SERVO_ENABLE_FAILED="+std::to_string(enabled));
    }
    if(canceled_() || massage_msgs::host_clock::monotonic_ns()-last_batch_.start_monotonic_ns>int64_t(feedback_age_s*1e9))
      return fail("FORCE_SAMPLE_EXPIRED_BEFORE_SERVO_REFERENCE");
    const auto dispatched_at=std::chrono::steady_clock::now();
    const int ret=sdk_compat::servo_p(c_.robot,&target,MoveMode::ABS,1);
    if(ret)return fail("SERVO_REFERENCE_FAILED="+std::to_string(ret));
    reference_z_=target.tran.z;
    next_observation_at_=dispatched_at+
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(reference_period_s));
    previous_velocity_=command_velocity;previous_xyz_velocity_=reference_velocity;
    // Never multiply by host lateness: each reference describes one SDK 8 ms step.
    return true;
  }
  bool stop() override
  {
    const auto started=std::chrono::steady_clock::now();bool commands_ok=true;
    {
      std::lock_guard<std::mutex> lock(c_.session_mutex);
      if(c_.control_owner.load()!=ControlOwner::kForceDescent || !c_.sdk_logged_in.load())return false;
      if(servo_debt_)
      {
        int abort=-1,off=-1;
        try{abort=c_.robot.motion_abort();}catch(...){last_error="ABORT_EXCEPTION";}
        try{off=sdk_compat::servo_move_enable(c_.robot,FALSE);}catch(...){last_error+="; SERVO_OFF_EXCEPTION";}
        commands_ok=!abort && !off;
      }
    }
    do
    {
      {
        std::lock_guard<std::mutex> lock(c_.session_mutex);
        if(c_.control_owner.load()!=ControlOwner::kForceDescent || !c_.sdk_logged_in.load())return false;
        BOOL servo=TRUE;
        int mode=-1;StopControlResult stopped;
        try{mode=sdk_compat::is_in_servomove(c_.robot,&servo);}catch(...){}
        try{stopped=read_stopped_locked(c_.robot);}catch(...){}
        if(commands_ok && !mode && !servo && stopped.confirmed)
        {servo_debt_=false;unresolved_mode_=false;previous_velocity_=0;previous_xyz_velocity_={};
          reference_z_.reset();next_observation_at_={};return true;}
      }
      std::this_thread::sleep_for(std::chrono::duration<double>(reference_period_s));
    }while(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()<stop_settle_s);
    last_error="STOP_UNCONFIRMED: abort/servo-off/mode/actual idle evidence incomplete";return false;
  }
  bool unresolved_mode()const{return unresolved_mode_;}
  const massage_msgs::msg::FeedbackReadBatch & initial_batch()const{return binding_;}
  const massage_msgs::msg::FeedbackReadBatch & actual_batch()const{return last_batch_;}
  std::string last_error;
private:
  static ForceDescentObservation invalid(ForceDescentObservation o,const std::string &reason)
  {o.error=reason;return o;}
  ForceDescentResources &c_;std::function<bool()> canceled_;
  bool bound_{false},servo_debt_{false},unresolved_mode_{false};std::array<double,3> previous_xyz_velocity_{};double previous_velocity_{0};int64_t last_end_{0};
  std::optional<double> reference_z_;
  std::chrono::steady_clock::time_point next_observation_at_{};
  massage_msgs::msg::FeedbackReadBatch binding_,last_batch_;
};
}
ForceDescentServer::ForceDescentServer(ForceDescentResources c):context_(std::move(c))
{
  server_=rclcpp_action::create_server<Action>(context_.node,"/jaka_driver/descend_to_force",
    [this](const auto &,std::shared_ptr<const Action::Goal> g){
      std::lock_guard<std::mutex> recovery(recovery_mutex_);
      if(!std::isfinite(g->target_force_n) || g->target_force_n<=0 || g->target_force_n>=13 ||
        closing_ || blocked_)return rclcpp_action::GoalResponse::REJECT;
      bool expected=false;if(!active_.compare_exchange_strong(expected,true))return rclcpp_action::GoalResponse::REJECT;
      std::lock_guard<std::mutex> lock(context_.session_mutex);
      if(!context_.sdk_logged_in.load() || !try_acquire_control(context_.control_owner,ControlOwner::kForceDescent))
      {active_=false;return rclcpp_action::GoalResponse::REJECT;}
      cancel_=false;return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [this](std::shared_ptr<Handle>){cancel_=true;return rclcpp_action::CancelResponse::ACCEPT;},
    [this](std::shared_ptr<Handle> h){
      if(worker_.joinable())worker_.join();
      try{worker_=std::thread([this,h]{try{execute(h);}catch(const std::exception &e){blocked_=true;active_=false;RCLCPP_ERROR(context_.node->get_logger(),"FORCE_DESCENT_TERMINAL_EXCEPTION: %s; ownership retained",e.what());}});}
      catch(const std::exception &e){auto r=std::make_shared<Action::Result>();r->error_code="WORKER_START_FAILED";r->message=e.what();
        release_control(context_.control_owner,ControlOwner::kForceDescent);active_=false;h->abort(r);}
    });
}
ForceDescentServer::~ForceDescentServer()
{closing_=true;cancel_=true;if(worker_.joinable())worker_.join();if(blocked_)request_stop();}
int ForceDescentServer::request_stop()
{
  std::lock_guard<std::mutex> recovery(recovery_mutex_);
  cancel_=true;
  if(active_)return 0; // queued cancellation: action result supplies stop evidence
  if(context_.control_owner.load()!=ControlOwner::kForceDescent)return -1;
  DriverIO io(context_,[]{return true;},true);
  if(!io.stop())return -1;
  release_control(context_.control_owner,ControlOwner::kForceDescent);blocked_=false;return 0;
}
void ForceDescentServer::execute(std::shared_ptr<Handle> handle)
{
  DriverIO io(context_,[this]{return cancel_.load() || closing_.load() || !rclcpp::ok();});
  ForceDescentRunner runner(io);
  std::optional<double> progress_origin_z;
  const auto r=runner.run(handle->get_goal()->target_force_n,
    [this]{return cancel_.load() || closing_.load() || !rclcpp::ok();},
    [handle,&progress_origin_z](double velocity,const ForceDescentObservation &o){auto p=std::make_shared<Action::Feedback>();
      p->phase=velocity<0?"DESCENDING":velocity>0?"CORRECTING_OVERFORCE":"STOPPING";
      if(!progress_origin_z)progress_origin_z=o.pose_mm_rad[2];
      p->force_n=o.force_n;p->speed_mm_s=std::abs(velocity);p->travel_mm=std::abs(o.pose_mm_rad[2]-*progress_origin_z);handle->publish_feedback(p);});
  auto result=std::make_shared<Action::Result>();result->success=r.success;result->error_code=r.error_code;
  result->message=io.last_error.empty()?r.message:r.message+": "+io.last_error;
  result->target_reached=r.target_reached;result->stop_confirmed=r.stop_confirmed;
  result->recovery_required=r.recovery_required || io.unresolved_mode();result->actual_pose_valid=r.actual_pose_valid;
  result->initial_pose_valid=r.initial_pose_valid;
  result->initial_force_n=r.initial_force_n;result->observed_force_n=r.observed_force_n;
  result->peak_force_n=r.peak_force_n;result->travel_mm=r.travel_mm;result->elapsed_s=r.elapsed_s;
  const auto measured_pose=[](const std::array<double,6> &value,
      const massage_msgs::msg::FeedbackReadBatch &batch)
  {
    geometry_msgs::msg::PoseStamped measured;
    measured.header.frame_id="world";
    measured.header.stamp=rclcpp::Time(batch.start_unix_ns,RCL_SYSTEM_TIME);
    auto &p=measured.pose;p.position.x=value[0]*.001;p.position.y=value[1]*.001;p.position.z=value[2]*.001;
    tf2::Quaternion q;q.setRPY(value[3],value[4],value[5]);
    p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();p.orientation.w=q.w();
    return measured;
  };
  if(r.initial_pose_valid)
  {
    const auto &b=io.initial_batch();
    result->initial_pose=measured_pose(r.initial_pose_mm_rad,b);
    result->observation_source=b.host_id+"/"+b.boot_id+"/"+b.reader_instance_id;
    result->initial_batch_id=b.batch_id;result->tool_id=b.tool_id;result->user_frame_id=b.user_frame_id;
    result->tool_tcp_mm_rad=b.tool_tcp_mm_rad;result->force_frame=b.force_frame;result->torque_reference=b.torque_reference;
  }
  // A rejected final read never inherits the last successful batch or pose.
  if(r.actual_pose_valid)
  {
    const auto &b=io.actual_batch();
    result->actual_pose=measured_pose(r.pose_mm_rad,b);result->actual_batch_id=b.batch_id;
  }
  if(result->recovery_required)blocked_=true;
  else release_control(context_.control_owner,ControlOwner::kForceDescent);
  if(handle->is_canceling())handle->canceled(result);else if(r.success)handle->succeed(result);else handle->abort(result);
  active_=false;
}
}
