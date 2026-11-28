#include "massage_task/real_technique_position_backend.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>

namespace massage_task::realtech
{
namespace
{
using namespace massage_motion;
double distance(const Vec3 &a,const Vec3 &b)
{return std::hypot(std::hypot(a[0]-b[0],a[1]-b[1]),a[2]-b[2]);}
Vec3 position(const FlowObservation &o)
{return {o.tcp->pose.position.x,o.tcp->pose.position.y,o.tcp->pose.position.z};}
geometry_msgs::msg::PoseStamped at(const FlowObservation &origin,const Vec3 &x)
{
  auto p=*origin.tcp;p.pose.position.x=x[0];p.pose.position.y=x[1];p.pose.position.z=x[2];return p;
}
bool positive(double x){return std::isfinite(x) && x>0;}
double rotation_distance(const FlowObservation &a,const FlowObservation &b)
{
  const auto &q=a.tcp->pose.orientation,&r=b.tcp->pose.orientation;
  const double dot=std::abs(q.x*r.x+q.y*r.y+q.z*r.z+q.w*r.w);
  return 2*std::acos(std::min(1.,dot));
}
double endpoint_tolerance(double length,double existing)
{
  if(length==0)return existing;
  const double tolerance=std::min(existing,std::nextafter(length/2,0.));
  if(!positive(tolerance))
    throw ContractError("POSITION_RESOLUTION_INVALID","nonzero LIN displacement cannot be geometrically distinguished");
  return tolerance;
}
bool same_identity(const FlowObservation &a,const FlowObservation &b)
{
  return a.source==b.source && a.tool_id==b.tool_id && a.user_frame_id==b.user_frame_id &&
    a.tool_tcp_mm_rad==b.tool_tcp_mm_rad && a.force_frame==b.force_frame &&
    a.torque_reference==b.torque_reference;
}
bool joint_start_matches(const std::vector<std::string> &names,const std::vector<double> &positions,
  const sensor_msgs::msg::JointState &actual)
{
  if(names.empty() || names.size()!=positions.size() || actual.name.size()!=actual.position.size())return false;
  for(std::size_t i=0;i<names.size();++i)
  {
    if(names[i].empty() || !std::isfinite(positions[i]) || std::count(names.begin(),names.end(),names[i])!=1 ||
      std::count(actual.name.begin(),actual.name.end(),names[i])!=1)return false;
    const auto found=std::find(actual.name.begin(),actual.name.end(),names[i]);
    const double value=actual.position[std::distance(actual.name.begin(),found)];
    if(!std::isfinite(value) || std::abs(value-positions[i])>MotionFlowConfig{}.joint_tolerance_rad)return false;
  }
  return true;
}
}
PositionBackend::PositionBackend(std::shared_ptr<IMotionPlanner> planner,
    std::shared_ptr<IContactMotionExecutor> motion,Observe observe,PositionBackendConfig config)
  :planner_(std::move(planner)),motion_(std::move(motion)),observe_(std::move(observe)),config_(std::move(config))
{
  if(!planner_ || !motion_ || !observe_ || !positive(config_.maximum_feedback_age_s) ||
    !positive(config_.translation_tolerance_m) || !positive(config_.rotation_tolerance_rad) ||
    !positive(config_.planning_timeout_s) || !positive(config_.execution_margin_s))
    throw std::invalid_argument("position backend needs existing valid control/feedback configuration");
}
void PositionBackend::adopt_preparation(PreparedPositionContext context)
{std::lock_guard<std::mutex> lock(preparation_mutex_);prepared_=std::move(context);}
void PositionBackend::clear_preparation()
{
  std::lock_guard<std::mutex> lock(preparation_mutex_);
  prepared_.reset();active_preparation_.reset();depth_active_=false;
}
void PositionBackend::set_push_reset(std::function<Receipt(const Plan &,Cancel)> reset)
{std::lock_guard<std::mutex> lock(preparation_mutex_);push_reset_=std::move(reset);}
bool PositionBackend::has_push_reset() const
{std::lock_guard<std::mutex> lock(preparation_mutex_);return bool(push_reset_);}
Receipt PositionBackend::reset_push(const Plan &plan,Cancel canceled)
{
  std::function<Receipt(const Plan &,Cancel)> reset;
  {std::lock_guard<std::mutex> lock(preparation_mutex_);reset=push_reset_;}
  if(!reset){Receipt r;r.message="external push return module missing";return r;}
  return reset(plan,std::move(canceled));
}
FlowObservation PositionBackend::read(bool require_idle)
{
  // A failed next read must never leave the previous success marked current.
  actual_.valid=false;actual_.tcp.reset();
  auto o = observe_();
  validate_observation(o, require_idle, true);
  if(depth_active_)validate_binding(o);
  last_sequence_=o.sequence;actual_=o;return o;
}
void PositionBackend::validate_observation(const FlowObservation &o, bool require_idle,
                                           bool check_task_context) const
{
  const auto now = std::chrono::steady_clock::now();
  const double age = std::chrono::duration<double>(now - o.sampled_at).count();
  const auto previous_sequence = check_task_context ? last_sequence_ : 0U;
  if(!o.valid || !o.powered || !o.enabled || !o.motion_allowed || !o.mode_valid ||
    !o.force_disabled || o.recovery_required || !o.tool_valid || !o.tcp ||
    o.tcp->header.frame_id!="world" || o.user_frame_id!=0 || o.source.empty() ||
    o.sequence<=previous_sequence || age<0 || age>config_.maximum_feedback_age_s ||
    (require_idle && !o.idle))
  {
    std::ostringstream detail;
    detail << "fresh same-batch position/tool, enabled position mode and no unresolved owner required"
           << "; valid=" << o.valid << " powered=" << o.powered << " enabled=" << o.enabled
           << " motion_allowed=" << o.motion_allowed << " idle=" << o.idle
           << " mode_valid=" << o.mode_valid << " force_disabled=" << o.force_disabled
           << " recovery_required=" << o.recovery_required << " tool_valid=" << o.tool_valid
           << " tool_id=" << o.tool_id << " user_frame_id=" << o.user_frame_id
           << " tcp_frame=" << (o.tcp ? o.tcp->header.frame_id : "missing")
           << " source=" << o.source << " sequence=" << o.sequence
           << " previous_sequence=" << previous_sequence
           << " age_s=" << age << " maximum_age_s=" << config_.maximum_feedback_age_s;
    if (!o.diagnostic.empty())
      detail << "; " << o.diagnostic;
    throw ContractError("POSITION_FEEDBACK_INVALID", detail.str());
  }
  if(check_task_context && !origin_.source.empty() && !same_identity(o,origin_))
    throw ContractError("POSITION_CONTEXT_CHANGED","driver source, tool or user frame changed");
  const auto &q=o.tcp->pose.orientation;
  const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  const auto x=position(o);
  if(!std::all_of(x.begin(),x.end(),[](double v){return std::isfinite(v);}) ||
    !std::isfinite(norm) || std::abs(norm-1)>1e-6)
    throw ContractError("POSITION_FEEDBACK_INVALID","invalid measured pose");
  if(!config_.model_context_check)
    throw ContractError("MODEL_CONTEXT_MISSING","robot model/controller TCP validation is required");
  const auto model_error=config_.model_context_check(o);
  if(!model_error.empty())throw ContractError("MODEL_CONTEXT_INVALID",model_error);
}
FlowResult PositionBackend::readiness() const
{
  FlowResult result;
  result.error = FlowError::kPrecondition;
  try
  {
    if (!config_.base_frame_confirmed)
      throw ContractError("BASE_FRAME_UNCONFIRMED",
                          "robot base XY/world mapping requires existing calibration evidence");
    const auto observation = observe_();
    validate_observation(observation, true, false);
    result.actual = observation;
    result.success = true;
    result.error = FlowError::kNone;
    result.message = "fresh position feedback and model context ready";
  }
  catch (const std::exception &e)
  {
    result.message = e.what();
  }
  return result;
}
void PositionBackend::validate_binding(const FlowObservation &o) const
{
  if(!active_preparation_ || !active_preparation_->ownership_valid ||
    active_preparation_->control_identity.empty() || active_preparation_->observation_source!=o.source ||
    active_preparation_->tool_id!=o.tool_id || active_preparation_->user_frame_id!=o.user_frame_id ||
    active_preparation_->tool_tcp_mm_rad!=o.tool_tcp_mm_rad || !active_preparation_->ownership_valid(o))
    throw ContractError("PREPARATION_CONTEXT_MISMATCH","measured depth and live external ownership must match current source/tool/frame");
}
Context PositionBackend::context()
{
  depth_active_=false;FlowObservation empty;origin_=empty;last_sequence_=0;compiled_.clear();
  if(!config_.base_frame_confirmed)
    throw ContractError("BASE_FRAME_UNCONFIRMED","robot base XY/world mapping requires existing calibration evidence");
  origin_=read(true);
  Context c;c.origin_m=position(origin_);c.translation_tolerance_m=config_.translation_tolerance_m;
  c.maximum_points=config_.maximum_points;
  {std::lock_guard<std::mutex> lock(preparation_mutex_);active_preparation_=prepared_;}
  if(active_preparation_)c.depth=active_preparation_->depth;
  return c;
}
std::string PositionBackend::preflight(Plan &plan,const Context &c,Cancel canceled)
{
  const auto effective_limits = limits();
  press_return_overhead_s_ = 0.0;
  depth_active_=plan.technique!=Technique::Push;
  if(depth_active_)validate_binding(origin_);
  if(motion_->execution_responsibility()!=ExecutionResponsibility::None)return "previous position motion responsibility pending";
  auto start=origin_.state;
  const auto refs=references(plan,c);
  double minimum_time=0;
  Vec3 previous_endpoint=plan.origin_m;
  std::size_t planning_sequence=0;
  const auto check=[&](MotionTarget target,MotionType kind) {
    if(canceled && canceled())throw ContractError("CANCELED","during whole-path planning");
    MotionRequest request;request.request_id="real-module/"+std::to_string(origin_.sequence)+"/"+std::to_string(planning_sequence++);
    request.motion_type=kind;request.target=std::move(target);request.start_state=start;
    request.velocity_scale=1;request.acceleration_scale=1;request.planning_timeout=config_.planning_timeout_s;
    request.avoid_collisions=true;
    auto checked=planner_->plan(request);
    if(canceled && canceled())throw ContractError("CANCELED","after planning; no movement submitted");
    const auto &trajectory=checked.trajectory.joint_trajectory;
    if(!checked.success || trajectory.points.empty() || trajectory.joint_names.empty())
      throw ContractError("POSITION_PLANNING_FAILED",checked.message);
    const auto &last=trajectory.points.back();
    const double duration=last.time_from_start.sec+last.time_from_start.nanosec*1e-9;
    if(!positive(duration) || last.positions.size()!=trajectory.joint_names.size())
      throw ContractError("POSITION_PLANNING_FAILED","planner returned invalid checked trajectory/timing");
    start.joint_state.name=trajectory.joint_names;start.joint_state.position=last.positions;start.is_diff=false;
    return checked;
  };
  const auto append=[&](StageKind stage,PlanResult checked,MotionTarget target,MotionType kind,const Vec3 &endpoint) {
    const auto &last=checked.trajectory.joint_trajectory.points.back().time_from_start;
    minimum_time+=last.sec+last.nanosec*1e-9;
    PlannedMotionSegment segment;segment.request_id="real-module/"+std::to_string(origin_.sequence)+"/execution/"+std::to_string(compiled_.size());segment.motion_type=kind;
    segment.target=std::move(target);segment.trajectory=checked.trajectory;segment.velocity_scale=1;segment.acceleration_scale=1;
    segment.planner_id=checked.planner_id;segment.allow_motion_time_scaling=true;
    segment.cartesian_path_length_m=kind==MotionType::kCirc ?
      2*3.14159265358979323846*plan.radius_m:distance(previous_endpoint,endpoint);
    if(kind==MotionType::kLin)
      segment.translation_tolerance_m=endpoint_tolerance(segment.cartesian_path_length_m,config_.translation_tolerance_m);
    checked.execution_segments={segment};
    compiled_.push_back({stage,std::move(checked),endpoint});
    previous_endpoint=endpoint;
  };
  for(const auto &stage:plan.stages)
  {
    if(stage.kind==StageKind::Outer)
    {
      constexpr double pi=3.14159265358979323846;
      auto mid=plan.origin_m,goal=plan.origin_m;
      mid[0]+=plan.radius_m*std::cos(-2*pi/3);mid[1]+=plan.radius_m*std::sin(-2*pi/3);
      goal[0]+=plan.radius_m*std::cos(-4*pi/3);goal[1]+=plan.radius_m*std::sin(-4*pi/3);
      CircularTarget circle{at(origin_,mid),at(origin_,goal),1U};
      // CircPlanner rejects count>0 because a defining arc cannot stand in for
      // full-circle collision/joint checks. Check three clockwise 120deg arcs,
      // chaining their actual planned joint endpoints, before any submission.
      PlanResult full;
      std::int64_t offset_ns=0;
      std::vector<double> raw_checkpoints_s;
      for(int arc=0;arc<3;++arc)
      {
        auto middle=plan.origin_m,end=plan.origin_m;
        const double a=-2*pi*(arc+.5)/3,b=-2*pi*(arc+1)/3;
        middle[0]+=plan.radius_m*std::cos(a);middle[1]+=plan.radius_m*std::sin(a);
        end[0]+=plan.radius_m*std::cos(b);end[1]+=plan.radius_m*std::sin(b);
        auto part=check(CircularTarget{at(origin_,middle),at(origin_,end),0U},MotionType::kCirc);
        const auto &trajectory=part.trajectory.joint_trajectory;
        if(arc==0)full=part;
        else
        {
          auto &joined=full.trajectory.joint_trajectory;
          if(joined.joint_names!=trajectory.joint_names ||
             joined.points.back().positions.size()!=trajectory.points.front().positions.size())
            throw ContractError("POSITION_PLANNING_FAILED","full-circle arc joint identity mismatch");
          for(std::size_t j=0;j<joined.joint_names.size();++j)
            if(std::abs(joined.points.back().positions[j]-trajectory.points.front().positions[j])>1e-9)
              throw ContractError("POSITION_PLANNING_FAILED","full-circle planned arc seam is discontinuous");
          for(std::size_t j=1;j<trajectory.points.size();++j)
          {
            auto point=trajectory.points[j];
            const std::int64_t time_ns=offset_ns+std::int64_t(point.time_from_start.sec)*1000000000LL+point.time_from_start.nanosec;
            if(time_ns>std::int64_t(std::numeric_limits<std::int32_t>::max())*1000000000LL+999999999LL)
              throw ContractError("TIMING_OVERFLOW","full-circle checked trajectory duration format overflow");
            point.time_from_start.sec=static_cast<std::int32_t>(time_ns/1000000000LL);
            point.time_from_start.nanosec=static_cast<std::uint32_t>(time_ns%1000000000LL);
            joined.points.push_back(std::move(point));
          }
        }
        const auto &last=full.trajectory.joint_trajectory.points.back().time_from_start;
        offset_ns=std::int64_t(last.sec)*1000000000LL+last.nanosec;
        raw_checkpoints_s.push_back(double(offset_ns) * 1e-9);
      }
      append(stage.kind,std::move(full),circle,MotionType::kCirc,position_at_progress(plan,stage.end_progress));
      compiled_.back().raw_checkpoints_s = std::move(raw_checkpoints_s);
      continue;
    }
    for(const auto &ref:refs)
      if(ref.progress>stage.start_progress && ref.progress<=stage.end_progress)
      {
        PoseTarget target{at(origin_,ref.position_m)};
        append(stage.kind,check(target,MotionType::kLin),target,MotionType::kLin,ref.position_m);
      }
  }
  if(minimum_time>plan.duration_s)
  {
    plan.duration_s=minimum_time;
    plan.extension_reasons.push_back("JOINT_OR_PLANNER_TIMING: sum of fully checked native segment durations");
  }
  double press_duration_s = 0.0;
  for(auto &item:compiled_)
  {
    auto &s=item.checked.execution_segments.front();
    s.desired_cartesian_speed_m_s=plan.velocity_coefficient_m/plan.duration_s;
    s.desired_cartesian_acceleration_m_s2=plan.acceleration_coefficient_m/(plan.duration_s*plan.duration_s);
    s.execution_timeout_s=plan.duration_s+config_.execution_margin_s;
    if (plan.technique == Technique::Press)
    {
      const double length = s.cartesian_path_length_m;
      constexpr double h1 = 15.0 / 8.0;
      const double h2 = 10.0 / std::sqrt(3.0);
      // A rest-to-rest native LIN with v=h1*L/t, a=h2*L/t^2 is trapezoidal:
      // its duration is L/v+v/a, not t. Keep the checked joint/planner time
      // as a lower bound for each leg, including asymmetric planned paths.
      const double native_factor = 1.0 / h1 + h1 / h2;
      const auto &last = s.trajectory.joint_trajectory.points.back().time_from_start;
      const double planned_time = last.sec + last.nanosec * 1e-9;
      const double minimum_profile_time =
          std::max({h1 * length / effective_limits.velocity_m_s,
                    std::sqrt(h2 * length / effective_limits.acceleration_m_s2),
                    planned_time / native_factor});
      const double profile_time = std::max(plan.duration_s / 2.0, minimum_profile_time);
      item.minimum_duration_s = native_factor * minimum_profile_time;
      item.nominal_duration_s = native_factor * profile_time;
      s.desired_cartesian_speed_m_s = h1 * length / profile_time;
      s.desired_cartesian_acceleration_m_s2 = h2 * length / (profile_time * profile_time);
      s.execution_timeout_s = item.nominal_duration_s + config_.execution_margin_s;
      press_duration_s += item.nominal_duration_s;
    }
  }
  if (press_duration_s > plan.duration_s)
  {
    plan.duration_s = press_duration_s;
    plan.extension_reasons.push_back("NATIVE_PRESS_TIMING: separate checked down/return durations");
  }
  return {};
}
Receipt PositionBackend::receipt(bool success,const std::string &message,bool stop) const
{
  Receipt r;r.success=success;r.message=message;
  const double age=std::chrono::duration<double>(std::chrono::steady_clock::now()-actual_.sampled_at).count();
  const bool fresh=actual_.valid && actual_.tcp && age>=0 && age<=config_.maximum_feedback_age_s;
  r.stop_confirmed=stop && fresh && actual_.idle;
  r.recovery_required=motion_->execution_responsibility()!=ExecutionResponsibility::None || !r.stop_confirmed;
  if(fresh){r.actual_position_valid=true;r.actual_position_m=position(actual_);}
  if(depth_active_ && active_preparation_)r.control_identity=active_preparation_->control_identity;
  return r;
}
Receipt PositionBackend::move_outer(const Vec3 &target_m,double nominal_period_s,Cancel canceled)
{
  std::vector<std::string> limiting_reasons;
  bool retain_recovery=false;
  const auto invalidate=[&] {actual_.valid=false;actual_.tcp.reset();};
  const auto finish=[&](bool success,const std::string &message,bool stopped) {
    Receipt result;
    try{result=receipt(success,message,stopped);}
    catch(const std::exception &e)
    {invalidate();result.message=message+"; receipt failed: "+e.what();result.recovery_required=true;}
    catch(...)
    {invalidate();result.message=message+"; unknown receipt failure";result.recovery_required=true;}
    result.recovery_required=result.recovery_required || retain_recovery;
    if(result.recovery_required)result.success=false;
    result.limiting_reasons=limiting_reasons;return result;
  };
  try
  {
    if(!config_.base_frame_confirmed)
      throw ContractError("BASE_FRAME_UNCONFIRMED","robot base XY/world mapping requires existing calibration evidence");
    if(!positive(nominal_period_s) ||
      !std::all_of(target_m.begin(),target_m.end(),[](double x){return std::isfinite(x);}))
      throw ContractError("OUTER_INPUT_INVALID","finite target and positive cadence-derived nominal period required");
    const auto limits=this->limits();
    if(!positive(limits.velocity_m_s) || limits.velocity_source.empty())
      throw ContractError("DEVICE_VELOCITY_UNCONFIRMED","effective velocity and source required");
    if(!positive(limits.acceleration_m_s2) || limits.acceleration_source.empty())
      throw ContractError("DEVICE_ACCELERATION_UNCONFIRMED","effective acceleration and source required");
    const auto start=read(true);
    if(motion_->execution_responsibility()!=ExecutionResponsibility::None)
      return finish(false,"previous position motion responsibility pending",true);
    if(canceled && canceled())return finish(false,"canceled before outer LIN planning",true);
    const double length=distance(position(start),target_m);
    if(!std::isfinite(length))throw ContractError("OUTER_INPUT_INVALID","outer displacement cannot be represented");
    if(length==0)
      return finish(true,"outer target equals fresh measured position; no motion submitted",true);
    const double translation_tolerance=endpoint_tolerance(length,config_.translation_tolerance_m);
    if(!joint_start_matches(start.state.joint_state.name,start.state.joint_state.position,start.state.joint_state))
      throw ContractError("POSITION_FEEDBACK_INVALID","complete finite measured joints required for outer LIN start");
    MotionRequest request;request.request_id="real-outer/"+std::to_string(start.sequence);
    request.motion_type=MotionType::kLin;request.target=PoseTarget{at(start,target_m)};
    request.start_state=start.state;request.start_state->is_diff=false;
    request.velocity_scale=1;request.acceleration_scale=1;request.avoid_collisions=true;
    request.planning_timeout=config_.planning_timeout_s;
    const auto planning_started=std::chrono::steady_clock::now();
    auto checked=planner_->plan(request);
    if(canceled && canceled())return finish(false,"canceled after outer LIN planning; no motion submitted",true);
    if(std::chrono::duration<double>(std::chrono::steady_clock::now()-planning_started).count()>config_.planning_timeout_s)
      throw ContractError("POSITION_PLANNING_FAILED","outer LIN planning exceeded existing planning budget");
    const auto &trajectory=checked.trajectory.joint_trajectory;
    if(!checked.success || trajectory.points.empty() || trajectory.joint_names.empty() ||
      !checked.trajectory.multi_dof_joint_trajectory.points.empty())
      throw ContractError("POSITION_PLANNING_FAILED",checked.message);
    double planned_duration=-1;
    for(const auto &point:trajectory.points)
    {
      const double time=point.time_from_start.sec+point.time_from_start.nanosec*1e-9;
      if(point.time_from_start.nanosec>=1000000000U || time<0 || time<=planned_duration ||
        point.positions.size()!=trajectory.joint_names.size() ||
        !std::all_of(point.positions.begin(),point.positions.end(),[](double x){return std::isfinite(x);}))
        throw ContractError("POSITION_PLANNING_FAILED","outer LIN planner returned invalid complete joint path/timing");
      planned_duration=time;
    }
    if(!positive(planned_duration) || !joint_start_matches(trajectory.joint_names,
      trajectory.points.front().positions,start.state.joint_state))
      throw ContractError("POSITION_PLANNING_FAILED","outer LIN checked path must start at the measured joints");
    const double c1=1.875*length,c2=(10/std::sqrt(3.))*length;
    const double velocity_time=c1/limits.velocity_m_s;
    const double acceleration_time=std::sqrt(c2/limits.acceleration_m_s2);
    const double duration=std::max({nominal_period_s,velocity_time,acceleration_time,planned_duration});
    const double timeout=duration+config_.execution_margin_s;
    const double clock_room=std::chrono::duration<double>(
      std::chrono::steady_clock::time_point::max()-std::chrono::steady_clock::now()).count();
    if(!positive(duration) || !positive(timeout) || timeout>clock_room)
      throw ContractError("TIMING_OVERFLOW","outer LIN timing exceeds monotonic-clock representation");
    if(velocity_time>nominal_period_s)limiting_reasons.push_back("DEVICE_VELOCITY: "+limits.velocity_source);
    if(acceleration_time>nominal_period_s)limiting_reasons.push_back("DEVICE_ACCELERATION: "+limits.acceleration_source);
    if(planned_duration>nominal_period_s)
      limiting_reasons.push_back("JOINT_OR_PLANNER_TIMING: complete checked outer LIN duration");
    PlannedMotionSegment segment;segment.request_id=request.request_id+"/execution";
    segment.motion_type=MotionType::kLin;segment.target=request.target;segment.trajectory=checked.trajectory;
    segment.velocity_scale=1;segment.acceleration_scale=1;segment.planner_id=checked.planner_id;
    segment.allow_motion_time_scaling=true;segment.cartesian_path_length_m=length;
    segment.translation_tolerance_m=translation_tolerance;
    segment.desired_cartesian_speed_m_s=c1/duration;
    segment.desired_cartesian_acceleration_m_s2=c2/(duration*duration);
    segment.execution_timeout_s=timeout;checked.execution_segments={segment};
    if(!positive(segment.desired_cartesian_speed_m_s) || !positive(segment.desired_cartesian_acceleration_m_s2))
      throw ContractError("TIMING_OVERFLOW","outer LIN derivative bounds cannot be represented");
    const auto before=read(true);
    if(!same_identity(start,before) || distance(position(start),position(before))>translation_tolerance ||
      rotation_distance(start,before)>config_.rotation_tolerance_rad ||
      !joint_start_matches(start.state.joint_state.name,start.state.joint_state.position,before.state.joint_state) ||
      !joint_start_matches(trajectory.joint_names,trajectory.points.front().positions,before.state.joint_state))
      throw ContractError("POSITION_START_CHANGED","fresh outer LIN start differs from the checked measured start");
    if(motion_->execution_responsibility()!=ExecutionResponsibility::None)
      return finish(false,"position responsibility appeared during outer LIN planning",true);
    if(canceled && canceled())return finish(false,"canceled before outer LIN submission",true);
    std::string feedback_error;
    bool gate_canceled=false;
    const auto value=motion_->execute(checked,[&] {
      try
      {
        if(canceled && canceled()){gate_canceled=true;return ContactMotionDecision::kFault;}
        const auto observation=read(false);
        if(!same_identity(start,observation))
          throw ContractError("POSITION_CONTEXT_CHANGED","outer LIN source/tool/frame changed during execution");
        return ContactMotionDecision::kContinue;
      }
      catch(const std::exception &e){invalidate();feedback_error=e.what();return ContactMotionDecision::kFault;}
      catch(...){invalidate();feedback_error="unknown outer LIN feedback failure";return ContactMotionDecision::kFault;}
    },nullptr);
    for(const auto &reason:value.limiting_reasons)
      if(std::find(limiting_reasons.begin(),limiting_reasons.end(),reason)==limiting_reasons.end())
        limiting_reasons.push_back(reason);
    retain_recovery=value.execution_responsibility!=ExecutionResponsibility::None;
    const auto actual=read(value.stop_confirmed);
    if(!same_identity(start,actual))
      throw ContractError("POSITION_CONTEXT_CHANGED","outer LIN final source/tool/frame changed");
    if(!value.success || !value.stop_confirmed || retain_recovery ||
      motion_->execution_responsibility()!=ExecutionResponsibility::None || !feedback_error.empty())
      return finish(false,value.message+" "+feedback_error,value.stop_confirmed);
    if(value.execution_evidence.submission!=MotionSubmission::Submitted)
      return finish(false,"outer LIN reported no confirmed motion submission",value.stop_confirmed);
    if(gate_canceled || (canceled && canceled()))return finish(false,"canceled during outer LIN",value.stop_confirmed);
    if(distance(position(actual),target_m)>translation_tolerance ||
      rotation_distance(start,actual)>config_.rotation_tolerance_rad)
      return finish(false,"outer LIN measured endpoint differs from checked target",true);
    return finish(true,"outer planned LIN completed; common ownership retained",true);
  }
  catch(const std::exception &e){invalidate();return finish(false,e.what(),false);}
  catch(...){invalidate();return finish(false,"unknown outer LIN exception; stop/position unconfirmed",false);}
}
Receipt PositionBackend::execute_once(const Plan &plan,Cancel canceled,StageProgress progress)
{
  if(compiled_.empty())return receipt(false,"complete position path not preflighted",true);
  std::vector<std::string> limits_applied;
  std::optional<StageKind> last_stage;
  for(const auto &item:compiled_)
  {
    if(canceled && canceled())return receipt(false,"canceled before next native reference",true);
    if(!last_stage || *last_stage!=item.stage){if(progress)progress(item.stage);last_stage=item.stage;}
    const auto *checked = &item.checked;
    massage_motion::PlanResult return_plan;
    if (plan.press_deadline_s && item.stage == StageKind::PressReturn)
    {
      return_plan = item.checked;
      auto &segment = return_plan.execution_segments.front();
      const double return_budget = *plan.press_deadline_s - now_s() - press_return_overhead_s_;
      const double duration =
          std::max(item.minimum_duration_s, std::min(item.nominal_duration_s, return_budget));
      const double scale = item.nominal_duration_s / duration;
      segment.desired_cartesian_speed_m_s *= scale;
      segment.desired_cartesian_acceleration_m_s2 *= scale * scale;
      segment.execution_timeout_s = duration + config_.execution_margin_s;
      checked = &return_plan;
    }
    std::string feedback_error;
    const auto value=motion_->execute(*checked,[&] {
      if(canceled && canceled())return ContactMotionDecision::kFault;
      try{read(false);return ContactMotionDecision::kContinue;}
      catch(const std::exception &e){feedback_error=e.what();return ContactMotionDecision::kFault;}
    },nullptr);
    for(const auto &limit:value.limiting_reasons)
      if(std::find(limits_applied.begin(),limits_applied.end(),limit)==limits_applied.end())limits_applied.push_back(limit);
    if(!value.success || !value.stop_confirmed || value.execution_responsibility!=ExecutionResponsibility::None)
      return receipt(false,value.message+" "+feedback_error,value.stop_confirmed);
    if(value.execution_evidence.submission==MotionSubmission::NotSubmitted)
      return receipt(false,"native reference reported no motion submission; cannot count a completed technique",value.stop_confirmed);
    try
    {
      const double confirmation_started = now_s();
      const auto actual=read(true);
      const auto tolerance=item.checked.execution_segments.front().translation_tolerance_m;
      if(distance(position(actual),item.endpoint_m)>(positive(tolerance)?tolerance:config_.translation_tolerance_m))
        return receipt(false,"native endpoint differs from checked technique path",true);
      if (plan.press_deadline_s && item.stage == StageKind::PressReturn)
        press_return_overhead_s_ =
            std::max(press_return_overhead_s_, now_s() - confirmation_started);
    }
    catch(const std::exception &e){return receipt(false,e.what(),value.stop_confirmed);}
  }
  auto result=receipt(true,"single position module completed; external ownership retained",true);
  result.limiting_reasons=std::move(limits_applied);return result;
}
Receipt PositionBackend::wait(double duration,Cancel canceled)
{
  const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(duration);
  while(std::chrono::steady_clock::now()<end)
  {
    if(canceled && canceled())
    {
      try{read(true);return receipt(false,"canceled during cadence wait",true);}
      catch(const std::exception &e){return receipt(false,e.what(),false);}
    }
    try{read(true);}catch(const std::exception &e){return receipt(false,e.what(),false);}
    // Existing monitoring poll interval, unrelated to technique frequency.
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return confirm();
}
double PositionBackend::now_s() const
{return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
Receipt PositionBackend::confirm()
{
  try{read(true);return receipt(true,"fresh final position; no release/approach performed",true);}
  catch(const std::exception &e){return receipt(false,e.what(),false);}
}
}
