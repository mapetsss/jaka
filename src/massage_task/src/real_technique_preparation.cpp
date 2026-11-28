#include "massage_task/real_technique_preparation.hpp"
#include "massage_msgs/descent_force_policy.hpp"
#include <algorithm>
#include <cmath>

namespace massage_task::realtech
{
namespace
{
using DescentResult=TechniquePreparation::DescentResult;
constexpr double press_approach_force_n = 4.0; // Stopped press upper-point calibration target.
Vec3 position(const geometry_msgs::msg::PoseStamped &p)
{return {p.pose.position.x,p.pose.position.y,p.pose.position.z};}
double distance(const Vec3 &a,const Vec3 &b)
{return std::hypot(std::hypot(a[0]-b[0],a[1]-b[1]),a[2]-b[2]);}
bool pose_valid(const geometry_msgs::msg::PoseStamped &p)
{
  const auto &q=p.pose.orientation;const auto x=position(p);
  const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  return p.header.frame_id=="world" && std::isfinite(norm) && std::abs(norm-1)<1e-6 &&
    std::all_of(x.begin(),x.end(),[](double v){return std::isfinite(v);});
}
double rotation(const geometry_msgs::msg::PoseStamped &a,const geometry_msgs::msg::PoseStamped &b)
{
  const auto &q=a.pose.orientation,&r=b.pose.orientation;
  return 2*std::acos(std::min(1.,std::abs(q.x*r.x+q.y*r.y+q.z*r.z+q.w*r.w)));
}
bool witness(const DescentResult &r,double force)
{
  return r.success && r.target_reached && r.stop_confirmed && !r.recovery_required &&
    r.initial_pose_valid && r.actual_pose_valid && pose_valid(r.initial_pose) && pose_valid(r.actual_pose) &&
    !r.observation_source.empty() && r.initial_batch_id>0 && r.actual_batch_id>=r.initial_batch_id &&
    r.tool_id>=0 && r.user_frame_id==0 && r.torque_reference==1 && r.force_frame>=0 &&
    std::all_of(r.tool_tcp_mm_rad.begin(),r.tool_tcp_mm_rad.end(),[](double v){return std::isfinite(v);}) &&
    std::isfinite(r.initial_force_n) && std::isfinite(r.observed_force_n) && std::isfinite(r.peak_force_n) &&
    massage_msgs::DescentForcePolicy::stopped_force_acceptable(force,r.observed_force_n);
}
bool bound_to(const DescentResult &r,const FlowObservation &o)
{
  const std::string prefix=r.observation_source+"/";
  return o.valid && o.tcp && o.source.compare(0,prefix.size(),prefix)==0 &&
    o.tool_id==r.tool_id && o.user_frame_id==r.user_frame_id && o.tool_tcp_mm_rad==r.tool_tcp_mm_rad &&
    o.force_frame==r.force_frame && o.torque_reference==r.torque_reference;
}
struct Scope
{
  FlowObservation binding;
  std::weak_ptr<massage_motion::ExecutionCancellation> cancellation;
};
void peak(Receipt &receipt,double force)
{
  if(std::isfinite(force) && (!receipt.observed_peak_force_n || force>*receipt.observed_peak_force_n))
    receipt.observed_peak_force_n=force;
}
}

TechniquePreparation::TechniquePreparation(std::shared_ptr<PositionBackend> backend,Descend descend)
  :backend_(std::move(backend)),descend_(std::move(descend))
{
  if(!backend_ || !descend_)throw std::invalid_argument("force preparation needs measured position backend and driver client");
  std::weak_ptr<PositionBackend> weak=backend_;
  backend_->set_push_reset([weak](const Plan &p,Cancel canceled) {
    if(const auto backend=weak.lock())return backend->move_outer(p.origin_m,p.schedule.period_s,std::move(canceled));
    Receipt r;r.message="outer position backend unavailable";r.recovery_required=true;return r;
  });
}
PreparationResult TechniquePreparation::prepare(const Input &input,
  std::shared_ptr<massage_motion::ExecutionCancellation> token)
{
  PreparationResult out;const double started=backend_->now_s();
  out.motion_not_started = true;
  auto finish=[&]{out.elapsed_s=std::max(0.,backend_->now_s()-started);return out;};
  try
  {
    const auto schedule=cadence(input);
    const double force=std::visit([](const auto &v){return v.maximum_force_n;},input);
    // This is the existing driver's programmed wrench bound, not a new technique limit.
    if(force>=13)throw ContractError("INVALID_TARGET","existing force-descent bound requires maximum_force_n < 13 N");
    const bool press=std::holds_alternative<PressInput>(input);
    if(press && force<=press_approach_force_n)
      throw ContractError("PRESS_FORCE_CONFLICT","maximum_force_n must exceed the 4 N press approach force");
    if(!token)throw ContractError("PREPARATION_OWNER_MISSING","outer cancellation/ownership scope required");
    auto canceled=[token]{return token->canceled();};
    if(canceled())throw ContractError("CANCELED","before force preparation");
    backend_->clear_preparation();
    auto context=backend_->context();
    const auto entry=backend_->last_observation();
    auto descend=[&](double target) {
      if(canceled())throw ContractError("CANCELED","between force preparation modules");
      const auto before_batch=backend_->last_observation().sequence;
      // Set before the call: exceptions and unknown replies cannot prove no dispatch.
      out.motion_not_started = false;
      auto r=descend_(target,token);
      const bool initial_measured=r.initial_pose_valid && pose_valid(r.initial_pose) &&
        r.initial_batch_id>before_batch && std::isfinite(r.initial_force_n) && bound_to(r,entry);
      out.force_applied|=target==force && initial_measured;
      if(initial_measured)peak(out.evidence,r.peak_force_n);
      out.evidence.stop_confirmed=r.stop_confirmed;
      out.evidence.recovery_required=r.recovery_required;
      out.evidence.actual_position_valid=false;
      if(!r.success || !r.target_reached || !r.stop_confirmed || r.recovery_required)
        throw ContractError(r.error_code.empty()?"FORCE_PREPARATION_FAILED":r.error_code,r.message);
      if(!witness(r,target) || r.initial_batch_id<=before_batch)
      {
        out.evidence.stop_confirmed=false;out.evidence.recovery_required=true;
        throw ContractError("FORCE_PREPARATION_WITNESS_INVALID","driver did not return a fresh complete measured force/pose/tool witness");
      }
      try
      {
        context=backend_->context();const auto current=backend_->last_observation();
        if(!bound_to(r,entry) || !bound_to(r,current) || current.source!=entry.source || current.sequence<=r.actual_batch_id ||
          distance(position(*current.tcp),position(r.actual_pose))>context.translation_tolerance_m ||
          rotation(*current.tcp,r.actual_pose)>MotionFlowConfig{}.rotation_tolerance_rad)
          throw ContractError("FORCE_PREPARATION_CONTEXT_CHANGED","fresh actual pose and source/tool/frame must match the stopped descent result");
      }
      catch(...)
      {
        out.evidence.stop_confirmed=false;out.evidence.recovery_required=true;
        out.evidence.actual_position_valid=false;throw;
      }
      const auto current=backend_->last_observation();
      out.evidence.actual_position_valid=true;out.evidence.actual_position_m=position(*current.tcp);
      out.evidence.control_identity=r.observation_source+"/force-preparation/"+std::to_string(r.actual_batch_id);
      return r;
    };
    std::optional<DescentResult> approach;
    if(press)approach=descend(press_approach_force_n);
    auto measured=descend(force);
    if(approach && (distance(position(approach->actual_pose),position(measured.initial_pose))>
        context.translation_tolerance_m || rotation(approach->actual_pose,measured.initial_pose)>
        MotionFlowConfig{}.rotation_tolerance_rad))
    {
      out.evidence.actual_position_valid=false;out.evidence.stop_confirmed=false;
      out.evidence.recovery_required=true;
      throw ContractError("FORCE_PREPARATION_CONTEXT_CHANGED","maximum-force descent must start at the measured 4 N approach pose");
    }
    // Only the stopped 4 N pose defines a press upper point. The initial
    // free-space pose of either descent must never become a cyclic endpoint.
    auto upper=approach ? position(approach->actual_pose):position(measured.initial_pose);
    const auto lower=position(measured.actual_pose);
    if(press)
    {
      if(upper[2]<=lower[2])throw ContractError("PRESS_STROKE_UNAVAILABLE","4 N approach pose must be above the measured maximum-force pose");
      const auto moved=backend_->move_outer(upper,schedule.period_s,canceled);
      const auto saved_peak=out.evidence.observed_peak_force_n;out.evidence=moved;
      if(saved_peak)peak(out.evidence,*saved_peak);
      if(!moved.success || !moved.stop_confirmed || moved.recovery_required)
        throw ContractError(canceled()?"CANCELED":"PRESS_UPPER_RETURN_FAILED",moved.message);
      if(!moved.actual_position_valid || moved.actual_position_m[2]<=lower[2])
        throw ContractError("PRESS_STROKE_UNAVAILABLE","actual returned upper point must be above measured lower point");
      upper=moved.actual_position_m;
    }
    if(canceled())throw ContractError("CANCELED","after force preparation");
    const auto binding=backend_->last_observation();
    auto scope=std::make_shared<Scope>();scope->binding=binding;scope->cancellation=token;
    std::weak_ptr<Scope> weak=scope;
    PreparedPositionContext prepared;
    prepared.depth={force,upper,lower,"measured driver force descent; target="+std::to_string(force)+
      " N; initial batch="+std::to_string(measured.initial_batch_id)+"; final batch="+std::to_string(measured.actual_batch_id)};
    if(approach)prepared.depth.provenance+="; press approach=4 N; approach batch="+
      std::to_string(approach->actual_batch_id);
    prepared.observation_source=binding.source;prepared.tool_id=binding.tool_id;prepared.user_frame_id=binding.user_frame_id;
    prepared.tool_tcp_mm_rad=binding.tool_tcp_mm_rad;
    prepared.control_identity=measured.observation_source+"/force-preparation/"+std::to_string(measured.actual_batch_id);
    prepared.ownership_valid=[weak](const FlowObservation &o) {
      const auto scope=weak.lock();if(!scope)return false;
      const auto token=scope->cancellation.lock();if(!token || token->canceled())return false;
      const auto &b=scope->binding;
      return o.source==b.source && o.sequence>=b.sequence && o.tool_id==b.tool_id &&
        o.user_frame_id==b.user_frame_id && o.tool_tcp_mm_rad==b.tool_tcp_mm_rad &&
        o.force_frame==b.force_frame && o.torque_reference==b.torque_reference;
    };
    backend_->adopt_preparation(std::move(prepared));
    out.scope=scope;out.success=true;out.evidence.success=true;
    out.evidence.control_identity=measured.observation_source+"/force-preparation/"+std::to_string(measured.actual_batch_id);
    out.message="measured force preparation completed";
    if(press)out.message+="; approach_force_n=4; press_upper_z_mm="+std::to_string(upper[2]*1000)+
      "; press_lower_z_mm="+std::to_string(lower[2]*1000)+"; press_stroke_mm="+std::to_string((upper[2]-lower[2])*1000);
  }
  catch(const ContractError &e)
  {out.error_code=e.code;out.message=e.what();backend_->clear_preparation();}
  catch(const std::exception &e)
  {
    out.error_code="FORCE_PREPARATION_EXCEPTION";out.message=e.what();out.evidence.recovery_required=true;
    out.evidence.stop_confirmed=false;out.evidence.actual_position_valid=false;backend_->clear_preparation();
  }
  catch(...)
  {
    out.error_code="FORCE_PREPARATION_EXCEPTION";out.message="unknown preparation exception; motion responsibility unresolved";
    out.evidence.recovery_required=true;out.evidence.stop_confirmed=false;
    out.evidence.actual_position_valid=false;backend_->clear_preparation();
  }
  return finish();
}

Result run_prepared_series(const Input &input,IModuleBackend &backend,
  std::shared_ptr<massage_motion::ExecutionCancellation> token,const Prepare &prepare,Progress progress)
{
  if(!prepare)return run_series(input,backend,[token]{return token->canceled();},std::move(progress));
  const double started=backend.now_s();
  const auto c=cadence(input);
  auto preparation=prepare(input,token);
  if(preparation.success && (!preparation.evidence.success || !preparation.evidence.stop_confirmed ||
    preparation.evidence.recovery_required || !preparation.evidence.actual_position_valid ||
    !std::isfinite(preparation.elapsed_s) || preparation.elapsed_s<0))
  {
    preparation.success=false;preparation.error_code="PREPARATION_RECEIPT_INVALID";
    preparation.message="preparation success lacks fresh stopped position and resolved responsibility";
    preparation.evidence.recovery_required=true;preparation.evidence.stop_confirmed=false;
    preparation.evidence.actual_position_valid=false;
  }
  Result result;
  if(preparation.success)
    result=run_series(input,backend,[token]{return token->canceled();},std::move(progress));
  else
  {
    result.error_code=preparation.error_code;result.message=preparation.message;
    result.requested_cycles=c.requested_cycles;result.requested_duration_s=c.requested_duration_s;
    result.requested_period_s=c.period_s;
    result.requested_maximum_force_n=std::visit([](const auto &r){return r.maximum_force_n;},input);
    result.force_role=std::holds_alternative<PushInput>(input)?ForceRole::ReservedUnused:ForceRole::DepthReference;
    result.evidence=preparation.evidence;
  }
  result.preparation_succeeded=preparation.success;
  result.preparation_force_applied=preparation.force_applied;
  result.preparation_duration_s=preparation.elapsed_s;
  result.planned_duration_s+=preparation.elapsed_s;
  result.actual_duration_s=std::max(0.,backend.now_s()-started);
  if(preparation.evidence.observed_peak_force_n)peak(result.evidence,*preparation.evidence.observed_peak_force_n);
  if(preparation.elapsed_s>0)
  {
    result.extended=true;
    result.reasons.push_back("FORCE_PREPARATION_TIME: measured preparation is outside effective technique cycles");
    if(result.success)result.message="COMPLETED_WITH_EXTENSION";
  }
  return result;
}
}
