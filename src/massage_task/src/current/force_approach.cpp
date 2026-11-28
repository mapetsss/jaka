#include "massage_task/force_approach.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>
namespace massage_task {
namespace {
struct OnExit {
  std::function<void()> call;
  ~OnExit(){
    call();
  }
};
bool positive(double x){
  return std::isfinite(x)&&x>0;
}
double dot(const std::array<double,3>& a,const std::array<double,3>& b){
  return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
std::string positive_fields(std::initializer_list<std::pair<const char *, double>> fields)
{
  for (const auto &field : fields) {
    if (!positive(field.second))
      return std::string(field.first) + " must be finite and positive";
  }
  return {};
}

std::string validate_request_identity(const ForceApproachRequest &request)
{
  if (request.task_id.empty()) return "task_id is empty";
  if (!request.revision) return "revision must be positive";
  if (request.motion_frame.empty()) return "motion_frame is empty";
  if (request.z_direction != 1 && request.z_direction != -1)
    return "z_direction must be +1 or -1";
  if (request.force_sign != 1 && request.force_sign != -1)
    return "force_sign must be +1 or -1";
  return {};
}

std::string validate_request_numbers(const ForceApproachRequest &request, double target)
{
  const auto numbers = positive_fields({
    {"resolved target_force_n", target}, {"speed_mm_s", request.speed_mm_s},
    {"maximum_distance_mm", request.maximum_distance_mm}, {"timeout_s", request.timeout_s},
    {"tolerance_n", request.tolerance_n}, {"stable_duration_s", request.stable_duration_s}
  });
  if (!numbers.empty()) return numbers;
  if (request.stable_duration_s >= request.timeout_s)
    return "stable_duration_s must be shorter than timeout_s";
  return {};
}

std::string validate_profile_budgets(const ForceApproachConfig &config,
const ForceApproachRequest &request, double target)
{
  if (config.profile_id.empty()) return "profile_id is not configured";
  if (!config.profile_revision) return "profile_revision must be positive";
  const auto numbers = positive_fields({
    {"profile maximum_target_force_n", config.maximum_target_force_n},
    {"profile maximum_speed_mm_s", config.maximum_speed_mm_s},
    {"profile maximum_distance_mm", config.maximum_distance_mm},
    {"profile maximum_timeout_s", config.maximum_timeout_s}
  });
  if (!numbers.empty()) return numbers;
  if (target > config.maximum_target_force_n) return "target_force_n exceeds profile maximum_target_force_n";
  if (request.speed_mm_s > config.maximum_speed_mm_s) return "speed_mm_s exceeds profile maximum_speed_mm_s";
  if (request.maximum_distance_mm > config.maximum_distance_mm) return "maximum_distance_mm exceeds profile budget";
  if (request.timeout_s > config.maximum_timeout_s) return "timeout_s exceeds profile maximum_timeout_s";
  return {};
}

std::string validate_timing_and_planning(const ForceApproachConfig &config)
{
  const auto numbers = positive_fields({
    {"maximum_feedback_age_s", config.maximum_feedback_age_s},
    {"maximum_batch_gap_s", config.maximum_batch_gap_s},
    {"maximum_lateral_displacement_mm", config.maximum_lateral_displacement_mm},
    {"acceleration_mm_s2", config.acceleration_mm_s2},
    {"planning_timeout_s", config.planning_timeout_s},
    {"velocity_scale", config.velocity_scale}, {"acceleration_scale", config.acceleration_scale}
  });
  if (!numbers.empty()) return numbers;
  if (config.velocity_scale > 1) return "velocity_scale exceeds 1";
  if (config.acceleration_scale > 1) return "acceleration_scale exceeds 1";
  return {};
}

std::string validate_release_configuration(const ForceApproachConfig &config)
{
  const auto numbers = positive_fields({
    {"release_speed_mm_s", config.release_speed_mm_s},
    {"release_acceleration_mm_s2", config.release_acceleration_mm_s2},
    {"release_timeout_s", config.release_timeout_s},
    {"release_clearance_mm", config.release_clearance_mm},
    {"release_maximum_distance_mm", config.release_maximum_distance_mm},
    {"release_force_threshold_n", config.release_force_threshold_n},
    {"release_torque_threshold_nm", config.release_torque_threshold_nm},
    {"release_confirmation_duration_s", config.release_confirmation_duration_s},
    {"release_pose_tolerance_mm", config.release_pose_tolerance_mm},
    {"rotation_tolerance_rad", config.rotation_tolerance_rad}
  });
  if (!numbers.empty()) return numbers;
  if (config.release_confirmation_duration_s >= config.release_timeout_s)
    return "release_confirmation_duration_s must be shorter than release_timeout_s";
  if (config.release_pose_tolerance_mm >= config.release_clearance_mm)
    return "release_pose_tolerance_mm must be smaller than release_clearance_mm";
  return {};
}

std::string validate_confirmations(const ForceApproachConfig &config)
{
  for (const auto &field : std::initializer_list<std::pair<const char *, bool>>{
    {"setup_confirmed", config.setup_confirmed},
    {"initial_no_contact_confirmed", config.initial_no_contact_confirmed},
    {"zero_bias_confirmed", config.zero_bias_confirmed},
    {"compensation_confirmed", config.compensation_confirmed},
    {"sensor_frame_confirmed", config.sensor_frame_confirmed},
    {"reference_point_confirmed", config.reference_point_confirmed},
    {"tool_transform_confirmed", config.tool_transform_confirmed}
  }) {
    if (!field.second) return std::string(field.first) + " is not confirmed";
  }
  if (config.expected_tool_id < 0) return "expected_tool_id is unknown";
  if (config.expected_user_frame_id != 0) return "expected_user_frame_id must be verified world frame 0";
  for (size_t j = 0; j < 6; ++j) {
    if (!positive(config.maximum_world_wrench[j])) return "maximum_world_wrench axis " + std::to_string(j) + " is invalid";
    if (!positive(config.maximum_sensor_wrench[j])) return "maximum_sensor_wrench axis " + std::to_string(j) + " is invalid";
    if (!std::isfinite(config.expected_tool_tcp_mm_rad[j])) return "expected_tool_tcp_mm_rad axis " + std::to_string(j) + " is non-finite";
  }
  return {};
}

std::string validate_state_clock(const massage_motion::ComplianceFeedback &sample,
const ForceApproachConfig &config)
{
  const auto &b = sample.read_batch;
  if (sample.stale || !b.valid) return "STATE batch invalid or stale";
  if (sample.feedback_source != "state_sdk" || b.feedback_source != "state_sdk")
    return "STATE source is unknown";
  if (b.host_id != massage_msgs::host_clock::host_id()) return "STATE host clock is foreign";
  if (b.boot_id != massage_msgs::host_clock::boot_id()) return "STATE boot clock is foreign";
  if (b.reader_instance_id.empty() || !b.batch_id) return "STATE reader/batch identity is empty";
  const auto now = massage_msgs::host_clock::monotonic_ns();
  if (b.start_monotonic_ns <= 0 || b.end_monotonic_ns < b.start_monotonic_ns || b.end_monotonic_ns > now)
    return "STATE read interval is invalid";
  if ((now - b.start_monotonic_ns) * 1e-9 > config.maximum_feedback_age_s)
    return "STATE read interval exceeds maximum_feedback_age_s";
  return {};
}

std::string validate_sensor_and_robot(const massage_motion::ComplianceFeedback &sample)
{
  const auto &b = sample.read_batch;
  if (!b.sensor_health_available) return "sensor health is unknown";
  if (!b.sensor_healthy || b.sensor_error_code) return "sensor is unhealthy or has an internal error";
  if (!b.robot_state_valid) return "same-batch robot state is unknown";
  if (!b.robot_powered) return "same-batch robot is not powered";
  if (!b.robot_enabled) return "same-batch robot is not enabled";
  if (!b.robot_motion_allowed) return "same-batch robot motion is not allowed";
  return {};
}

std::string validate_mode_and_tool(const massage_motion::ComplianceFeedback &sample,
const ForceApproachConfig &config)
{
  const auto &b = sample.read_batch;
  if (sample.status == massage_motion::ComplianceStatus::kFault) return "STATE reports a fault";
  if (!sample.session_id.empty() || !b.session_id.empty()) return "another force session retains responsibility";
  if (!sample.mode_valid || !b.mode_valid) return "force mode is unknown";
  if (sample.force_enabled || b.force_enabled || sample.release_active) return "native force/release mode must be off";
  if (!b.tool_valid) return "same-batch tool identity is invalid";
  if (b.tool_id != config.expected_tool_id) return "same-batch tool_id changed";
  if (b.user_frame_id != config.expected_user_frame_id) return "same-batch user_frame_id changed";
  if (b.torque_reference != 1) return "same-batch torque reference is not verified TCP reference 1";
  if (b.force_frame != 0 && b.force_frame != 1) return "same-batch compensated force frame is unsupported";
  for (size_t j = 0; j < 6; ++j) {
    if (!std::isfinite(b.tool_tcp_mm_rad[j]) ||
    std::abs(b.tool_tcp_mm_rad[j] - config.expected_tool_tcp_mm_rad[j]) > 1e-9)
    return "same-batch tool TCP transform changed";
  }
  return {};
}

std::string validate_sdk_reads(const massage_motion::ComplianceFeedback &sample)
{
  const auto &b = sample.read_batch;
  if (b.signal_names.empty() || b.signal_names.size() != b.signal_error_codes.size())
    return "SDK read result domains are missing";
  for (const char *name : {"mode", "get_tcp_position", "get_torque_sensor_data", "get_ft_ctrl_frame",
    "get_torque_ref_point", "get_tool_id", "get_user_frame_id", "get_robot_status_simple",
    "get_motion_status", "get_program_state", "is_in_drag_mode"}) {
    if (std::find(b.signal_names.begin(), b.signal_names.end(), name) == b.signal_names.end())
      return std::string("required aligned SDK signal missing: ") + name;
  }
  for (size_t j = 0; j < b.signal_error_codes.size(); ++j) {
    if (b.signal_error_codes[j]) return b.signal_names[j] + " SDK error=" + std::to_string(b.signal_error_codes[j]);
  }
  return {};
}

std::string validate_wrench_and_pose(const massage_motion::ComplianceFeedback &sample,
const ForceApproachConfig &config)
{
  const auto &b = sample.read_batch;
  for (size_t j = 0; j < 6; ++j) {
    if (!std::isfinite(sample.wrench[j]) || !std::isfinite(b.compensated_wrench_raw[j]))
      return "force/torque axis " + std::to_string(j) + " is non-finite";
    if (std::abs(sample.wrench[j]) >= config.maximum_world_wrench[j])
      return "world force/torque axis " + std::to_string(j) + " protection exceeded";
    if (std::abs(b.compensated_wrench_raw[j]) >= config.maximum_sensor_wrench[j])
      return "sensor force/torque axis " + std::to_string(j) + " protection exceeded";
    if (!std::isfinite(b.tcp_raw_mm_rad[j])) return "raw TCP pose is non-finite";
  }
  for (size_t j = 0; j < 3; ++j) {
    if (!std::isfinite(sample.tcp_position[j])) return "world TCP position is non-finite";
    if (std::abs(sample.tcp_position[j] - b.tcp_raw_mm_rad[j] * 0.001) > 1e-9)
      return "world TCP position is not aligned with the raw STATE batch";
  }
  return {};
}

std::string validate_state_sample(const massage_motion::ComplianceFeedback &sample,
const ForceApproachConfig &config)
{
  auto issue = validate_state_clock(sample, config);
  if (!issue.empty()) return issue;
  issue = validate_sensor_and_robot(sample);
  if (!issue.empty()) return issue;
  issue = validate_mode_and_tool(sample, config);
  if (!issue.empty()) return issue;
  issue = validate_sdk_reads(sample);
  if (!issue.empty()) return issue;
  return validate_wrench_and_pose(sample, config);
}
}
ForceApproachRunner::ForceApproachRunner(ForceApproachConfig config,std::shared_ptr<MotionFlow> flow,
std::shared_ptr<massage_motion::IMotionPlanner> planner,std::shared_ptr<IContactMotionExecutor> executor,Observe observe,ResolveAxis resolve)
:config_(config),flow_(std::move(flow)),planner_(std::move(planner)),executor_(std::move(executor)),observe_(std::move(observe)),resolve_(std::move(resolve)) {
  if (!flow_||!planner_||!executor_||!observe_)throw std::invalid_argument("force approach dependencies required");
}
void ForceApproachRunner::cancel(){
  std::lock_guard<std::mutex> guard(active_mutex_);
  if (auto token=active_cancel_.lock())token->cancel();
}
ForceApproachResult ForceApproachRunner::run(const ForceApproachRequest& request,Progress progress,
std::shared_ptr<massage_motion::ExecutionCancellation> cancellation) {
  ForceApproachResult result;
  const auto fail=[&](const std::string& why){
    result.success=false;
    result.message=why;
    return result;
  };
  const double target=request.target_force_n==0?config_.target_force_n:request.target_force_n;
  auto issue = validate_request_identity(request);
  if (!issue.empty()) return fail(issue);
  issue = validate_request_numbers(request, target);
  if (!issue.empty()) return fail(issue);
  issue = validate_profile_budgets(config_, request, target);
  if (!issue.empty()) return fail(issue);
  issue = validate_timing_and_planning(config_);
  if (!issue.empty()) return fail(issue);
  issue = validate_release_configuration(config_);
  if (!issue.empty()) return fail(issue);
  issue = validate_confirmations(config_);
  if (!issue.empty()) return fail(issue);
  if (pending_contact())return fail("previous approach contact responsibility remains; explicit identity-bound recovery required");
  auto session=flow_->acquire(false,cancellation);
  if (!session)return fail("MotionFlow busy or blocked; explicit release/recovery required");
  {
    std::lock_guard<std::mutex> guard(active_mutex_);
    active_cancel_=session->cancellation;
  }
  OnExit cleanup{
    [this]{
      std::lock_guard<std::mutex> guard(active_mutex_);
      active_cancel_.reset();
    }
  };
  FlowObservation actual;
  const auto entry=flow_->observe_entry(*session,actual);
  if (!entry.success||!actual.tcp)return fail("measured initial pose unavailable: "+entry.message);
  if (actual.tcp->header.frame_id!="world")return fail("initial TCP must be measured in world");
  std::array<double,3> axis{
    0,0,1};
  const auto& q=actual.tcp->pose.orientation;
  const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (!std::isfinite(norm)||std::abs(norm-1)>1e-6)return fail("measured TCP quaternion invalid");
  if (request.motion_frame=="tool"||request.motion_frame=="tcp")
    axis={
    2*(q.x*q.z+q.w*q.y),2*(q.y*q.z-q.w*q.x),1-2*(q.x*q.x+q.y*q.y)};
  else if(request.motion_frame!="world") {
    const auto resolved=resolve_?resolve_(request.motion_frame,*actual.tcp):std::nullopt;
    if (!resolved)return fail("motion frame axis has no verified world transform");
    axis=*resolved;
  }
  if (!std::all_of(axis.begin(),axis.end(),[](double v){
    return std::isfinite(v);
  })||std::abs(dot(axis,axis)-1)>1e-6)
  return fail("resolved positive Z axis is not a finite world unit vector");
  std::array<double,3> origin{
    actual.tcp->pose.position.x,actual.tcp->pose.position.y,actual.tcp->pose.position.z};
  if (!std::all_of(origin.begin(),origin.end(),[](double v){
    return std::isfinite(v);
  }))return fail("initial TCP position invalid");
  auto pose=*actual.tcp;
  auto recorded_origin_pose=pose;
  pose.pose.position.x+=axis[0]*request.z_direction*request.maximum_distance_mm*0.001;
  pose.pose.position.y+=axis[1]*request.z_direction*request.maximum_distance_mm*0.001;
  pose.pose.position.z+=axis[2]*request.z_direction*request.maximum_distance_mm*0.001;
  const auto began=std::chrono::steady_clock::now();
  uint64_t last_batch=0;
  int64_t last_read=0,stable_since=0;
  std::string reader,session_id,fault;
  massage_motion::ComplianceFeedback latest_sample;
  bool reached=false, latest_idle=false, stop_read=false;
  double projection=0,travel=0;
  const auto retain_contact=[&] {
    ForceApproachPending pending;
    pending.task_id=request.task_id;
    pending.revision=request.revision;
    pending.original_pose=recorded_origin_pose;
    pending.original_pose.pose.position.x=origin[0];
    pending.original_pose.pose.position.y=origin[1];
    pending.original_pose.pose.position.z=origin[2];
    pending.axis_world=axis;
    pending.z_direction=request.z_direction;
    pending.reader_instance_id=reader;
    pending.joint_names=actual.state.joint_state.name;
    std::lock_guard<std::mutex> guard(responsibility_mutex_);
    pending_=pending;
  };
  const auto monitor=[&]()->ContactMotionDecision {
    if (!stop_read&&session->cancellation&&session->cancellation->canceled()){
      fault="force approach canceled";
      return ContactMotionDecision::kFault;
    }
    const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
    if (elapsed>request.timeout_s){
      fault="force approach timeout";
      return ContactMotionDecision::kFault;
    }
    massage_motion::ComplianceFeedback sample;
    try{
      sample=observe_();
    }
    catch (const std::exception& e){
      fault=std::string("STATE observer failed: ")+e.what();
      return ContactMotionDecision::kFault;
    }
    catch (...){
      fault="STATE observer failed";
      return ContactMotionDecision::kFault;
    }
    const auto reject = [&](const std::string &why) {
      fault = why;
      return ContactMotionDecision::kFault;
    };
    if (std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count() > request.timeout_s)
      return reject("force approach timeout after STATE wait");
    const auto issue = validate_state_sample(sample, config_);
    if (!issue.empty()) return reject(issue);
    const auto &b = sample.read_batch;
    latest_idle = b.robot_idle;
    if (!last_batch) {
      origin=sample.tcp_position;
      if (request.motion_frame=="tool"||request.motion_frame=="tcp") {
        const double r=b.tcp_raw_mm_rad[3],p=b.tcp_raw_mm_rad[4],y=b.tcp_raw_mm_rad[5];
        axis={
          std::cos(y)*std::sin(p)*std::cos(r)+std::sin(y)*std::sin(r),
          std::sin(y)*std::sin(p)*std::cos(r)-std::cos(y)*std::sin(r),std::cos(p)*std::cos(r)};
      }
    }
    std::array<double,3> offset;
    for (size_t j=0;j<3;++j){
      if (!std::isfinite(sample.tcp_position[j]))return reject("TCP unavailable");
      offset[j]=sample.tcp_position[j]-origin[j];
    }
    const double along=dot(offset,axis);
    travel=along*request.z_direction*1000;
    double lateral2=std::max(0.0,dot(offset,offset)-along*along);
    if (travel< -config_.maximum_lateral_displacement_mm||travel>request.maximum_distance_mm||
    std::sqrt(lateral2)*1000>config_.maximum_lateral_displacement_mm)return reject("motion displacement/lateral protection exceeded");
    if (last_batch&&(reader!=b.reader_instance_id||session_id!=b.session_id||b.batch_id<last_batch||b.start_monotonic_ns<last_read))
      return reject("STATE batch identity/sequence regressed");
    const bool duplicate=last_batch&&b.batch_id==last_batch;
    if (duplicate&&b.start_monotonic_ns!=last_read)return reject("STATE duplicate batch identity mutated");
    if (!duplicate) {
      if (last_batch&&b.start_monotonic_ns<=last_read)return reject("new batch timestamp did not advance");
      if (last_batch&&(b.start_monotonic_ns-last_read)*1e-9>config_.maximum_batch_gap_s)stable_since=0;
      reader=b.reader_instance_id;
      session_id=b.session_id;
      last_batch=b.batch_id;
      last_read=b.start_monotonic_ns;
      projection=request.force_sign*(sample.wrench[0]*axis[0]+sample.wrench[1]*axis[1]+sample.wrench[2]*axis[2]);
      if (projection>target+request.tolerance_n)return reject("projected force overshoot exceeds tolerance");
      if (projection>=target) {
        if (!stable_since)stable_since=last_read;
        reached=(last_read-stable_since)*1e-9>=request.stable_duration_s;
      }
      else {
        stable_since=0;
        reached=false;
      }
    }
    auto measured=*actual.tcp;
    measured.pose.position.x=sample.tcp_position[0];
    measured.pose.position.y=sample.tcp_position[1];
    measured.pose.position.z=sample.tcp_position[2];
    // STATE includes current TCP orientation; keep this actual pose, not a planned endpoint.
    const double rx=b.tcp_raw_mm_rad[3],ry=b.tcp_raw_mm_rad[4],rz=b.tcp_raw_mm_rad[5];
    const double cr=std::cos(rx/2),sr=std::sin(rx/2),cp=std::cos(ry/2),sp=std::sin(ry/2),cy=std::cos(rz/2),sy=std::sin(rz/2);
    measured.pose.orientation.w=cr*cp*cy+sr*sp*sy;
    measured.pose.orientation.x=sr*cp*cy-cr*sp*sy;
    measured.pose.orientation.y=cr*sp*cy+sr*cp*sy;
    measured.pose.orientation.z=cr*cp*sy-sr*sp*cy;
    result.actual_pose=measured;
    latest_sample=sample;
    if (progress)progress({
      reached?"force_reached_stopping":"approaching",projection,travel,elapsed});
    return reached?ContactMotionDecision::kStop:ContactMotionDecision::kContinue;
  };
  if (monitor()==ContactMotionDecision::kFault)return fail(fault);
  if (!latest_idle)return fail("initial same-batch robot idle not confirmed");
  if (projection>=target){
    result.contact_possible=result.recovery_required=true;
    retain_contact();
    flow_->block();
    return fail("target force already present before motion; explicit stop/release evidence required");
  }
  // Bind planning geometry and joints to the first aligned STATE batch, not a neighboring topic read.
  if (!latest_sample.read_batch.joints_valid||actual.state.joint_state.name.size()!=6)
    return fail("aligned six-joint planning start unavailable");
  actual.state.joint_state.position.assign(latest_sample.read_batch.joint_position_rad.begin(),latest_sample.read_batch.joint_position_rad.end());
  for (auto value:actual.state.joint_state.position)if(!std::isfinite(value))return fail("aligned joint position invalid");
  pose=*result.actual_pose;
  recorded_origin_pose=pose;
  origin={
    pose.pose.position.x,pose.pose.position.y,pose.pose.position.z};
  // Re-resolve moving tool +Z against this aligned current orientation.
  if (request.motion_frame=="tool"||request.motion_frame=="tcp") {
    const auto& tq=pose.pose.orientation;
    axis={
      2*(tq.x*tq.z+tq.w*tq.y),2*(tq.y*tq.z-tq.w*tq.x),1-2*(tq.x*tq.x+tq.y*tq.y)};
  }
  pose.pose.position.x+=axis[0]*request.z_direction*request.maximum_distance_mm*0.001;
  pose.pose.position.y+=axis[1]*request.z_direction*request.maximum_distance_mm*0.001;
  pose.pose.position.z+=axis[2]*request.z_direction*request.maximum_distance_mm*0.001;
  double projection_capacity = 0;
  for (size_t j = 0; j < 3; ++j)
    projection_capacity += std::abs(axis[j]) * config_.maximum_world_wrench[j];
  if (target >= projection_capacity)
    return fail("target projection cannot fit within configured world force protection");
  massage_motion::MotionRequest motion;
  motion.request_id=request.task_id+"_z_"+std::to_string(request.revision);
  motion.motion_type=massage_motion::MotionType::kLin;
  motion.target=massage_motion::PoseTarget{
    pose};
  motion.start_state=actual.state;
  motion.velocity_scale=config_.velocity_scale;
  motion.acceleration_scale=config_.acceleration_scale;
  motion.planning_timeout=config_.planning_timeout_s;
  massage_motion::PlanResult plan;
  try{
    plan=planner_->plan(motion);
  }
  catch (const std::exception& e){
    return fail(std::string("approach planning exception: ")+e.what());
  }
  if (!plan.success||plan.trajectory.joint_trajectory.points.empty())return fail("approach planning failed: "+plan.message);
  if (plan.execution_segments.empty()) {
    massage_motion::PlannedMotionSegment segment;
    segment.request_id=motion.request_id;
    segment.motion_type=motion.motion_type;
    segment.target=motion.target;
    segment.trajectory=plan.trajectory;
    segment.planner_id=plan.planner_id;
    segment.velocity_scale=motion.velocity_scale;
    segment.acceleration_scale=motion.acceleration_scale;
    plan.execution_segments.push_back(segment);
  }
  for (auto& segment:plan.execution_segments){
    if (segment.motion_type!=massage_motion::MotionType::kLin)return fail("approach plan must contain bounded LIN geometry");
    segment.desired_cartesian_speed_m_s=request.speed_mm_s*0.001;
    segment.desired_cartesian_acceleration_m_s2=config_.acceleration_mm_s2*0.001;
  }
  const auto before_dispatch=monitor();
  if (before_dispatch==ContactMotionDecision::kFault)return fail(fault);
  if (!latest_idle)return fail("robot left idle during planning; no approach submitted");
  if (projection>=target){
    result.contact_possible=result.recovery_required=true;
    retain_contact();
    flow_->block();
    return fail("force rose before dispatch; stop/release evidence required");
  }
  // Once dispatch is attempted, contact/stop responsibility survives this Session's lock.
  result.contact_possible=result.recovery_required=true;
  retain_contact();
  flow_->block();
  ContactMotionResult execution;
  try{
    execution=executor_->execute(plan,monitor);
  }
  catch (const std::exception& e){
    return fail(std::string("approach execution unknown: ")+e.what());
  }
  catch (...){
    return fail("approach execution unknown exception");
  }
  // Keep actual execution receipt separate from fresh post-stop force/pose evidence.
  result.stop_confirmed=execution.stop_confirmed &&
  execution.execution_evidence.stop==massage_motion::StopEvidence::Confirmed &&
  execution.execution_evidence.submission==massage_motion::MotionSubmission::Submitted &&
  execution.execution_responsibility!=massage_motion::ExecutionResponsibility::Pending;
  const auto returned_batch=last_batch;
  const auto prior_fault=fault;
  bool post_stop_observed=false;
  stop_read=true;
  while (result.stop_confirmed) {
    const auto decision=monitor();
    if (decision==ContactMotionDecision::kFault)break;
    if (last_batch>returned_batch&&latest_idle){
      post_stop_observed=true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!prior_fault.empty())fault=prior_fault;
  result.target_reached=reached;
  if (!result.stop_confirmed)return fail("force approach stop receipt unconfirmed; recovery required");
  if (!fault.empty())return fail(fault+"; stop receipt confirmed; explicit release/recovery required");
  if (!post_stop_observed)return fail("stop receipt confirmed but distinct post-stop STATE/idle unverified; recovery required");
  if (!reached)return fail("bounded LIN ended without sustained measured target force; explicit recovery required");
  if (!execution.success)return fail("force-triggered stop failed: "+execution.message);
  if (session->cancellation->canceled()) return fail("force approach canceled after stop; recovery retained");
  result.success=true;
  result.message="target force sustained in distinct host batches; stopped contact retained; explicit release/recovery required";
  return result;
}
}

namespace massage_task {
namespace {
geometry_msgs::msg::PoseStamped approach_pose(const massage_motion::ComplianceFeedback &sample) {
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.position.x = sample.tcp_position[0];
  pose.pose.position.y = sample.tcp_position[1];
  pose.pose.position.z = sample.tcp_position[2];
  const auto &raw = sample.read_batch.tcp_raw_mm_rad;
  const double cr = std::cos(raw[3] / 2), sr = std::sin(raw[3] / 2);
  const double cp = std::cos(raw[4] / 2), sp = std::sin(raw[4] / 2);
  const double cy = std::cos(raw[5] / 2), sy = std::sin(raw[5] / 2);
  auto &q = pose.pose.orientation;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return pose;
}
std::string release_sample_error(const massage_motion::ComplianceFeedback &sample,
const ForceApproachConfig &config, const ForceApproachPending &pending)
{
  const auto issue = validate_state_sample(sample, config);
  if (!issue.empty()) return issue;
  if (sample.read_batch.reader_instance_id != pending.reader_instance_id)
    return "recovery STATE reader changed since approach";
  return {};
}
}
// namespace

std::optional<ForceApproachPending> ForceApproachRunner::pending_contact() const {
  std::lock_guard<std::mutex> guard(responsibility_mutex_);
  return pending_;
}

ForceApproachRecoveryResult ForceApproachRunner::recover(const ForceApproachRecoveryRequest &request,
Progress progress, std::shared_ptr<massage_motion::ExecutionCancellation> cancellation) {
  ForceApproachRecoveryResult result;
  const auto fail = [&](const std::string &message) {
    result.message = message;
    result.blocked = true;
    return result;
  };
  auto pending = pending_contact();
  if (!pending || pending->task_id != request.task_id || pending->revision != request.revision ||
  request.recovery_id.empty()) return fail("original approach identity or recovery command ID mismatch");
  const auto release_issue = validate_release_configuration(config_);
  if (!release_issue.empty()) return fail(release_issue);
  auto session = flow_->acquire(true, cancellation);
  if (!session) return fail("MotionFlow owner busy; recovery not submitted");
  {
    std::lock_guard<std::mutex> guard(responsibility_mutex_);
    if (recovery_ids_.count(request.recovery_id)) return fail("recovery ID already consumed; explicit fresh ID required");
    if (recovery_ids_.size() >= 256) return fail("recovery command history capacity reached");
    recovery_ids_.insert(request.recovery_id);
  }
  {
    std::lock_guard<std::mutex> guard(active_mutex_);
    active_cancel_ = session->cancellation;
  }
  OnExit cleanup{
    [this] {
      std::lock_guard<std::mutex> guard(active_mutex_);
      active_cancel_.reset();
    }
  };
  const auto began = std::chrono::steady_clock::now();
  const auto origin_pose = pending->original_pose;
  const std::array<double, 3> origin{
    origin_pose.pose.position.x,
    origin_pose.pose.position.y, origin_pose.pose.position.z};
  double start_travel_mm = NAN, current_travel_mm = NAN;
  uint64_t batch = 0;
  int64_t read_ns = 0, low_since = 0;
  bool low_confirmed = false, idle = false, stop_read = false;
  std::string fault;
  massage_motion::ComplianceFeedback latest;
  const auto monitor = [&]() {
    const auto reject = [&](const std::string &message) {
      fault = message;
      return ContactMotionDecision::kFault;
    };
    if (!stop_read && session->cancellation->canceled()) return reject("explicit recovery canceled");
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    if (elapsed > config_.release_timeout_s) return reject("guarded recovery timed out");
    try {
      latest = observe_();
    }
    catch (...) {
      return reject("recovery STATE observer exception");
    }
    const auto invalid = release_sample_error(latest, config_, *pending);
    if (!invalid.empty()) return reject(invalid);
    const auto &b = latest.read_batch;
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count() > config_.release_timeout_s)
      return reject("guarded recovery timed out after STATE wait");
    if (batch && (b.batch_id < batch || b.start_monotonic_ns < read_ns))
      return reject("recovery batch regressed");
    const bool duplicate = batch && batch == b.batch_id;
    if ((duplicate && b.start_monotonic_ns != read_ns) ||
    (!duplicate && batch && b.start_monotonic_ns <= read_ns))
    return reject("recovery batch identity mutated");
    const auto pose = approach_pose(latest);
    const auto &a = pose.pose.orientation;
    const auto &q = origin_pose.pose.orientation;
    const double quaternion_dot = std::clamp(std::abs(a.x*q.x+a.y*q.y+a.z*q.z+a.w*q.w), 0.0, 1.0);
    if (2 * std::acos(quaternion_dot) > config_.rotation_tolerance_rad)
      return reject("recovery cannot rotate a changed contact orientation");
    std::array<double, 3> displacement;
    for (size_t j = 0; j < 3; ++j) displacement[j] = latest.tcp_position[j] - origin[j];
    const double along = dot(displacement, pending->axis_world);
    current_travel_mm = along * pending->z_direction * 1000;
    const double lateral_mm = std::sqrt(std::max(0.0, dot(displacement, displacement) - along*along)) * 1000;
    if (lateral_mm > config_.release_pose_tolerance_mm || current_travel_mm < -config_.release_pose_tolerance_mm)
      return reject("recovery is outside the recorded reverse path");
    if (!std::isfinite(start_travel_mm)) {
      start_travel_mm = current_travel_mm;
      if (!std::isfinite(pending->release_origin_travel_mm)) {
        pending->release_origin_travel_mm = start_travel_mm;
        std::lock_guard<std::mutex> guard(responsibility_mutex_);
        pending_->release_origin_travel_mm = start_travel_mm;
      }
    }
    if (current_travel_mm > start_travel_mm + config_.release_pose_tolerance_mm ||
    pending->release_origin_travel_mm - current_travel_mm > config_.release_maximum_distance_mm)
    return reject("recovery reversed travel exceeded recorded budget");
    const bool at_origin = std::sqrt(dot(displacement, displacement)) * 1000 <= config_.release_pose_tolerance_mm;
    bool low = true;
    for (size_t j = 0; j < 6; ++j) {
      const double threshold = j < 3 ? config_.release_force_threshold_n : config_.release_torque_threshold_nm;
      low = low && std::abs(latest.wrench[j]) <= threshold &&
      std::abs(b.compensated_wrench_raw[j]) <= threshold;
    }
    const bool clearance = pending->release_origin_travel_mm - current_travel_mm >= config_.release_clearance_mm;
    if (clearance && at_origin) {
      pending->guarded_clearance_observed = true;
      std::lock_guard<std::mutex> guard(responsibility_mutex_);
      pending_->guarded_clearance_observed = true;
    }
    if (!duplicate) {
      if (batch && (b.start_monotonic_ns-read_ns) * 1e-9 > config_.maximum_batch_gap_s) low_since = 0;
      batch = b.batch_id;
      read_ns = b.start_monotonic_ns;
      if (low && clearance && at_origin) {
        if (!low_since) low_since = read_ns;
        low_confirmed = (read_ns-low_since) * 1e-9 >= config_.release_confirmation_duration_s;
      }
      else {
        low_since = 0;
        low_confirmed = false;
      }
    }
    idle = b.robot_idle;
    result.actual_pose = pose;
    if (progress) progress({
      low_confirmed ? "release_measured_stopping" : "guarded_reverse_path",
      0, start_travel_mm-current_travel_mm, elapsed});
    return low_confirmed ? ContactMotionDecision::kStop : ContactMotionDecision::kContinue;
  };
  if (monitor() == ContactMotionDecision::kFault) return fail(fault);
  if (!idle) return fail("recovery initial stopped state is not confirmed");
  const bool resume_confirmation = start_travel_mm <= config_.release_pose_tolerance_mm &&
  pending->guarded_clearance_observed && pending->recovery_stop_confirmed;
  if ((!resume_confirmation && start_travel_mm < config_.release_clearance_mm) ||
  pending->release_origin_travel_mm > config_.release_maximum_distance_mm)
  return fail("recorded reverse path cannot prove required release clearance");
  if (!latest.read_batch.joints_valid || pending->joint_names.size() != 6)
    return fail("recovery aligned planning start unavailable");
  auto endpoint = *result.actual_pose;
  // Reverse only the measured along-axis displacement; no lateral/rotation shortcut.
  for (size_t j = 0; j < 3; ++j) {
    const double value = latest.tcp_position[j] - pending->axis_world[j] *
    pending->z_direction * start_travel_mm * 0.001;
    if (j == 0) endpoint.pose.position.x = value;
    if (j == 1) endpoint.pose.position.y = value;
    if (j == 2) endpoint.pose.position.z = value;
  }
  massage_motion::MotionRequest motion;
  motion.request_id = request.task_id + "_recover_" + request.recovery_id;
  motion.motion_type = massage_motion::MotionType::kLin;
  motion.target = massage_motion::PoseTarget{
    endpoint};
  moveit_msgs::msg::RobotState start;
  start.joint_state.name = pending->joint_names;
  start.joint_state.position.assign(latest.read_batch.joint_position_rad.begin(), latest.read_batch.joint_position_rad.end());
  motion.start_state = start;
  motion.velocity_scale = config_.velocity_scale;
  motion.acceleration_scale = config_.acceleration_scale;
  motion.planning_timeout = config_.planning_timeout_s;
  massage_motion::PlanResult plan;
  try {
    plan = planner_->plan(motion);
  }
  catch (...) {
    return fail("guarded recovery planning exception");
  }
  if (!plan.success || plan.trajectory.joint_trajectory.points.empty())
    return fail("guarded reverse path planning failed");
  if (plan.execution_segments.empty()) {
    massage_motion::PlannedMotionSegment segment;
    segment.request_id = motion.request_id;
    segment.motion_type = motion.motion_type;
    segment.target = motion.target;
    segment.trajectory = plan.trajectory;
    segment.planner_id = plan.planner_id;
    segment.velocity_scale = motion.velocity_scale;
    segment.acceleration_scale = motion.acceleration_scale;
    plan.execution_segments.push_back(segment);
  }
  for (auto &segment : plan.execution_segments) {
    if (segment.motion_type != massage_motion::MotionType::kLin)
      return fail("guarded recovery plan contains non-LIN geometry");
    segment.desired_cartesian_speed_m_s = config_.release_speed_mm_s * 0.001;
    segment.desired_cartesian_acceleration_m_s2 = config_.release_acceleration_mm_s2 * 0.001;
  }
  if (monitor() == ContactMotionDecision::kFault) return fail(fault);
  ContactMotionResult execution;
  if (resume_confirmation) {
    // A previous guarded reverse call already has a real stop receipt. Recheck only;
    // never manufacture a new command receipt or repeat the original descent.
    result.stop_confirmed = true;
    execution.success = true;
  }
  else {
    try {
      execution = executor_->execute(plan, monitor);
    }
    catch (...) {
      return fail("guarded recovery execution unknown; responsibility retained");
    }
    result.stop_confirmed = execution.stop_confirmed &&
    execution.execution_evidence.submission == massage_motion::MotionSubmission::Submitted &&
    execution.execution_evidence.stop == massage_motion::StopEvidence::Confirmed &&
    execution.execution_responsibility != massage_motion::ExecutionResponsibility::Pending;
    {
      std::lock_guard<std::mutex> guard(responsibility_mutex_);
      pending_->recovery_stop_confirmed = result.stop_confirmed;
    }
  }
  const auto previous_fault = fault;
  const auto returned_batch = batch;
  stop_read = true;
  while (result.stop_confirmed) {
    const auto decision = monitor();
    if (decision == ContactMotionDecision::kFault) break;
    if (batch > returned_batch && low_confirmed && idle) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!previous_fault.empty()) fault = previous_fault;
  if (!result.stop_confirmed) return fail("guarded recovery stop receipt unconfirmed");
  if (!fault.empty()) return fail(fault);
  if (!execution.success || !low_confirmed || !idle || batch <= returned_batch)
    return fail("release completion lacks distinct low-force/torque/clearance/origin/idle evidence");
  if (session->cancellation->canceled()) return fail("guarded recovery canceled before final confirmation; responsibility retained");
  result.unloaded = true;
  result.separated = true;
  // These task evidence flags are derived above; they are not a NativeForceControl receipt.
  // Z never changed force mode/configuration. The last aligned STATE confirms they stayed off/matched.
  massage_msgs::msg::PressContactState evidence;
  evidence.stage = massage_msgs::msg::PressContactState::SEPARATED;
  evidence.session_id = request.task_id + ":" + std::to_string(request.revision);
  evidence.stop_confirmed = true;
  evidence.force_disabled = true;
  evidence.configuration_restored = true;
  evidence.unloaded = true;
  evidence.separated = true;
  const auto cleared = flow_->confirm_recovery(*session, evidence);
  if (!cleared.success) return fail("measured release complete but MotionFlow recheck failed: " + cleared.message);
  const bool committed = session->cancellation->submit([&] {
    std::lock_guard<std::mutex> guard(responsibility_mutex_);
    pending_.reset();
  });
  if (!committed) {
    flow_->block();
    return fail("guarded recovery canceled during confirmation; responsibility retained");
  }
  result.success = true;
  result.blocked = false;
  result.message = "identity-bound reverse path stopped; distinct STATE batches confirm low force/torque, clearance and original position; MotionFlow recovered";
  return result;
}
}
// namespace massage_task
