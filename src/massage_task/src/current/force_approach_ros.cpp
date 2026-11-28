#include "massage_task/force_approach_ros.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <cmath>
#include <stdexcept>
namespace massage_task {
namespace {
rclcpp::ExecutorOptions reader_executor_options(const rclcpp::Node::SharedPtr& node) {
  rclcpp::ExecutorOptions options;
  if (node)options.context=node->get_node_base_interface()->get_context();
  return options;
}
}
ForceApproachConfig load_force_approach_config(const rclcpp::Node::SharedPtr& node,const PressForceProfile& profile) {
  ForceApproachConfig c;
  c.setup_confirmed=profile.ready&&profile.scene_confirmed;
  c.profile_id=profile.id;
  c.profile_revision=profile.revision;
  const auto read=[&](const std::string& name,auto fallback){
    const auto key="force_approach."+name;
    if (!node->has_parameter(key))node->declare_parameter(key,fallback);
    return node->get_parameter(key).get_value<decltype(fallback)>();
  };
  if (!node->has_parameter("contact_defaults.target_force_n"))node->declare_parameter("contact_defaults.target_force_n",0.0);
  c.target_force_n=node->get_parameter("contact_defaults.target_force_n").as_double();
  c.maximum_feedback_age_s=read("maximum_feedback_age_s",profile.feedback_timeout);
  c.maximum_batch_gap_s=read("maximum_batch_gap_s",profile.feedback_timeout);
  c.maximum_lateral_displacement_mm=read("maximum_lateral_displacement_mm",profile.maximum_lateral*1000);
  c.maximum_world_wrench=profile.maximum_wrench;
  c.maximum_sensor_wrench=profile.maximum_sensor_wrench;
  c.maximum_target_force_n=read("maximum_target_force_n",profile.maximum_target_force);
  c.maximum_speed_mm_s=read("maximum_speed_mm_s",profile.load_speed*1000);
  c.maximum_distance_mm=read("maximum_distance_mm",profile.maximum_depth*1000);
  c.maximum_timeout_s=read("maximum_timeout_s",profile.search_timeout);
  c.velocity_scale=read("velocity_scale",0.0);
  c.acceleration_scale=read("acceleration_scale",0.0);
  c.acceleration_mm_s2=read("acceleration_mm_s2",profile.load_acceleration*1000);
  c.planning_timeout_s=read("planning_timeout_s",0.0);
  c.initial_no_contact_confirmed=read("initial_no_contact_confirmed",profile.no_contact_confirmed);
  c.release_speed_mm_s=read("release_speed_mm_s",profile.release_speed*1000);
  c.release_acceleration_mm_s2=read("release_acceleration_mm_s2",profile.release_acceleration*1000);
  c.release_timeout_s=read("release_timeout_s",profile.release_timeout);
  c.release_clearance_mm=read("release_clearance_mm",profile.minimum_clearance*1000);
  c.release_maximum_distance_mm=read("release_maximum_distance_mm",profile.maximum_release_distance*1000);
  c.release_force_threshold_n=read("release_force_threshold_n",profile.release_threshold);
  c.release_torque_threshold_nm=read("release_torque_threshold_nm",profile.release_torque_threshold);
  c.release_confirmation_duration_s=read("release_confirmation_duration_s",profile.release_confirmation_duration);
  c.release_pose_tolerance_mm=read("release_pose_tolerance_mm",profile.position_tolerance*1000);
  c.rotation_tolerance_rad=read("rotation_tolerance_rad",0.0);
  c.zero_bias_confirmed=read("zero_bias_confirmed",false);
  c.compensation_confirmed=read("compensation_confirmed",false);
  c.sensor_frame_confirmed=read("sensor_frame_confirmed",profile.sensor_frame_confirmed);
  c.reference_point_confirmed=read("reference_point_confirmed",false);
  c.tool_transform_confirmed=read("tool_transform_confirmed",false);
  c.expected_tool_id=static_cast<int>(read("expected_tool_id",int64_t{
    profile.tool_id}));
  c.expected_user_frame_id=static_cast<int>(read("expected_user_frame_id",int64_t{
    -1}));
  const auto tool=read("expected_tool_tcp_mm_rad",std::vector<double>{});
  if (tool.size()==6)std::copy(tool.begin(),tool.end(),c.expected_tool_tcp_mm_rad.begin());
  else if(!tool.empty()||c.tool_transform_confirmed)throw std::invalid_argument("force_approach.expected_tool_tcp_mm_rad requires six explicit values");
  return c;
}
ForceApproachStateReader::ForceApproachStateReader(rclcpp::Node::SharedPtr node,std::string service,double timeout)
:node_(std::move(node)),timeout_s_(timeout),callbacks_(reader_executor_options(node_)) {
  if (!node_||service.empty()||!std::isfinite(timeout)||timeout<=0)throw std::invalid_argument("STATE reader node/service/finite positive timeout required");
  group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
  client_=node_->create_client<massage_msgs::srv::NativeForceControl>(service,rmw_qos_profile_services_default,group_);
  callbacks_.add_callback_group(group_,node_->get_node_base_interface());
  worker_=std::thread([this]{
    callbacks_.spin();
  });
}
ForceApproachStateReader::~ForceApproachStateReader(){
  callbacks_.cancel();
  if (worker_.joinable())worker_.join();
}
massage_motion::ComplianceFeedback ForceApproachStateReader::feedback() {
  std::lock_guard<std::mutex> lock(mutex_);
  auto s=massage_motion::unavailable_compliance_feedback();
  const auto duration=std::chrono::duration<double>(timeout_s_);
  if (!client_->wait_for_service(duration))return s;
  auto request=std::make_shared<massage_msgs::srv::NativeForceControl::Request>();
  request->command=massage_msgs::srv::NativeForceControl::Request::STATE;
  auto future=client_->async_send_request(request);
  if (future.wait_for(duration)!=std::future_status::ready){
    client_->remove_pending_request(future);
    return s;
  }
  const auto response=future.get();
  if (!response)return s;
  const auto now=massage_msgs::host_clock::monotonic_ns();
  const auto& b=response->read_batch;
  s.read_batch=b;
  s.feedback_source=b.feedback_source;
  s.session_id=b.session_id;
  s.receive_monotonic_ns=s.used_monotonic_ns=now;
  s.response_send_monotonic_ns=response->response_send_monotonic_ns;
  s.response_send_unix_ns=response->response_send_unix_ns;
  s.age=s.tcp_age=s.mode_age=b.start_monotonic_ns>0?(now-b.start_monotonic_ns)*1e-9:INFINITY;
  s.mode_valid=response->mode_valid&&b.mode_valid;
  s.force_enabled=response->force_control_enabled;
  s.release_active=response->release_active;
  s.stop_confirmed=response->stop_confirmed;
  s.configuration_restored=response->configuration_restored;
  s.unloaded=response->unloaded;
  s.separated=response->separated;
  s.wrench=response->world_wrench;
  for (size_t j=0;j<3;++j)s.tcp_position[j]=response->tcp_position_mm[j]*0.001;
  s.joint_positions.assign(b.joint_position_rad.begin(),b.joint_position_rad.end());
  s.stale=!response->success||!b.valid||s.age<0||s.age>timeout_s_;
  s.status=response->faulted?massage_motion::ComplianceStatus::kFault:massage_motion::ComplianceStatus::kIdle;
  return s;
}
ForceApproachActionServer::ForceApproachActionServer(rclcpp::Node::SharedPtr node,std::shared_ptr<ForceApproachRunner> runner,std::string name,std::string recovery_name)
:node_(std::move(node)),runner_(std::move(runner)) {
  if (!node_||!runner_||name.empty())throw std::invalid_argument("approach action dependencies required");
  server_=rclcpp_action::create_server<Action>(node_,name,
  [this](const auto& id,const std::shared_ptr<const Action::Goal>& g){
    std::lock_guard<std::mutex> lock(mutex_);
    if (active_||g->task_id.empty()||!g->revision||g->motion_frame.empty()||
    (g->z_direction!=1&&g->z_direction!=-1)||(g->force_sign!=1&&g->force_sign!=-1)||
    !std::isfinite(g->target_force_n)||g->target_force_n<0)return rclcpp_action::GoalResponse::REJECT;
    const auto prior=revisions_.find(g->task_id);
    if ((prior!=revisions_.end()&&g->revision<=prior->second)||(prior==revisions_.end()&&revisions_.size()>=256))return rclcpp_action::GoalResponse::REJECT;
    revisions_[g->task_id]=g->revision;
    goal_id_=id;
    active_=true;
    cancellation_=std::make_shared<massage_motion::ExecutionCancellation>();
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  },
  [this](const std::shared_ptr<GoalHandle>& handle){
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_||handle->get_goal_id()!=goal_id_)return rclcpp_action::CancelResponse::REJECT;
    cancellation_->cancel();
    return rclcpp_action::CancelResponse::ACCEPT;
  },
  [this](const std::shared_ptr<GoalHandle>& handle){
    if (worker_.joinable())worker_.join();
    try{
      worker_=std::thread([this,handle,token=cancellation_]{
        execute(handle,token);
      });
    }
    catch (const std::exception& e){
      auto r=std::make_shared<Action::Result>();
      r->message=e.what();
      handle->abort(r);
      std::lock_guard<std::mutex> lock(mutex_);
      active_=false;
    }
  });
  recovery_server_=rclcpp_action::create_server<Recovery>(node_,recovery_name,
  [this](const auto& id,const std::shared_ptr<const Recovery::Goal>& goal){
    std::lock_guard<std::mutex> lock(mutex_);
    const auto pending=runner_->pending_contact();
    if (active_||!pending||goal->recovery_id.empty()||pending->task_id!=goal->task_id||pending->revision!=goal->revision)
      return rclcpp_action::GoalResponse::REJECT;
    goal_id_=id;
    active_=true;
    cancellation_=std::make_shared<massage_motion::ExecutionCancellation>();
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  },
  [this](const std::shared_ptr<RecoveryGoalHandle>& handle){
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_||handle->get_goal_id()!=goal_id_)return rclcpp_action::CancelResponse::REJECT;
    cancellation_->cancel();
    return rclcpp_action::CancelResponse::ACCEPT;
  },
  [this](const std::shared_ptr<RecoveryGoalHandle>& handle){
    if (worker_.joinable())worker_.join();
    try{
      worker_=std::thread([this,handle,token=cancellation_]{
        execute_recovery(handle,token);
      });
    }
    catch (const std::exception& e){
      auto result=std::make_shared<Recovery::Result>();
      result->message=e.what();
      result->blocked=true;
      handle->abort(result);
      std::lock_guard<std::mutex> lock(mutex_);
      active_=false;
    }
  });
}
ForceApproachActionServer::~ForceApproachActionServer(){
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cancellation_)cancellation_->cancel();
  }
  if (worker_.joinable())worker_.join();
}
void ForceApproachActionServer::execute(const std::shared_ptr<GoalHandle>& handle,const std::shared_ptr<massage_motion::ExecutionCancellation>& token) {
  auto answer=std::make_shared<Action::Result>();
  try{
    const auto g=handle->get_goal();
    ForceApproachRequest request{
      g->task_id,g->revision,g->motion_frame,g->z_direction,g->target_force_n,g->speed_mm_s,
      g->maximum_distance_mm,g->timeout_s,g->force_sign,g->tolerance_n,g->stable_duration_s};
    const auto value=runner_->run(request,[&](const ForceApproachProgress& value){
      auto f=std::make_shared<Action::Feedback>();
      f->stage=value.stage;
      f->projected_force_n=value.projected_force_n;
      f->travel_mm=value.travel_mm;
      f->elapsed_s=value.elapsed_s;
      handle->publish_feedback(f);
    },token);
    answer->success=value.success&&!token->canceled();
    answer->message=value.message;
    answer->stop_confirmed=value.stop_confirmed;
    answer->target_reached=value.target_reached;
    answer->contact_possible=value.contact_possible;
    answer->recovery_required=value.recovery_required;
    answer->actual_pose_valid=value.actual_pose.has_value();
    if (value.actual_pose)answer->actual_pose=*value.actual_pose;
  }
  catch (const std::exception& e){
    answer->message=std::string("approach exception: ")+e.what();
    answer->recovery_required=true;
    answer->contact_possible=true;
  }
  catch (...) {
    answer->message = "unknown approach exception; inspect retained contact responsibility";
    answer->recovery_required = runner_->pending_contact().has_value();
    answer->contact_possible = answer->recovery_required;
  }
  try{
    if (handle->is_canceling())handle->canceled(answer);
    else if(answer->success)handle->succeed(answer);
    else handle->abort(answer);
  }
  catch (const std::exception& e){
    RCLCPP_ERROR(node_->get_logger(),"approach result publication failed: %s",e.what());
  }
  std::lock_guard<std::mutex> lock(mutex_);
  active_=false;
}
}

namespace massage_task {
void ForceApproachActionServer::execute_recovery(const std::shared_ptr<RecoveryGoalHandle>& handle,
const std::shared_ptr<massage_motion::ExecutionCancellation>& token) {
  auto result=std::make_shared<Recovery::Result>();
  result->blocked=true;
  try {
    const auto goal=handle->get_goal();
    const auto value=runner_->recover({
      goal->task_id,goal->revision,goal->recovery_id},
    [&](const ForceApproachProgress& state){
      auto feedback=std::make_shared<Recovery::Feedback>();
      feedback->stage=state.stage;
      feedback->projected_force_n=state.projected_force_n;
      feedback->travel_mm=state.travel_mm;
      feedback->elapsed_s=state.elapsed_s;
      handle->publish_feedback(feedback);
    },token);
    result->success=value.success&&!token->canceled();
    result->message=value.message;
    result->stop_confirmed=value.stop_confirmed;
    result->unloaded=value.unloaded;
    result->separated=value.separated;
    result->blocked=value.blocked;
    result->actual_pose_valid=value.actual_pose.has_value();
    if (value.actual_pose)result->actual_pose=*value.actual_pose;
  }
  catch (const std::exception& error){
    result->message=std::string("guarded recovery exception: ")+error.what();
  }
  catch (...) {
    result->message = "unknown recovery exception; responsibility retained";
  }
  try {
    if (handle->is_canceling())handle->canceled(result);
    else if(result->success)handle->succeed(result);
    else handle->abort(result);
  }
  catch (const std::exception& error){
    RCLCPP_ERROR(node_->get_logger(),"guarded recovery result publication failed: %s",error.what());
  }
  std::lock_guard<std::mutex> lock(mutex_);
  active_=false;
}
}
