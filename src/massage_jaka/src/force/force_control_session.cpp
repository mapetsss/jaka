#include "massage_jaka/force_control_session.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <jsoncpp/json/json.h>
#include <cmath>
#include <sstream>
namespace massage_jaka {
using namespace massage_motion;
namespace {
int64_t stamp_ns(const builtin_interfaces::msg::Time &s){return int64_t(s.sec)*1000000000LL+s.nanosec;}
bool valid(const geometry_msgs::msg::Wrench &w){for(double x:{w.force.x,w.force.y,w.force.z,w.torque.x,w.torque.y,w.torque.z})if(!std::isfinite(x))return false;return true;}
}
ForceControlSession::ForceControlSession(rclcpp::Node::SharedPtr node,std::shared_ptr<FeedbackSourceRegistry> sources,Configure configure,massage_msgs::FeedbackTimingPolicy policy)
:configured_policy_(policy),policy_(policy),node_(std::move(node)),sources_(std::move(sources)),configure_(std::move(configure)),lifecycle_(node_) {
  intake_=std::make_unique<ExecutionCallbackExecutor>(node_);
  rclcpp::SubscriptionOptions options;options.callback_group=intake_->group();
  const auto capture=[this](std::size_t i,const rclcpp::MessageInfo &info,auto save) {
    const auto entry=massage_msgs::host_clock::monotonic_ns();
    if(!sources_->accepts(FeedbackSourceRegistry::topics[i],info))return;
    std::lock_guard<std::mutex> lock(mutex_);
    if(!save())return;
    receive_ns_[i]=entry;++deliveries_[i];changed_.notify_all();
  };
  auto qos=rclcpp::SensorDataQoS().keep_last(1);
  subscriptions_.push_back(node_->create_subscription<massage_msgs::msg::RobotMsg>(sources_->topics[0],qos,
    [this,capture](massage_msgs::msg::RobotMsg::ConstSharedPtr m,const rclcpp::MessageInfo &i){capture(0,i,[&]{const auto id=massage_msgs::robot_identity(*m);
      if((!robot_identity_.empty() && robot_identity_!=id) || m->feedback_sequence<robot_batch_)
        robot_fault_=true;
      if(robot_identity_.empty())robot_identity_=id;
      robot_batch_=m->feedback_sequence;
      robot_fault_ |= massage_msgs::robot_safety_fault(*m);
      robot_=*m;return true;});},options));
  subscriptions_.push_back(node_->create_subscription<geometry_msgs::msg::TwistStamped>(sources_->topics[1],qos,
    [this,capture](geometry_msgs::msg::TwistStamped::ConstSharedPtr m,const rclcpp::MessageInfo &i){capture(1,i,[&]{
      if(m->header.frame_id!="jaka_user_frame_0")return false;
      for(double x:{m->twist.linear.x,m->twist.linear.y,m->twist.linear.z,m->twist.angular.x,m->twist.angular.y,m->twist.angular.z})if(!std::isfinite(x))return false;
      source_ros_ns_[1]=stamp_ns(m->header.stamp);return true;});},options));
  subscriptions_.push_back(node_->create_subscription<sensor_msgs::msg::JointState>(sources_->topics[2],qos,
    [this,capture](sensor_msgs::msg::JointState::ConstSharedPtr m,const rclcpp::MessageInfo &i){capture(2,i,[&]{
      if(m->name.size()!=6 || m->position.size()!=6)return false;
      for(double x:m->position)if(!std::isfinite(x))return false;
      source_ros_ns_[2]=stamp_ns(m->header.stamp);return true;});},options));
  for(std::size_t lane:{3U,4U})subscriptions_.push_back(node_->create_subscription<geometry_msgs::msg::WrenchStamped>(sources_->topics[lane],qos,
    [this,capture,lane](geometry_msgs::msg::WrenchStamped::ConstSharedPtr m,const rclcpp::MessageInfo &i){capture(lane,i,[&]{
      if(!valid(m->wrench) || m->header.frame_id.empty() || (lane==4 && m->header.frame_id!="massage_tool_tip_world_aligned"))return false;
      source_ros_ns_[lane]=stamp_ns(m->header.stamp);return true;});},options));
  subscriptions_.push_back(node_->create_subscription<std_msgs::msg::String>(sources_->topics[5],qos,
    [this,capture](std_msgs::msg::String::ConstSharedPtr m,const rclcpp::MessageInfo &i){capture(5,i,[&]{diagnostic_=m->data;return true;});},options));
}
ForceControlSession::~ForceControlSession(){closing_=true;changed_.notify_all();intake_.reset();}
std::string ForceControlSession::state() const {std::lock_guard<std::mutex> lock(mutex_);return state_;}
void ForceControlSession::transition(const std::string &next,const std::string &reason) {
  std::lock_guard<std::mutex> lock(mutex_);state_=next;
  RCLCPP_INFO(node_->get_logger(),"FORCE_SESSION policy=%s state=%s monotonic_ns=%lld control_limit_ns=%lld observation_limit_ns=%lld reason=%s",massage_msgs::FeedbackTimingPolicy::version,next.c_str(),
    static_cast<long long>(massage_msgs::host_clock::monotonic_ns()),
    static_cast<long long>(policy_.control_limit_ns),static_cast<long long>(policy_.observation_limit_ns),reason.c_str());
}
bool ForceControlSession::fresh_robot(std::string &reason,bool require_enabled) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now=massage_msgs::host_clock::monotonic_ns();
  if(robot_fault_){reason="ROBOT_FAULT_OR_IDENTITY_CHANGED";return false;}
  if(!receive_ns_[0] || !massage_msgs::FeedbackTimingPolicy::accepts(now-receive_ns_[0],policy_.control_limit_ns) ||
    !massage_msgs::robot_source_fresh(robot_,now,policy_.control_limit_ns)) {
    reason="ROBOT_CONTROL_SOURCE_STALE_OR_INVALID";return false;
  }
  if(robot_.motion_state!=0 || (require_enabled && (robot_.power_state!=1 || robot_.servo_state!=1))) {
    reason="DEVICE_NOT_IDLE_ENABLED_HEALTHY";return false;
  }
  return true;
}
bool ForceControlSession::feedback_ready(std::string &reason) {
  // Copy the bounded latest values briefly; JSON parsing never holds the intake lock.
  std::array<int64_t,6> received,stamped;
  massage_msgs::msg::RobotMsg robot;
  std::string diagnostic;
  {std::lock_guard<std::mutex> lock(mutex_);
    received=receive_ns_;stamped=source_ros_ns_;robot=robot_;diagnostic=diagnostic_;}
  const auto now=massage_msgs::host_clock::monotonic_ns(),ros=node_->now().nanoseconds();
  if(!fresh_robot(reason,true))return false;
  for(std::size_t i=0;i<received.size();++i) {
    const auto limit=(i==3 || i==5)?policy_.observation_limit_ns:policy_.control_limit_ns;
    if(!received[i] || now<received[i] || now-received[i]>limit){reason="RECEIPT_STALE:"+sources_->topics[i];return false;}
    if(i>0 && i<5 && (stamped[i]<=0 || ros<stamped[i] || ros-stamped[i]>limit)) {reason="SOURCE_STALE:"+sources_->topics[i];return false;}
  }
  Json::Value d;Json::CharReaderBuilder b;std::string error;std::istringstream stream(diagnostic);
  if(!Json::parseFromStream(b,stream,&d,&error)){reason="MALFORMED_DIAGNOSTIC";return false;}
  for(const auto *key:{"host_id","boot_id","reader_instance_id"})if(!d[key].isString()){reason="MALFORMED_DIAGNOSTIC_IDENTITY";return false;}
  for(const auto *key:{"session_epoch","read_monotonic_ns","controller_code","sdk_read_error","motion_state","power_state","servo_state","collision_state"})if(!d[key].isIntegral()){reason="MALFORMED_DIAGNOSTIC_FIELD:"+std::string(key);return false;}
  if(!d["valid"].isBool()){reason="MALFORMED_DIAGNOSTIC_VALIDITY";return false;}
  if(d["host_id"].asString()!=massage_msgs::host_clock::host_id() || d["boot_id"].asString()!=massage_msgs::host_clock::boot_id() ||
    d["reader_instance_id"].asString().empty() || !d.isMember("session_epoch")){reason="DIAGNOSTIC_CLOCK_IDENTITY_UNAVAILABLE";return false;}
  const auto identity=d["host_id"].asString()+"/"+d["boot_id"].asString()+"/"+d["reader_instance_id"].asString()+"/"+d["session_epoch"].asString();
  if(!diagnostic_identity_.empty() && diagnostic_identity_!=identity){outcome_unknown_=true;reason="DIAGNOSTIC_SESSION_CHANGED";return false;}
  diagnostic_identity_=identity;
  const auto read=d["read_monotonic_ns"].asInt64();
  if(!d["valid"].asBool() || d["sdk_read_error"].asInt()!=0 || d["controller_code"].asInt()!=0 || read<=0 || now<read || now-read>policy_.observation_limit_ns){reason="DIAGNOSTIC_INVALID_OR_STALE";return false;}
  if(d["power_state"].asInt()!=1 || d["servo_state"].asInt()!=1 || d["collision_state"].asInt()!=0 ||
    (d["motion_state"].asInt()!=0 && d["motion_state"].asInt()!=3)){reason="DIAGNOSTIC_EXPLICIT_SAFETY_FAULT";return false;}
  if(d["host_id"].asString()!=robot.host_id || d["boot_id"].asString()!=robot.boot_id ||
    d["reader_instance_id"].asString()!=robot.reader_instance_id || d["session_epoch"].asUInt64()!=robot.session_epoch) {
    outcome_unknown_=true;reason="DIAGNOSTIC_ROBOT_SESSION_MISMATCH";return false;
  }
  reason="role limits satisfied; independent serialized safety evidence; host read times";return true;
}
ComplianceResult ForceControlSession::prepare(const ComplianceRequest &request,
  const std::shared_ptr<ExecutionCancellation> &cancel,const ConfigurationObserver &observer) {
  std::unique_lock<std::mutex> run(run_mutex_,std::try_to_lock);
  if(!run.owns_lock())return {false,ComplianceError::kAlreadyActive,0,"preparation already owned by another request",ComplianceStatus::kIdle};
  const auto canceled=[&]{return closing_.load() || (cancel && cancel->canceled()) || !rclcpp::ok(node_->get_node_base_interface()->get_context());};
  const auto fail=[&](const std::string &reason){transition(canceled()?"Canceled":outcome_unknown_?"RecoveryRequired":"Fault",reason);return ComplianceResult{false,ComplianceError::kFeedbackUnavailable,0,reason,ComplianceStatus::kFault};};
  policy_=configured_policy_;
  if(request.feedback_timeout>0)policy_.control_limit_ns=massage_msgs::FeedbackTimingPolicy::nanoseconds(request.feedback_timeout);
  std::string reason;
  const auto wait=[&](const std::string &state,double seconds,auto predicate) {
    transition(state,request.request_id);
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    for(;;) {
      if(canceled()){reason="CANCELED; no subsequent preparation command";return false;}
      const auto source=sources_->status();
      if(source.fault){reason=source.reason;return false;}
      {std::lock_guard<std::mutex> lock(mutex_);if(robot_fault_){reason="ROBOT_FAULT_OR_IDENTITY_CHANGED";return false;}}
      if(predicate())return true;
      if(std::chrono::steady_clock::now()>=deadline){reason="STATE_DEADLINE:"+state+":"+reason;return false;}
      std::unique_lock<std::mutex> lock(mutex_);changed_.wait_for(lock,std::chrono::milliseconds(20));
    }
  };
  if(outcome_unknown_)return fail("prior submitted command/session outcome unresolved; no writes replayed");
  if(!wait("Discovering",5.0,[&]{return sources_->status().confirmed;}))return fail(reason);
  transition("Connecting",request.request_id);
  bool connected;
  {std::lock_guard<std::mutex> lock(mutex_);connected=receive_ns_[0]>0;}
  // Allow a first post-binding delivery before deciding to send idempotent login.
  if(!connected) {
    wait("ConnectionEvidence",1.0,[&]{std::lock_guard<std::mutex> lock(mutex_);return receive_ns_[0]>0;});
    {std::lock_guard<std::mutex> lock(mutex_);connected=receive_ns_[0]>0;}
    if(!connected) {
      if(sources_->status().fault)return fail(sources_->status().reason);
      if(canceled())return fail("canceled before login");
      const auto reply=lifecycle_.login(cancel);
      if(!reply.success){outcome_unknown_=reply.message.find("UNKNOWN")!=std::string::npos;return fail(reply.message);}
    }
  }
  const auto fresh_state=[&]{return fresh_robot(reason,false);};
  if(!wait("Connected",5.0,fresh_state))return fail(reason);
  for(bool enabling:{false,true}) {
    if(canceled())return fail("canceled before lifecycle command");
    if(!fresh_state())return fail(reason);
    bool completed,safety_fault;
    {std::lock_guard<std::mutex> lock(mutex_);
      safety_fault=robot_.collision_state!=0 || robot_.motion_state!=0;
      completed=enabling?robot_.servo_state==1:robot_.power_state==1;
    }
    if(safety_fault)return fail("device fault before lifecycle command");
    if(!sources_->status().confirmed)return fail("source changed before lifecycle command");
    transition(enabling?"Enabling":"Powering",completed?"fresh completed state reused; command not sent":request.request_id);
    if(!completed) {
      const auto reply=enabling?lifecycle_.enable_robot(cancel):lifecycle_.power_on(cancel);
      if(!reply.success){outcome_unknown_=reply.message.find("UNKNOWN")!=std::string::npos;return fail(reply.message);}
    }
    if(!wait(enabling?"Enabled":"Powered",5.0,[&]{if(!fresh_state())return false;std::lock_guard<std::mutex> lock(mutex_);return enabling?robot_.servo_state==1:robot_.power_state==1;}))return fail(reason);
  }
  if(!wait("FeedbackReady",5.0,[&]{return feedback_ready(reason);} ))return fail(reason);
  if(canceled())return fail("canceled before configuration");
  transition("Configuring",request.request_id);
  auto configured_request=request;configured_request.cancellation=cancel;
  const auto configured=configure_(configured_request);
  const auto &result=configured.result;
  if(!result.success) {
    // Record command uncertainty before calling external receipt observers.
    // An observer exception must not make a submitted configuration replayable.
    outcome_unknown_=configured.evidence.delivery==CommandDelivery::kUnknown ||
      configured.evidence.outcome==CommandOutcome::kUnknown;
  }
  // Capture this command before the separate post-configuration readiness wait.
  // A later cancellation/failure does not rewrite the already returned receipt.
  if(observer)observer(configured);
  if(!result.success)return fail(result.message);
  // No pre-configuration delivery can prove the final ready state.
  std::array<uint64_t,6> before;
  {std::lock_guard<std::mutex> lock(mutex_);before=deliveries_;}
  if(!wait("ConfigurationFeedback",5.0,[&]{
    {std::lock_guard<std::mutex> lock(mutex_);
      for(std::size_t i=0;i<before.size();++i)if(deliveries_[i]<=before[i])return false;}
    return feedback_ready(reason);} ))return fail(reason);
  transition("ForceReady","configuration readback/restoration confirmed; no force START or motion sent");
  return {true,ComplianceError::kNone,0,"ForceReady: "+request.request_id,ComplianceStatus::kIdle};
}
}
