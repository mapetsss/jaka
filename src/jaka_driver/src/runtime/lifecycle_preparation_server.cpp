#include "jaka_driver/lifecycle_preparation_server.hpp"
#include "jaka_driver/sdk_compat.hpp"
#include <cmath>
#include <cstring>
#include "massage_msgs/feedback_timing_policy.hpp"
namespace jaka_driver {
LifecyclePreparationServer::LifecyclePreparationServer(const rclcpp::Node::SharedPtr &node,
  JAKAZuRobot &robot,std::atomic_bool &logged,std::atomic<ControlOwner> &owner,std::mutex &sdk_mutex)
:robot_(robot),logged_(logged),owner_(owner),sdk_mutex_(sdk_mutex),
 timeout_(node->declare_parameter<double>("lifecycle_transition_timeout",20.0)),logger_(node->get_logger()) {
  if(!std::isfinite(timeout_) || timeout_<=0)throw std::invalid_argument("invalid lifecycle timeout");
  group_=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  const auto callback=[this](bool enabled) {
    return [this,enabled](rclcpp::Service<Trigger>::SharedPtr service,
      std::shared_ptr<rmw_request_id_t> header,std::shared_ptr<Trigger::Request>) {
      begin(enabled,std::move(service),std::move(header));
    };
  };
  power_=node->create_service<Trigger>("/jaka_driver/power_on",callback(false),rmw_qos_profile_services_default,group_);
  enable_=node->create_service<Trigger>("/jaka_driver/enable_robot",callback(true),rmw_qos_profile_services_default,group_);
  timer_=node->create_wall_timer(std::chrono::milliseconds(50),[this]{tick();},group_);
}
LifecyclePreparationServer::~LifecyclePreparationServer(){timer_->cancel();cancel("driver shutdown; transition canceled");}
void LifecyclePreparationServer::finish(bool success,const std::string &reason) {
  if(!pending_)return;
  auto p=std::move(*pending_);pending_.reset();
  if(!success && p.sent) {uncertain_=true;unresolved_enable_=p.enable;}
  // A canceled/timed-out submitted transition may still complete in the SDK.
  // Reconcile the same transition by a later request; never replay its command.
  if(!uncertain_)release_control(owner_,ControlOwner::kPreparation);
  RCLCPP_INFO(logger_,"LIFECYCLE operation=%s success=%d elapsed_ms=%.3f reason=%s",
    p.enable?"enable_robot":"power_on",success,
    std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-p.started).count(),reason.c_str());
  Trigger::Response response;response.success=success;response.message=reason;
  try {p.service->send_response(*p.header,response);}catch(const std::exception &e){RCLCPP_ERROR(logger_,"lifecycle response unknown to client: %s",e.what());}
}
void LifecyclePreparationServer::begin(bool enable,rclcpp::Service<Trigger>::SharedPtr service,
  std::shared_ptr<rmw_request_id_t> header) {
  std::lock_guard<std::mutex> lock(mutex_);
  const bool reconcile=uncertain_ && owner_.load()==ControlOwner::kPreparation &&
    enable==unresolved_enable_;
  if(pending_ || (!reconcile && !try_acquire_control(owner_,ControlOwner::kPreparation))) {
    Trigger::Response r;r.success=false;r.message="control owned; lifecycle command not sent";
    service->send_response(*header,r);return;
  }
  const auto now=std::chrono::steady_clock::now();
  pending_=Pending{enable,false,std::move(service),std::move(header),now,
    now+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout_))};
  std::lock_guard<std::mutex> sdk(sdk_mutex_);
  if(!logged_.load()){finish(false,"SDK not logged in; command not sent");return;}
  const auto read_started=std::chrono::steady_clock::now();
  RobotStatus_simple status{};int ret=robot_.get_robot_status_simple(&status);
  const double read_seconds = std::chrono::duration<double>(
    std::chrono::steady_clock::now()-read_started).count();
  if(ret) {
    finish(false,"status SDK read failed; sdk_return="+std::to_string(ret)+
      "; read_ms="+std::to_string(read_seconds*1000.0)+"; command not sent");return;
  }
  if(read_seconds>massage_msgs::FeedbackTimingPolicy::control_seconds) {
    finish(false,"status SDK read stale; sdk_return=0; read_ms="+
      std::to_string(read_seconds*1000.0)+"; limit_ms="+
      std::to_string(massage_msgs::FeedbackTimingPolicy::control_seconds*1000.0)+
      "; command not sent");return;
  }
  if(status.errcode) {
    finish(false,"controller status fault; controller_code="+std::to_string(status.errcode)+
      "; controller_message="+std::string(status.errmsg,strnlen(status.errmsg,sizeof(status.errmsg)))+
      "; command not sent");return;
  }
  if(enable && !status.powered_on){finish(false,"robot not powered; enable not sent");return;}
  const bool already=enable?status.enabled:status.powered_on;
  if(already) {uncertain_=false;finish(true,"current SDK status confirms completed state; command not repeated");return;}
  if(uncertain_){finish(false,"prior lifecycle outcome unresolved; incomplete state observed; command not replayed");return;}
  pending_->sent=true;
  ret=enable?robot_.enable_robot():robot_.power_on();
  if(ret){finish(false,"SDK command returned error="+std::to_string(ret));return;}
  RCLCPP_INFO(logger_,"LIFECYCLE operation=%s accepted; awaiting fresh SDK state",enable?"enable_robot":"power_on");
}
void LifecyclePreparationServer::tick() {
  std::lock_guard<std::mutex> lock(mutex_);if(!pending_)return;
  if(std::chrono::steady_clock::now()>=pending_->deadline){finish(false,"state deadline after command; outcome unknown; reconcile before another request");return;}
  const auto entered=std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> sdk(sdk_mutex_);
  if(!logged_.load()){finish(false,"SDK connection lost after command; outcome unknown");return;}
  RobotStatus_simple status{};const int ret=robot_.get_robot_status_simple(&status);
  if(std::chrono::duration<double>(std::chrono::steady_clock::now()-entered).count()>
    massage_msgs::FeedbackTimingPolicy::control_seconds){finish(false,"lifecycle state read stale; responsibility retained");return;}
  if(ret || status.errcode){finish(false,"status fault after command; sdk_return="+std::to_string(ret)+"; controller_code="+std::to_string(status.errcode)+"; outcome unknown");return;}
  RCLCPP_DEBUG(logger_,"LIFECYCLE state read elapsed_ms=%.3f",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-entered).count());
  if(pending_->enable?status.enabled:status.powered_on) {
    if(pending_->enable) {
      const int configured=sdk_compat::servo_speed_foresight(robot_,15,0.03);
      if(configured){finish(false,"enabled but servo foresight configuration failed; sdk_return="+std::to_string(configured));return;}
    }
    finish(true,"fresh SDK state confirms completed lifecycle transition");
  }
}
void LifecyclePreparationServer::cancel(const std::string &reason) {
  std::lock_guard<std::mutex> lock(mutex_);finish(false,reason+"; submitted command is not rolled back");
}
}
