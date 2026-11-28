#include "massage_jaka/force_preparation_service.hpp"
namespace massage_jaka {
ForcePreparationService::ForcePreparationService(rclcpp::Node::SharedPtr node,
  std::shared_ptr<ForceControlSession> session,std::function<massage_motion::ComplianceRequest()> request)
:session_(std::move(session)) {
  callbacks_=std::make_unique<massage_motion::ExecutionCallbackExecutor>(node);
  using S=std_srvs::srv::Trigger;
  prepare_=node->create_service<S>("/massage_task/prepare_force_control",
    [this,request](rclcpp::Service<S>::SharedPtr service,std::shared_ptr<rmw_request_id_t> header,std::shared_ptr<S::Request>) {
      std::lock_guard<std::mutex> lock(mutex_);
      if(busy_ || closing_){S::Response r;r.success=false;r.message="preparation busy/closing; not started";service->send_response(*header,r);return;}
      if(worker_.joinable())worker_.join();
      auto input=request();cancellation_=std::make_shared<massage_motion::ExecutionCancellation>();
      busy_=true;
      worker_=std::thread([this,input,service,header,cancel=cancellation_] {
        S::Response r;
        try{const auto result=session_->prepare(input,cancel);r.success=result.success;r.message=session_->state()+": "+result.message;}
        catch(const std::exception &e){r.success=false;r.message=std::string("preparation exception: ")+e.what();}
        try{service->send_response(*header,r);}catch(const std::exception &e){RCLCPP_ERROR(rclcpp::get_logger("force_preparation"),"response outcome unknown to client: %s",e.what());}
        std::lock_guard<std::mutex> done(mutex_);busy_=false;
      });
    },rmw_qos_profile_services_default,callbacks_->group());
  state_=node->create_service<S>("/massage_task/get_force_preparation_state",
    [this](std::shared_ptr<S::Request>,std::shared_ptr<S::Response> r){r->success=true;r->message=session_->state();},
    rmw_qos_profile_services_default,callbacks_->group());
  cancel_=node->create_service<S>("/massage_task/cancel_force_preparation",
    [this](std::shared_ptr<S::Request>,std::shared_ptr<S::Response> response) {
      std::lock_guard<std::mutex> lock(mutex_);
      if(cancellation_)cancellation_->cancel();
      response->success=true;response->message="cancellation latched; submitted lifecycle commands need state reconciliation";
    },rmw_qos_profile_services_default,callbacks_->group());
}
ForcePreparationService::~ForcePreparationService() {
  callbacks_.reset();
  {std::lock_guard<std::mutex> lock(mutex_);closing_=true;if(cancellation_)cancellation_->cancel();}
  if(worker_.joinable())worker_.join();
}
}
