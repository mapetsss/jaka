#include "massage_jaka/jaka_lifecycle_client.hpp"

#include <chrono>
#include <future>
#include <optional>
#include <utility>

namespace massage_jaka
{

JakaLifecycleClient::JakaLifecycleClient(
    rclcpp::Node::SharedPtr node,
    std::string service_prefix)
    : node_(std::move(node))
{
    node_->get_parameter_or("jaka_service_timeout", service_timeout_, service_timeout_);
    callbacks_=std::make_unique<massage_motion::ExecutionCallbackExecutor>(node_);
    login_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/login",rmw_qos_profile_services_default,callbacks_->group());
    power_on_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/power_on",rmw_qos_profile_services_default,callbacks_->group());
    enable_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/enable_robot",rmw_qos_profile_services_default,callbacks_->group());
    disable_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/disable_robot",rmw_qos_profile_services_default,callbacks_->group());
    power_off_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/power_off",rmw_qos_profile_services_default,callbacks_->group());
    logout_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/logout",rmw_qos_profile_services_default,callbacks_->group());
    stop_client_ = node_->create_client<std_srvs::srv::Trigger>(
        service_prefix + "/stop_move",rmw_qos_profile_services_default,callbacks_->group());
}

LifecycleResult JakaLifecycleClient::call(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const std::string & operation, std::shared_ptr<massage_motion::ExecutionCancellation> canceled)
{
    const auto timeout = std::chrono::duration<double>(service_timeout_);
    const auto discovery_deadline=std::chrono::steady_clock::now()+timeout;
    while(!client->wait_for_service(std::chrono::milliseconds(20))) {
        if(canceled && canceled->canceled())return {false,operation+" NOT_SENT: canceled during discovery"};
        if(std::chrono::steady_clock::now()>=discovery_deadline || !rclcpp::ok(node_->get_node_base_interface()->get_context()))
            return {false,operation+" NOT_SENT: service unavailable"};
    }
    if(canceled && canceled->canceled())return {false,operation+" NOT_SENT: canceled"};
    std::optional<rclcpp::Client<std_srvs::srv::Trigger>::FutureAndRequestId> submitted;
    const auto send=[&]{submitted.emplace(client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()));};
    if(canceled) {if(!canceled->submit(send))return {false,operation+" NOT_SENT: canceled before submission"};}
    else send();
    auto &future=*submitted;
    const auto deadline=std::chrono::steady_clock::now()+timeout;
    while(future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready)
    {
        if(std::chrono::steady_clock::now()<deadline && !(canceled && canceled->canceled()))continue;
        client->remove_pending_request(future);
        return {false, operation + " UNKNOWN: submitted; response deadline; reconcile state before retry"};
    }
    const auto response = future.get();
    return {response->success, response->message};
}

JakaLifecycleClient::~JakaLifecycleClient(){callbacks_.reset();}
LifecycleResult JakaLifecycleClient::login(std::shared_ptr<massage_motion::ExecutionCancellation> c) {return call(login_client_, "login",c);}
LifecycleResult JakaLifecycleClient::power_on(std::shared_ptr<massage_motion::ExecutionCancellation> c) {return call(power_on_client_, "power_on",c);}
LifecycleResult JakaLifecycleClient::enable_robot(std::shared_ptr<massage_motion::ExecutionCancellation> c) {return call(enable_client_, "enable_robot",c);}
LifecycleResult JakaLifecycleClient::disable_robot() {return call(disable_client_, "disable_robot");}
LifecycleResult JakaLifecycleClient::power_off() {return call(power_off_client_, "power_off");}
LifecycleResult JakaLifecycleClient::logout() {return call(logout_client_, "logout");}
LifecycleResult JakaLifecycleClient::stop_motion() {return call(stop_client_, "stop_motion");}

}  // namespace massage_jaka
