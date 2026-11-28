#include "massage_task_client/force_preparation_client.hpp"
#include "std_srvs/srv/trigger.hpp"
namespace massage_task_client {
ForcePreparationReply prepare_force_control(const rclcpp::Node::SharedPtr &node,double timeout) {
  auto client=node->create_client<std_srvs::srv::Trigger>("/massage_task/prepare_force_control");
  if(!client->wait_for_service(std::chrono::seconds(5)))return {false,"NOT_SENT","preparation endpoint unavailable"};
  const auto submitted=std::chrono::steady_clock::now();
  auto future=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  if(rclcpp::spin_until_future_complete(node,future,std::chrono::duration<double>(timeout))!=rclcpp::FutureReturnCode::SUCCESS) {
    client->remove_pending_request(future);return {false,"UNKNOWN","submitted; no response; query state/cancel, do not replay"};
  }
  const auto reply=future.get();
  RCLCPP_INFO(node->get_logger(),"FORCE_PREPARATION_REPLY elapsed_ms=%.3f",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-submitted).count());
  return {reply->success,"REPLY_RECEIVED",reply->message};
}
}
