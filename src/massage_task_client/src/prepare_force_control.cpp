#include "massage_task_client/force_preparation_client.hpp"
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("prepare_force_control_client");
  const auto result=massage_task_client::prepare_force_control(node);
  RCLCPP_INFO(node->get_logger(),"FORCE_PREPARATION_RESULT success=%d delivery=%s message=%s",result.success,result.delivery.c_str(),result.message.c_str());
  rclcpp::shutdown();return result.success?0:result.delivery=="UNKNOWN"?3:2;
}
