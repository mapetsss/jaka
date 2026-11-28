#include "jaka_driver/compliance_server.hpp"
#include <limits>
namespace jaka_driver {
ComplianceServer::ComplianceServer(rclcpp::Node::SharedPtr node,ComplianceOperations & operations,
  rclcpp::CallbackGroup::SharedPtr group):operations_(operations) {
  query_group_=node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  set_=node->create_service<massage_msgs::srv::SetComplianceProfile>("/jaka_driver/set_compliance_profile",
    [this](const std::shared_ptr<massage_msgs::srv::SetComplianceProfile::Request> request,
      std::shared_ptr<massage_msgs::srv::SetComplianceProfile::Response> response) {
      ComplianceJson q;q["sensor_compensation"]=request->sensor_compensation;q["compliance_type"]=request->compliance_type;
      q["compliance_linear_speed_limit_mm_s"]=request->compliance_linear_speed_limit_mm_s;
      q["compliance_angular_speed_limit_rad_s"]=request->compliance_angular_speed_limit_rad_s;
      q["approach_linear_speed_limit_mm_s"]=request->approach_linear_speed_limit_mm_s;
      q["approach_angular_speed_limit_rad_s"]=request->approach_angular_speed_limit_rad_s;
      try {
        if(!request->restore_of_operation_id.empty())q["restore_of_operation_id"]=request->restore_of_operation_id;
        if(!request->expected_current_context_json.empty()){
          try {q["expected_current_context"]=compliance_parse_json(request->expected_current_context_json);}
          catch(const std::exception & e) {q["local_input_error"]=e.what();}
        }
        if(!request->selected_groups.empty())for(auto & g:request->selected_groups)q["selected_groups"].append(g);
        auto result=operations_.configure(q);
        response->operation_id=result["operation_id"].asString();response->result=result["result"].asString();
        response->operation_json=compliance_json_text(result);response->message=result["reason"].asString();response->success=result["success"].asBool();
        response->error_code=response->result=="configuration_acknowledged_observation_pending"?0:(response->success?0:-1);
        const auto actual=result["actual_configuration"];
        // The JSON validity contract is authoritative. Legacy scalars are explicitly invalid sentinels.
        response->actual_sensor_compensation=actual.isMember("sensor_compensation")?actual["sensor_compensation"].asInt():-1;
        response->actual_compliance_type=actual.isMember("compliance_type")?actual["compliance_type"].asInt():-1;
        const auto value=[&](const char * k){return actual.isMember(k)&&actual[k].isNumeric()?actual[k].asDouble():std::numeric_limits<double>::quiet_NaN();};
        response->actual_compliance_linear_speed_limit_mm_s=value("compliance_linear_speed_limit_mm_s");
        response->actual_compliance_angular_speed_limit_rad_s=value("compliance_angular_speed_limit_rad_s");
        response->actual_approach_linear_speed_limit_mm_s=value("approach_linear_speed_limit_mm_s");
        response->actual_approach_angular_speed_limit_rad_s=value("approach_angular_speed_limit_rad_s");
      }catch(const std::exception & e) {response->success=false;response->error_code=-1;response->result="rejected_before_write";response->message=e.what();}
    },rmw_qos_profile_services_default,group);
  query_=node->create_service<massage_msgs::srv::GetComplianceOperation>("/jaka_driver/get_compliance_operation",
    [this](const std::shared_ptr<massage_msgs::srv::GetComplianceOperation::Request> request,
      std::shared_ptr<massage_msgs::srv::GetComplianceOperation::Response> response) {
      try {auto result=operations_.query(request->operation_id);response->success=result["success"].asBool();response->result=result["result"].asString();response->operation_json=compliance_json_text(result);}
      catch(const std::exception & e){response->success=false;response->result="unknown_operation";ComplianceJson j;j["reason"]=e.what();response->operation_json=compliance_json_text(j);}
    },rmw_qos_profile_services_default,query_group_);
  read_=node->create_service<std_srvs::srv::Trigger>("/jaka_driver/get_compliance_configuration",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      try {auto result=operations_.read_context();response->success=true;for(const auto & k:result["reads"].getMemberNames())if(!result["reads"][k]["valid"].asBool())response->success=false;response->message=compliance_json_text(result);}
      catch(const std::exception & e){response->success=false;response->message=e.what();}
    },rmw_qos_profile_services_default,group);
}
}
