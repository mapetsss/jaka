#include "massage_jaka/force_preparation_service.hpp"
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_msgs/host_read_clock.hpp"
// Preparation-only assembly of the exact component used by technique_task_real_node.
// No motion planner, SDK session, force START, FT zero, or contact request is created.
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<rclcpp::Node>("force_control_session");
    auto profile=massage_task::load_press_force_profile(node);
    const auto target=node->declare_parameter<double>("target_normal_force",0.0);
    auto sources=std::make_shared<massage_jaka::FeedbackSourceRegistry>(node);
    massage_jaka::JakaNativeForceConfig config;config.sources=sources;
    config.wrench_topic="/jaka_driver/wrench_world_tcp";
    config.feedback_timeout=profile.feedback_timeout>0?profile.feedback_timeout:massage_msgs::FeedbackTimingPolicy::control_seconds;
    config.damping[2]=profile.damping;config.rebound[2]=profile.rebound;
    config.compliance_speed_mm_s=profile.compliance_speed*1000;
    config.approach_speed_mm_s=profile.load_speed*1000;config.angular_speed_rad_s=profile.angular_speed;
    auto force=std::make_shared<massage_jaka::JakaNativeForceController>(node,config);
    auto session=std::make_shared<massage_jaka::ForceControlSession>(node,sources,
      [force,profile,target](const massage_motion::ComplianceRequest &r)
        -> massage_motion::ComplianceOperationResult {
        const auto error=profile.validate(target);
        if(!error.empty()) {
          massage_motion::ComplianceOperationResult rejected;
          rejected.result={false,massage_motion::ComplianceError::kInvalidRequest,0,
            "PARAMETERS_UNAVAILABLE: "+error+"; no CONFIGURE/START/motion sent",massage_motion::ComplianceStatus::kIdle};
          rejected.evidence={"CONFIGURE",massage_motion::CommandDelivery::kNotSent,
            massage_motion::CommandOutcome::kRejected,rejected.result.message,false,{}};
          if(!r.request_id.empty())rejected.evidence.command_identity.logical_request_id=r.request_id;
          // No outgoing command or observation: target/snapshot remain unavailable.
          return rejected;
        }
        return force->configure(r);
      });
    massage_jaka::ForcePreparationService service(node,session,[profile,target] {
      massage_task::MassageTaskRequest r;r.task_id="prepare/"+std::to_string(massage_msgs::host_clock::monotonic_ns());
      r.press_force_profile=profile;r.press_force.target_normal_force=target;
      return massage_task::make_press_force_request(r,0);
    });
    RCLCPP_INFO(node->get_logger(),"FORCE_PREPARATION_SERVICE_READY policy=%s profile=%s revision=%llu control_limit_ns=%lld state_wait_ns=%lld target_N=%.6f profile_ready=%d",
      massage_msgs::FeedbackTimingPolicy::version,profile.id.c_str(),static_cast<unsigned long long>(profile.revision),
      static_cast<long long>(massage_msgs::FeedbackTimingPolicy::nanoseconds(config.feedback_timeout)),
      static_cast<long long>(massage_msgs::FeedbackTimingPolicy::nanoseconds(config.state_response_timeout)),target,profile.ready);
    rclcpp::spin(node);
  } catch(const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("force_preparation"),"%s",e.what());rclcpp::shutdown();return 2;
  }
  rclcpp::shutdown();return 0;
}
