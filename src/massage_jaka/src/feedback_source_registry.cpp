#include "massage_jaka/feedback_source_registry.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <iomanip>
#include <sstream>
#include <rmw/qos_profiles.h>
namespace massage_jaka {
const std::array<std::string,6> FeedbackSourceRegistry::topics{
  "/jaka_driver/robot_states","/jaka_driver/tool_position","/joint_states",
  "/jaka_driver/wrench","/jaka_driver/wrench_world_tcp","/jaka_driver/controller_diagnostics"};
FeedbackSourceRegistry::FeedbackSourceRegistry(rclcpp::Node::SharedPtr node,std::string expected)
:node_(std::move(node)),expected_(std::move(expected)),started_(std::chrono::steady_clock::now()) {
  management_=std::make_unique<massage_motion::ExecutionCallbackExecutor>(node_);
  timer_=node_->create_wall_timer(std::chrono::milliseconds(200),[this]{refresh();},management_->group());
}
FeedbackSourceRegistry::~FeedbackSourceRegistry(){timer_->cancel();management_.reset();}
FeedbackSourceRegistry::Status FeedbackSourceRegistry::status() const {std::lock_guard<std::mutex> lock(mutex_);return status_;}
bool FeedbackSourceRegistry::accepts(const std::string &topic,const rclcpp::MessageInfo &info) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found=bindings_.find(topic);
  return status_.confirmed && !status_.fault && found!=bindings_.end() &&
    std::equal(found->second.begin(),found->second.end(),info.get_rmw_message_info().publisher_gid.data);
}
void FeedbackSourceRegistry::refresh() {
  static const std::array<std::string,6> types{"massage_msgs/msg/RobotMsg","geometry_msgs/msg/TwistStamped",
    "sensor_msgs/msg/JointState","geometry_msgs/msg/WrenchStamped","geometry_msgs/msg/WrenchStamped","std_msgs/msg/String"};
  const std::map<std::string,std::string> services{
    {"/jaka_driver/login","std_srvs/srv/Trigger"},{"/jaka_driver/power_on","std_srvs/srv/Trigger"},
    {"/jaka_driver/enable_robot","std_srvs/srv/Trigger"},{"/jaka_driver/stop_move","std_srvs/srv/Trigger"},
    {"/jaka_driver/native_force_control","massage_msgs/srv/NativeForceControl"},
    {"/jaka_driver/execute_joint_move/_action/send_goal","massage_msgs/action/ExecuteJointMove_SendGoal"},
    {"/jaka_driver/execute_cartesian_move/_action/send_goal","massage_msgs/action/ExecuteCartesianMove_SendGoal"}};
  bool complete=true,conflict=false;std::string reason="SOURCES_CONFIRMED";
  std::map<std::string,std::array<uint8_t,RMW_GID_STORAGE_SIZE>> found;
  std::vector<std::string> evidence;
  try {
    auto nodes=node_->get_node_names();
    if(std::count(nodes.begin(),nodes.end(),"/"+expected_)>1){conflict=true;reason="DUPLICATE_DRIVER_NODE";}
    for(std::size_t i=0;i<topics.size();++i) {
      const auto endpoints=node_->get_publishers_info_by_topic(topics[i]);
      if(endpoints.empty()){complete=false;reason="ENDPOINT_ABSENT:"+topics[i];continue;}
      if(endpoints.size()!=1){conflict=true;reason="DUPLICATE_PUBLISHER:"+topics[i];continue;}
      const auto &p=endpoints.front();
      if(p.topic_type()!=types[i]){conflict=true;reason="WRONG_TYPE:"+topics[i];continue;}
      if(p.node_name()=="_NODE_NAME_UNKNOWN_" || p.node_namespace()=="_NODE_NAMESPACE_UNKNOWN_") {
        complete=false;reason="IDENTITY_PENDING:"+topics[i];continue;
      }
      if(p.node_name()!=expected_ || p.node_namespace()!="/"){conflict=true;reason="FOREIGN_PUBLISHER:"+topics[i];continue;}
      const auto qos=p.qos_profile().get_rmw_qos_profile();
      rmw_qos_compatibility_type_t compat;char why[512]{};
      auto reader=rmw_qos_profile_sensor_data;reader.depth=1;
      if(rmw_qos_profile_check_compatible(qos,reader,&compat,why,sizeof(why))!=RMW_RET_OK) {
        complete=false;reason="QOS_UNAVAILABLE:"+topics[i];continue;
      }
      if(compat==RMW_QOS_COMPATIBILITY_ERROR){conflict=true;reason="QOS_INCOMPATIBLE:"+topics[i];continue;}
      found[topics[i]]=p.endpoint_gid();
      std::ostringstream row;row<<topics[i]<<" gid=";
      for(auto x:p.endpoint_gid())row<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(x);
      row<<" reliability="<<qos.reliability<<" depth="<<std::dec<<qos.depth;
      row<<" qos_prediction="<<(compat==RMW_QOS_COMPATIBILITY_WARNING?"unavailable":"compatible")<<" reason="<<why;
      evidence.push_back(row.str());
    }
    std::map<std::string,int> owners;
    for(const auto &n:node_->get_node_graph_interface()->get_node_names_and_namespaces()) {
      for(const auto &s:node_->get_service_names_and_types_by_node(n.first,n.second)) {
        auto required=services.find(s.first);if(required==services.end())continue;
        ++owners[s.first];
        if(n.first!=expected_ || n.second!="/" || s.second!=std::vector<std::string>{required->second}) {
          conflict=true;reason="ILLEGAL_SERVICE_ACTION_OWNER:"+s.first;
        }
      }
    }
    const auto global=node_->get_service_names_and_types();
    for(const auto &s:services) {
      auto endpoint=global.find(s.first);
      if(endpoint!=global.end() && endpoint->second!=std::vector<std::string>{s.second}){conflict=true;reason="WRONG_SERVICE_ACTION_TYPE:"+s.first;}
      if(owners[s.first]>1){conflict=true;reason="DUPLICATE_SERVICE_ACTION:"+s.first;}
      if(owners[s.first]==0){complete=false;reason="SERVICE_ACTION_IDENTITY_PENDING:"+s.first;}
    }
  } catch(const std::exception &e){complete=false;reason="GRAPH_UNAVAILABLE:"+std::string(e.what());}
  std::lock_guard<std::mutex> lock(mutex_);
  if(status_.fault)return;
  if(status_.confirmed && (!complete || found!=bindings_)){conflict=true;reason="BOUND_SOURCE_CHANGED:"+reason;}
  if(!complete && std::chrono::steady_clock::now()>discovery_deadline()){conflict=true;reason="DISCOVERY_DEADLINE:"+reason;}
  const bool first_confirmation=complete && !conflict && !status_.confirmed;
  if(reason!=status_.reason || first_confirmation || conflict) {
    RCLCPP_INFO(node_->get_logger(),"SOURCE_REGISTRY confirmed=%d fault=%d reason=%s matched_count=unavailable device_authentication=unavailable",complete&&!conflict,conflict,reason.c_str());
    if(first_confirmation)for(const auto &row:evidence)RCLCPP_INFO(node_->get_logger(),"SOURCE_ENDPOINT %s",row.c_str());
  }
  status_.confirmed=complete&&!conflict;status_.fault=conflict;status_.reason=reason;
  if(first_confirmation){bindings_=std::move(found);status_.confirmed_ns=massage_msgs::host_clock::monotonic_ns();}
  if(conflict)bindings_.clear();
}
}
