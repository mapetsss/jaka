// Test-only executable: no JAKA SDK linkage, login, driver startup or device I/O.
#include <cstdlib>
#include <iostream>
#include <thread>
#include "compliance_test_device.hpp"
#include "jaka_driver/compliance_server.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
int main(int argc,char ** argv) {
  const char * domain=std::getenv("ROS_DOMAIN_ID"), * expected=std::getenv("JAKA_TEST_DOMAIN_ID"),
    * local=std::getenv("ROS_LOCALHOST_ONLY");
  if (!domain || !expected || !local || std::string(local)!="1" ||
      std::string(domain)!=expected || std::string(domain)=="0" || std::string(domain)=="66") {
    std::cerr<<"Refusing real/unknown environment before rclcpp init\n";return 64;
  }
  if (argc!=4) {std::cerr<<"journal_root delayed|normal lifetime_seconds\n";return 64;}
  const bool delayed=std::string(argv[2])=="delayed";
  const double lifetime=std::stod(argv[3]);
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("compliance_sdk_stub");
  compliance_test::Device device;
  std::mutex sdk;
  std::atomic<bool> logged{true};
  std::atomic<jaka_driver::ControlOwner> owner{jaka_driver::ControlOwner::kIdle};
  jaka_driver::ComplianceOperations operations(device,sdk,logged,owner,argv[1],.5,.15);
  auto configuration=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto feedback=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  jaka_driver::ComplianceServer bridge(node,operations,configuration);
  auto diagnostic=node->create_publisher<std_msgs::msg::String>("/jaka_driver/controller_diagnostics",100);
  auto wrench=node->create_publisher<geometry_msgs::msg::WrenchStamped>("/jaka_driver/wrench",100);
  auto world=node->create_publisher<geometry_msgs::msg::WrenchStamped>("/jaka_driver/wrench_world_tcp",100);
  auto tcp=node->create_publisher<geometry_msgs::msg::TwistStamped>("/jaka_driver/tool_position",100);
  auto joints=node->create_publisher<sensor_msgs::msg::JointState>("/joint_states",100);
  auto status=node->create_publisher<massage_msgs::msg::RobotMsg>("/jaka_driver/robot_states",100);
  int64_t configured=0;bool fault_sent=false;
  const auto start=std::chrono::steady_clock::now();
  auto timer=node->create_wall_timer(std::chrono::milliseconds(20),[&] {
    const auto now=jaka_driver::compliance_now_ns();
    if (device.total_writes.load()>=3 && !configured) configured=now;
    const bool fault=delayed && configured && !fault_sent && now-configured>150000000;
    if (fault) fault_sent=true;
    jaka_driver::ControllerDiagnostic f;f.valid=true;f.controller_code=fault?983151:0;
    f.controller_text=fault?"synthetic delayed old function called":"";
    f.motion_state=fault?4:0;f.power_state=f.servo_state=1;f.collision_state=0;f.read_monotonic_ns=now;
    std_msgs::msg::String d;d.data=jaka_driver::compliance_json_text(operations.ingest(f));diagnostic->publish(d);
    geometry_msgs::msg::WrenchStamped w;w.header.stamp=node->now();w.header.frame_id="synthetic_source";
    w.wrench.force.x=31;w.wrench.force.z=2;w.wrench.torque.y=.04;wrench->publish(w);
    w.header.frame_id="synthetic_world_tcp_derived_same_sensor";world->publish(w);
    geometry_msgs::msg::TwistStamped p;p.header.stamp=node->now();p.header.frame_id="jaka_user_frame_0";tcp->publish(p);
    sensor_msgs::msg::JointState j;j.header.stamp=node->now();j.position={0,0,0,0,0,0};joints->publish(j);
    massage_msgs::msg::RobotMsg state;state.motion_state=f.motion_state;state.power_state=state.servo_state=1;status->publish(state);
    if (std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()>lifetime) rclcpp::shutdown();
  },feedback);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),3);
  executor.add_node(node);executor.spin();
  rclcpp::shutdown();return 0;
}
