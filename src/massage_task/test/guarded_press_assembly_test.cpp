// Cross-layer software fixture. Only these local fake ROS endpoints are started;
// no driver, vendor SDK, or robot connection exists in this executable.
#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include "current_technique_test_support.hpp"
#include "massage_jaka/guarded_position_controller.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_task/guarded_press_cycle.hpp"
#include "massage_task/current_native_backend.hpp"
#include "massage_task/native_contact_motion_executor.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <mutex>
#include <atomic>
#include "tf2/LinearMath/Quaternion.h"
#include <thread>

namespace {
using namespace massage_task;
using namespace massage_motion;
using namespace std::chrono_literals;
using Service=massage_msgs::srv::GuardedPositionControl;
using Action=massage_msgs::action::ExecuteCartesianMove;
using Handle=rclcpp_action::ServerGoalHandle<Action>;
struct Plant {
  std::mutex mutex;
  double z=.02,force=0;
  std::array<double,3> rpy{0,0,0};
  bool active=false,moving=false,learning=false,unhealthy=false,no_target=false;
  std::string id,completed;
  std::uint64_t batch=0;
  std::optional<massage_msgs::msg::FeedbackReadBatch> upper,lower;
  std::vector<Action::Goal> goals;
  std::vector<std::uint8_t> commands;
  std::shared_ptr<Handle> handle;
  int ticks=0,starts=0,completes=0,cancels=0;
  void command(const Service::Request &q,Service::Response &r) {
    std::lock_guard<std::mutex> lock(mutex);
    commands.push_back(q.command);r.success=true;r.command_id=q.command_id;
    if(q.command==q.START){++starts;active=true;id=q.guard_id;}
    if(q.command==q.STOP){moving=false;}
    if(q.command==q.REGISTER_UPPER)upper=q.witness;
    if(q.command==q.REGISTER_LOWER)lower=q.witness;
    if(q.command==q.COMPLETE){++completes;active=false;completed=id;id.clear();}
    r.active=active;r.guard_id=id;r.completed_guard_id=completed;
    r.motion_active=moving;r.motion_stopped=!moving;
    r.completion_confirmed=!active&&!completed.empty();
    r.configuration_unchanged=true;r.unloaded=force<=.1;r.separated=r.unloaded&&z>=.005;
    r.upper_registered=upper.has_value();r.lower_registered=lower.has_value();
    if(upper){r.upper_witness=*upper;r.upper_world_wrench=upper->compensated_wrench_raw;}
    if(lower){r.lower_witness=*lower;r.lower_world_wrench=lower->compensated_wrench_raw;}
    auto &b=r.read_batch;
    b.valid=b.mode_valid=b.tool_valid=b.joints_valid=true;
    b.sensor_health_available=true;b.sensor_healthy=!unhealthy;
    b.robot_state_valid=b.robot_powered=b.robot_enabled=b.robot_motion_allowed=true;
    b.robot_idle=!moving;b.tool_id=1;b.user_frame_id=0;b.force_frame=1;b.torque_reference=1;
    b.feedback_source="state_sdk";b.host_id=massage_msgs::host_clock::host_id();
    b.boot_id=massage_msgs::host_clock::boot_id();b.reader_instance_id="guarded_assembly_reader";
    b.batch_id=++batch;b.start_monotonic_ns=b.end_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
    b.start_unix_ns=b.end_unix_ns=massage_msgs::host_clock::unix_ns();
    b.tool_tcp_mm_rad={0,0,50,0,0,0};b.tcp_raw_mm_rad={0,0,z*1000,rpy[0],rpy[1],rpy[2]};
    b.compensated_wrench_raw={0,0,force,0,0,0};r.world_wrench=b.compensated_wrench_raw;
    for(const auto *name:{"mode","get_tcp_position","get_torque_sensor_data","get_ft_ctrl_frame",
      "get_torque_ref_point","get_joint_position","get_tool_id","get_tool_data","get_user_frame_id","get_robot_status_simple",
      "get_motion_status","get_program_state","is_in_drag_mode"}){
      b.signal_names.push_back(name);b.signal_error_codes.push_back(0);
      b.signal_start_monotonic_ns.push_back(b.start_monotonic_ns);
      b.signal_end_monotonic_ns.push_back(b.end_monotonic_ns);
    }
    r.response_send_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
    r.response_send_unix_ns=massage_msgs::host_clock::unix_ns();
  }
  void accept(const std::shared_ptr<Handle> &h){
    std::lock_guard<std::mutex> lock(mutex);handle=h;goals.push_back(*h->get_goal());
    moving=true;learning=goals.back().guarded_position_purpose==0&&!lower;ticks=0;
  }
  void tick(){
    std::lock_guard<std::mutex> lock(mutex);
    if(!handle)return;
    if(handle->is_canceling()){
      moving=false;++cancels;auto r=std::make_shared<Action::Result>();r->stop_confirmed=true;
      handle->canceled(r);handle.reset();return;
    }
    if(!moving)return;
    const auto &g=*handle->get_goal();++ticks;
    if(learning){
      if(lower)return; // hold the exact taught lower witness until acknowledged cancel
      // This successful plant holds its first target-force position while the
      // ROS witness/cancel round trip completes. Continuing timer-driven steps
      // here made success depend on service latency rather than core behavior.
      z=.02-std::min(ticks,4)*.0003;
      force=no_target?.2:(ticks<2?.3:ticks<4?.6:1.0);
      return;
    }
    if(ticks<4)return;
    z=g.target_pose[2]*.001;
    force=g.guarded_position_purpose==2?0:g.guarded_position_purpose==1?.6:.9;
    moving=false;auto r=std::make_shared<Action::Result>();r->success=r->stop_confirmed=true;
    handle->succeed(r);handle.reset();
  }
};
class Planner final:public IMotionPlanner {
public:
  PlanResult plan(const MotionRequest &q)override{
    PlanResult p;p.success=q.start_state.has_value();p.planner_id="assembly_synthetic_planner";
    if(!p.success)return p;
    auto &t=p.trajectory.joint_trajectory;t.joint_names=q.start_state->joint_state.name;t.points.resize(2);
    for(auto &v:t.points)v.positions=q.start_state->joint_state.position;
    t.points.back().time_from_start.nanosec=100000000;return p;
  }
};
class Scene final:public IContactSceneManager {
public:int prepares=0,restores=0;
  bool prepare()override{++prepares;return true;}
  bool allow_tool_contact(bool)override{return true;}
  bool restore()override{++restores;return true;}
};
class GuardedPressAssemblyTest:public testing::Test {
protected:
  static void SetUpTestSuite(){rclcpp::InitOptions options;options.set_domain_id(jaka::test::isolated_domain());rclcpp::init(0,nullptr,options);}
  static void TearDownTestSuite(){rclcpp::shutdown();}
  void SetUp()override{
    node=std::make_shared<rclcpp::Node>("guarded_press_assembly_fixture");
    group=node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service=node->create_service<Service>("/guarded_assembly/guard",
      [this](Service::Request::SharedPtr q,Service::Response::SharedPtr r){plant.command(*q,*r);},rmw_qos_profile_services_default,group);
    rate=node->create_service<massage_msgs::srv::GetRapidRate>("/guarded_assembly/rate",
      [this](massage_msgs::srv::GetRapidRate::Request::SharedPtr, massage_msgs::srv::GetRapidRate::Response::SharedPtr r){r->success=true;r->rapid_rate=rapid_rate.load();},rmw_qos_profile_services_default,group);
    action=rclcpp_action::create_server<Action>(node,"/guarded_assembly/move",
      [this](const auto &,std::shared_ptr<const Action::Goal> g){
        std::lock_guard<std::mutex> lock(plant.mutex);
        if(g->guarded_position_id!=plant.id||!g->force_session_id.empty()||g->motion_type!=g->LINEAR)
          return rclcpp_action::GoalResponse::REJECT;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },[](auto){return rclcpp_action::CancelResponse::ACCEPT;},[this](auto h){plant.accept(h);},
      rcl_action_server_get_default_options(),group);
    joints=node->create_publisher<sensor_msgs::msg::JointState>("/guarded_assembly/joints",rclcpp::SensorDataQoS());
    timer=node->create_wall_timer(5ms,[this]{
      plant.tick();sensor_msgs::msg::JointState j;j.header.stamp=node->now();
      for(int n=1;n<=6;++n)j.name.push_back("joint_"+std::to_string(n));j.position.assign(6,0.0);joints->publish(j);
    },group);
    executor.add_node(node);spin=std::thread([this]{executor.spin();});
    guard=std::make_shared<massage_jaka::JakaGuardedPositionController>(node,"/guarded_assembly/guard",200ms);
    massage_jaka::JakaNativeCartesianExecutorConfig ec;
    ec.action_name="/guarded_assembly/move";ec.rapid_rate_service="/guarded_assembly/rate";ec.joint_state_topic="/guarded_assembly/joints";
    ec.action_server_timeout=1;ec.result_grace_period=.5;
    cartesian=std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node,ec);
    cartesian->set_guarded_identity_provider([this]{return guard->motion_identity();});
    planner=std::make_shared<Planner>();scene=std::make_shared<Scene>();
    contact=std::make_shared<NativeContactMotionExecutor>(cartesian,planner,nullptr);
    core=make_guarded_press_cycle(guard,planner,contact,scene);
    backend=std::make_shared<NativeCurrentTechniqueBackend>(nullptr,planner,contact,cartesian,scene,[this]{return observe();});
    backend->set_guarded_press(core);
    MotionFlowConfig fc;fc.maximum_feedback_age_s=.2;
    for(int n=1;n<=6;++n)fc.joint_names.push_back("joint_"+std::to_string(n));
    flow=std::make_shared<MotionFlow>(fc,planner,cartesian,[this]{return observe();});
    config=current_test::config();config.press_maximum_travel_m=.003;config.translation_tolerance_m=.0002;
    config.force_profile.feedback_timeout=config.maximum_feedback_age_s=.2;
    config.force_profile.release_confirmation_duration=.01;
    runner=std::make_shared<CurrentTechniqueRunner>(flow,config,backend);
    jaka::test::require_graph(node,{"guarded_press_assembly_fixture"},
      {{"/guarded_assembly/guard","guarded_press_assembly_fixture"},{"/guarded_assembly/rate","guarded_press_assembly_fixture"}},
      {{"/guarded_assembly/joints","guarded_press_assembly_fixture"}});
    std::this_thread::sleep_for(30ms);
  }
  FlowObservation observe(){
    auto s=guard->state();const auto &f=s.feedback;const auto &b=f.read_batch;
    FlowObservation o;o.valid=s.success&&!f.stale;o.powered=b.robot_powered;o.enabled=b.robot_enabled;
    o.motion_allowed=b.robot_motion_allowed;o.idle=b.robot_idle;o.mode_valid=f.mode_valid;
    o.force_disabled=!f.force_enabled;o.recovery_required=s.active;o.tool_valid=b.tool_valid;
    o.tool_id=b.tool_id;o.user_frame_id=b.user_frame_id;o.tool_tcp_mm_rad=b.tool_tcp_mm_rad;
    o.source=b.host_id+"/"+b.boot_id+"/"+b.reader_instance_id+"/safety";o.sequence=b.batch_id;
    o.sampled_at=std::chrono::steady_clock::time_point(std::chrono::nanoseconds(b.start_monotonic_ns));
    o.state.is_diff=false;o.state.joint_state.name=f.joint_names;o.state.joint_state.position=f.joint_positions;
    geometry_msgs::msg::PoseStamped p;p.header.frame_id="world";
    tf2::Quaternion orientation;orientation.setRPY(b.tcp_raw_mm_rad[3],b.tcp_raw_mm_rad[4],b.tcp_raw_mm_rad[5]);
    p.pose.orientation.x=orientation.x();p.pose.orientation.y=orientation.y();
    p.pose.orientation.z=orientation.z();p.pose.orientation.w=orientation.w();
    p.pose.position.x=f.tcp_position[0];p.pose.position.y=f.tcp_position[1];p.pose.position.z=f.tcp_position[2];o.tcp=p;return o;
  }
  void TearDown()override{
    runner.reset();backend.reset();core.reset();contact.reset();cartesian.reset();guard.reset();
    executor.cancel();if(spin.joinable())spin.join();executor.remove_node(node);
  }
  Plant plant;rclcpp::Node::SharedPtr node;rclcpp::CallbackGroup::SharedPtr group;
  std::atomic<double> rapid_rate{1.0};
  rclcpp::Service<Service>::SharedPtr service;rclcpp::Service<massage_msgs::srv::GetRapidRate>::SharedPtr rate;
  rclcpp_action::Server<Action>::SharedPtr action;rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints;
  rclcpp::TimerBase::SharedPtr timer;rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(),4};std::thread spin;
  std::shared_ptr<massage_jaka::JakaGuardedPositionController> guard;
  std::shared_ptr<massage_jaka::JakaNativeCartesianExecutor> cartesian;
  std::shared_ptr<Planner> planner;std::shared_ptr<Scene> scene;std::shared_ptr<NativeContactMotionExecutor> contact;
  std::shared_ptr<IGuardedPressCycle> core;std::shared_ptr<NativeCurrentTechniqueBackend> backend;
  std::shared_ptr<MotionFlow> flow;std::shared_ptr<CurrentTechniqueRunner> runner;CurrentTechniqueConfig config;
};
TEST_F(GuardedPressAssemblyTest, TwoCyclesConsumeRealRosAdaptersAndSeparateFinalRelease){
  auto q=current_test::request(TechniquePathType::kPress);q.cycles=2;
  auto r=runner->run(q);ASSERT_TRUE(r.success)<<r.message;
  EXPECT_EQ(r.completed_cycles,2U);EXPECT_TRUE(r.press_positions_learned);
  EXPECT_GT(r.press_upper_pose.pose.position.z,r.press_lower_pose.pose.position.z);
  EXPECT_FALSE(r.recovery_required);EXPECT_TRUE(r.evidence.actual.force_disabled);
  ASSERT_TRUE(r.force_trigger_feedback);EXPECT_TRUE(r.force_trigger_feedback->session_id.empty());
  EXPECT_FALSE(r.force_trigger_feedback->force_enabled);
  EXPECT_EQ(plant.starts,1);EXPECT_EQ(plant.completes,1);EXPECT_EQ(scene->prepares,1);EXPECT_EQ(scene->restores,1);
  ASSERT_EQ(plant.goals.size(),5U);
  EXPECT_EQ(plant.goals[0].guarded_position_purpose,0U);EXPECT_EQ(plant.goals[1].guarded_position_purpose,1U);
  EXPECT_EQ(plant.goals[2].guarded_position_purpose,0U);EXPECT_EQ(plant.goals[3].guarded_position_purpose,1U);
  EXPECT_EQ(plant.goals[4].guarded_position_purpose,2U);
  for(const auto &g:plant.goals){EXPECT_TRUE(g.force_session_id.empty());EXPECT_EQ(g.linear_cycle_count,0U);EXPECT_DOUBLE_EQ(g.linear_hold_duration,0);}
  EXPECT_NEAR(plant.goals[2].target_pose[2]*.001,r.press_lower_pose.pose.position.z,1e-12);
  EXPECT_NEAR(plant.goals[4].target_pose[2],20,1e-12);
}
TEST_F(GuardedPressAssemblyTest, UnhealthyCanonicalSourceRejectsBeforeAnyMotion){
  {std::lock_guard<std::mutex> lock(plant.mutex);plant.unhealthy=true;}
  auto r=runner->run(current_test::request(TechniquePathType::kPress));
  EXPECT_FALSE(r.success);EXPECT_EQ(r.completed_cycles,0U);EXPECT_EQ(plant.starts,0);EXPECT_TRUE(plant.goals.empty());
}

TEST_F(GuardedPressAssemblyTest, AdaptivePressPreservesCyclesAcrossRapidRateClamping){
  rapid_rate.store(.2);
  config.force_profile.load_speed = config.force_profile.release_speed = .5;
  config.return_speed_m_s = .5;
  config.acceleration_m_s2 = 100;
  config.force_profile.load_acceleration = config.force_profile.release_acceleration = 100;
  runner = std::make_shared<CurrentTechniqueRunner>(flow,config,backend);
  auto q=current_test::request(TechniquePathType::kPress);
  q.frequency_per_min=6000;q.run_duration_s=.02;
  const auto result=runner->run(q);
  ASSERT_TRUE(result.success)<<result.message;
  EXPECT_EQ(result.completed_cycles,2U);
  EXPECT_GT(result.actual_run_duration_s,.02);
  bool at_program_bound=false;
  for(const auto &goal:plant.goals){
    EXPECT_LE(goal.speed,500);EXPECT_LE(goal.acceleration,2000);
    at_program_bound=at_program_bound || goal.speed==500;
  }
  EXPECT_TRUE(at_program_bound);
}
TEST_F(GuardedPressAssemblyTest, NonzeroRollPitchYawIsPreservedThroughCoreAndNativeGoalConversion){
  {std::lock_guard<std::mutex> lock(plant.mutex);plant.rpy={.2,-.1,.3};}
  auto q=current_test::request(TechniquePathType::kPress);q.cycles=1;
  auto r=runner->run(q);ASSERT_TRUE(r.success)<<r.message;
  EXPECT_EQ(r.completed_cycles,1U);ASSERT_EQ(plant.goals.size(),3U);
  tf2::Quaternion expected;expected.setRPY(.2,-.1,.3);
  ASSERT_TRUE(r.handoff);const auto &actual=r.handoff->actual_exit.tcp->pose.orientation;
  EXPECT_NEAR(actual.x,expected.x(),1e-12);EXPECT_NEAR(actual.y,expected.y(),1e-12);
  EXPECT_NEAR(actual.z,expected.z(),1e-12);EXPECT_NEAR(actual.w,expected.w(),1e-12);
  for(const auto &g:plant.goals){
    EXPECT_NEAR(g.target_pose[3],.2,1e-12);EXPECT_NEAR(g.target_pose[4],-.1,1e-12);
    EXPECT_NEAR(g.target_pose[5],.3,1e-12);
  }
}
} // namespace
