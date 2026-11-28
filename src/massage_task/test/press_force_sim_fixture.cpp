#include "massage_task/press_wrench_recording.hpp"
// 仅用于测试的三滑块被控对象适配器；正式任务和原生 ROS 适配器按原实现运行。
// 机械臂 IK、碰撞和旋转须另外核验。
#include <charconv>
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include <cstdlib>
#include <iostream>
#include <memory>
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_task/native_contact_motion_executor.hpp"
#include "massage_task/technique_task_ros_interface.hpp"

using namespace massage_motion;
using namespace massage_task;
namespace
{
PressForceProfile fixture_profile()
{
  PressForceProfile p;
  p.ready=p.scene_confirmed=p.no_contact_confirmed=p.mode_switch_confirmed=p.sensor_frame_confirmed=true;
  p.id="isolated_slider";p.point_id="slider_surface";p.scene_object_id="slider_pad";p.revision=1;p.tool_id=1;
  p.surface={0,0,0};p.fixture_center={0,0,-.025};p.fixture_size={.4,.4,.05};
  p.point_tolerance=.001;p.surface_uncertainty=p.tcp_uncertainty=.0001;p.margin=.0005;
  p.clearance=.012;p.position_tolerance=.0005;p.minimum_clearance=.005;
  p.maximum_depth=.008;p.maximum_lateral=.002;p.maximum_joint_displacement=.5;
  p.maximum_total_displacement=p.maximum_release_distance=.024;
  p.minimum_force=.5;p.maximum_target_force=3;p.maximum_normal_force=6;
  p.maximum_wrench={6,6,6,1,1,1};p.maximum_sensor_wrench=p.maximum_wrench;
  p.contact_threshold=.3;p.release_threshold=.1;p.release_torque_threshold=.1;
  p.contact_duration=.06;p.stable_duration=.12;p.stable_tolerance=.15;p.hold_tolerance=.25;
  p.unstable_grace=.5;p.hold_wall_margin=2;p.release_confirmation_duration=.1;
  p.search_timeout=5;p.build_timeout=5;p.release_timeout=6;p.session_timeout=35;p.feedback_timeout=.2;
  p.load_speed=p.release_speed=.005;p.compliance_speed=.008;
  p.load_acceleration=p.release_acceleration=.05;p.angular_speed=.1;p.damping=10;
  p.native_force_sign=-1;p.compressive_force_sign=1;p.maximum_cycles=2;
  return p;
}
class SliderPlanner final : public IMotionPlanner
{
public:
  PlanResult plan(const MotionRequest & r) override
  {
    PlanResult p;
    const auto * target=std::get_if<PoseTarget>(&r.target);
    if (!target || target->pose.header.frame_id!="world") return p;
    const auto & v=target->pose.pose.position;
    if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
      std::hypot(v.x,v.y)>.002 || v.z<-.008-1e-9 || v.z>.012+1e-9) return p;
    p.success=true;p.planner_id="test_three_slider_only";
    p.trajectory.joint_trajectory.joint_names={"joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"};
    trajectory_msgs::msg::JointTrajectoryPoint point;point.positions=std::vector<double>(6,0);
    p.trajectory.joint_trajectory.points.push_back(point);point.time_from_start.sec=6;
    p.trajectory.joint_trajectory.points.push_back(point);
    return p;
  }
};
class SliderTransfer final : public ITrajectoryExecutor
{
public:
  explicit SliderTransfer(std::shared_ptr<massage_jaka::JakaNativeCartesianExecutor> ex):ex_(std::move(ex)){}
  ExecutionResult execute(const ExecutionRequest & r) override
  {
    auto request=r;
    // 此被控对象仅支持平移，不证明原生机器人 PTP 或旋转能力。
    if (request.motion_type!=MotionType::kPtp) return {};
    request.motion_type=MotionType::kLin;request.desired_cartesian_speed_m_s=.005;
    return ex_->execute(request);
  }
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return ex_->execution_responsibility();}
  massage_motion::CancelRequestResult request_cancel() override
  {return ex_->request_cancel();}
  bool cancel() override {return ex_->cancel();}
  ExecutionStatus status() const override {return ex_->status();}
private:
  std::shared_ptr<massage_jaka::JakaNativeCartesianExecutor> ex_;
};
class SliderGates final : public ITechniqueTrajectoryPlanner, public IToolAlignmentValidator,
  public IReturnTrajectorySafetyValidator
{
public:
  PlanResult plan(const TechniquePath &,const moveit_msgs::msg::RobotState &,bool) override {return PlanResult();}
  ToolAlignmentMetrics validate_trajectory(const moveit_msgs::msg::RobotTrajectory &,const ToolAlignmentGateConfig &) override
  {ToolAlignmentMetrics m;m.valid=m.accepted=true;return m;}
  ToolAlignmentMetrics validate_current(const std::string &,const ToolAlignmentGateConfig &) override
  {ToolAlignmentMetrics m;m.valid=m.accepted=true;return m;}
  ReturnTrajectorySafetyResult validate(const moveit_msgs::msg::RobotTrajectory &,const ReturnTrajectorySafetyConfig &) override
  {return {true,true,"synthetic slider transfer gate"};}
};
class SliderFt final : public IForceTorqueManager
{
public:
  explicit SliderFt(std::shared_ptr<IComplianceController> f):force_(std::move(f)){}
  ForceTorqueResult zero_and_validate() override
  {
    const auto f=force_->feedback();
    const bool valid=!f.stale && f.mode_valid && !f.force_enabled && f.tcp_position[2]>.011 &&
      std::abs(f.wrench[2])<.1 && force_->force_session_id().empty();
    return {valid,"fixture baseline validation only; no real FT zero",0};
  }
private:
  std::shared_ptr<IComplianceController> force_;
};
class SliderScene final : public IContactSceneManager
{
public:
  bool prepare() override {return true;}
  bool allow_tool_contact(bool) override {return true;}
  bool restore() override {return true;}
};
}
int main(int argc,char ** argv)
{
  const char * raw=std::getenv("ROS_DOMAIN_ID"),* agreement=std::getenv("JAKA_FIXTURE_DOMAIN_ID");
  const char * local=std::getenv("ROS_LOCALHOST_ONLY");
  int domain=0;const std::string text=raw?raw:"";
  const auto parsed=std::from_chars(text.data(),text.data()+text.size(),domain);
  if (!agreement || text!=agreement || parsed.ec!=std::errc{} || parsed.ptr!=text.data()+text.size() ||
    domain<1 || domain>101 || domain==66 || !local || std::string(local)!="1") return 2;
  rclcpp::InitOptions init;init.set_domain_id(domain);rclcpp::init(argc,argv,init);
  auto node=std::make_shared<rclcpp::Node>("press_force_sim_fixture",rclcpp::NodeOptions().arguments(
    {"--ros-args","-r","/jaka_driver/tool_position:=/fixture/tcp"}));
  int code=0;
  try {
    const auto p=fixture_profile();
    if (!p.validate(2).empty()) throw std::runtime_error(p.validate(2));
    auto planner=std::make_shared<SliderPlanner>();auto gates=std::make_shared<SliderGates>();
    massage_jaka::JakaNativeForceConfig fc;
    fc.service="/fixture/force";fc.wrench_topic="/fixture/wrench";fc.wrench_frame="world";
    fc.joint_topic="/fixture/joints";fc.damping[2]=p.damping;fc.compliance_speed_mm_s=p.compliance_speed*1000;
    fc.approach_speed_mm_s=p.load_speed*1000;fc.angular_speed_rad_s=p.angular_speed;
    fc.feedback_timeout=p.feedback_timeout;fc.service_timeout=1;
    jaka::test::require_graph(node,{"press_force_sim_fixture","press_force_mujoco_bridge","press_force_sim_client"},
      {{"/fixture/force","press_force_mujoco_bridge"},{"/fixture/rapid","press_force_mujoco_bridge"},
       {"/fixture/motion/_action/send_goal","press_force_mujoco_bridge"}},
      {{"/fixture/wrench","press_force_mujoco_bridge"},{"/fixture/joints","press_force_mujoco_bridge"},{"/fixture/tcp","press_force_mujoco_bridge"}});
    auto force=std::make_shared<massage_jaka::JakaNativeForceController>(node,fc);
    massage_jaka::JakaNativeCartesianExecutorConfig cc;
    cc.action_name="/fixture/motion";cc.rapid_rate_service="/fixture/rapid";cc.joint_state_topic="/fixture/joints";
    cc.action_server_timeout=2;cc.translation_tolerance_mm=.5;
    auto free=std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node,cc);
    cc.force_session_id=[force]{return force->session_id();};
    auto backend=std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node,cc);
    auto contact=std::make_shared<NativeContactMotionExecutor>(backend,planner,force);
    auto machine=std::make_shared<MassageTaskStateMachine>(planner,gates,gates,gates,
      std::make_shared<SliderTransfer>(free),force,std::make_shared<SliderFt>(force),std::make_shared<SliderScene>(),contact);
    TechniqueTaskDispatcherConfig config;config.base_request.press_force_profile=p;
    const char *record_root=std::getenv("JAKA_FIXTURE_RECORD_ROOT");
    if(!record_root || !*record_root)throw std::runtime_error("isolated fixture recording root is required");
    config.recording.required=true;config.recording.root=record_root;
    config.recording.wrench_topics={"/fixture/wrench"};
    config.recording.wrench_processing={"isolated_plant_wrench"};config.recording.wrench_parents={""};
    config.base_request.native_cartesian_max_speed=.1;config.base_request.native_cartesian_max_acceleration=.5;
    auto dispatcher=std::make_shared<TechniqueTaskDispatcher>(machine,config);
    auto recording_taps=attach_press_wrench_recording(node,dispatcher,config.recording);
    auto orchestrator=std::make_shared<TechniqueTaskOrchestrator>(dispatcher,false);
    TechniqueTaskRosInterfaceNames names;names.expected_environment=TechniqueTaskEnvironment::kSimulation;
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),4);
    executor.add_node(node);
    const auto ready_deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    bool ready=false;
    while (std::chrono::steady_clock::now()<ready_deadline && rclcpp::ok()) {
      executor.spin_some();const auto f=force->feedback();
      ready=!f.stale && f.mode_valid && f.tcp_age<=p.feedback_timeout && f.mode_age<=p.feedback_timeout;
      if (ready) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (!ready) throw std::runtime_error("fixture initial force/TCP/mode feedback not ready");
    auto interface=std::make_shared<TechniqueTaskRosInterface>(node,orchestrator,names);
    executor.spin();executor.remove_node(node);
    interface.reset();orchestrator.reset();machine.reset();contact.reset();backend.reset();free.reset();force.reset();
  } catch (const std::exception & e) {std::cerr<<e.what()<<'\n';code=1;}
  node.reset();rclcpp::shutdown();return code;
}
