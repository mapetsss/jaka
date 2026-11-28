// BUILD_TESTING 专用集成入口：复用正式仿真规划与执行组件，不改写下发轨迹或注入场景。
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <thread>
#include "isolated_ros_test.hpp"
#include "rclcpp/rclcpp.hpp"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/pose_ik_competitive_planner.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_motion/named_joint_targets.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/simulation_technique_profile_planner.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"
#include "massage_task/live_plan_reuse_validator.hpp"

namespace
{
void assert_mujoco_sources(const rclcpp::Node::SharedPtr & node)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  do {
    for (const auto & name : node->get_node_names())
      if (name.find("driver") != std::string::npos)
        throw std::runtime_error("测试域发现驱动节点，拒绝发送运动");
    const auto sources = node->get_publishers_info_by_topic("/joint_states");
    if (sources.size() == 1U && sources.front().node_name() == "massage_mujoco" &&
      sources.front().node_namespace() == "/") return;
    if (!sources.empty()) throw std::runtime_error("测试域关节反馈来源不是唯一 MuJoCo 节点");
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  } while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline);
  throw std::runtime_error("测试域缺少已确认的 MuJoCo 反馈源");
}
}  // 匿名命名空间

int main(int argc,char ** argv) {
  unsigned domain;
  try {domain = massage_task::test::isolated_domain();}
  catch (const std::exception & e) {std::cerr << e.what() << std::endl; return 2;}
  rclcpp::InitOptions options; options.set_domain_id(domain);
  rclcpp::init(argc,argv,options);
  auto node=std::make_shared<rclcpp::Node>("massage_press_mujoco_test",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor spin;spin.add_node(node);std::thread thread([&](){spin.spin();});
  int rc=1;
  try {
    robot_model_loader::RobotModelLoader loader(node,"robot_description",true);
    moveit::core::RobotModelConstPtr model=loader.getModel();
    massage_motion::PlannerConfig cfg;cfg.planning_group="jaka_s5";cfg.end_effector_link="massage_tool_tip";cfg.reference_frame="world";cfg.planning_pipeline="pilz_industrial_motion_planner";
    RCLCPP_INFO(node->get_logger(),"SIM TOOL MODEL: tip=massage_tool_tip; flange/base/PLA head included");
    auto sdk=std::make_shared<massage_motion::MotionPlanningSdk>(node,cfg);
    auto competition=std::make_shared<massage_motion::CompetitiveMotionPlanner>(std::vector<massage_motion::PlanningSource>{{"sdk",sdk,5,true}});
    massage_motion::PoseIkCompetitivePlannerConfig ik;ik.planning_group="jaka_s5";ik.tip_link="massage_tool_tip";ik.ik.maximum_attempts=32;ik.ik.maximum_unique_candidates=8;
    auto planner=std::make_shared<massage_motion::PoseIkCompetitivePlanner>(node,competition,model,ik);
    auto technique=massage_task::make_simulation_technique_profile_planner(node,planner,model,60.);
    auto alignment=std::make_shared<massage_task::MoveItToolAlignmentValidator>(node,model,"massage_tool_tip");
    auto executor=std::make_shared<massage_motion::MoveItTrajectoryExecutor>(node);
    auto checker=std::make_shared<massage_task::LivePlanReuseValidator>(node,model,1.0);
    std::string technique_name="press";
    node->get_parameter_or("technique",technique_name,std::string("press"));
    if(technique_name!="press" && technique_name!="knead" && technique_name!="push") throw std::runtime_error("unsupported simulation technique");
    int rounds=1;
    node->get_parameter_or("rounds",rounds,1);
    if (rounds < 1 || rounds > 10) throw std::runtime_error("测试轮次必须为 1 至 10");
    for(int round=1;round<=rounds;++round) {
      assert_mujoco_sources(node);
      massage_task::MassageTaskStateMachine machine(planner,technique,alignment,alignment,executor,nullptr,nullptr,nullptr);
      massage_task::MassageTaskRequest request;
      request.direct_joint_transfer=true;
      request.task_id="mujoco_head_"+technique_name+"_round_"+std::to_string(round);request.tool_link="massage_tool_tip";
      request.technique=technique_name=="push"?massage_motion::TechniquePathType::kPush:
        (technique_name=="knead"?massage_motion::TechniquePathType::kKnead:massage_motion::TechniquePathType::kPress);
      request.standby_target=massage_motion::JointTarget{std::vector<double>(massage_motion::kMassageWorkJointPositions.begin(),massage_motion::kMassageWorkJointPositions.end())};
      request.contact_pose.header.frame_id="world";request.contact_pose.pose.position.x=-.471238630147741;request.contact_pose.pose.position.y=.156275068796867;request.contact_pose.pose.position.z=.281381721182422;request.contact_pose.pose.orientation.w=1;
      request.surface_normal.z=1;request.surface_tangent.y=1;request.execution_environment="simulation";
      if(technique_name=="push") {
        if(rounds!=1) throw std::runtime_error("push test requires rounds=1; configure push_repetitions instead");
        node->get_parameter_or("push_length",request.push.length,0.2);
        node->get_parameter_or("push_speed",request.push.speed,0.1127016653792583);
        request.push.maximum_speed=.5;request.push.direction_y=1.;request.push.sample_period=.02;
        int repetitions=3;
        node->get_parameter_or("push_repetitions",repetitions,3);
        if(repetitions<1 || repetitions>20) throw std::runtime_error("push_repetitions must be 1..20");
        request.push_repetitions=static_cast<std::size_t>(repetitions);
        request.return_to_standby=true;
      }
      request.free_space_velocity_scale=.5;request.free_space_acceleration_scale=.2;
      node->get_parameter_or("free_space_velocity_scale",request.free_space_velocity_scale,.5);
      node->get_parameter_or("free_space_acceleration_scale",request.free_space_acceleration_scale,.2);
      request.precontact_distance=.02;request.press.stroke=.004;request.press.cycle_duration=std::acos(-1.)/2;request.press.cycles=10;request.press.sample_period=.02;request.press.maximum_speed=.01;
      request.knead.sample_period=.02;request.knead.radius=.005;request.knead.cycle_duration=1.5;request.knead.cycles=10;request.knead.maximum_speed=.022;
      node->get_parameter_or("knead_radius",request.knead.radius,.005);
      node->get_parameter_or("knead_cycle_duration",request.knead.cycle_duration,1.5);
      node->get_parameter_or("knead_maximum_speed",request.knead.maximum_speed,.022);
      double press_speed_mm_s=4.2;
      node->get_parameter_or("press_speed_mm_s",press_speed_mm_s,4.2);
      request.press.cycle_duration=std::acos(-1.)*request.press.stroke/(press_speed_mm_s/1000.);
      request.planning_timeout=60;request.execution_timing.margin=15;
      request.plan_cache=std::make_shared<massage_task::TaskPlanCache>();
      request.plan_cache->check=[checker](const moveit_msgs::msg::RobotTrajectory & t){return checker->check(t);};
      request.plan_cache->log=[node](const std::string & s){RCLCPP_INFO(node->get_logger(),"%s",s.c_str());};
      request.execution_mode=massage_task::MassageExecutionMode::kPlanOnly;
      auto preflight=machine.run(request);if(!preflight.success)throw std::runtime_error("preflight: "+preflight.message);
      if(!machine.reset())throw std::runtime_error("reset failed");
      request.execution_mode=massage_task::MassageExecutionMode::kFreeSpace;request.execute=true;
      auto result=machine.run(request);
      RCLCPP_INFO(node->get_logger(),"MUJOCO ROUND %d success=%d cycles=%zu recovery=%d message=%s",round,result.success,result.completed_technique_cycles,result.recovery_succeeded,result.message.c_str());
      if(!result.success || result.completed_technique_cycles!=(technique_name=="push"?request.push_repetitions:10U) || !result.recovery_succeeded)throw std::runtime_error(result.message);
    }
    rc=0;
  }catch(const std::exception & e){RCLCPP_ERROR(node->get_logger(),"MUJOCO TEST FAIL: %s",e.what());}
  catch (...) {RCLCPP_ERROR(node->get_logger(),"MUJOCO TEST FAIL: 未知异常");}
  spin.cancel();rclcpp::shutdown();thread.join();return rc;
}
