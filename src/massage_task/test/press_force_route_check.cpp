// 离线完整 S5 模型几何检查，不创建 MoveGroup、SDK 或运动端点。
// 合成间隙和盒体仅为测试参数，不属于已确认的 P1 物理配置。
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "moveit/planning_scene/planning_scene.h"
#include "massage_motion/tool_orientation.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
namespace
{
std::string read(const char * path)
{std::ifstream f(path);if (!f) throw std::runtime_error("model input missing");std::ostringstream s;s<<f.rdbuf();return s.str();}
void require(bool x,const std::string & why) {if (!x) throw std::runtime_error(why);}
}
int main(int argc,char ** argv)
{
  const char * raw=std::getenv("ROS_DOMAIN_ID"),* local=std::getenv("ROS_LOCALHOST_ONLY");
  const std::string text=raw?raw:"";int domain=0;
  const auto parsed=std::from_chars(text.data(),text.data()+text.size(),domain);
  if (parsed.ec!=std::errc{} || parsed.ptr!=text.data()+text.size() || domain<1 || domain>101 || domain==66 ||
    !local || std::string(local)!="1" || argc!=4) return 2;
  rclcpp::InitOptions init;init.set_domain_id(domain);rclcpp::init(argc,argv,init);int code=1;
  try {
    auto node=std::make_shared<rclcpp::Node>("press_force_route_check",rclcpp::NodeOptions()
      .automatically_declare_parameters_from_overrides(true).parameter_overrides({
        rclcpp::Parameter("robot_description",read(argv[1])),rclcpp::Parameter("robot_description_semantic",read(argv[2])),
        rclcpp::Parameter("robot_description_kinematics.jaka_s5.kinematics_solver","kdl_kinematics_plugin/KDLKinematicsPlugin"),
        rclcpp::Parameter("robot_description_kinematics.jaka_s5.kinematics_solver_search_resolution",.005),
        rclcpp::Parameter("robot_description_kinematics.jaka_s5.kinematics_solver_timeout",.005)}));
    robot_model_loader::RobotModelLoader loader(node,"robot_description",true);auto model=loader.getModel();
    require(bool(model),"S5 model missing");const auto * group=model->getJointModelGroup("jaka_s5");
    require(group && group->getVariableCount()==6 && group->getSolverInstance(),"six-axis IK solver unavailable");
    planning_scene::PlanningScene scene(model);
    moveit_msgs::msg::CollisionObject object;object.id="offline_p1_fixture";object.header.frame_id="world";object.operation=object.ADD;
    shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={.10,.10,.05};
    geometry_msgs::msg::Pose box_pose;box_pose.orientation.w=1;box_pose.position.x=-.397869;
    box_pose.position.y=-.125419;box_pose.position.z=.068736-.025;
    object.primitives={box};object.primitive_poses={box_pose};require(scene.processCollisionObjectMsg(object),"box insertion failed");
    massage_motion::ToolOrientationRequest orientation;orientation.surface_normal_world={0,0,1};orientation.tangent_direction_world={0,1,0};
    const auto aligned=massage_motion::make_surface_aligned_tool_orientation(orientation);require(aligned.valid,"tool orientation invalid");
    Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
    target.linear()=Eigen::Quaterniond(aligned.orientation.w,aligned.orientation.x,aligned.orientation.y,aligned.orientation.z).toRotationMatrix();
    target.translation()=Eigen::Vector3d(-.397869,-.125419,.068736+.012);
    moveit::core::RobotState seed(model);seed.setToDefaultValues();
    seed.setJointGroupPositions(group,std::vector<double>{-M_PI,M_PI/2,-M_PI/2,M_PI/2,M_PI/2,-1.1344640137963142});seed.update();
    auto state=seed;require(state.setFromIK(group,target,"massage_tool_tip",.05),"P1 precontact IK rejected");state.update();
    std::vector<double> initial,pre;seed.copyJointGroupPositions(group,initial);state.copyJointGroupPositions(group,pre);
    std::ofstream trace(argv[3]);require(bool(trace),"route trace missing");
    trace<<"stage,index,tcp_x,tcp_y,tcp_z,q1,q2,q3,q4,q5,q6,fk_error_m,rotation_error_rad\n";
    double max_fk=0,max_rotation=0,max_step=0;std::size_t samples=0;
    const auto check=[&](const std::string & stage,int index,const moveit::core::RobotState & s,double fk,double rotation) {
      require(s.satisfiesBounds(group),stage+" joint limit rejected");
      collision_detection::CollisionRequest req;req.group_name="jaka_s5";req.contacts=true;req.max_contacts=8;
      collision_detection::CollisionResult result;scene.checkCollision(req,result,s);
      if (result.collision) for (const auto & pair:result.contacts) std::cerr<<"collision "<<pair.first.first<<' '<<pair.first.second<<'\n';
      require(!result.collision,stage+" collision at sample "+std::to_string(index));
      std::vector<double> q;s.copyJointGroupPositions(group,q);const auto & tcp=s.getGlobalLinkTransform("massage_tool_tip");
      trace<<std::setprecision(12)<<stage<<','<<index<<','<<tcp.translation().x()<<','<<tcp.translation().y()<<','<<tcp.translation().z();
      for (double x:q) trace<<','<<x;
      trace<<','<<fk<<','<<rotation<<'\n';++samples;
      max_fk=std::max(max_fk,fk);max_rotation=std::max(max_rotation,rotation);
    };
    for (int i=0;i<=100;++i) {
      auto s=seed;std::vector<double> q(6);
      for (std::size_t j=0;j<6;++j) q[j]=initial[j]+(pre[j]-initial[j])*i/100.;
      s.setJointGroupPositions(group,q);s.update();check("synthetic_joint_approach",i,s,0,0);
    }
    // 使用与正式实现一致的工具和目标接触权限，保留机械臂与夹具碰撞及自碰撞检查。
    // 释放运动沿同一受限走廊执行。
    scene.getAllowedCollisionMatrixNonConst().setEntry("massage_head_link",object.id,true);
    for (int leg=0;leg<2;++leg) for (int i=0;i<=40;++i) {
      const auto previous=state;target.translation().z()=.068736+(leg==0 ? .012-.020*i/40. : -.008+.020*i/40.);
      require(state.setFromIK(group,target,"massage_tool_tip",.05),"corridor IK rejected");state.update();
      const auto & actual=state.getGlobalLinkTransform("massage_tool_tip");
      const double fk=(actual.translation()-target.translation()).norm();
      const double rotation=Eigen::AngleAxisd(target.linear().transpose()*actual.linear()).angle();
      require(fk<.0001 && rotation<.001,"corridor FK/orientation residual exceeded");
      std::vector<double> q,old;state.copyJointGroupPositions(group,q);previous.copyJointGroupPositions(group,old);
      for (std::size_t j=0;j<6;++j) {const double step=std::abs(q[j]-old[j]);max_step=std::max(max_step,step);require(step<.1,"corridor branch discontinuity");}
      check(leg==0 ? "bounded_search":"outward_release",i,state,fk,rotation);
    }
    scene.getAllowedCollisionMatrixNonConst().setEntry("massage_head_link",object.id,false);
    check("permissions_restored",0,state,0,0);
    std::cout<<"ROUTE PASS six_joints=6 samples="<<samples<<" max_fk_m="<<max_fk<<" max_rotation_rad="<<max_rotation
      <<" max_joint_step_rad="<<max_step<<"; synthetic geometry only, no physical P1 acceptance\n";code=0;
  } catch (const std::exception & e) {std::cerr<<"ROUTE FAIL "<<e.what()<<'\n';}
  rclcpp::shutdown();return code;
}
