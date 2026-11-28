#include "massage_task/live_plan_reuse_validator.hpp"
#include "gtest/gtest.h"
#include "srdfdom/model.h"
#include "urdf_parser/urdf_parser.h"
#include "shape_msgs/msg/solid_primitive.hpp"
#include <atomic>
#include <cstdlib>
#include <thread>
namespace {
TEST(LivePlanReuseValidatorTest, FreshnessDeviationAndChangedSceneAreIndependentlyGated) {
  const std::string xml=R"(<robot name="cache_test">
    <link name="world"/><link name="tool"><collision><origin xyz="1 0 0"/>
    <geometry><sphere radius="0.03"/></geometry></collision></link>
    <joint name="joint_1" type="revolute"><parent link="world"/><child link="tool"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>)";
  auto urdf_model=urdf::parseURDF(xml);
  auto srdf_model=std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf_model->initString(*urdf_model,
    "<robot name='cache_test'><group name='jaka_s5'><joint name='joint_1'/></group></robot>"));
  auto model=std::make_shared<moveit::core::RobotModel>(urdf_model,srdf_model);
  auto context=std::make_shared<rclcpp::Context>();
  ASSERT_NE(std::getenv("JAKA_TEST_DOMAIN_ID"),nullptr);
  ASSERT_STREQ(std::getenv("ROS_LOCALHOST_ONLY"),"1");
  const auto domain = std::stoul(std::getenv("JAKA_TEST_DOMAIN_ID"));
  ASSERT_GE(domain,1UL);
  ASSERT_LE(domain,101UL);
  ASSERT_NE(domain,66UL);
  ASSERT_NE(std::getenv("ROS_DOMAIN_ID"),nullptr);
  ASSERT_EQ(domain,std::stoul(std::getenv("ROS_DOMAIN_ID")));
  rclcpp::InitOptions options;
  options.set_domain_id(domain);
  context->init(0,nullptr,options);
  auto node=std::make_shared<rclcpp::Node>("cache_validator_test",rclcpp::NodeOptions().context(context));
  std::atomic<bool> publish{true},obstacle{false};std::atomic<double> q{0.0}, obstacle_angle{.5};
  auto publisher=node->create_publisher<sensor_msgs::msg::JointState>("/joint_states",10);
  auto timer=node->create_wall_timer(std::chrono::milliseconds(10),[&]() {
    if(!publish.load()) return;
    sensor_msgs::msg::JointState state;state.name={"joint_1"};state.position={q.load()};publisher->publish(state);
  });
  auto service=node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [&](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
    std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> response) {
      response->scene.robot_model_name="cache_test";
      response->scene.robot_state.joint_state.name={"joint_1"};
      response->scene.robot_state.joint_state.position={q.load()};
      if(obstacle.load()) {
        moveit_msgs::msg::CollisionObject object;object.id="new_obstacle";object.header.frame_id="world";
        shape_msgs::msg::SolidPrimitive sphere;sphere.type=sphere.SPHERE;sphere.dimensions={0.04};
        geometry_msgs::msg::Pose pose;pose.orientation.w=1;
        pose.position.x=std::cos(obstacle_angle.load());pose.position.y=std::sin(obstacle_angle.load());
        object.primitives.push_back(sphere);object.primitive_poses.push_back(pose);
        object.operation=object.ADD;response->scene.world.collision_objects.push_back(object);
      }
    });
  massage_task::LivePlanReuseValidator validator(node,model,.1);
  rclcpp::ExecutorOptions executor_options;executor_options.context=context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);executor.add_node(node);
  std::thread spin([&](){executor.spin();});
  struct Cleanup {rclcpp::Executor & executor;std::thread & thread;rclcpp::Context::SharedPtr context;
    ~Cleanup(){executor.cancel();thread.join();context->shutdown("test finished");}} cleanup{executor,spin,context};
  moveit_msgs::msg::RobotTrajectory trajectory;trajectory.joint_trajectory.joint_names={"joint_1"};
  for(double position:{0.,.5}) {
    trajectory_msgs::msg::JointTrajectoryPoint p;p.positions={position};
    p.time_from_start.nanosec=static_cast<unsigned>(position*1e9);
    trajectory.joint_trajectory.points.push_back(p);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  using D=massage_task::ReuseDecision;
  EXPECT_EQ(validator.check(trajectory).decision,D::kReuse);
  q=.01;std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(validator.check(trajectory).decision,D::kReplan);
  EXPECT_EQ(validator.check_suffix({trajectory,trajectory}).decision,D::kReuse);
  auto invalid=trajectory;invalid.joint_trajectory.points.back().positions={1.5};
  EXPECT_EQ(validator.check_suffix({trajectory,invalid}).decision,D::kReject);
  q=0.;std::this_thread::sleep_for(std::chrono::milliseconds(50));
  obstacle=true;
  EXPECT_EQ(validator.check(trajectory).decision,D::kReject);
  EXPECT_EQ(validator.check_suffix({trajectory}).decision,D::kReject);
  // 两端均不碰撞，新障碍只位于轨迹内部，执行前复检仍必须拒绝。
  obstacle_angle=.25;
  EXPECT_EQ(validator.check(trajectory).decision,D::kReject);
  EXPECT_EQ(validator.check_suffix({trajectory}).decision,D::kReject);
  obstacle=false;
  auto discontinuous=trajectory;
  discontinuous.joint_trajectory.points.back().time_from_start.nanosec=0;
  EXPECT_EQ(validator.check(discontinuous).decision,D::kReject);
  obstacle=false;publish=false;std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(validator.check(trajectory).decision,D::kReject);
  EXPECT_EQ(validator.check_suffix({trajectory}).decision,D::kReject);
}
}
