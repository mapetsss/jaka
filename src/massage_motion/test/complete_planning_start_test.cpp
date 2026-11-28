#include "gtest/gtest.h"
#include "massage_motion/complete_planning_start.hpp"
#include "srdfdom/model.h"
#include "urdf_parser/urdf_parser.h"
#include <limits>

namespace massage_motion
{
TEST(CompletePlanningStart, PreservesOtherJointsAndAttachedCollisionGeometry)
{
  auto urdf = urdf::parseURDF(R"(<robot name="test">
    <link name="base"/><link name="tool"/><link name="other"/>
    <joint name="arm" type="continuous"><parent link="base"/><child link="tool"/>
      <axis xyz="0 0 1"/><limit effort="1" velocity="1"/></joint>
    <joint name="aux" type="continuous"><parent link="base"/><child link="other"/>
      <axis xyz="0 0 1"/><limit effort="1" velocity="1"/></joint></robot>)");
  ASSERT_TRUE(urdf);
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,
    R"(<robot name="test"><group name="arm_group"><joint name="arm"/></group></robot>)"));
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  moveit_msgs::msg::RobotState scene, start;
  scene.joint_state.name = {"arm", "aux"};
  scene.joint_state.position = {0.1, 0.7};
  moveit_msgs::msg::AttachedCollisionObject body;
  body.link_name = "tool";
  body.object.header.frame_id = "tool";
  body.object.id = "held_object";
  body.object.operation = moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = {0.1, 0.1, 0.1};
  body.object.primitives.push_back(box);
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  body.object.primitive_poses.push_back(pose);
  scene.attached_collision_objects.push_back(body);
  start.is_diff = true;
  start.joint_state.name = {"arm"};
  start.joint_state.position = {0.4};
  const auto complete = complete_planning_start(model, "arm_group", scene, start);
  EXPECT_FALSE(complete.is_diff);
  moveit::core::RobotState restored(model);
  moveit::core::robotStateMsgToRobotState(complete, restored);
  EXPECT_DOUBLE_EQ(restored.getVariablePosition("arm"), 0.4);
  EXPECT_DOUBLE_EQ(restored.getVariablePosition("aux"), 0.7);
  ASSERT_TRUE(restored.hasAttachedBody("held_object"));
  ASSERT_EQ(complete.attached_collision_objects.size(), 1U);
  EXPECT_EQ(complete.attached_collision_objects[0].object.primitives[0].dimensions,
    box.dimensions);
  start.joint_state.position.clear();
  EXPECT_THROW(complete_planning_start(model, "arm_group", scene, start), std::invalid_argument);
  start.joint_state.position = {std::numeric_limits<double>::quiet_NaN()};
  EXPECT_THROW(complete_planning_start(model, "arm_group", scene, start), std::invalid_argument);
  start.joint_state.name = {"aux"};
  start.joint_state.position = {0.4};
  EXPECT_THROW(complete_planning_start(model, "arm_group", scene, start), std::invalid_argument);
}
}
