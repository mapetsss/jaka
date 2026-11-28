#include <cmath>
#include <functional>

#include "gtest/gtest.h"
#include "massage_motion/ptp_scene_checks.hpp"
#include "srdfdom/model.h"
#include "urdf_parser/urdf_parser.h"

namespace massage_motion
{
namespace
{
class PtpSceneChecksTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto urdf = urdf::parseURDF(R"(<robot name="test">
      <link name="base"/><link name="tool"><collision><origin xyz="0.5 0 0"/>
        <geometry><sphere radius="0.1"/></geometry></collision></link><link name="other"/>
      <joint name="arm" type="continuous"><parent link="base"/><child link="tool"/>
        <axis xyz="0 0 1"/><limit effort="1" velocity="1"/></joint>
      <joint name="aux" type="continuous"><parent link="base"/><child link="other"/>
        <axis xyz="0 0 1"/><limit effort="1" velocity="1"/></joint></robot>)");
    ASSERT_TRUE(urdf);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf,
      R"(<robot name="test"><group name="arm_group"><joint name="arm"/></group></robot>)"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    planning_scene::PlanningScene scene(model);
    scene.getPlanningSceneMsg(message);
  }

  moveit_msgs::msg::CollisionObject obstacle(double x = 0.5)
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = "base";
    object.id = "obstacle";
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {0.15, 0.15, 0.15};
    object.primitives.push_back(box);
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1;
    pose.position.x = x;
    object.primitive_poses.push_back(pose);
    return object;
  }

  bool collision(planning_scene::PlanningScene & scene, double angle = 0)
  {
    auto state = scene.getCurrentState();
    state.setVariablePosition("arm", angle);
    state.update();
    const auto slow = check_ptp_collision(scene, state, "arm_group", false);
    const auto fast = check_ptp_collision(scene, state, "arm_group", true);
    EXPECT_EQ(fast.collision, slow.collision);
    if (slow.collision)
    {
      EXPECT_FALSE(fast.contacts.empty());
      EXPECT_EQ(fast.contact_count, slow.contact_count);
      EXPECT_EQ(fast.contacts.size(), slow.contacts.size());
      for (const auto & pair : slow.contacts)
      {
        EXPECT_NE(fast.contacts.find(pair.first), fast.contacts.end());
      }
    }
    return fast.collision;
  }

  moveit::core::RobotModelPtr model;
  moveit_msgs::msg::PlanningScene message;
  PtpSceneCache cache;
};

TEST_F(PtpSceneChecksTest, FastQueryPreservesFreeAndInteriorCollisionSamplesAndDetails)
{
  message.world.collision_objects.push_back(obstacle());
  auto & scene = cache.update(model, message, true);
  EXPECT_FALSE(collision(scene, -0.7));
  EXPECT_FALSE(collision(scene, 0.7));
  bool interior_collision = false;
  for (int i = 0; i <= 70; ++i)
  {
    interior_collision |= collision(scene, -0.7 + 0.02 * i);
  }
  EXPECT_TRUE(interior_collision);
}

TEST_F(PtpSceneChecksTest, ReuseReadsLatestJointsAndDoesNotKeepOmittedFeedback)
{
  message.robot_state.joint_state.name = {"arm", "aux"};
  message.robot_state.joint_state.position = {0.1, 0.7};
  cache.update(model, message, true);
  EXPECT_FALSE(cache.reused());
  message.robot_state.joint_state.position = {0.4, -0.3};
  auto & latest = cache.update(model, message, true);
  EXPECT_TRUE(cache.reused());
  EXPECT_DOUBLE_EQ(latest.getCurrentState().getVariablePosition("arm"), 0.4);
  EXPECT_DOUBLE_EQ(latest.getCurrentState().getVariablePosition("aux"), -0.3);
  message.robot_state.joint_state.name = {"arm"};
  message.robot_state.joint_state.position = {0.8};
  auto & partial = cache.update(model, message, true);
  planning_scene::PlanningScene fresh(model);
  ASSERT_TRUE(fresh.setPlanningSceneMsg(message));
  EXPECT_DOUBLE_EQ(partial.getCurrentState().getVariablePosition("aux"),
    fresh.getCurrentState().getVariablePosition("aux"));
}

TEST_F(PtpSceneChecksTest, WorldAndPermissionsChangesTakeEffectImmediately)
{
  EXPECT_FALSE(collision(cache.update(model, message, true)));
  message.world.collision_objects.push_back(obstacle());
  EXPECT_TRUE(collision(cache.update(model, message, true)));
  EXPECT_FALSE(cache.reused());
  EXPECT_TRUE(collision(cache.update(model, message, true)));
  EXPECT_TRUE(cache.reused());
  collision_detection::AllowedCollisionMatrix acm;
  acm.setEntry("tool", "obstacle", true);
  acm.getMessage(message.allowed_collision_matrix);
  EXPECT_FALSE(collision(cache.update(model, message, true)));
  EXPECT_FALSE(cache.reused());
  message.allowed_collision_matrix = moveit_msgs::msg::AllowedCollisionMatrix{};
  EXPECT_TRUE(collision(cache.update(model, message, true)));
  message.world.collision_objects.clear();
  EXPECT_FALSE(collision(cache.update(model, message, true)));
}

TEST_F(PtpSceneChecksTest, AttachedBodiesAreRefreshedAndRemoved)
{
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = "tool";
  attached.object = obstacle(1.0);
  attached.object.header.frame_id = "tool";
  attached.object.id = "held";
  attached.touch_links = {"tool"};
  message.robot_state.attached_collision_objects.push_back(attached);
  cache.update(model, message, true);
  auto & same = cache.update(model, message, true);
  ASSERT_TRUE(cache.reused());
  ASSERT_TRUE(same.getCurrentState().hasAttachedBody("held"));
  message.robot_state.attached_collision_objects.clear();
  auto & removed = cache.update(model, message, true);
  EXPECT_FALSE(cache.reused());
  EXPECT_FALSE(removed.getCurrentState().hasAttachedBody("held"));
}

TEST_F(PtpSceneChecksTest, MovingFrameWorldObjectIsRebuiltForLatestJoints)
{
  auto object = obstacle();
  object.header.frame_id = "tool";
  message.world.collision_objects.push_back(object);
  message.robot_state.joint_state.name = {"arm", "aux"};
  message.robot_state.joint_state.position = {0, 0};
  EXPECT_TRUE(collision(cache.update(model, message, true)));
  message.robot_state.joint_state.position[0] = 1.2;
  auto & updated = cache.update(model, message, true);
  EXPECT_FALSE(cache.reused());
  // The object is fixed relative to tool in this message, so a freshly
  // reconstructed scene still reports collision after the arm rotates.
  EXPECT_TRUE(collision(updated, 1.2));
  planning_scene::PlanningScene fresh(model);
  ASSERT_TRUE(fresh.setPlanningSceneMsg(message));
  moveit_msgs::msg::PlanningScene actual, expected;
  updated.getPlanningSceneMsg(actual);
  fresh.getPlanningSceneMsg(expected);
  EXPECT_EQ(actual.world, expected.world);
}

TEST_F(PtpSceneChecksTest, GeometryMetadataChangesAndDiffsForceFreshConstruction)
{
  const std::vector<std::function<void(moveit_msgs::msg::PlanningScene &)>> changes{
    [](auto & scene) {scene.link_padding[0].padding += 0.01;},
    [](auto & scene) {scene.link_scale[0].scale += 0.1;},
    [](auto & scene) {
      geometry_msgs::msg::TransformStamped frame;
      frame.header.frame_id = "base";
      frame.child_frame_id = "external";
      frame.transform.rotation.w = 1;
      frame.transform.translation.x = 0.1;
      scene.fixed_frame_transforms.push_back(frame);
    },
    [](auto & scene) {
      moveit_msgs::msg::ObjectColor color;
      color.id = "obstacle";
      color.color.r = 1;
      scene.object_colors.push_back(color);
    }};
  ASSERT_FALSE(message.link_padding.empty());
  ASSERT_FALSE(message.link_scale.empty());
  for (const auto & change : changes)
  {
    cache.update(model, message, true);
    auto changed = message;
    change(changed);
    auto & updated = cache.update(model, changed, true);
    EXPECT_FALSE(cache.reused());
    planning_scene::PlanningScene fresh(model);
    ASSERT_TRUE(fresh.setPlanningSceneMsg(changed));
    moveit_msgs::msg::PlanningScene actual, expected;
    updated.getPlanningSceneMsg(actual);
    fresh.getPlanningSceneMsg(expected);
    EXPECT_EQ(actual, expected);
  }
  cache.update(model, message, false);
  EXPECT_FALSE(cache.reused());
  cache.update(model, message, false);
  EXPECT_FALSE(cache.reused());
  message.is_diff = true;
  cache.update(model, message, true);
  cache.update(model, message, true);
  EXPECT_FALSE(cache.reused());
  message.is_diff = false;
  message.robot_state.is_diff = true;
  cache.update(model, message, true);
  cache.update(model, message, true);
  EXPECT_FALSE(cache.reused());
}
}  // namespace
}  // namespace massage_motion
