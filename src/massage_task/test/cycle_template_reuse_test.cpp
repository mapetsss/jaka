#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "urdf_parser/urdf_parser.h"
#include "srdfdom/model.h"
#include "massage_task/cycle_template_reuse.hpp"
#include "massage_motion/planning_reuse_scope.hpp"
#include "massage_motion/pose_ik_candidate_generator.hpp"

namespace massage_task
{
namespace
{
class CycleTemplateReuseTest : public testing::Test
{
protected:
  void SetUp() override
  {
    auto urdf = urdf::parseURDF(R"(<robot name="test">
      <link name="base"/><link name="tool"><collision><origin xyz="0.5 0 0"/>
        <geometry><sphere radius="0.05"/></geometry></collision></link>
      <joint name="arm" type="revolute"><parent link="base"/><child link="tool"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
      </joint></robot>)");
    ASSERT_TRUE(urdf);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf,
      R"(<robot name="test"><group name="arm_group"><joint name="arm"/></group></robot>)"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    scene = std::make_unique<planning_scene::PlanningScene>(model);
    request.motion_type = massage_motion::MotionType::kLin;
    request.target = massage_motion::PoseTarget{target(.7)};
    request.start_state = moveit_msgs::msg::RobotState{};
    request.start_state->joint_state.name = {"arm"};
    request.start_state->joint_state.position = {-.7};
    trajectory.joint_trajectory.joint_names = {"arm"};
    trajectory_msgs::msg::JointTrajectoryPoint first, last;
    first.positions = {-.7}; last.positions = {.7}; last.time_from_start.sec = 2;
    trajectory.joint_trajectory.points = {first, last};
  }

  geometry_msgs::msg::PoseStamped target(double angle) const
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "base";
    p.pose.orientation.z = std::sin(angle/2);
    p.pose.orientation.w = std::cos(angle/2);
    return p;
  }

  bool valid() const
  {return validate_cycle_template(*scene, request, trajectory, "arm_group", "tool");}

  moveit_msgs::msg::CollisionObject obstacle() const
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = "base"; object.id = "middle";
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX; box.dimensions = {.1, .1, .1};
    object.primitives = {box};
    geometry_msgs::msg::Pose p; p.orientation.w = 1; p.position.x = .5;
    object.primitive_poses = {p};
    return object;
  }

  moveit::core::RobotModelPtr model;
  std::unique_ptr<planning_scene::PlanningScene> scene;
  massage_motion::MotionRequest request;
  moveit_msgs::msg::RobotTrajectory trajectory;
};

TEST_F(CycleTemplateReuseTest, ValidatesCompletePathAndRejectsChangedStartOrEndpoint)
{
  ASSERT_TRUE(valid());
  request.start_state->joint_state.position[0] += 1.0e-8;
  EXPECT_FALSE(valid());
  request.start_state->joint_state.position[0] = -.7;
  request.start_state->joint_state.position[0] += .01;
  EXPECT_FALSE(valid());
  request.start_state->joint_state.position[0] = -.7;
  request.target = massage_motion::PoseTarget{target(.6)};
  EXPECT_FALSE(valid());
  request.target = massage_motion::PoseTarget{target(.7)};
  std::get<massage_motion::PoseTarget>(request.target).pose.header.frame_id = "tool";
  EXPECT_FALSE(valid());
}

TEST_F(CycleTemplateReuseTest, RejectsInteriorCollisionEvenWhenEndpointsAreFree)
{
  ASSERT_TRUE(scene->processCollisionObjectMsg(obstacle()));
  auto state = scene->getCurrentState();
  for (double q : {-.7, .7})
  {
    state.setVariablePosition("arm", q); state.update();
    ASSERT_FALSE(scene->isStateColliding(state, "arm_group"));
  }
  EXPECT_FALSE(valid());
}

TEST_F(CycleTemplateReuseTest, RejectsInvalidTimeBoundsDerivativesAndNonfinitePositions)
{
  const auto original = trajectory;
  auto & last = trajectory.joint_trajectory.points.back();
  last.time_from_start.sec = 0;
  EXPECT_FALSE(valid());
  trajectory = original;
  trajectory.joint_trajectory.points.back().positions[0] = 1.2;
  EXPECT_FALSE(valid());
  trajectory = original;
  trajectory.joint_trajectory.points.back().positions[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(valid());
  trajectory = original;
  trajectory.joint_trajectory.points.back().velocities = {2};
  EXPECT_FALSE(valid());
  trajectory = original;
  trajectory.joint_trajectory.joint_names = {"unknown"};
  EXPECT_FALSE(valid());
}

TEST_F(CycleTemplateReuseTest, RequestKeyAndSceneSignatureIncludeSafetyRelevantChanges)
{
  auto other = request;
  ASSERT_TRUE(same_cycle_template_request(request, other));
  other.start_state->joint_state.position[0] += 1.0e-8;
  EXPECT_FALSE(same_cycle_template_request(request, other));
  other = request;
  other.velocity_scale *= .5;
  EXPECT_FALSE(same_cycle_template_request(request, other));
  other = request; other.avoid_collisions = false;
  EXPECT_FALSE(same_cycle_template_request(request, other));
  other = request; std::get<massage_motion::PoseTarget>(other.target).linear_cycle_count = 2;
  EXPECT_FALSE(same_cycle_template_request(request, other));
  other = request; std::get<massage_motion::PoseTarget>(other.target).pose.pose.position.x += .01;
  EXPECT_FALSE(same_cycle_template_request(request, other));
  request.motion_type = massage_motion::MotionType::kCirc;
  request.target = massage_motion::CircularTarget{target(0), target(.7)};
  other = request;
  ASSERT_TRUE(same_cycle_template_request(request, other));
  std::get<massage_motion::CircularTarget>(other.target).interim_pose = target(.1);
  EXPECT_FALSE(same_cycle_template_request(request, other));

  moveit_msgs::msg::PlanningScene message;
  scene->getPlanningSceneMsg(message);
  ASSERT_TRUE(fixed_cycle_scene(message, "base"));
  const auto signature = cycle_scene_geometry(message);
  auto changed = message; changed.robot_state.joint_state.position = {.4};
  EXPECT_EQ(signature, cycle_scene_geometry(changed));
  changed = message; changed.world.collision_objects.push_back(obstacle());
  EXPECT_NE(signature, cycle_scene_geometry(changed));
  changed.world.collision_objects.back().header.frame_id = "tool";
  EXPECT_FALSE(fixed_cycle_scene(changed, "base"));
  changed = message; changed.is_diff = true;
  EXPECT_FALSE(fixed_cycle_scene(changed, "base"));
  changed = message; changed.robot_state.is_diff = true;
  EXPECT_FALSE(fixed_cycle_scene(changed, "base"));
  changed = message; changed.allowed_collision_matrix.default_entry_names = {"tool"};
  changed.allowed_collision_matrix.default_entry_values = {true};
  EXPECT_NE(signature, cycle_scene_geometry(changed));
  changed = message; ASSERT_FALSE(changed.link_padding.empty());
  changed.link_padding[0].padding += .1;
  EXPECT_NE(signature, cycle_scene_geometry(changed));
  changed = message;
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = "tool"; attached.object = obstacle();
  changed.robot_state.attached_collision_objects.push_back(attached);
  EXPECT_NE(signature, cycle_scene_geometry(changed));
}

TEST_F(CycleTemplateReuseTest, CancellationAndDeadlineStopValidation)
{
  {massage_motion::PlanningReuseScope scope([] {return true;}); EXPECT_FALSE(valid());}
  {massage_motion::PlanningReuseScope scope({}, std::chrono::steady_clock::now()); EXPECT_FALSE(valid());}
  EXPECT_TRUE(valid());
}

TEST_F(CycleTemplateReuseTest, IkPoolRevalidationChecksActualFkBoundsAndFrame)
{
  massage_motion::PoseIkCandidateGenerator generator(model, "arm_group", "tool");
  massage_motion::PoseIkCandidateReport pool;
  pool.success = true; pool.variable_names = {"arm"}; pool.requested_tip_link = "tool";
  pool.candidates = {{1U, .02, {.7}}};
  ASSERT_TRUE(generator.revalidate(pool, request.start_state->joint_state, target(.7)));
  EXPECT_FALSE(generator.revalidate(pool, request.start_state->joint_state, target(.6)));
  pool.candidates[0].positions = {1.2};
  EXPECT_FALSE(generator.revalidate(pool, request.start_state->joint_state, target(1.2)));
  pool.candidates[0].positions = {std::numeric_limits<double>::infinity()};
  EXPECT_FALSE(generator.revalidate(pool, request.start_state->joint_state, target(.7)));
  pool.candidates[0].positions = {.7};
  auto moving = target(.7); moving.header.frame_id = "tool";
  EXPECT_FALSE(generator.revalidate(pool, request.start_state->joint_state, moving));
}
}  // 匿名命名空间
}  // 命名空间 massage_task
