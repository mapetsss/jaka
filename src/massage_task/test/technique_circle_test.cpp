#include "massage_task/cycle_template_reuse.hpp"
#include "massage_task/technique_timing.hpp"
#include "massage_task/plan_reuse.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdlib>
#include <atomic>
#include <stdexcept>
#include <thread>
#include "srdfdom/model.h"
#include "urdf_parser/urdf_parser.h"
#include "massage_motion/planning_reuse_scope.hpp"
#include "massage_task/moveit_technique_trajectory_planner.hpp"
#include "massage_motion/technique_path_generator.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "../src/current/current_tool_transform.hpp"
#include "massage_task/simulation_technique_profile_planner.hpp"
#include "moveit/kinematics_base/kinematics_base.h"

namespace {
class RecordingPlanner : public massage_motion::IMotionPlanner {
public:
  std::vector<massage_motion::MotionRequest> requests;
  massage_motion::PlanResult plan(const massage_motion::MotionRequest & request) override {
    requests.push_back(request);
    massage_motion::PlanResult result;
    result.success = true;
    result.planner_id = "CIRC";
    result.trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.0};
    result.trajectory.joint_trajectory.points.push_back(point);
    point.time_from_start.sec = 1;
    result.trajectory.joint_trajectory.points.push_back(point);
    return result;
  }
};
class TechniqueCircleTest : public testing::Test {
protected:
  static void SetUpTestSuite() {
    const char * raw = std::getenv("JAKA_TEST_DOMAIN_ID");
    if (!raw || !std::getenv("ROS_LOCALHOST_ONLY") ||
      std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1")
      throw std::runtime_error("Missing isolated ROS test domain");
    std::size_t used = 0;
    const int domain = std::stoi(raw, &used);
    if (used != std::string(raw).size() || domain < 1 || domain > 101 || domain == 66)
      throw std::runtime_error("Unsafe ROS test domain");
    rclcpp::InitOptions options; options.set_domain_id(domain);
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();}
};
class SpinningExecutor {
public:
  explicit SpinningExecutor(rclcpp::Node::SharedPtr node)
  : executor(rclcpp::ExecutorOptions(), 2) {
    executor.add_node(node); thread = std::thread([this] {executor.spin();});
  }
  ~SpinningExecutor() {executor.cancel(); thread.join();}
private:
  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread thread;
};
class PressPlanner : public massage_motion::IMotionPlanner {
public:
  int calls{0};
  double return_error{0.0};
  massage_motion::PlanResult plan(const massage_motion::MotionRequest & request) override {
    ++calls;
    massage_motion::PlanResult result;
    result.success = true; result.planner_id = "LIN";
    auto & path = result.trajectory.joint_trajectory;
    path.joint_names = {"arm"};
    trajectory_msgs::msg::JointTrajectoryPoint first, last;
    first.positions = request.start_state->joint_state.position;
    last.positions = {std::get<massage_motion::PoseTarget>(request.target).pose.pose.position.z};
    if (last.positions[0] == 0.0) last.positions[0] += return_error;
    last.time_from_start.sec = 1;
    path.points = {first, last};
    return result;
  }
};
TEST_F(TechniqueCircleTest, ActualSceneRepliesPermitReuseOnlyWithinScopedPlanning) {
  auto node = std::make_shared<rclcpp::Node>("cycle_template_service_test");
  auto urdf = urdf::parseURDF(R"(<robot name="test"><link name="world"/>
    <link name="massage_tool_tip"/><joint name="arm" type="prismatic">
    <parent link="world"/><child link="massage_tool_tip"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>)");
  ASSERT_TRUE(urdf);
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,
    R"(<robot name="test"><group name="jaka_s5"><joint name="arm"/></group></robot>)"));
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  planning_scene::PlanningScene scene(model);
  auto service = node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [&](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
      std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> reply) {
      scene.getPlanningSceneMsg(reply->scene);
    });
  auto motion = std::make_shared<PressPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, motion, .15, .15, 10.,
    "massage_tool_tip", model);
  SpinningExecutor executor(node);
  massage_motion::PressPathRequest req;
  req.contact_pose.header.frame_id = "world"; req.contact_pose.pose.orientation.w = 1.;
  req.stroke = .004; req.cycle_duration = 2.; req.cycles = 5;
  req.sample_period = .02; req.maximum_speed = .05;
  auto path = massage_motion::TechniquePathGenerator::generate_press(req);
  ASSERT_TRUE(path.success);
  moveit_msgs::msg::RobotState start;
  start.joint_state.name = {"arm"}; start.joint_state.position = {0}; start.is_diff = true;
  {
    massage_motion::PlanningReuseScope scope;
    auto result = planner.plan(path.path, start, false);
    ASSERT_TRUE(result.success) << result.message;
    EXPECT_EQ(motion->calls, 2);
    ASSERT_EQ(result.execution_segments.size(), 1U);
    EXPECT_EQ(std::get<massage_motion::PoseTarget>(result.execution_segments[0].target).linear_cycle_count, 5U);
    EXPECT_EQ(result.trajectory.joint_trajectory.points.size(), 20U);
    ASSERT_TRUE(planner.plan(path.path, start, false).success);
    EXPECT_EQ(motion->calls, 4);  // 新调用重新建立本地模板。
  }
  ASSERT_TRUE(planner.plan(path.path, start, false).success);
  EXPECT_EQ(motion->calls, 14);  // 未开启复用作用域时，每段行程均调用后端。
  node->set_parameter(rclcpp::Parameter("reuse_technique_cycle_templates", false));
  massage_motion::PlanningReuseScope scope;
  ASSERT_TRUE(planner.plan(path.path, start, false).success);
  EXPECT_EQ(motion->calls, 24);
  node->set_parameter(rclcpp::Parameter("reuse_technique_cycle_templates", true));
  motion->return_error = 1.0e-8;
  const auto drifted = planner.plan(path.path, start, false);
  ASSERT_TRUE(drifted.success);
  EXPECT_EQ(motion->calls, 27);  // 微小的不匹配也会重新生成正向行程。
  const auto & points = drifted.trajectory.joint_trajectory.points;
  for (std::size_t i = 1; i < points.size(); ++i)
  {
    if (points[i].time_from_start == points[i-1].time_from_start)
    {
      EXPECT_EQ(points[i].positions, points[i-1].positions);
    }
  }
}
TEST_F(TechniqueCircleTest, ChecksEveryHalfArcButDispatchesOneCompleteCircleCommand) {
  auto node = std::make_shared<rclcpp::Node>("circle_planner_test");
  auto motion = std::make_shared<RecordingPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, motion, .15, 1., 10.);
  massage_motion::KneadPathRequest req;
  req.center_pose.header.frame_id = "world";
  req.center_pose.pose.orientation.w = 1.;
  req.radius = .05; req.cycle_duration = 1.; req.cycles = 10;
  req.sample_period = .02; req.maximum_speed = .5;
  auto path = massage_motion::TechniquePathGenerator::generate_knead(req);
  ASSERT_TRUE(path.success);
  auto result = planner.plan(path.path, moveit_msgs::msg::RobotState(), false);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(motion->requests.size(), 20U);
  ASSERT_EQ(result.execution_segments.size(), 1U);
  const auto & segment = result.execution_segments.front();
  const auto & circle = std::get<massage_motion::CircularTarget>(segment.target);
  EXPECT_EQ(circle.circle_count, 10U);
  EXPECT_EQ(circle.interim_pose.pose, path.path.points[13].pose);
  EXPECT_EQ(circle.goal_pose.pose, path.path.points[26].pose);
  EXPECT_NEAR(segment.desired_cartesian_speed_m_s, .3141592653589793, 1e-10);
  EXPECT_EQ(segment.trajectory, result.trajectory);
  EXPECT_EQ(segment.trajectory.joint_trajectory.points.size(), 40U);
  EXPECT_FALSE(motion->requests.front().start_state.has_value());
}
TEST_F(TechniqueCircleTest, PressChecksAllStrokesAndDispatchesOneCyclicCommand) {
  auto node = std::make_shared<rclcpp::Node>("press_planner_test");
  auto motion = std::make_shared<RecordingPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, motion, .15, .15, 10.);
  massage_motion::PressPathRequest req;
  req.contact_pose.header.frame_id = "world";
  req.contact_pose.pose.orientation.w = 1.;
  req.stroke = .004; req.cycle_duration = 2.; req.cycles = 10;
  req.sample_period = .02; req.maximum_speed = .05;
  auto path = massage_motion::TechniquePathGenerator::generate_press(req);
  ASSERT_TRUE(path.success);
  auto result = planner.plan(path.path, moveit_msgs::msg::RobotState(), false);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(motion->requests.size(), 20U);
  ASSERT_EQ(result.execution_segments.size(), 1U);
  EXPECT_EQ(std::get<massage_motion::PoseTarget>(result.execution_segments[0].target).linear_cycle_count, 10U);
  EXPECT_EQ(result.execution_segments[0].trajectory, result.trajectory);
  for (const auto & segment : result.execution_segments)
    EXPECT_EQ(segment.motion_type, massage_motion::MotionType::kLin);
}
}

TEST_F(TechniqueCircleTest, PressHoldSurvivesCompressionAndMotionRetime)
{
  auto node = std::make_shared<rclcpp::Node>("press_hold_test");
  auto backend = std::make_shared<PressPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, backend, .1, .1, 5, "tip");
  massage_motion::PressPathRequest req;
  req.contact_pose.header.frame_id = "world"; req.contact_pose.pose.orientation.w = 1;
  req.stroke = .004; req.cycle_duration = 6; req.cycles = 2;
  req.hold_duration = 2.5; req.sample_period = .02; req.maximum_speed = .05;
  auto path = massage_motion::TechniquePathGenerator::generate_press(req); ASSERT_TRUE(path.success);
  moveit_msgs::msg::RobotState state; state.joint_state.name = {"arm"}; state.joint_state.position = {0};
  auto plan = planner.plan(path.path, state, false); ASSERT_TRUE(plan.success) << plan.message;
  ASSERT_EQ(plan.execution_segments.size(), 1U); ASSERT_EQ(plan.trajectory_holds.size(), 2U);
  const auto & target = std::get<massage_motion::PoseTarget>(plan.execution_segments[0].target);
  EXPECT_EQ(target.linear_cycle_count, 2U); EXPECT_DOUBLE_EQ(target.linear_hold_duration, 2.5);
  EXPECT_EQ(backend->calls, 4);
  ASSERT_TRUE(massage_task::retime_technique_plan(plan, 12.0));
  const auto & points = plan.trajectory.joint_trajectory.points;
  const auto sec = [](const auto & d) {return d.sec + d.nanosec * 1e-9;};
  EXPECT_NEAR(sec(points.back().time_from_start), 17.0, 1e-9);
  for (const auto & h : plan.trajectory_holds) {
    EXPECT_EQ(points[h.point_index].positions, points[h.point_index+1].positions);
    EXPECT_NEAR(sec(points[h.point_index+1].time_from_start) - sec(points[h.point_index].time_from_start), 2.5, 1e-9);
    EXPECT_EQ(points[h.point_index].velocities, std::vector<double>{0});
  }
  for (size_t i=1; i<points.size(); ++i) EXPECT_GT(sec(points[i].time_from_start),sec(points[i-1].time_from_start));
  auto different = path.path; different.press_hold_duration = 3;
  EXPECT_FALSE(massage_task::same_technique_path(path.path, different));
  different = path.path; different.holds[0].duration = 3;
  EXPECT_FALSE(massage_task::same_technique_path(path.path, different));
  massage_motion::MotionRequest a,b; a.motion_type=b.motion_type=massage_motion::MotionType::kLin;
  a.target=target; b=a; std::get<massage_motion::PoseTarget>(b.target).linear_hold_duration=3;
  EXPECT_FALSE(massage_task::same_motion_geometry(a,b));
  b=a; b.start_state=a.start_state=state;
  EXPECT_TRUE(massage_task::same_cycle_template_request(a,b));
  std::get<massage_motion::PoseTarget>(b.target).linear_hold_duration=3;
  EXPECT_FALSE(massage_task::same_cycle_template_request(a,b));
}

TEST_F(TechniqueCircleTest, CircleCompressionPreservesMostConservativeAcceptedBackoff)
{
  class BackoffPlanner final : public RecordingPlanner {
  public:
    massage_motion::PlanResult plan(const massage_motion::MotionRequest & request) override {
      const double maximum = requests.size() % 2U == 0U ? .5 : .25;
      if (request.acceleration_scale > maximum) {
        massage_motion::PlanResult rejected;
        rejected.message = "该半圆仅接受较低加速度";
        return rejected;
      }
      return RecordingPlanner::plan(request);
    }
  };
  auto node = std::make_shared<rclcpp::Node>("circle_backoff_test");
  auto backend = std::make_shared<BackoffPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, backend, .15, 1., 10.);
  massage_motion::KneadPathRequest request;
  request.center_pose.header.frame_id = "world"; request.center_pose.pose.orientation.w = 1.;
  request.radius = .01; request.cycle_duration = 4.; request.cycles = 2;
  request.sample_period = .02; request.maximum_speed = .05;
  const auto path = massage_motion::TechniquePathGenerator::generate_knead(request);
  ASSERT_TRUE(path.success);
  const auto plan = planner.plan(path.path, moveit_msgs::msg::RobotState(), false);
  ASSERT_TRUE(plan.success) << plan.message;
  ASSERT_EQ(backend->requests.size(), 4U);
  ASSERT_EQ(plan.execution_segments.size(), 1U);
  EXPECT_DOUBLE_EQ(plan.execution_segments.front().acceleration_scale, .25);
  EXPECT_DOUBLE_EQ(plan.execution_segments.front().velocity_scale, .15 * .25);
  EXPECT_DOUBLE_EQ(plan.execution_segments.front().desired_cartesian_speed_m_s, path.path.nominal_speed);
}

TEST_F(TechniqueCircleTest, MotionRetimeUpdatesAggregateAndEverySegmentAtomically)
{
  auto node = std::make_shared<rclcpp::Node>("motion_retime_test");
  auto backend = std::make_shared<RecordingPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, backend, .1, .1, 10.);
  massage_motion::PressPathRequest request;
  request.contact_pose.header.frame_id = "world"; request.contact_pose.pose.orientation.w = 1.;
  request.stroke = .004; request.cycle_duration = 4.; request.cycles = 1;
  request.sample_period = .02; request.maximum_speed = .05;
  const auto path = massage_motion::TechniquePathGenerator::generate_press(request);
  ASSERT_TRUE(path.success);
  auto plan = planner.plan(path.path, moveit_msgs::msg::RobotState(), false);
  ASSERT_TRUE(plan.success);
  ASSERT_TRUE(massage_task::retime_technique_plan(plan, 4.));
  EXPECT_EQ(plan.execution_segments.front().trajectory, plan.trajectory);
  EXPECT_EQ(plan.trajectory.joint_trajectory.points.back().time_from_start.sec, 4);
  plan.execution_segments.front().trajectory.joint_trajectory.points.back().time_from_start.sec = -1;
  const auto invalid = plan;
  EXPECT_FALSE(massage_task::retime_technique_plan(plan, 8.));
  EXPECT_EQ(plan.trajectory, invalid.trajectory);
  EXPECT_EQ(plan.execution_segments.front().trajectory, invalid.execution_segments.front().trajectory);
}

TEST(CurrentToolTransformTest, RejectsOldFutureAndUnstampedSamplesInRosClock)
{
  geometry_msgs::msg::TransformStamped transform;
  const rclcpp::Time now(10, 0, RCL_ROS_TIME);
  transform.header.stamp = rclcpp::Time(9, 900000000, RCL_ROS_TIME);
  EXPECT_TRUE(massage_task::detail::fresh_tool_transform(transform, now));
  transform.header.stamp = rclcpp::Time(9, 800000000, RCL_ROS_TIME);
  EXPECT_FALSE(massage_task::detail::fresh_tool_transform(transform, now));
  transform.header.stamp = rclcpp::Time(10, 100000000, RCL_ROS_TIME);
  EXPECT_FALSE(massage_task::detail::fresh_tool_transform(transform, now));
  transform.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
  EXPECT_FALSE(massage_task::detail::fresh_tool_transform(transform, now));
}

TEST_F(TechniqueCircleTest, CurrentAlignmentAndTcpTranslationRejectStaleTf)
{
  auto urdf = urdf::parseURDF(R"(<robot name="tool_test"><link name="world"/>
    <link name="massage_tool_tip"/><joint name="arm" type="prismatic">
    <parent link="world"/><child link="massage_tool_tip"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>)");
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,
    "<robot name='tool_test'><group name='jaka_s5'><joint name='arm'/></group></robot>"));
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  auto node = std::make_shared<rclcpp::Node>("actual_tool_freshness_test");
  massage_task::MoveItToolAlignmentValidator alignment(node, model, "massage_tool_tip", .1);
  auto backend = std::make_shared<RecordingPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node, backend, .1, .1, 10.);
  tf2_ros::TransformBroadcaster broadcaster(node);
  std::atomic<bool> stale{true};
  auto timer = node->create_wall_timer(std::chrono::milliseconds(10), [&] {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "world"; transform.child_frame_id = "massage_tool_tip";
    transform.header.stamp = node->now() - rclcpp::Duration::from_seconds(stale ? 1. : 0.);
    transform.transform.rotation.x = 1.; transform.transform.rotation.w = 0.;
    broadcaster.sendTransform(transform);
  });
  SpinningExecutor executor(node);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  massage_motion::ToolAlignmentGateConfig gate;
  gate.expected_orientation.x = 1.; gate.expected_orientation.w = 0.;
  EXPECT_FALSE(alignment.validate_current("world", gate).accepted);
  massage_motion::PressPathRequest request;
  request.contact_pose.header.frame_id = "world";
  request.contact_pose.pose.orientation.x = 1.; request.contact_pose.pose.orientation.w = 0.;
  request.stroke = .004; request.cycle_duration = 2.; request.cycles = 1;
  request.sample_period = .02; request.maximum_speed = .05;
  const auto path = massage_motion::TechniquePathGenerator::generate_press(request);
  ASSERT_TRUE(path.success) << path.message;
  EXPECT_FALSE(planner.plan(path.path, moveit_msgs::msg::RobotState(), true).success);
  EXPECT_TRUE(backend->requests.empty());
  stale = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_TRUE(alignment.validate_current("world", gate).accepted);
  EXPECT_TRUE(planner.plan(path.path, moveit_msgs::msg::RobotState(), true).success);
}

TEST_F(TechniqueCircleTest, ReturnSafetyRejectsInteriorHeightDropWithSafeEndpoints)
{
  auto urdf = urdf::parseURDF(R"(<robot name="return_test"><link name="world"/><link name="rotor"/>
    <link name="massage_tool_tip"/><joint name="arm" type="revolute">
    <parent link="world"/><child link="rotor"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
    <joint name="offset" type="fixed"><parent link="rotor"/><child link="massage_tool_tip"/>
    <origin xyz="0 0 -0.5"/></joint></robot>)");
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initString(*urdf,
    "<robot name='return_test'><group name='jaka_s5'><joint name='arm'/></group></robot>"));
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  auto node = std::make_shared<rclcpp::Node>("return_interior_height_test");
  massage_task::MoveItToolAlignmentValidator validator(node, model);
  moveit_msgs::msg::RobotTrajectory trajectory;
  trajectory.joint_trajectory.joint_names = {"arm"};
  trajectory_msgs::msg::JointTrajectoryPoint first, last;
  first.positions = {-.7}; last.positions = {.7}; last.time_from_start.sec = 2;
  trajectory.joint_trajectory.points = {first, last};
  massage_task::ReturnTrajectorySafetyConfig config;
  config.diagnostic_link = "massage_tool_tip";
  config.minimum_tool_z = config.minimum_diagnostic_link_z = -.45;
  config.surface_origin = {{0, 0, -1}};
  config.protected_tangent_min = -1; config.protected_tangent_max = 1;
  config.protected_lateral_half_width = 1; config.minimum_surface_clearance = .6;
  const auto result = validator.validate(trajectory, config);
  ASSERT_TRUE(result.valid) << result.message;
  EXPECT_FALSE(result.accepted);
  EXPECT_NEAR(result.minimum_tool_z, -.5, 1.0e-6);
}

namespace {
// 两滑块解析 IK 仅作为纯软件替身；校验的是输出按名称解释后的物理位置。
class PlanarIk final : public kinematics::KinematicsBase {
  std::vector<std::string> joints_{"axis_x", "axis_y"}, links_{"massage_tool_tip"};
public:
  PlanarIk() {setValues("planar_test", "jaka_s5", "world", links_, .01);}
  const std::vector<std::string> & getJointNames() const override {return joints_;}
  const std::vector<std::string> & getLinkNames() const override {return links_;}
  bool supportsGroup(const moveit::core::JointModelGroup *, std::string *) const override {return true;}
  bool getPositionIK(const geometry_msgs::msg::Pose & pose, const std::vector<double> &,
    std::vector<double> & q, moveit_msgs::msg::MoveItErrorCodes & error,
    const kinematics::KinematicsQueryOptions &) const override {
    q = {pose.position.x, pose.position.y}; error.val = error.SUCCESS; return true;
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose & pose, const std::vector<double> & seed,
    double, std::vector<double> & q, moveit_msgs::msg::MoveItErrorCodes & error,
    const kinematics::KinematicsQueryOptions & options) const override {
    return getPositionIK(pose, seed, q, error, options);
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose & pose, const std::vector<double> & seed,
    double timeout, const std::vector<double> &, std::vector<double> & q,
    moveit_msgs::msg::MoveItErrorCodes & error, const kinematics::KinematicsQueryOptions & options) const override {
    return searchPositionIK(pose, seed, timeout, q, error, options);
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose & pose, const std::vector<double> & seed,
    double timeout, std::vector<double> & q, const IKCallbackFn & callback,
    moveit_msgs::msg::MoveItErrorCodes & error, const kinematics::KinematicsQueryOptions & options) const override {
    if (!searchPositionIK(pose, seed, timeout, q, error, options)) return false;
    if (callback) callback(pose, q, error);
    return error.val == error.SUCCESS;
  }
  bool searchPositionIK(const geometry_msgs::msg::Pose & pose, const std::vector<double> & seed,
    double timeout, const std::vector<double> &, std::vector<double> & q, const IKCallbackFn & callback,
    moveit_msgs::msg::MoveItErrorCodes & error, const kinematics::KinematicsQueryOptions & options) const override {
    return searchPositionIK(pose, seed, timeout, q, callback, error, options);
  }
  bool getPositionFK(const std::vector<std::string> & links, const std::vector<double> & q,
    std::vector<geometry_msgs::msg::Pose> & poses) const override {
    if (q.size() != 2U) return false;
    geometry_msgs::msg::Pose pose; pose.position.x = q[0]; pose.position.y = q[1]; pose.orientation.w = 1.;
    poses.assign(links.size(), pose); return true;
  }
};
class PermutedPlanner final : public massage_motion::IMotionPlanner {
public:
  std::size_t calls{0U};
  massage_motion::PlanResult plan(const massage_motion::MotionRequest & request) override {
    ++calls;
    massage_motion::PlanResult result; result.success = true; result.planner_id = "CIRC";
    auto & path = result.trajectory.joint_trajectory;
    path.joint_names = {"axis_y", "axis_x"};
    trajectory_msgs::msg::JointTrajectoryPoint first, last;
    first.positions = request.start_state->joint_state.position;
    const auto & goal = std::get<massage_motion::CircularTarget>(request.target).goal_pose.pose.position;
    last.positions = {goal.y, goal.x}; last.time_from_start.sec = 1;
    path.points = {first, last}; return result;
  }
};
moveit::core::RobotModelPtr planar_circle_model()
{
  auto urdf = urdf::parseURDF(R"(<robot name="planar_test"><link name="world"/><link name="slide"/>
    <link name="massage_tool_tip"/><joint name="axis_x" type="prismatic">
    <parent link="world"/><child link="slide"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
    <joint name="axis_y" type="prismatic"><parent link="slide"/><child link="massage_tool_tip"/>
    <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>)");
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initString(*urdf,
    "<robot name='planar_test'><group name='jaka_s5'><chain base_link='world' tip_link='massage_tool_tip'/></group></robot>"))
    throw std::runtime_error("Invalid planar test model");
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  model->setKinematicsAllocators({{"jaka_s5", [](const moveit::core::JointModelGroup *) {
    return std::make_shared<PlanarIk>();}}});
  return model;
}
}

TEST_F(TechniqueCircleTest, DenseCirclePreservesPhysicalPositionsWithPermutedPlannerJointNames)
{
  auto model = planar_circle_model();
  auto node = std::make_shared<rclcpp::Node>("dense_circle_joint_order_test");
  planning_scene::PlanningScene scene(model);
  auto service = node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [&](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
      std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> reply) {scene.getPlanningSceneMsg(reply->scene);});
  SpinningExecutor executor(node);
  auto planner = massage_task::make_simulation_technique_profile_planner(
    node, std::make_shared<PermutedPlanner>(), model, 10.);
  massage_motion::KneadPathRequest request;
  request.center_pose.header.frame_id = "world"; request.center_pose.pose.orientation.w = 1.;
  request.center_pose.pose.position.x = .2; request.center_pose.pose.position.y = .3;
  request.radius = .01; request.cycle_duration = 4.; request.cycles = 1;
  request.sample_period = .02; request.maximum_speed = .05;
  const auto path = massage_motion::TechniquePathGenerator::generate_knead(request);
  ASSERT_TRUE(path.success);
  const auto & first = path.path.points.front().pose.position;
  moveit_msgs::msg::RobotState start;
  start.joint_state.name = {"axis_y", "axis_x"}; start.joint_state.position = {first.y, first.x};
  const auto plan = planner->plan(path.path, start, false);
  ASSERT_TRUE(plan.success) << plan.message;
  ASSERT_EQ(plan.trajectory.joint_trajectory.points.size(), path.path.points.size());
  moveit::core::RobotState executed(model);
  for (std::size_t i = 0; i < path.path.points.size(); ++i) {
    executed.setVariablePositions(plan.trajectory.joint_trajectory.joint_names,
      plan.trajectory.joint_trajectory.points[i].positions);
    executed.update();
    const auto actual = executed.getGlobalLinkTransform("massage_tool_tip").translation();
    EXPECT_NEAR(actual.x(), path.path.points[i].pose.position.x, 1.0e-6);
    EXPECT_NEAR(actual.y(), path.path.points[i].pose.position.y, 1.0e-6);
  }
}

TEST_F(TechniqueCircleTest, ProfileChecksSixGeometricHalfArcsButProducesOneThreeCircleCommand) {
  auto node=std::make_shared<rclcpp::Node>("profile_circle_test");
  auto motion=std::make_shared<RecordingPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node,motion,.15,1.,10.);
  massage_motion::KneadPathRequest r;
  r.center_pose.header.frame_id="world";r.center_pose.pose.orientation.w=1;
  r.radius=.0125;r.peak_speed_m_s=.05;r.ramp_duration_s=.2;
  r.profile_version=massage_msgs::knead::kWholeAction;
  r.cycles=3;r.sample_period=.02;r.maximum_speed=.5;
  const auto path=massage_motion::TechniquePathGenerator::generate_knead(r);
  ASSERT_TRUE(path.success);
  const auto result=planner.plan(path.path,{},false);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(result.execution_segments.size(),1U);
  ASSERT_EQ(motion->requests.size(),6U);
  const auto & segment=result.execution_segments.front();
  const auto & circle=std::get<massage_motion::CircularTarget>(segment.target);
  EXPECT_EQ(circle.circle_count,3U);
  EXPECT_NEAR(circle.interim_pose.pose.position.x,0,1e-12);
  EXPECT_NEAR(circle.interim_pose.pose.position.y,.0125,1e-12);
  EXPECT_NEAR(circle.goal_pose.pose.position.x,-.0125,1e-12);
  EXPECT_DOUBLE_EQ(segment.desired_cartesian_speed_m_s,.05);
  EXPECT_DOUBLE_EQ(segment.desired_cartesian_acceleration_m_s2,.25);
  EXPECT_EQ(segment.trajectory,result.trajectory);
  for (std::size_t i=0;i<3;++i) {
    EXPECT_DOUBLE_EQ(motion->requests[2*i].velocity_scale,.1);
    EXPECT_DOUBLE_EQ(motion->requests[2*i].acceleration_scale,.5);
    const auto & first_half=std::get<massage_motion::CircularTarget>(motion->requests[2*i].target);
    const auto & second_half=std::get<massage_motion::CircularTarget>(motion->requests[2*i+1].target);
    const auto & geometry=path.path.knead_circle_points[i];
    EXPECT_EQ(first_half.interim_pose.pose,path.path.points[geometry[1]].pose);
    EXPECT_EQ(first_half.goal_pose.pose,path.path.points[geometry[2]].pose);
    EXPECT_EQ(second_half.interim_pose.pose,path.path.points[geometry[3]].pose);
    EXPECT_EQ(second_half.goal_pose.pose,path.path.points[geometry[4]].pose);
  }
}

TEST_F(TechniqueCircleTest, WholeActionDenseProfileKeepsPeakAtCircleBoundariesAndChecksJointLimits)
{
  auto model=planar_circle_model();
  for (const auto & name : {"axis_x", "axis_y"}) {
    auto bound=model->getVariableBounds(name);
    bound.acceleration_bounded_=true; bound.max_acceleration_=.5; bound.min_acceleration_=-.5;
    model->getJointModel(name)->setVariableBounds(name,bound);
  }
  auto node=std::make_shared<rclcpp::Node>("whole_action_dense_circle_test");
  planning_scene::PlanningScene scene(model);
  auto service=node->create_service<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
    [&](const std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Request>,
      std::shared_ptr<moveit_msgs::srv::GetPlanningScene::Response> reply) {
      scene.getPlanningSceneMsg(reply->scene);
    });
  SpinningExecutor executor(node);
  auto backend=std::make_shared<PermutedPlanner>();
  auto planner=massage_task::make_checked_technique_profile_planner(node,backend,model,10.);
  massage_motion::KneadPathRequest request;
  request.center_pose.header.frame_id="world"; request.center_pose.pose.orientation.w=1.;
  request.center_pose.pose.position.x=.2; request.center_pose.pose.position.y=.3;
  request.radius=.0125; request.peak_speed_m_s=.05; request.ramp_duration_s=.2;
  request.profile_version=massage_msgs::knead::kWholeAction;
  request.cycles=3; request.sample_period=.02; request.maximum_speed=.5;
  const auto path=massage_motion::TechniquePathGenerator::generate_knead(request);
  ASSERT_TRUE(path.success) << path.message;
  const auto & first=path.path.points.front().pose.position;
  moveit_msgs::msg::RobotState start;
  start.joint_state.name={"axis_y","axis_x"}; start.joint_state.position={first.y,first.x};
  const auto plan=planner->plan(path.path,start,false);
  ASSERT_TRUE(plan.success) << plan.message;
  EXPECT_EQ(backend->calls,6U);
  ASSERT_EQ(plan.execution_segments.size(),1U);
  EXPECT_EQ(std::get<massage_motion::CircularTarget>(plan.execution_segments.front().target).circle_count,3U);
  EXPECT_EQ(plan.execution_segments.front().trajectory,plan.trajectory);
  EXPECT_TRUE(plan.trajectory_holds.empty());
  const auto & points=plan.trajectory.joint_trajectory.points;
  ASSERT_EQ(points.size(),path.path.points.size());
  const auto seconds=[](const auto & d) {return d.sec+d.nanosec*1e-9;};
  // Independent expected values; six fake Pilz seconds must not retime this reference.
  EXPECT_NEAR(seconds(points.back().time_from_start),4.91238898038469,1e-9);
  EXPECT_EQ(points.front().velocities,(std::vector<double>{0.,0.}));
  EXPECT_EQ(points.back().velocities,(std::vector<double>{0.,0.}));
  for (std::size_t cycle=0;cycle<2;++cycle) {
    const auto index=path.path.knead_circle_points[cycle].back();
    EXPECT_NEAR(seconds(points[index].time_from_start),cycle==0 ? 1.67079632679490 : 3.24159265358979,1e-9);
    ASSERT_EQ(points[index].velocities.size(),2U);
    EXPECT_NEAR(std::hypot(points[index].velocities[0],points[index].velocities[1]),.05,1e-12);
  }
  moveit::core::RobotState executed(model);
  for (std::size_t i=0;i<points.size();++i) {
    if (i>0) EXPECT_GT(seconds(points[i].time_from_start),seconds(points[i-1].time_from_start));
    executed.setVariablePositions(plan.trajectory.joint_trajectory.joint_names,points[i].positions);
    executed.update();
    const auto actual=executed.getGlobalLinkTransform("massage_tool_tip").translation();
    EXPECT_NEAR(actual.x(),path.path.points[i].pose.position.x,1e-6);
    EXPECT_NEAR(actual.y(),path.path.points[i].pose.position.y,1e-6);
  }
  auto bound=model->getVariableBounds("axis_x");
  bound.max_velocity_=.025; bound.min_velocity_=-.025;
  model->getJointModel("axis_x")->setVariableBounds("axis_x",bound);
  EXPECT_FALSE(planner->plan(path.path,start,false).success);
  bound.max_velocity_=1.; bound.min_velocity_=-1.;
  bound.max_acceleration_=.1; bound.min_acceleration_=-.1;
  model->getJointModel("axis_x")->setVariableBounds("axis_x",bound);
  const auto acceleration_rejected=planner->plan(path.path,start,false);
  EXPECT_FALSE(acceleration_rejected.success);
  EXPECT_NE(acceleration_rejected.message.find("acceleration limit"),std::string::npos);
}

TEST_F(TechniqueCircleTest, ProfileRejectsFailedHalfArcWithoutBackoff)
{
  class RejectingPlanner final : public RecordingPlanner {
  public:
    massage_motion::PlanResult plan(const massage_motion::MotionRequest & request) override {
      requests.push_back(request);
      massage_motion::PlanResult result; result.message="configured limit forbids requested profile";
      return result;
    }
  };
  auto node=std::make_shared<rclcpp::Node>("whole_action_no_backoff_test");
  auto backend=std::make_shared<RejectingPlanner>();
  massage_task::MoveItTechniqueTrajectoryPlanner planner(node,backend,.15,1.,10.);
  massage_motion::KneadPathRequest request;
  request.center_pose.header.frame_id="world"; request.center_pose.pose.orientation.w=1.;
  request.radius=.0125; request.peak_speed_m_s=.05; request.ramp_duration_s=.2;
  request.profile_version=massage_msgs::knead::kWholeAction;
  request.cycles=3; request.sample_period=.02; request.maximum_speed=.5;
  const auto path=massage_motion::TechniquePathGenerator::generate_knead(request);
  ASSERT_TRUE(path.success);
  EXPECT_FALSE(planner.plan(path.path,{},false).success);
  ASSERT_EQ(backend->requests.size(),1U);
  EXPECT_DOUBLE_EQ(backend->requests.front().velocity_scale,.1);
  EXPECT_DOUBLE_EQ(backend->requests.front().acceleration_scale,.5);
}
