#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <cstdlib>
#include <stdexcept>
#include "massage_motion/planning_reuse_scope.hpp"

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"

#include "massage_motion/pose_ik_competitive_planner.hpp"

namespace
{

class RecordingPlanner final : public massage_motion::IMotionPlanner
{
public:
  massage_motion::PlanResult plan(
    const massage_motion::MotionRequest & request) override
  {
    requests.push_back(request);
    massage_motion::PlanResult result;
    if (reject_remaining > 0)
    {
      --reject_remaining;
      return result;
    }
    result.success = true;
    result.error = massage_motion::MotionError::kNone;
    result.message = "planned";
    result.trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory_msgs::msg::JointTrajectoryPoint start;
    start.positions = {0.0};
    result.trajectory.joint_trajectory.points.push_back(start);
    trajectory_msgs::msg::JointTrajectoryPoint goal;
    const auto * target = std::get_if<massage_motion::JointTarget>(&request.target);
    goal.positions = target && !target->positions.empty() ?
      target->positions : std::vector<double>{0.0};
    goal.time_from_start.sec = goal.positions.front() < 0.5 ? 1 : 2;
    result.trajectory.joint_trajectory.points.push_back(goal);
    return result;
  }

  std::vector<massage_motion::MotionRequest> requests;
  int reject_remaining{0};
};

class PoseIkCompetitivePlannerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const char * raw = std::getenv("JAKA_TEST_DOMAIN_ID");
    if (!raw || !std::getenv("ROS_LOCALHOST_ONLY") ||
      std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1")
      throw std::runtime_error("Missing isolated ROS test domain");
    std::size_t used = 0;
    const int domain = std::stoi(raw, &used);
    if (used != std::string(raw).size() || domain < 1 || domain > 101 || domain == 66)
      throw std::runtime_error("Unsafe ROS test domain");
    rclcpp::InitOptions options;
    options.set_domain_id(domain);
    if (!rclcpp::ok()) rclcpp::init(0, nullptr, options);
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) rclcpp::shutdown();
  }

  massage_motion::PoseIkCompetitivePlannerConfig config() const
  {
    massage_motion::PoseIkCompetitivePlannerConfig result;
    result.planning_group = "test_group";
    result.tip_link = "test_tip";
    result.joint_state_topic = "/pose_ik_competition_test/joint_states";
    result.joint_state_timeout = 0.1;
    result.competition.maximum_joint_travel = 1.0;
    return result;
  }

  geometry_msgs::msg::PoseStamped pose() const
  {
    geometry_msgs::msg::PoseStamped result;
    result.header.frame_id = "world";
    result.pose.orientation.w = 1.0;
    return result;
  }

  massage_motion::MotionRequest request() const
  {
    massage_motion::MotionRequest r;
    r.request_id = "reuse";
    r.target = massage_motion::PoseTarget{pose()};
    r.start_state = moveit_msgs::msg::RobotState{};
    r.start_state->joint_state.name = {"joint_1"};
    r.start_state->joint_state.position = {0.0};
    return r;
  }

  static massage_motion::PoseIkCandidateReport pool()
  {
    massage_motion::PoseIkCandidateReport report;
    report.success = true;
    report.variable_names = {"joint_1"};
    report.candidates = {{1U, 0.02, {0.8}}, {2U, 0.02, {0.2}}};
    return report;
  }
};

TEST_F(PoseIkCompetitivePlannerTest, ForwardsNonPtpPoseRequestUnchanged)
{
  auto node = std::make_shared<rclcpp::Node>("pose_ik_route_test");
  auto backend = std::make_shared<RecordingPlanner>();
  int generator_calls = 0;
  massage_motion::PoseIkCompetitivePlanner planner(
    node, backend,
    [&](const auto &, const auto &)
    {
      ++generator_calls;
      return massage_motion::PoseIkCandidateReport{};
    },
    config());
  massage_motion::MotionRequest request;
  request.request_id = "lin";
  request.motion_type = massage_motion::MotionType::kLin;
  request.target = massage_motion::PoseTarget{pose()};

  const auto result = planner.plan(request);

  EXPECT_TRUE(result.success);
  EXPECT_EQ(generator_calls, 0);
  ASSERT_EQ(backend->requests.size(), 1U);
  EXPECT_EQ(backend->requests.front().request_id, "lin");
  EXPECT_EQ(backend->requests.front().motion_type, massage_motion::MotionType::kLin);
}

TEST_F(PoseIkCompetitivePlannerTest, RejectsPtpPoseWithoutFreshStartState)
{
  auto node = std::make_shared<rclcpp::Node>("pose_ik_stale_state_test");
  auto backend = std::make_shared<RecordingPlanner>();
  int generator_calls = 0;
  massage_motion::PoseIkCompetitivePlanner planner(
    node, backend,
    [&](const auto &, const auto &)
    {
      ++generator_calls;
      return massage_motion::PoseIkCandidateReport{};
    },
    config());
  massage_motion::MotionRequest request;
  request.request_id = "ptp";
  request.motion_type = massage_motion::MotionType::kPtp;
  request.target = massage_motion::PoseTarget{pose()};

  const auto result = planner.plan(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_motion::MotionError::kPlanningFailed);
  EXPECT_NE(result.message.find("没有收到新鲜"), std::string::npos);
  EXPECT_EQ(generator_calls, 0);
  EXPECT_TRUE(backend->requests.empty());
}

TEST_F(PoseIkCompetitivePlannerTest, SelectsLowestScoringAcceptedIkTrajectory)
{
  auto node = std::make_shared<rclcpp::Node>("pose_ik_selection_test");
  auto backend = std::make_shared<RecordingPlanner>();
  massage_motion::PoseIkCompetitivePlanner planner(
    node, backend,
    [](const auto &, const auto &)
    {
      massage_motion::PoseIkCandidateReport report;
      report.success = true;
      report.requested_tip_link = "test_tip";
      report.solver_tip_link = "test_tip";
      report.candidates = {
        {1U, 0.02, {0.8}},
        {2U, 0.02, {0.2}}};
      return report;
    },
    config());
  massage_motion::MotionRequest request;
  request.request_id = "ptp";
  request.motion_type = massage_motion::MotionType::kPtp;
  request.target = massage_motion::PoseTarget{pose()};
  moveit_msgs::msg::RobotState start;
  start.joint_state.name = {"joint_1"};
  start.joint_state.position = {0.0};
  request.start_state = start;

  const auto result = planner.plan(request);

  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.planner_id, "pose_ik_competition");
  ASSERT_EQ(backend->requests.size(), 2U);
  EXPECT_TRUE(backend->requests[0].start_state.has_value());
  EXPECT_TRUE(backend->requests[1].start_state.has_value());
  ASSERT_EQ(result.trajectory.joint_trajectory.points.size(), 2U);
  EXPECT_DOUBLE_EQ(
    result.trajectory.joint_trajectory.points.back().positions.front(), 0.2);
  EXPECT_NE(result.message.find("selected=1"), std::string::npos);
}

TEST_F(PoseIkCompetitivePlannerTest, ReusesPoolOnlyInOneScopeAndStillCompetesAllCandidates)
{
  auto node = std::make_shared<rclcpp::Node>("ik_reuse_scope_test");
  auto backend = std::make_shared<RecordingPlanner>();
  int generated = 0;
  massage_motion::PoseIkCompetitivePlanner planner(node, backend,
    [&](const auto &, const auto &) {++generated; return pool();}, config(),
    [](auto &, const auto &, const auto &) {return true;});
  const auto r = request();
  {
    massage_motion::PlanningReuseScope scope;
    ASSERT_TRUE(planner.plan(r).success);
    const auto reused = planner.plan(r);
    ASSERT_TRUE(reused.success);
    EXPECT_EQ(generated, 1);
    EXPECT_EQ(backend->requests.size(), 4U);
    EXPECT_DOUBLE_EQ(reused.trajectory.joint_trajectory.points.back().positions[0], .2);
  }
  {
    massage_motion::PlanningReuseScope new_scope;
    ASSERT_TRUE(planner.plan(r).success);
    EXPECT_EQ(generated, 2);
  }
  ASSERT_TRUE(planner.plan(r).success);
  ASSERT_TRUE(planner.plan(r).success);
  EXPECT_EQ(generated, 4);
}

TEST_F(PoseIkCompetitivePlannerTest, SeedTargetAndSwitchChangesRegeneratePool)
{
  auto node = std::make_shared<rclcpp::Node>("ik_reuse_key_test");
  auto backend = std::make_shared<RecordingPlanner>();
  int generated = 0;
  massage_motion::PoseIkCompetitivePlanner planner(node, backend,
    [&](const auto &, const auto &) {++generated; return pool();}, config(),
    [](auto &, const auto &, const auto &) {return true;});
  massage_motion::PlanningReuseScope scope;
  auto r = request();
  ASSERT_TRUE(planner.plan(r).success);
  r.start_state->joint_state.position[0] = .01;
  ASSERT_TRUE(planner.plan(r).success);
  std::get<massage_motion::PoseTarget>(r.target).pose.pose.position.x += .01;
  ASSERT_TRUE(planner.plan(r).success);
  EXPECT_EQ(generated, 3);
  node->set_parameter(rclcpp::Parameter("reuse_task_ik_candidates", false));
  ASSERT_TRUE(planner.plan(r).success);
  ASSERT_TRUE(planner.plan(r).success);
  node->set_parameter(rclcpp::Parameter("reuse_task_ik_candidates", true));
  ASSERT_TRUE(planner.plan(r).success);
  ASSERT_TRUE(planner.plan(r).success);
  EXPECT_EQ(generated, 6);
}

TEST_F(PoseIkCompetitivePlannerTest, CachedPoolRejectionRetriesFullGeneratorAndRecaches)
{
  auto node = std::make_shared<rclcpp::Node>("ik_reuse_fallback_test");
  auto backend = std::make_shared<RecordingPlanner>();
  int generated = 0;
  massage_motion::PoseIkCompetitivePlanner planner(node, backend,
    [&](const auto &, const auto &) {++generated; return pool();}, config(),
    [](auto &, const auto &, const auto &) {return true;});
  massage_motion::PlanningReuseScope scope;
  ASSERT_TRUE(planner.plan(request()).success);
  backend->reject_remaining = 2;
  ASSERT_TRUE(planner.plan(request()).success);
  EXPECT_EQ(generated, 2);
  EXPECT_EQ(backend->requests.size(), 6U);
  ASSERT_TRUE(planner.plan(request()).success);
  EXPECT_EQ(generated, 2);
  EXPECT_EQ(backend->requests.size(), 8U);
}

TEST_F(PoseIkCompetitivePlannerTest, InvalidCachedFkFallsBackAndCancellationStopsCalls)
{
  auto node = std::make_shared<rclcpp::Node>("ik_reuse_validation_test");
  auto backend = std::make_shared<RecordingPlanner>();
  int generated = 0;
  massage_motion::PoseIkCompetitivePlanner planner(node, backend,
    [&](const auto &, const auto &) {++generated; return pool();}, config(),
    [](auto &, const auto &, const auto &) {return false;});
  bool canceled = false;
  massage_motion::PlanningReuseScope scope([&] {return canceled;});
  ASSERT_TRUE(planner.plan(request()).success);
  ASSERT_TRUE(planner.plan(request()).success);
  EXPECT_EQ(generated, 2);
  canceled = true;
  EXPECT_FALSE(planner.plan(request()).success);
  EXPECT_EQ(generated, 2);
  EXPECT_EQ(backend->requests.size(), 4U);
}

TEST_F(PoseIkCompetitivePlannerTest, InvalidCompetitionConfigReportsField)
{
  auto node = std::make_shared<rclcpp::Node>("invalid_ik_weights");
  auto backend = std::make_shared<RecordingPlanner>();
  auto invalid = config(); invalid.competition.trajectory_duration_weight = -0.1;
  try {
    massage_motion::PoseIkCompetitivePlanner planner(node, backend,
      [](const auto &, const auto &) {return pool();}, invalid);
    FAIL() << "invalid weights accepted";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("trajectory_duration_weight"), std::string::npos);
  }
}

TEST_F(PoseIkCompetitivePlannerTest, CancellationDuringGenerationNeverPlansCandidates)
{
  auto node = std::make_shared<rclcpp::Node>("ik_generation_cancel");
  auto backend = std::make_shared<RecordingPlanner>();
  bool canceled = false;
  massage_motion::PlanningReuseScope scope([&] {return canceled;});
  massage_motion::PoseIkCompetitivePlanner planner(node, backend,
    [&](const auto &, const auto &) {canceled = true; return pool();}, config());
  const auto result = planner.plan(request());
  EXPECT_EQ(result.error, massage_motion::MotionError::kCanceled);
  EXPECT_TRUE(backend->requests.empty());
}

TEST_F(PoseIkCompetitivePlannerTest, GeneratorExceptionRetainsStageAndCause)
{
  auto node = std::make_shared<rclcpp::Node>("pose_ik_exception_test");
  auto backend = std::make_shared<RecordingPlanner>();
  massage_motion::PoseIkCompetitivePlanner planner(node, backend,
    [](const auto &, const auto &) -> massage_motion::PoseIkCandidateReport {
      throw std::runtime_error("injected IK failure");
    }, config());
  const auto result = planner.plan(request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_motion::MotionError::kPlanningFailed);
  EXPECT_NE(result.message.find("request=reuse"), std::string::npos);
  EXPECT_NE(result.message.find("stage=ik_generator"), std::string::npos);
  EXPECT_NE(result.message.find("injected IK failure"), std::string::npos);
  EXPECT_TRUE(backend->requests.empty());
}

}  // namespace
