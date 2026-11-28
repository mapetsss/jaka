#include <limits>

#include "gtest/gtest.h"
#include "massage_motion/execution_types.hpp"
#include "massage_motion/execution_validation.hpp"

// 有效的 joint trajectory + 有效 timeout -> 通过
TEST(ExecutionValidationTest, AcceptsValidRequest)
{
    massage_motion::ExecutionRequest request;
    request.request_id = "test_request";
    request.timeout = 5.0;

    // 构造一个有效的 RobotTrajectory
    moveit_msgs::msg::RobotTrajectory trajectory;
    trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory.joint_trajectory.points.resize(1);
    trajectory.joint_trajectory.points[0].positions = {0.0};
    request.robot_trajectory = trajectory;

    const massage_motion::ExecutionValidationResult result =
        massage_motion::validate_execution_request(request);

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kNone);
}

// timeout = 0.0 -> kInvalidRequest
TEST(ExecutionValidationTest, RejectsZeroTimeout)
{
    massage_motion::ExecutionRequest request;
    request.request_id = "test_request";
    request.timeout = 0.0;

    // 构造一个有效的 RobotTrajectory
    moveit_msgs::msg::RobotTrajectory trajectory;
    trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory.joint_trajectory.points.resize(1);
    trajectory.joint_trajectory.points[0].positions = {0.0};
    request.robot_trajectory = trajectory;

    const massage_motion::ExecutionValidationResult result =
        massage_motion::validate_execution_request(request);

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kInvalidRequest);
}

// timeout = NaN -> kInvalidRequest
TEST(ExecutionValidationTest, RejectsNaNTimeout)
{
    massage_motion::ExecutionRequest request;
    request.request_id = "test_request";
    request.timeout = std::numeric_limits<double>::quiet_NaN();

    // 构造一个有效的 RobotTrajectory
    moveit_msgs::msg::RobotTrajectory trajectory;
    trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory.joint_trajectory.points.resize(1);
    trajectory.joint_trajectory.points[0].positions = {0.0};
    request.robot_trajectory = trajectory;

    const massage_motion::ExecutionValidationResult result =
        massage_motion::validate_execution_request(request);

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kInvalidRequest);
}

// joint 和 multi-DOF 轨迹都为空 -> kEmptyTrajectory
TEST(ExecutionValidationTest, RejectsEmptyTrajectory)
{
    massage_motion::ExecutionRequest request;
    request.request_id = "test_request";
    request.timeout = 5.0;

    // 构造一个空的 RobotTrajectory
    moveit_msgs::msg::RobotTrajectory trajectory;
    request.robot_trajectory = trajectory;

    const massage_motion::ExecutionValidationResult result =
        massage_motion::validate_execution_request(request);

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, massage_motion::ExecutionError::kEmptyTrajectory);
}

namespace
{
massage_motion::ExecutionRequest joint_request()
{
  massage_motion::ExecutionRequest request;
  request.timeout = 5.0;
  request.request_id = "trajectory_boundary";
  auto & trajectory = request.robot_trajectory.joint_trajectory;
  trajectory.joint_names = {"joint_1", "joint_2"};
  trajectory.points.resize(2);
  trajectory.points[0].positions = {0.0, 0.0};
  trajectory.points[1].positions = {0.1, 0.1};
  trajectory.points[1].time_from_start.sec = 1;
  return request;
}
}

TEST(ExecutionValidationTest, RejectsNamesDimensionsAndNonfiniteOptionalFields)
{
  auto request = joint_request();
  request.robot_trajectory.joint_trajectory.joint_names[1] = "joint_1";
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[1].positions.pop_back();
  EXPECT_NE(massage_motion::validate_execution_request(request).message.find("point[1].positions size=1"), std::string::npos);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[1].velocities = {0.0, std::numeric_limits<double>::quiet_NaN()};
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[0].accelerations = {0.0};
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[1].effort = {0.0, std::numeric_limits<double>::infinity()};
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
}

TEST(ExecutionValidationTest, RejectsMalformedOrDecreasingTimeAndPreservesStaticZeroTime)
{
  auto request = joint_request();
  request.robot_trajectory.joint_trajectory.points[0].time_from_start.sec = -1;
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[0].time_from_start.nanosec = 1000000000U;
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[0].time_from_start.sec = 2;
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  request = joint_request();
  request.robot_trajectory.joint_trajectory.points[1] = request.robot_trajectory.joint_trajectory.points[0];
  EXPECT_TRUE(massage_motion::validate_execution_request(request).valid);
}

TEST(ExecutionValidationTest, ValidatesMultiDofAndEveryPresentBranch)
{
  auto request = joint_request();
  auto & multi = request.robot_trajectory.multi_dof_joint_trajectory;
  multi.joint_names = {"floating_joint"};
  multi.points.resize(1);
  multi.points[0].transforms.resize(1);
  multi.points[0].transforms[0].rotation.w = 1.0;
  EXPECT_TRUE(massage_motion::validate_execution_request(request).valid);
  multi.points[0].transforms[0].rotation.w = 0.0;
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  multi.points[0].transforms[0].rotation.w = 1.0;
  multi.points[0].velocities.resize(1);
  multi.points[0].velocities[0].angular.z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(massage_motion::validate_execution_request(request).valid);
  multi.points[0].velocities.clear();
  request.robot_trajectory.joint_trajectory = trajectory_msgs::msg::JointTrajectory();
  EXPECT_TRUE(massage_motion::validate_execution_request(request).valid);
}
