#include <limits>

#include "gtest/gtest.h"

#include "massage_motion/motion_types.hpp"
#include "massage_motion/motion_validation.hpp"

namespace massage_motion
{

TEST(MotionValidationTest, AcceptsValidPtpJointTarget)
{
    MotionRequest request;
    request.motion_type = MotionType::kPtp;

    JointTarget target;
    target.positions = {0.0, 1.0, -1.0, 0.5, 0.0, 0.0};
    request.target = target;

    // 调用被测试函数
    const ValidationResult result = validate_motion_request(request);

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.error, MotionError::kNone);
}

TEST(MotionValidationTest, AcceptsValidPtpNamedJointTarget)
{
    MotionRequest request;
    request.motion_type = MotionType::kPtp;
    request.target = NamedJointTarget{"massage_home"};

    const ValidationResult result = validate_motion_request(request);

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.error, MotionError::kNone);
}

TEST(MotionValidationTest, RejectsEmptyPtpNamedJointTarget)
{
    MotionRequest request;
    request.motion_type = MotionType::kPtp;
    request.target = NamedJointTarget{};

    const ValidationResult result = validate_motion_request(request);

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, MotionError::kInvalidRequest);
}

TEST(MotionValidationTest, RejectsZeroVelocityScale)
{
    // 先构造一个其他字段都有效的请求，只让 velocity_scale 出错。
    MotionRequest request;
    request.motion_type = MotionType::kPtp;
    request.velocity_scale = 0.0;

    JointTarget target;
    target.positions = {0.0, 1.0, -1.0, 0.5, 0.0, 0.0};
    request.target = target;

    const ValidationResult result = validate_motion_request(request);

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, MotionError::kInvalidRequest);
}

TEST(MotionValidationTest, RejectsLinTargetWithoutFrameId)
{
    MotionRequest request;
    request.motion_type = MotionType::kLin;

    PoseTarget target;
    // 故意不设置 target.pose.header.frame_id。
    target.pose.pose.orientation.w = 1.0;
    request.target = target;

    const ValidationResult result = validate_motion_request(request);

    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.error, MotionError::kInvalidRequest);
}

TEST(MotionValidationTest, AcceptsAlignedFiniteStartState)
{
    MotionRequest request;
    request.motion_type = MotionType::kLin;
    PoseTarget target;
    target.pose.header.frame_id = "world";
    target.pose.pose.orientation.w = 1.0;
    request.target = target;
    moveit_msgs::msg::RobotState start_state;
    start_state.joint_state.name = {"joint_1", "joint_2"};
    start_state.joint_state.position = {0.1, -0.2};
    request.start_state = start_state;

    const ValidationResult result = validate_motion_request(request);

    EXPECT_TRUE(result.valid) << result.message;
}

TEST(MotionValidationTest, RejectsMalformedStartStates)
{
    MotionRequest request;
    request.motion_type = MotionType::kLin;
    PoseTarget target;
    target.pose.header.frame_id = "world";
    target.pose.pose.orientation.w = 1.0;
    request.target = target;

    moveit_msgs::msg::RobotState start_state;
    start_state.joint_state.name = {"joint_1", "joint_2"};
    start_state.joint_state.position = {0.1};
    request.start_state = start_state;
    EXPECT_FALSE(validate_motion_request(request).valid);

    start_state.joint_state.position = {0.1, 0.2};
    start_state.joint_state.name = {"joint_1", "joint_1"};
    request.start_state = start_state;
    EXPECT_FALSE(validate_motion_request(request).valid);

    start_state.joint_state.name = {"joint_1", "joint_2"};
    start_state.joint_state.position[1] =
        std::numeric_limits<double>::quiet_NaN();
    request.start_state = start_state;
    EXPECT_FALSE(validate_motion_request(request).valid);
}

}

TEST(MotionValidationBoundaries, IdentifiesJointIndexAndActualValue)
{
  massage_motion::MotionRequest request;
  request.request_id = "bad_joint";
  request.target = massage_motion::JointTarget{{0.0, std::numeric_limits<double>::infinity()}};
  const auto result = massage_motion::validate_motion_request(request);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.message.find("request=bad_joint"), std::string::npos);
  EXPECT_NE(result.message.find("positions (rad/m)[1]"), std::string::npos);
}

TEST(MotionValidationBoundaries, RejectsBadPoseForEveryMotionType)
{
  using namespace massage_motion;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.orientation.w = 1.0;
  for (MotionType type : {MotionType::kPtp, MotionType::kLin, MotionType::kCirc}) {
    for (int defect = 0; defect < 4; ++defect) {
      auto bad = pose;
      if (defect == 0) bad.pose.position.x = std::numeric_limits<double>::quiet_NaN();
      if (defect == 1) bad.pose.orientation.w = 0.0;
      if (defect == 2) bad.pose.orientation.w = 2.0;
      if (defect == 3) bad.pose.orientation.x = std::numeric_limits<double>::infinity();
      MotionRequest request;
      request.motion_type = type;
      request.target = type == MotionType::kCirc ? MotionTarget{CircularTarget{bad, pose, 0}} : MotionTarget{PoseTarget{bad}};
      EXPECT_FALSE(validate_motion_request(request).valid) << static_cast<int>(type) << " defect=" << defect;
    }
  }
  MotionRequest request;
  request.motion_type = MotionType::kCirc;
  auto bad_goal = pose;
  bad_goal.pose.position.z = std::numeric_limits<double>::infinity();
  request.target = CircularTarget{pose, bad_goal, 0};
  EXPECT_FALSE(validate_motion_request(request).valid);
}

TEST(MotionValidationBoundaries, SeparatesCycleLimitFromHoldRelationship)
{
  using namespace massage_motion;
  MotionRequest request;
  request.motion_type = MotionType::kLin;
  PoseTarget target;
  target.pose.header.frame_id = "world";
  target.pose.pose.orientation.w = 1.0;
  target.linear_hold_duration = 2.0;
  request.target = target;
  EXPECT_NE(validate_motion_request(request).message.find("requires linear_cycle_count"), std::string::npos);
  target.linear_cycle_count = 21;
  request.target = target;
  EXPECT_NE(validate_motion_request(request).message.find("linear_cycle_count=21"), std::string::npos);
  target.linear_cycle_count = 1;
  request.target = target;
  EXPECT_TRUE(validate_motion_request(request).valid);
}
