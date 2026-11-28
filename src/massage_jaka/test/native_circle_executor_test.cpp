#include <chrono>
#include <cmath>
#include <cstdlib>
#include <thread>
#include <gtest/gtest.h>
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_msgs/knead_profile.hpp"
using namespace std::chrono_literals;
namespace {
class NativeCircleExecutorTest : public testing::Test {
protected:
  using Action = massage_msgs::action::ExecuteCartesianMove;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  static void SetUpTestSuite() {
    const char * text = std::getenv("ROS_DOMAIN_ID");
    const char * local = std::getenv("ROS_LOCALHOST_ONLY");
    char * end = nullptr;
    const long domain = text ? std::strtol(text, &end, 10) : -1;
    if (!text || !end || *end || domain < 1 || domain > 232 || domain == 66 ||
      !local || std::string(local) != "1")
      throw std::runtime_error("explicit isolated ROS domain required");
    rclcpp::InitOptions options; options.set_domain_id(static_cast<size_t>(domain));
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override {
    node = std::make_shared<rclcpp::Node>("native_circle_executor_test");
    rate_service = node->create_service<massage_msgs::srv::GetRapidRate>(
      "/circle_test/rate", [this](
        const std::shared_ptr<massage_msgs::srv::GetRapidRate::Request>,
        std::shared_ptr<massage_msgs::srv::GetRapidRate::Response> response) {
        response->success = true; response->rapid_rate = rate;
        response->approach_limit_valid=approach_valid;
        response->approach_linear_speed_limit_mm_s=approach_speed;
        response->approach_angular_speed_limit_rad_s=1;
      });
    server = rclcpp_action::create_server<Action>(node, "/circle_test/move",
      [this](const auto &, auto goal) {goals.push_back(*goal); return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [](auto) {return rclcpp_action::CancelResponse::ACCEPT;},
      [](std::shared_ptr<Handle> handle) {
        auto result = std::make_shared<Action::Result>();
        result->success = true; result->stop_confirmed = true; handle->succeed(result);
      });
    publisher = node->create_publisher<sensor_msgs::msg::JointState>("/circle_test/joints", 10);
    massage_jaka::JakaNativeCartesianExecutorConfig cfg;
    cfg.action_name = "/circle_test/move"; cfg.rapid_rate_service = "/circle_test/rate";
    cfg.joint_state_topic = "/circle_test/joints"; cfg.maximum_linear_speed_mm_s = effective_speed_limit();
    cfg.programmed_linear_speed_limit_mm_s = programmed_speed_limit();
    cfg.require_actual_approach_limit=require_actual_approach();
    backend = std::make_unique<massage_jaka::JakaNativeCartesianExecutor>(node, cfg);
    ros.add_node(node); spin = std::thread([this]() {ros.spin();});
    sensor_msgs::msg::JointState state;
    state.name = {"joint_1"}; state.position = {0.};
    const auto discovery_deadline=std::chrono::steady_clock::now()+3s;
    while(publisher->get_subscription_count()==0 && std::chrono::steady_clock::now()<discovery_deadline)
      std::this_thread::sleep_for(10ms);
    ASSERT_GT(publisher->get_subscription_count(),0U);
    for (int i=0; i<30; ++i) {
      state.header.stamp = node->now();
      publisher->publish(state);
      std::this_thread::sleep_for(10ms);
    }
  }
  void TearDown() override {ros.cancel(); spin.join(); ros.remove_node(node); backend.reset();}
  massage_motion::ExecutionRequest request() {
    massage_motion::ExecutionRequest req;
    req.request_id = "knead"; req.has_motion_semantics = true;
    req.motion_type = massage_motion::MotionType::kCirc;
    req.velocity_scale = .15; req.acceleration_scale = 1.; req.timeout = 30.;
    req.desired_cartesian_speed_m_s = .3141592653589793;
    req.robot_trajectory.joint_trajectory.joint_names = {"joint_1"};
    trajectory_msgs::msg::JointTrajectoryPoint p; p.positions = {0.};
    req.robot_trajectory.joint_trajectory.points = {p};
    geometry_msgs::msg::PoseStamped mid, end;
    mid.header.frame_id = end.header.frame_id = "world";
    mid.pose.orientation.w = end.pose.orientation.w = 1.;
    mid.pose.position.y = .05; end.pose.position.x = -.05;
    req.motion_target = massage_motion::CircularTarget{mid, end, 10U};
    return req;
  }
  virtual double effective_speed_limit() const {return 500.;}
  virtual double programmed_speed_limit() const {return 500.;}
  virtual bool require_actual_approach() const {return false;}
  double approach_speed=3000.;bool approach_valid=true;
  double rate = 1.;
  rclcpp::Node::SharedPtr node;
  rclcpp::Service<massage_msgs::srv::GetRapidRate>::SharedPtr rate_service;
  rclcpp_action::Server<Action>::SharedPtr server;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
  rclcpp::executors::MultiThreadedExecutor ros;
  std::thread spin;
  std::unique_ptr<massage_jaka::JakaNativeCartesianExecutor> backend;
  std::vector<Action::Goal> goals;
};
TEST_F(NativeCircleExecutorTest, SixtyRpmReachesExistingActionAsOneTenCircleGoal) {
  auto result = backend->execute(request());
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(goals.size(), 1U);
  EXPECT_DOUBLE_EQ(goals[0].circle_count, 10.);
  EXPECT_EQ(goals[0].circle_mode, 0U);
  EXPECT_NEAR(goals[0].speed, 314.1592653589793, 1e-8);
  EXPECT_DOUBLE_EQ(goals[0].acceleration, 500.);
  EXPECT_DOUBLE_EQ(goals[0].target_pose[0], -50.);
  EXPECT_DOUBLE_EQ(goals[0].midpoint_pose[1], 50.);
}

class ReleasedNativeExecutorTest:public NativeCircleExecutorTest
{
protected:
  double effective_speed_limit() const override {return 3000.;}
  double programmed_speed_limit() const override {return 3000.;}
};
TEST_F(ReleasedNativeExecutorTest, ExplicitDeviceCapabilityRemovesLegacy500ProgramCap)
{
  auto req=request();req.motion_type=massage_motion::MotionType::kLin;
  geometry_msgs::msg::PoseStamped end;end.header.frame_id="world";end.pose.orientation.w=1;end.pose.position.x=.02;
  req.motion_target=massage_motion::PoseTarget{end};req.desired_cartesian_speed_m_s=1.2;
  req.allow_motion_time_scaling=true;
  const auto result=backend->execute(req);
  ASSERT_TRUE(result.success)<<result.message;ASSERT_EQ(goals.size(),1U);
  EXPECT_DOUBLE_EQ(goals[0].speed,1200);EXPECT_DOUBLE_EQ(goals[0].target_pose[0],20);
}
TEST_F(ReleasedNativeExecutorTest, LowRapidRateExtendsOuterCircleWithoutDroppingIt)
{
  rate=.1;auto req=request();req.desired_cartesian_speed_m_s=1.2;req.allow_motion_time_scaling=true;
  auto &circle=std::get<massage_motion::CircularTarget>(req.motion_target);circle.circle_count=1;
  const auto result=backend->execute(req);
  ASSERT_TRUE(result.success)<<result.message;ASSERT_EQ(goals.size(),1U);
  EXPECT_DOUBLE_EQ(goals[0].circle_count,1);EXPECT_DOUBLE_EQ(goals[0].speed,3000);
  EXPECT_NE(result.message.find("performance_limited=true"),std::string::npos);
}
TEST_F(ReleasedNativeExecutorTest, OrdinaryAdaptiveCircleWithAccelerationIsNotLegacyProfile)
{
  auto req=request();req.allow_motion_time_scaling=true;
  req.desired_cartesian_acceleration_m_s2=.25;
  req.cartesian_path_length_m=.02*M_PI;
  std::get<massage_motion::CircularTarget>(req.motion_target).circle_count=1;
  const auto result=backend->execute(req);
  ASSERT_TRUE(result.success)<<result.message;ASSERT_EQ(goals.size(),1U);
  EXPECT_EQ(goals[0].circle_count,1);EXPECT_EQ(goals[0].profile_version,massage_msgs::knead::kUniform);
  EXPECT_DOUBLE_EQ(goals[0].profile_ramp_duration_s,0);EXPECT_DOUBLE_EQ(goals[0].acceleration,250);
}
class ObservedLimitExecutorTest:public ReleasedNativeExecutorTest
{
protected:
  bool require_actual_approach() const override{return true;}
};
TEST_F(ObservedLimitExecutorTest, ExistingControllerApproachLimitIsReadAndRetained)
{
  approach_speed=7.5;auto req=request();req.allow_motion_time_scaling=true;
  req.cartesian_path_length_m=M_PI;
  const auto result=backend->execute(req);
  ASSERT_TRUE(result.success)<<result.message;ASSERT_EQ(goals.size(),1U);
  EXPECT_DOUBLE_EQ(goals[0].speed,7.5);EXPECT_EQ(goals[0].circle_count,10);
  EXPECT_GT(goals[0].timeout,400.);
  EXPECT_FALSE(result.limiting_reasons.empty());
}
TEST_F(ObservedLimitExecutorTest, MissingActualControllerLimitDoesNotUseACatalogueGuess)
{
  approach_valid=false;auto req=request();req.allow_motion_time_scaling=true;
  const auto result=backend->execute(req);
  EXPECT_FALSE(result.success);EXPECT_TRUE(goals.empty());
  EXPECT_NE(result.message.find("CONTROLLER_CAPABILITY_UNCONFIRMED"),std::string::npos);
}

TEST_F(NativeCircleExecutorTest, AdaptiveLinClampsToEffectiveProgramBoundsAndReportsLimitation) {
  rate = .2;
  auto req = request();
  req.motion_type = massage_motion::MotionType::kLin;
  geometry_msgs::msg::PoseStamped end;
  end.header.frame_id = "world"; end.pose.orientation.w = 1; end.pose.position.x = .001;
  req.motion_target = massage_motion::PoseTarget{end};
  req.desired_cartesian_speed_m_s = .5;
  req.desired_cartesian_acceleration_m_s2 = .5;
  req.allow_motion_time_scaling = true;
  const auto result = backend->execute(req);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(goals.size(), 1U);
  EXPECT_DOUBLE_EQ(goals[0].speed, 500);
  EXPECT_DOUBLE_EQ(goals[0].acceleration, 2000);
  EXPECT_DOUBLE_EQ(goals[0].timeout, 30);
  EXPECT_NE(result.message.find("performance_limited=true"), std::string::npos);
}
TEST_F(NativeCircleExecutorTest, HealthyLowRateGetsLongerDerivedExecutionWindow)
{
  rate=.001;auto req=request();req.motion_type=massage_motion::MotionType::kLin;
  geometry_msgs::msg::PoseStamped end;end.header.frame_id="world";end.pose.orientation.w=1;end.pose.position.x=.5;
  req.motion_target=massage_motion::PoseTarget{end};req.desired_cartesian_speed_m_s=.5;
  req.allow_motion_time_scaling=true;req.cartesian_path_length_m=.5;
  const auto result=backend->execute(req);
  ASSERT_TRUE(result.success)<<result.message;ASSERT_EQ(goals.size(),1U);
  EXPECT_GT(goals[0].timeout,1000.0);
  EXPECT_DOUBLE_EQ(goals[0].target_pose[0],500);
}
TEST_F(NativeCircleExecutorTest, TwentyFiveMillimeterSixtyRpmFitsAirLimits) {
  rate = .5;
  auto req = request();
  req.desired_cartesian_speed_m_s = .05 * M_PI;
  req.maximum_cartesian_speed_m_s = .5;
  req.maximum_cartesian_acceleration_m_s2 = .5;
  auto & circle = std::get<massage_motion::CircularTarget>(req.motion_target);
  circle.interim_pose.pose.position.y = .025;
  circle.goal_pose.pose.position.x = -.025;
  circle.circle_count = 1U;
  const auto result = backend->execute(req);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(goals.size(), 1U);
  EXPECT_NEAR(goals[0].speed, 100.0 * M_PI, 1e-8);
  EXPECT_DOUBLE_EQ(goals[0].acceleration, 1000.0);
}
TEST_F(NativeCircleExecutorTest, LowMultiplierRejectsInsteadOfSilentlyReducingFrequency) {
  rate = .5;
  auto result = backend->execute(request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error, massage_motion::ExecutionError::kRejected);
  EXPECT_TRUE(goals.empty());
}
TEST_F(NativeCircleExecutorTest, PushIsOneLinearStrokeWithoutQueueAndKeepsRequestedSpeed) {
  auto req = request();
  req.motion_type = massage_motion::MotionType::kLin;
  req.desired_cartesian_speed_m_s = .5;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world"; pose.pose.orientation.w = 1.; pose.pose.position.y = .5;
  req.motion_target = massage_motion::PoseTarget{pose};
  const auto result = backend->execute(req);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(goals.size(), 1U);
  EXPECT_EQ(goals[0].linear_cycle_count, 0U);
  EXPECT_DOUBLE_EQ(goals[0].circle_count, 0.);
  EXPECT_DOUBLE_EQ(goals[0].target_pose[1], 500.);
  EXPECT_DOUBLE_EQ(goals[0].speed, 500.);
}
TEST_F(NativeCircleExecutorTest, PushRejectsLowMultiplierInsteadOfSlowingDownSilently) {
  rate = .9;
  auto req = request();
  req.motion_type = massage_motion::MotionType::kLin;
  req.desired_cartesian_speed_m_s = .5;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world"; pose.pose.orientation.w = 1.; pose.pose.position.y = .5;
  req.motion_target = massage_motion::PoseTarget{pose};
  EXPECT_FALSE(backend->execute(req).success);
  EXPECT_TRUE(goals.empty());
}
TEST_F(NativeCircleExecutorTest, PressPassesTenCyclesAsOneLinearGoal) {
  auto req = request();
  req.motion_type = massage_motion::MotionType::kLin;
  req.desired_cartesian_speed_m_s = .008;
  req.maximum_cartesian_speed_m_s = .05;
  req.maximum_cartesian_acceleration_m_s2 = .2;
  req.acceleration_scale = .12;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world"; pose.pose.orientation.w = 1.; pose.pose.position.z = -.004;
  req.motion_target = massage_motion::PoseTarget{pose, 10U};
  auto result = backend->execute(req);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(goals.size(), 1U);
  EXPECT_EQ(goals[0].motion_type, Action::Goal::LINEAR);
  EXPECT_EQ(goals[0].linear_cycle_count, 10U);
  EXPECT_EQ(goals[0].circle_count, 0.);
  EXPECT_DOUBLE_EQ(goals[0].target_pose[2], -4.);
  EXPECT_DOUBLE_EQ(goals[0].speed, 8.);
  EXPECT_DOUBLE_EQ(goals[0].acceleration, 60.);
}

TEST_F(NativeCircleExecutorTest, PressSpeedAndAccelerationCapsRejectBeforeGoal) {
  auto req = request();
  req.motion_type = massage_motion::MotionType::kLin;
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "world";
  pose.pose.orientation.w = 1.0;
  pose.pose.position.z = -.004;
  req.motion_target = massage_motion::PoseTarget{pose, 1U};
  req.maximum_cartesian_speed_m_s = .05;
  req.maximum_cartesian_acceleration_m_s2 = .2;
  req.desired_cartesian_speed_m_s = .06;
  req.acceleration_scale = .12;
  EXPECT_FALSE(backend->execute(req).success);
  EXPECT_TRUE(goals.empty());

  req.desired_cartesian_speed_m_s = .008;
  req.acceleration_scale = .5;  // 250 mm/s^2 exceeds the press cap of 200.
  EXPECT_FALSE(backend->execute(req).success);
  EXPECT_TRUE(goals.empty());
}

TEST_F(NativeCircleExecutorTest, ProfilePeakRampAndRadiusReachNativeActionWithRapidCompensation) {
  rate=.5;auto req=request();
  req.desired_cartesian_speed_m_s=.05;
  req.desired_cartesian_acceleration_m_s2=.25;
  req.knead_profile_version=massage_msgs::knead::kWholeAction;
  req.maximum_cartesian_speed_m_s=.5;req.maximum_cartesian_acceleration_m_s2=.5;
  auto & circle=std::get<massage_motion::CircularTarget>(req.motion_target);
  circle.circle_count=3;circle.interim_pose.pose.position.y=.0125;circle.goal_pose.pose.position.x=-.0125;
  const auto result=backend->execute(req);ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(goals.size(),1U);
  EXPECT_EQ(goals[0].circle_count,3);EXPECT_EQ(goals[0].circle_mode,0);
  EXPECT_EQ(goals[0].profile_version,massage_msgs::knead::kWholeAction);
  EXPECT_DOUBLE_EQ(goals[0].speed,100);
  EXPECT_DOUBLE_EQ(goals[0].acceleration,500);EXPECT_DOUBLE_EQ(goals[0].profile_ramp_duration_s,.2);
  EXPECT_DOUBLE_EQ(goals[0].expected_rapid_rate,.5);
  EXPECT_DOUBLE_EQ(goals[0].midpoint_pose[1],12.5);EXPECT_DOUBLE_EQ(goals[0].target_pose[0],-12.5);
  goals.clear();
  rate=.12;  // Below max(50/500, 250/2000); the requested profile must not be clipped.
  EXPECT_FALSE(backend->execute(req).success);
  EXPECT_TRUE(goals.empty());
  rate=.5;
  req.knead_profile_version=massage_msgs::knead::kUniform;
  EXPECT_FALSE(backend->execute(req).success);
  EXPECT_TRUE(goals.empty());
}

TEST_F(NativeCircleExecutorTest, LinearApproachExplicitAccelerationIsNotKneadProfile) {
  rate=.5;auto req=request();req.motion_type=massage_motion::MotionType::kLin;
  req.desired_cartesian_speed_m_s=.002;req.desired_cartesian_acceleration_m_s2=.006;
  req.maximum_cartesian_speed_m_s=.002;req.maximum_cartesian_acceleration_m_s2=.060;
  geometry_msgs::msg::PoseStamped pose;pose.header.frame_id="world";
  pose.pose.orientation.w=1;pose.pose.position.z=.077;
  req.motion_target=massage_motion::PoseTarget{pose};
  const auto result=backend->execute(req);ASSERT_TRUE(result.success)<<result.message;
  ASSERT_EQ(goals.size(),1U);EXPECT_EQ(goals[0].profile_version,massage_msgs::knead::kUniform);
  EXPECT_DOUBLE_EQ(goals[0].speed,4);EXPECT_DOUBLE_EQ(goals[0].acceleration,12);
}

}

TEST_F(NativeCircleExecutorTest, DerivedToleranceReachesDriverWithoutRelaxingExistingTolerance) {
  auto req=request();req.translation_tolerance_m=.00002;
  const auto result=backend->execute(req);ASSERT_TRUE(result.success)<<result.message;
  ASSERT_EQ(goals.size(),1u);EXPECT_DOUBLE_EQ(goals.back().translation_tolerance,.02);
}
TEST_F(NativeCircleExecutorTest, InvalidDerivedToleranceNeverDispatches) {
  auto req=request();req.translation_tolerance_m=-.001;
  const auto result=backend->execute(req);EXPECT_FALSE(result.success);EXPECT_TRUE(goals.empty());
}
