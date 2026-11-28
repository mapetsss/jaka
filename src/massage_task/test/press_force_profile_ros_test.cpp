#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_task/press_force_profile.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
#include "../demo/real_press_recording_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include <gtest/gtest.h>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace
{
TEST(PressForceProfileRos, ActiveYamlPropagatesToRequestAndExplicitOverridesRemainEffective)
{
  for (const bool overridden : {false, true})
  {
    rclcpp::NodeOptions options;
    std::vector<std::string> arguments{"--ros-args", "--params-file", PRESS_FORCE_PROFILE_TEST_FILE};
    if (overridden)
      arguments.insert(arguments.end(), {"-p", "press_force.feedback_timeout:=0.180"});
    options.arguments(arguments);
    auto node = std::make_shared<rclcpp::Node>("technique_task_real_node", options);
    const auto profile = massage_task::load_press_force_profile(node);
    EXPECT_EQ(profile.revision, 10u);
    EXPECT_FALSE(profile.ready);
    EXPECT_FALSE(profile.mode_switch_confirmed);
    EXPECT_FALSE(profile.no_contact_confirmed);
    EXPECT_DOUBLE_EQ(node->declare_parameter("robot_state_timeout", 0.0), .200);
    EXPECT_DOUBLE_EQ(profile.feedback_timeout, overridden ? .180 : .200);
    massage_task::MassageTaskRequest task;
    task.task_id = "isolated-profile";
    task.press_force_profile = profile;
    const auto request = massage_task::make_press_force_request(task, 0);
    EXPECT_DOUBLE_EQ(request.feedback_timeout, profile.feedback_timeout);
    EXPECT_EQ(massage_msgs::FeedbackTimingPolicy::nanoseconds(request.feedback_timeout),
              overridden ? 180000000LL : 200000000LL);
    EXPECT_FALSE(profile.validate(10.0).empty()); // timing cannot confirm readiness.
  }
}

TEST(RealPressRecordingConfig, AutomaticallyDeclaredYamlOverridesAreReadWithoutRedeclaration)
{
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides({
    rclcpp::Parameter("press_recording.root", "/isolated/records"),
    rclcpp::Parameter("press_recording.context_file", "/isolated/context.json")});
  auto node = std::make_shared<rclcpp::Node>("recording_override_fixture", options);
  const auto config = massage_task::real::load_real_press_recording_config(*node);
  EXPECT_TRUE(config.required);
  EXPECT_EQ(config.root, "/isolated/records");
  EXPECT_EQ(config.context_file, "/isolated/context.json");
}

TEST(RealPressRecordingConfig, MissingPathsRemainEmptyAndRecordingRemainsRequired)
{
  auto node = std::make_shared<rclcpp::Node>("recording_default_fixture");
  const auto config = massage_task::real::load_real_press_recording_config(*node);
  EXPECT_TRUE(config.required);
  EXPECT_TRUE(config.root.empty());
  EXPECT_TRUE(config.context_file.empty());
}

auto profile_node(std::optional<std::int64_t> tool_id)
{
  rclcpp::NodeOptions options;
  if (tool_id)
    options.parameter_overrides({rclcpp::Parameter("press_force.tool_id", *tool_id)});
  return std::make_shared<rclcpp::Node>("profile_range_fixture", options);
}

TEST(PressForceProfileRos, MissingAndMinusOneRemainUnconfiguredWithoutLoaderFailure)
{
  for (const auto id : {std::optional<std::int64_t>{}, std::optional<std::int64_t>{-1}})
  {
    auto profile = massage_task::load_press_force_profile(profile_node(id));
    EXPECT_EQ(profile.tool_id, -1);
    profile.ready = true;
    profile.id = "fixture";
    profile.revision = 1;
    profile.point_id = "point";
    EXPECT_NE(profile.validate(10.0).find("tool_id"), std::string::npos);
  }
}

TEST(PressForceProfileRos, RepresentableValuesArePreservedForDeclaredAndExistingParameters)
{
  for (const auto id : {std::int64_t{0}, std::int64_t{std::numeric_limits<int>::max()}})
  {
    auto node = profile_node(id);
    EXPECT_EQ(massage_task::load_press_force_profile(node).tool_id, id);
    // The second read exercises has_parameter rather than declare_parameter.
    EXPECT_EQ(massage_task::load_press_force_profile(node).tool_id, id);
  }
}

TEST(PressForceProfileRos, OutOfRangeValuesAreRejectedBeforeNarrowing)
{
  for (const auto id : {std::int64_t{std::numeric_limits<int>::max()} + 1,
                       std::int64_t{std::numeric_limits<int>::min()} - 1,
                       std::numeric_limits<std::int64_t>::max(),
                       std::numeric_limits<std::int64_t>::min()})
  {
    auto node = profile_node(id);
    EXPECT_THROW(massage_task::load_press_force_profile(node), std::invalid_argument);
    EXPECT_THROW(massage_task::load_press_force_profile(node), std::invalid_argument);
  }
}
} // namespace

int main(int argc, char **argv)
{
  rclcpp::InitOptions options;
  options.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(argc, argv, options);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
