#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_motion/execution_callback_executor.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include <gtest/gtest.h>

using massage_motion::ExecutionCallbackExecutor;
using namespace std::chrono_literals;

TEST(ExecutionCallbackExecutor, ImmediateDestructionDetachesGroupAndDoesNotWaitForSpinStart)
{
  auto node = std::make_shared<rclcpp::Node>("callback_lifetime_test");
  for (int attempt = 0; attempt < 50; ++attempt)
  {
    rclcpp::CallbackGroup::SharedPtr retained_group;
    {
      ExecutionCallbackExecutor callbacks(node);
      retained_group = callbacks.group();
      EXPECT_TRUE(retained_group->get_associated_with_executor_atomic().load());
    }
    EXPECT_FALSE(retained_group->get_associated_with_executor_atomic().load());
  }
}

TEST(ExecutionCallbackExecutor, UnwindingReleasesGroupBeforeDependentResources)
{
  auto node = std::make_shared<rclcpp::Node>("callback_unwind_test");
  rclcpp::CallbackGroup::SharedPtr retained_group;
  EXPECT_THROW(
      {
        ExecutionCallbackExecutor callbacks(node);
        retained_group = callbacks.group();
        throw std::runtime_error("later adapter construction failed");
      },
      std::runtime_error);
  ASSERT_TRUE(retained_group);
  EXPECT_FALSE(retained_group->get_associated_with_executor_atomic().load());
}

TEST(ExecutionCallbackExecutor, SceneReplyCompletesWithoutParentExecutor)
{
  auto node = std::make_shared<rclcpp::Node>("scene_reply_lifetime_test");
  ExecutionCallbackExecutor callbacks(node);
  using Service = moveit_msgs::srv::GetPlanningScene;
  auto server = node->create_service<Service>(
      "/refactor_lifetime_fixture/scene",
      [](Service::Request::SharedPtr, Service::Response::SharedPtr response)
      { response->scene.name = "mock_scene"; }, rmw_qos_profile_services_default,
      callbacks.group());
  auto client = node->create_client<Service>("/refactor_lifetime_fixture/scene",
                                             rmw_qos_profile_services_default, callbacks.group());
  ASSERT_TRUE(client->wait_for_service(2s));
  const auto services = node->get_node_graph_interface()->get_service_names_and_types_by_node(
      node->get_name(), node->get_namespace());
  ASSERT_EQ(services.count("/refactor_lifetime_fixture/scene"), 1U);
  auto reply = client->async_send_request(std::make_shared<Service::Request>());
  ASSERT_EQ(reply.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(reply.get()->scene.name, "mock_scene");
}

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
