// Integration probe: isolated MoveGroup scene transactions, no motion or SDK.
#include <iostream>
#include <stdexcept>

#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "real_contact_adapters.hpp"

namespace
{
void require(bool condition, const char *message)
{
  if (!condition)
    throw std::runtime_error(message);
}

void check_scene(const rclcpp::Node::SharedPtr &node, bool original)
{
  using namespace massage_task;
  real::MoveItContactSceneBackend backend(node);
  const std::string id =
      original ? "refactor_scene_original_allowed" : "refactor_scene_original_denied";
  const std::string tool = "massage_head_link";
  const std::string unrelated_a = "refactor_unrelated_a";
  const std::string unrelated_b = "refactor_unrelated_b";
  auto matrix = backend.read_permissions();
  require(matrix.has_value(), "planning scene unavailable");
  require(backend.apply_permission(*matrix, tool, id, original), "initial permission failed");
  matrix = backend.read_permissions();
  require(matrix.has_value(), "initial permissions unreadable");
  require(backend.apply_permission(*matrix, unrelated_a, unrelated_b, true),
          "unrelated seed failed");

  ContactSceneSession<real::MoveItContactSceneBackend> session(
      backend, {id, "world", {2.0, 2.0, 2.0}, {0.1, 0.1, 0.1}}, tool, true);
  try
  {
    require(session.prepare(), "fixture preparation failed");
    require(backend.object_exists(id), "fixture missing after apply");
    require(session.allow_tool_contact(true), "contact permission failed");
    matrix = backend.read_permissions();
    require(matrix && backend.is_allowed(*matrix, tool, id), "contact not allowed");
    // Model another scene user's update after the original snapshot was saved.
    require(backend.apply_permission(*matrix, unrelated_a, unrelated_b, false),
            "unrelated update failed");
    require(session.allow_tool_contact(false), "permission restoration failed");
    matrix = backend.read_permissions();
    require(matrix && backend.is_allowed(*matrix, tool, id) == original,
            "original permission lost");
    require(!backend.is_allowed(*matrix, unrelated_a, unrelated_b), "unrelated update overwritten");
    require(session.restore(), "scene restoration failed");
    require(!backend.object_exists(id), "owned fixture not removed");
    require(session.restore(), "idempotent restoration failed");
    matrix = backend.read_permissions();
    require(matrix.has_value(), "final permissions unreadable");
    matrix->removeEntry(unrelated_a);
    matrix->removeEntry(unrelated_b);
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    matrix->getMessage(diff.allowed_collision_matrix);
    moveit::planning_interface::PlanningSceneInterface scene;
    require(scene.applyPlanningScene(diff), "unrelated test entries cleanup failed");
  }
  catch (...)
  {
    // Do not mask the original failure or claim successful cleanup.
    std::cerr << "SCENE_FAILURE cleanup=" << session.restore() << '\n';
    throw;
  }
  std::cout << "SCENE_PASS original_allowed=" << original << '\n';
}
} // namespace

int main(int argc, char **argv)
{
  rclcpp::InitOptions options;
  options.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(argc, argv, options);
  int code = 0;
  {
    auto node = std::make_shared<rclcpp::Node>("refactor_contact_scene_check");
    try
    {
      check_scene(node, false);
      check_scene(node, true);
    }
    catch (const std::exception &error)
    {
      std::cerr << "SCENE_FAILURE " << error.what() << '\n';
      code = 1;
    }
  }
  rclcpp::shutdown();
  return code;
}
