#ifndef MASSAGE_TASK__REAL_CONTACT_ADAPTERS_HPP_
#define MASSAGE_TASK__REAL_CONTACT_ADAPTERS_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <vector>
#include <string>
#include <utility>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "massage_motion/execution_callback_executor.hpp"
#include "massage_task/contact_scene_session.hpp"
#include "massage_task/ft_baseline_monitor.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "moveit/collision_detection/collision_matrix.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace massage_task::real
{
// ROS/MoveIt adapters own subscriptions, service calls and scene cleanup.
// The executable only constructs and connects these components.
class MoveItContactSceneBackend
{
public:
  struct Permission
  {
    std::optional<bool> explicit_value;
    bool tool_present, fixture_present;
  };
  explicit MoveItContactSceneBackend(rclcpp::Node::SharedPtr node) : callbacks_(node)
  {
    client_ = node->create_client<moveit_msgs::srv::GetPlanningScene>(
        "/get_planning_scene", rmw_qos_profile_services_default, callbacks_.group());
  }
  FixtureObservation observe_fixture(const std::string &id)
  {
    auto snapshot = read_scene(moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY |
                               moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS);
    if (!snapshot)
      return FixtureObservation::Unknown;
    for (const auto &attached : snapshot->robot_state.attached_collision_objects)
      if (attached.object.id == id)
        return FixtureObservation::Foreign;
    for (const auto &object : snapshot->world.collision_objects)
      if (object.id == id)
        return object.subframe_names == std::vector<std::string>{ownership_marker_}
                   ? FixtureObservation::Owned : FixtureObservation::Foreign;
    return FixtureObservation::Absent;
  }

  bool object_exists(const std::string &id)
  {
    const auto observed = observe_fixture(id);
    if (observed == FixtureObservation::Unknown)
      throw std::runtime_error("planning scene object observation unavailable");
    return observed != FixtureObservation::Absent;
  }

  bool add_fixture(const massage_task::ContactFixture &fixture)
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = fixture.object_id;
    object.header.frame_id = fixture.frame;
    object.operation = object.ADD;
    // A new session subframe identifies this write without changing geometry.
    std::random_device random;
    ownership_marker_ = "contact_session";
    for (int i = 0; i < 4; ++i)
      ownership_marker_ += "_" + std::to_string(random());
    object.subframe_names = {ownership_marker_};
    geometry_msgs::msg::Pose marker_pose;
    marker_pose.orientation.w = 1;
    object.subframe_poses = {marker_pose};
    shape_msgs::msg::SolidPrimitive box;
    box.type = box.BOX;
    box.dimensions.assign(fixture.size_m.begin(), fixture.size_m.end());
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1;
    pose.position.x = fixture.center_m[0];
    pose.position.y = fixture.center_m[1];
    pose.position.z = fixture.center_m[2];
    object.primitives = {box};
    object.primitive_poses = {pose};
    return scene_.applyCollisionObject(object);
  }

  std::optional<collision_detection::AllowedCollisionMatrix> read_permissions()
  {
    auto snapshot = read_scene(moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX);
    if (!snapshot)
      return std::nullopt;
    return collision_detection::AllowedCollisionMatrix(snapshot->allowed_collision_matrix);
  }

  std::optional<Permission> explicit_permission(const collision_detection::AllowedCollisionMatrix &matrix,
                                          const std::string &tool, const std::string &id) const
  {
    std::vector<std::string> names;
    matrix.getAllEntryNames(names);
    const bool tool_present = std::find(names.begin(), names.end(), tool) != names.end();
    const bool fixture_present = std::find(names.begin(), names.end(), id) != names.end();
    collision_detection::AllowedCollision::Type type;
    if (!matrix.getEntry(tool, id, type))
      return Permission{std::nullopt, tool_present, fixture_present};
    if (type == collision_detection::AllowedCollision::CONDITIONAL)
      return std::nullopt;
    return Permission{type == collision_detection::AllowedCollision::ALWAYS, tool_present, fixture_present};
  }

  bool restore_permission(collision_detection::AllowedCollisionMatrix &matrix,
                          const std::string &tool, const std::string &id, const Permission &saved)
  {
    if (saved.explicit_value)
      matrix.setEntry(tool, id, *saved.explicit_value);
    else
      matrix.removeEntry(tool, id);
    // The wire matrix is dense: remove rows introduced by this owned fixture's
    // permission write so an absent original does not become explicit false.
    if (!saved.tool_present) matrix.removeEntry(tool);
    if (!saved.fixture_present) matrix.removeEntry(id);
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    matrix.getMessage(diff.allowed_collision_matrix);
    return scene_.applyPlanningScene(diff);
  }

  bool is_allowed(const collision_detection::AllowedCollisionMatrix &matrix,
                  const std::string &tool, const std::string &id) const
  {
    collision_detection::AllowedCollision::Type type;
    return matrix.getAllowedCollision(tool, id, type) &&
           type == collision_detection::AllowedCollision::ALWAYS;
  }

  bool apply_permission(collision_detection::AllowedCollisionMatrix &matrix,
                        const std::string &tool, const std::string &id, bool allowed)
  {
    matrix.setEntry(tool, id, allowed);
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    matrix.getMessage(diff.allowed_collision_matrix);
    return scene_.applyPlanningScene(diff);
  }

  bool remove_fixture(const std::string &id)
  {
    // Recheck after permission restoration; never remove based on id alone.
    // MoveIt has no compare-and-delete API, so external same-id writers must
    // remain excluded while this synchronous session owns the object.
    if (observe_fixture(id) != FixtureObservation::Owned)
      return false;
    moveit_msgs::msg::CollisionObject object;
    object.id = id;
    object.operation = object.REMOVE;
    return scene_.applyCollisionObject(object);
  }

private:
  std::optional<moveit_msgs::msg::PlanningScene> read_scene(std::uint32_t components)
  {
    if (!client_->wait_for_service(std::chrono::seconds(2)))
      return std::nullopt;
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = components;
    auto future = client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
    {
      client_->remove_pending_request(future);
      return std::nullopt;
    }
    return future.get()->scene;
  }

  std::string ownership_marker_;
  moveit::planning_interface::PlanningSceneInterface scene_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr client_;
  // Declared last: stop and join replies before destroying their client/scene.
  massage_motion::ExecutionCallbackExecutor callbacks_;
};

class RealContactSceneManager final : public massage_task::IContactSceneManager
{
public:
  RealContactSceneManager(rclcpp::Node::SharedPtr node,
                          const massage_task::PressForceProfile &profile, std::string tool)
      : backend_(std::move(node)),
        session_(backend_,
                 {profile.scene_object_id, "world", profile.fixture_center, profile.fixture_size},
                 std::move(tool), profile.scene_confirmed)
  {
  }
  bool prepare() override
  {
    return session_.prepare();
  }
  bool allow_tool_contact(bool allowed) override
  {
    return session_.allow_tool_contact(allowed);
  }
  bool restore() override
  {
    return session_.restore();
  }
  SceneOperationResult last_operation_result() const override
  {
    return session_.last_operation_result();
  }

private:
  MoveItContactSceneBackend backend_;
  massage_task::ContactSceneSession<MoveItContactSceneBackend> session_;
};

// Acquisition settings are explicit at the call site; force and torque limits
// have different units and are independently checked after zeroing.
struct RealFtConfig
{
  std::string wrench_topic;
  std::string expected_frame;
  double maximum_force_bias{0.0};
  std::size_t required_samples{0U};
  double timeout_seconds{0.0};
  std::string zero_service;
  double maximum_torque_bias{0.0};
};

class RealFtManager final : public massage_task::IForceTorqueManager
{
public:
  RealFtManager(rclcpp::Node::SharedPtr node, RealFtConfig config)
      : baseline_({std::move(config.expected_frame), config.maximum_force_bias,
                   config.maximum_torque_bias, config.required_samples}),
        timeout_(config.timeout_seconds)
  {
    zero_client_ = node->create_client<std_srvs::srv::Trigger>(config.zero_service);
    subscription_ = node->create_subscription<geometry_msgs::msg::WrenchStamped>(
        std::move(config.wrench_topic), rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr message)
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
          const std::array<double, 6> values{message->wrench.force.x,  message->wrench.force.y,
                                             message->wrench.force.z,  message->wrench.torque.x,
                                             message->wrench.torque.y, message->wrench.torque.z};
          if (baseline_.observe(stamp, system_time_ns(), message->header.frame_id, values))
            condition_.notify_all();
        });
  }

  massage_task::ForceTorqueResult zero_and_validate() override
  {
    const auto timeout = std::chrono::duration<double>(timeout_);
    if (!zero_client_->wait_for_service(timeout))
      return {false, "zero_ft_sensor service unavailable", 0.0};
    auto future =
        zero_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (future.wait_for(timeout) != std::future_status::ready)
    {
      zero_client_->remove_pending_request(future);
      return {false, "FT zero response unknown", 0.0};
    }
    if (!future.get()->success)
      return {false, "FT zeroing failed", 0.0};

    std::unique_lock<std::mutex> lock(mutex_);
    baseline_.begin_after_zero(system_time_ns());
    if (!condition_.wait_for(lock, timeout, [&]() { return baseline_.has_required_samples(); }))
      return {false, "timed out waiting for world-frame FT feedback", 0.0};
    const auto result = baseline_.result();
    return {result.success, result.message, result.maximum_component};
  }

private:
  static std::int64_t system_time_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
  }

  massage_task::FtBaselineMonitor baseline_;
  double timeout_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr zero_client_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr subscription_;
  std::mutex mutex_;
  std::condition_variable condition_;
};
} // namespace massage_task::real

#endif
