/**
 * @file simulation_technique_profile_planner.cpp
 * @brief 仿真手法轨迹生成与复检；节点装配不承担 IK、稠密路径和时序算法。
 */
#include "massage_task/simulation_technique_profile_planner.hpp"
#include "massage_task/moveit_technique_trajectory_planner.hpp"
#include "massage_task/technique_timing.hpp"
#include "massage_motion/planning_reuse_scope.hpp"
#include "joint_trajectory_sampling.hpp"
#include "moveit/planning_scene/planning_scene.h"
#include <algorithm>
#include <Eigen/QR>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace
{
class SimulationTechniqueProfilePlanner final :
  public massage_task::ITechniqueTrajectoryPlanner
{
public:
  SimulationTechniqueProfilePlanner(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<massage_motion::IMotionPlanner> planner,
    moveit::core::RobotModelConstPtr robot_model,
    double timeout, std::string tool_link)
    : tool_link_(std::move(tool_link)), logger_(node->get_logger()), node_(std::move(node)),
    robot_model_(std::move(robot_model)),
    push_(std::make_shared<massage_task::MoveItTechniqueTrajectoryPlanner>(
        node_, planner, 0.15, 1.0, timeout, tool_link_, robot_model_)),
    press_(std::make_shared<massage_task::MoveItTechniqueTrajectoryPlanner>(
        node_, planner, 0.15, 0.30, timeout, tool_link_, robot_model_)),
    knead_(std::make_shared<massage_task::MoveItTechniqueTrajectoryPlanner>(
        node_, planner, 0.20, 1.0, timeout, tool_link_, robot_model_))
  {
    scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>(
      "/get_planning_scene");
  }

  massage_motion::PlanResult plan(
    const massage_motion::TechniquePath & path,
    const moveit_msgs::msg::RobotState & start_state,
    bool align_to_current_tcp) override
  {
    massage_motion::PlanResult result;
    switch (path.type)
    {
      case massage_motion::TechniquePathType::kPush:
        result = push_->plan(path, start_state, align_to_current_tcp);
        break;
      case massage_motion::TechniquePathType::kPress:
        result = press_->plan(path, start_state, align_to_current_tcp);
        break;
      case massage_motion::TechniquePathType::kKnead:
        result = knead_->plan(path, start_state, align_to_current_tcp);
        break;
      default:
        result.message = "unsupported simulation technique profile";
        return result;
    }
    if (!result.success || result.trajectory.joint_trajectory.points.empty())
      return result;
    if (path.type == massage_motion::TechniquePathType::kKnead)
    {
      const auto dense = checked_dense_circle(path, result.trajectory);
      if (dense.trajectory.joint_trajectory.points.empty())
      {
        result.success = false;
        result.message = "揉法完整稠密圆轨迹失败: " + dense.message;
        return result;
      }
      result.trajectory = dense.trajectory;
      if (result.execution_segments.size() != 1U) {
        result.success = false; result.message = "揉法必须只有一个完整多圈 CIRC 执行段"; return result;
      }
      result.execution_segments.front().trajectory = dense.trajectory;
      if (path.knead_profile) {
        const auto & circle = std::get<massage_motion::CircularTarget>(
          result.execution_segments.front().target);
        if (circle.circle_count != path.knead_profile->cycles) {
          result.success = false; result.message = "整动作 profile 与 CIRC 圈数不一致"; return result;
        }
        // Dense IK already checks the requested SI timing against joint limits.
        // Global retime would silently change peak/ramp; reject limits instead.
        result.message = "整动作揉法完整稠密校验成功：一个连续多圈执行段，保留首尾包络时序";
        return result;
      }
    }

    const auto & last = result.trajectory.joint_trajectory.points.back().time_from_start;
    const double planned = static_cast<double>(last.sec) +
      static_cast<double>(last.nanosec) * 1.0e-9;
    if (!std::isfinite(planned) || planned <= 0.0 ||
      !std::isfinite(path.duration) || path.duration <= 0.0 ||
      !result.trajectory.multi_dof_joint_trajectory.points.empty())
    {
      result.success = false;
      result.message = "仿真手法轨迹时序无效或包含未支持的多自由度轨迹";
      return result;
    }
    // Pilz LIN/CIRC 的规划比例不等于手法请求的笛卡尔时序。
    // 保留已通过碰撞检查的位置，必要时放慢整个关节轨迹，
    // 并同步调整速度、加速度；不加快规划器已生成的较慢轨迹。
    double total_hold = 0.0;
    for (const auto & hold : result.trajectory_holds)
      total_hold += hold.duration;
    const double factor = std::max(1.0, (path.duration - total_hold) / (planned - total_hold));
    if (path.duration > static_cast<double>(std::numeric_limits<std::int32_t>::max()) ||
      planned > static_cast<double>(std::numeric_limits<std::int32_t>::max()) ||
      !std::isfinite(factor))
    {
      result.success = false;
      result.message = "仿真手法目标时长超出轨迹时间范围";
      return result;
    }
    if (!massage_task::retime_technique_plan(result, path.duration - total_hold))
    {
      result.success = false;
      result.message = "仿真保持时序或元数据无效";
      return result;
    }
    RCLCPP_INFO(
      logger_, "SIM TECHNIQUE TIMING: type=%d requested=%.3f s "
      "planned=%.3f s applied=%.3f s scale=%.3f points=%zu",
      static_cast<int>(path.type), path.duration, planned,
      (planned - total_hold) * factor + total_hold, factor,
      result.trajectory.joint_trajectory.points.size());
    return result;
  }

private:
  struct DenseCircleResult
  {
    moveit_msgs::msg::RobotTrajectory trajectory;
    std::string message;
  };
  DenseCircleResult checked_dense_circle(
    const massage_motion::TechniquePath & path,
    const moveit_msgs::msg::RobotTrajectory & checked)
  {
    moveit_msgs::msg::RobotTrajectory dense;
    const auto reject = [](const std::string & reason) {
      DenseCircleResult rejected;
      rejected.message = reason;
      return rejected;
    };
    if (!robot_model_)
      return reject("RobotModel 未加载");
    if (!robot_model_->hasLinkModel(tool_link_))
      return reject("模型缺少 massage_tool_tip");
    if (path.points.size() < 2U)
      return reject("圆轨迹至少需要两个路径点");
    if (!scene_client_->wait_for_service(std::chrono::seconds(2)))
      return reject("场景服务在 2 s 内不可用");
    if (path.duration > static_cast<double>(std::numeric_limits<std::int32_t>::max()))
      return reject("path.duration 超出 int32 秒范围: actual=" + std::to_string(path.duration));
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    // 使用与原生 PTP 规划器相同的完整场景请求，
    // 包括坐标变换和 octomap 碰撞几何。
    query->components.components = 1023;
    auto future = scene_client_->async_send_request(query);
    if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
    {
      scene_client_->remove_pending_request(future);
      return reject("场景服务回复超过 2 s 期限");
    }
    planning_scene::PlanningScene scene(robot_model_);
    scene.setPlanningSceneMsg(future.get()->scene);
    const auto * group = robot_model_->getJointModelGroup("jaka_s5");
    const auto & checked_joint = checked.joint_trajectory;
    if (!group || checked_joint.points.empty() ||
      checked_joint.joint_names.size() != group->getVariableCount() ||
      checked_joint.points.front().positions.size() != checked_joint.joint_names.size())
      return reject("jaka_s5 组、起点轨迹或关节维度无效");
    const std::unordered_set<std::string> names(
      checked_joint.joint_names.begin(), checked_joint.joint_names.end());
    if (names.size() != group->getVariableCount())
      return reject("起点关节名称存在重复或数量不匹配");
    for (const auto & name : group->getVariableNames())
      if (!names.count(name))
        return reject("起点缺少关节: " + name);
    if (!std::all_of(checked_joint.points.front().positions.begin(),
      checked_joint.points.front().positions.end(), [](double q) {
        return std::isfinite(q);
      }))
      return reject("起点关节位置不是有限数");
    moveit::core::RobotState state(scene.getCurrentState());
    state.setVariablePositions(
      checked_joint.joint_names, checked_joint.points.front().positions);
    state.update();
    if (!state.satisfiesBounds(group))
      return reject("起点关节状态超出限位");
    if (scene.isStateColliding(state, "jaka_s5"))
      return reject("起点与当前场景发生碰撞");
    const auto & first = path.points.front().pose.position;
    const auto start_tcp = state.getGlobalLinkTransform(tool_link_).translation();
    const Eigen::Vector3d offset(
      start_tcp.x() - first.x, start_tcp.y() - first.y,
      start_tcp.z() - first.z);
    if (!offset.allFinite())
      return reject("起点 TCP 与路径起点的偏移不是有限数");
    // RobotState 按组顺序输出，名称和限值索引必须使用同一顺序。
    dense.joint_trajectory.joint_names = group->getVariableNames();
    std::size_t budget = massage_task::detail::kTrajectorySampleBudget;
    std::vector<double> previous;
    double previous_time = 0.0;
    for (std::size_t index = 0U; index < path.points.size(); ++index)
    {
      const auto reject_point = [&](const std::string & reason) {
        return reject("point=" + std::to_string(index) + ": " + reason);
      };
      if (massage_motion::PlanningReuseScope::stopped())
        return reject_point("规划已取消");
      if (budget == 0U)
        return reject_point("稠密轨迹采样预算耗尽");
      --budget;
      const auto & point = path.points[index];
      if (!std::isfinite(point.time_from_start) || point.time_from_start < 0.0 ||
        point.time_from_start > std::numeric_limits<std::int32_t>::max())
        return reject_point("time_from_start 无效: actual=" + std::to_string(point.time_from_start) + " s");
      Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
      const auto & position = point.pose.position;
      const auto & rotation = point.pose.orientation;
      target.translation() = Eigen::Vector3d(
        position.x, position.y, position.z) + offset;
      const Eigen::Quaterniond quaternion(rotation.w, rotation.x, rotation.y, rotation.z);
      if (!target.translation().allFinite() || !quaternion.coeffs().allFinite() ||
        quaternion.norm() < 1.0e-12)
        return reject_point("目标位置或四元数无效");
      target.linear() = quaternion.normalized().toRotationMatrix();
      if (index > 0U && !state.setFromIK(
          group, target, tool_link_, 0.02))
        return reject_point("IK 求解在 0.02 s 预算内失败");
      state.update();
      std::vector<double> joints;
      state.copyJointGroupPositions(group, joints);
      if (!state.satisfiesBounds(group))
        return reject_point("IK 关节状态超出限位");
      if (scene.isStateColliding(state, "jaka_s5"))
        return reject_point("IK 状态与当前场景发生碰撞");
      const auto actual_tcp = state.getGlobalLinkTransform(tool_link_);
      const double position_error = (actual_tcp.translation() - target.translation()).norm();
      if (position_error > 1.0e-4)
        return reject_point("FK 位置误差=" + std::to_string(position_error) + " m > 0.0001 m");
      const double orientation_error = Eigen::AngleAxisd(actual_tcp.linear().transpose() * target.linear()).angle();
      if (orientation_error > 1.0e-3)
        return reject_point("FK 朝向误差=" + std::to_string(orientation_error) + " rad > 0.001 rad");
      if (!previous.empty())
      {
        const double dt = point.time_from_start - previous_time;
        if (dt <= 0.0)
          return reject_point("路径时间不递增: dt=" + std::to_string(dt) + " s");
        for (std::size_t axis = 0U; axis < joints.size(); ++axis)
        {
          const auto & bound = robot_model_->getVariableBounds(
            dense.joint_trajectory.joint_names[axis]);
          if (bound.velocity_bounded_ &&
            std::abs(joints[axis] - previous[axis]) >
            bound.max_velocity_ * dt + 1.0e-6)
            return reject_point("关节速度超限: joint=" + dense.joint_trajectory.joint_names[axis] +
                     ", actual=" + std::to_string(std::abs(joints[axis] - previous[axis]) / dt) +
                     ", limit=" + std::to_string(bound.max_velocity_));
        }
        auto sampled_state = state;
        std::string inspection_fault;
        const auto inspect = [&](const std::vector<double> & q) {
          if (massage_motion::PlanningReuseScope::stopped())
          {
            inspection_fault = "区间复检已取消";
            return false;
          }
          sampled_state.setJointGroupPositions(group, q);
          sampled_state.update();
          if (!sampled_state.satisfiesBounds(group))
          {
            inspection_fault = "区间关节状态超出限位";
            return false;
          }
          if (scene.isStateColliding(sampled_state, "jaka_s5"))
          {
            inspection_fault = "区间状态与当前场景发生碰撞";
            return false;
          }
          return true;
        };
        std::string sampling_fault;
        if (!massage_task::detail::inspect_joint_interval(previous, joints, dt, inspect, budget, &sampling_fault))
          return reject_point(sampling_fault + (inspection_fault.empty() ? "" : "; " + inspection_fault));
      }
      trajectory_msgs::msg::JointTrajectoryPoint sample;
      sample.positions = joints;
      if (path.knead_profile) {
        // Solve the full fixed-orientation TCP twist at the validated IK state.
        const auto & profile = *path.knead_profile;
        const double t = point.time_from_start;
        const double speed = profile.speed(t);
        if (!std::isfinite(point.tangential_speed_m_s) ||
          std::abs(point.tangential_speed_m_s - speed) > 1.0e-9)
          return reject_point("路径切向速度与整动作绝对时间 profile 不一致");
        const double angle = profile.distance(t) / profile.radius_m;
        const auto & start = path.points.front().pose.position;
        // Center from antipodal points; tangent follows the configured initial direction.
        const auto & half = path.points[path.knead_circle_points.front()[2]].pose.position;
        const double cx = (start.x + half.x)/2.0, cy = (start.y + half.y)/2.0;
        const double ux = (start.x-cx)/profile.radius_m, uy = (start.y-cy)/profile.radius_m;
        Eigen::VectorXd twist = Eigen::VectorXd::Zero(6);
        twist[0] = speed * (-ux*std::sin(angle)-uy*std::cos(angle));
        twist[1] = speed * (-uy*std::sin(angle)+ux*std::cos(angle));
        Eigen::MatrixXd jacobian;
        if (!state.getJacobian(group, robot_model_->getLinkModel(tool_link_),
            Eigen::Vector3d::Zero(), jacobian)) return reject_point("TCP Jacobian unavailable");
        const Eigen::VectorXd velocity = jacobian.completeOrthogonalDecomposition().solve(twist);
        if (!velocity.allFinite() || (jacobian*velocity-twist).norm() > 1e-6)
          return reject_point("fixed-orientation TCP twist infeasible");
        sample.velocities.assign(velocity.data(), velocity.data()+velocity.size());
        for (std::size_t axis = 0; axis < sample.velocities.size(); ++axis) {
          const auto & bound = robot_model_->getVariableBounds(dense.joint_trajectory.joint_names[axis]);
          if (bound.velocity_bounded_ && std::abs(sample.velocities[axis]) > bound.max_velocity_+1e-6)
            return reject_point("profile joint velocity limit exceeded");
        }
      }
      const auto nanoseconds = static_cast<std::int64_t>(
        std::llround(point.time_from_start * 1.0e9));
      sample.time_from_start.sec = static_cast<std::int32_t>(
        nanoseconds / 1000000000LL);
      sample.time_from_start.nanosec = static_cast<std::uint32_t>(
        nanoseconds % 1000000000LL);
      dense.joint_trajectory.points.push_back(std::move(sample));
      previous = std::move(joints);
      previous_time = point.time_from_start;
    }
    auto & points = dense.joint_trajectory.points;
    if (path.knead_profile) {
      for (std::size_t i = 0; i < points.size(); ++i) {
        const auto left = i == 0 ? i : i-1;
        const auto right = i+1 == points.size() ? i : i+1;
        const double dt = path.points[right].time_from_start-path.points[left].time_from_start;
        points[i].accelerations.resize(points[i].positions.size());
        for (std::size_t axis = 0; axis < points[i].positions.size(); ++axis) {
          const double acceleration = (points[right].velocities[axis]-points[left].velocities[axis])/dt;
          const auto & bound = robot_model_->getVariableBounds(dense.joint_trajectory.joint_names[axis]);
          if (!std::isfinite(acceleration) || (bound.acceleration_bounded_ &&
            std::abs(acceleration) > bound.max_acceleration_+1e-6))
            return reject("profile joint acceleration limit exceeded: " + dense.joint_trajectory.joint_names[axis]);
          points[i].accelerations[axis] = acceleration;
        }
      }
      return {std::move(dense), {}};
    }
    for (std::size_t index = 0U; index < points.size(); ++index)
    {
      auto & sample = points[index];
      sample.velocities.resize(checked_joint.joint_names.size(), 0.0);
      if (index == 0U || index + 1U == points.size())
        continue;
      const double dt = path.points[index + 1U].time_from_start -
        path.points[index - 1U].time_from_start;
      for (std::size_t axis = 0U; axis < sample.velocities.size(); ++axis)
        sample.velocities[axis] =
          (points[index + 1U].positions[axis] -
          points[index - 1U].positions[axis]) / dt;
    }
    return {std::move(dense), {}};
  }

  std::string tool_link_;
  rclcpp::Logger logger_;
  rclcpp::Node::SharedPtr node_;
  moveit::core::RobotModelConstPtr robot_model_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  std::shared_ptr<massage_task::MoveItTechniqueTrajectoryPlanner> push_;
  std::shared_ptr<massage_task::MoveItTechniqueTrajectoryPlanner> press_;
  std::shared_ptr<massage_task::MoveItTechniqueTrajectoryPlanner> knead_;
};

}  // 匿名命名空间

std::shared_ptr<massage_task::ITechniqueTrajectoryPlanner>
massage_task::make_simulation_technique_profile_planner(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<massage_motion::IMotionPlanner> planner,
  moveit::core::RobotModelConstPtr robot_model, double timeout, std::string tool_link)
{
  if (!node || !planner || !robot_model)
    throw std::invalid_argument("仿真轨迹组件缺少依赖");
  return std::make_shared<SimulationTechniqueProfilePlanner>(
    std::move(node), std::move(planner), std::move(robot_model), timeout, std::move(tool_link));
}

std::shared_ptr<massage_task::ITechniqueTrajectoryPlanner>
massage_task::make_checked_technique_profile_planner(rclcpp::Node::SharedPtr node,
  std::shared_ptr<massage_motion::IMotionPlanner> planner,
  moveit::core::RobotModelConstPtr robot_model, double timeout, std::string tool_link)
{
  return make_simulation_technique_profile_planner(std::move(node), std::move(planner),
    std::move(robot_model), timeout, std::move(tool_link));
}
