#ifndef MASSAGE_MOTION__POSE_IK_COMPETITIVE_PLANNER_HPP_
#define MASSAGE_MOTION__POSE_IK_COMPETITIVE_PLANNER_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "moveit/robot_model/robot_model.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/motion_planner.hpp"
#include "massage_motion/pose_ik_candidate_generator.hpp"

namespace massage_motion
{

struct PoseIkCompetitivePlannerConfig
{
  std::string planning_group;
  std::string tip_link;
  std::string joint_state_topic{"/joint_states"};
  double joint_state_timeout{2.0};
  PoseIkCandidateGeneratorConfig ik;
  PlanCompetitionConfig competition;
};

using PoseIkGeneratorFunction = std::function<PoseIkCandidateReport(
    const sensor_msgs::msg::JointState &,
    const geometry_msgs::msg::PoseStamped &)>;
using PoseIkRevalidationFunction = std::function<bool(PoseIkCandidateReport &,
    const sensor_msgs::msg::JointState &, const geometry_msgs::msg::PoseStamped &)>;

// 将 PTP 位姿展开为唯一 IK 关节候选，再用相同规则规划和评分；其他动作保持原语义。
// plan 同步阻塞且同实例串行，反馈回调只由 joint_state_mutex_ 保护。
class PoseIkCompetitivePlanner final : public IMotionPlanner
{
public:
  PoseIkCompetitivePlanner(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<IMotionPlanner> planner,
    moveit::core::RobotModelConstPtr robot_model,
    PoseIkCompetitivePlannerConfig config);

  // 可注入生成器用于纯软件验证；正式构造函数仍使用 RobotModel 的 IK 插件。
  PoseIkCompetitivePlanner(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<IMotionPlanner> planner,
    PoseIkGeneratorFunction generator,
    PoseIkCompetitivePlannerConfig config,
    PoseIkRevalidationFunction revalidate = {});

  PlanResult plan(const MotionRequest & request) override;

private:
  PlanResult plan_candidates(const MotionRequest &, const sensor_msgs::msg::JointState &,
    const PoseIkCandidateReport &);
  sensor_msgs::msg::JointState fixed_start_joint_state(
    const MotionRequest & request, std::string * error) const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  std::shared_ptr<IMotionPlanner> planner_;
  PoseIkCompetitivePlannerConfig config_;
  PoseIkGeneratorFunction generator_;
  PoseIkRevalidationFunction revalidate_;
  struct CachedCandidates
  {
    geometry_msgs::msg::PoseStamped target;
    std::vector<double> seed;
    PoseIkCandidateReport report;
  };
  std::vector<CachedCandidates> candidate_cache_;
  std::uint64_t cache_generation_{0};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  mutable std::mutex joint_state_mutex_;
  sensor_msgs::msg::JointState latest_joint_state_;
  std::chrono::steady_clock::time_point latest_joint_state_received_{};
  std::mutex plan_mutex_;
};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__POSE_IK_COMPETITIVE_PLANNER_HPP_
