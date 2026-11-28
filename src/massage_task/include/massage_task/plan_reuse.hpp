/**
 * @file plan_reuse.hpp
 * @brief 定义单任务规划缓存及复用判定，比较运动请求和手法路径的规划输入。
 */

#ifndef MASSAGE_TASK__PLAN_REUSE_HPP_
#define MASSAGE_TASK__PLAN_REUSE_HPP_
#include <atomic>
#include <functional>
#include <map>
#include "massage_motion/motion_planner.hpp"
#include "massage_motion/technique_path_generator.hpp"
namespace massage_task {
// 复用：缓存仍适用；重规划：需要重建路径；拒绝：当前反馈或安全检查不允许执行。
enum class ReuseDecision { kReuse, kReplan, kReject };
struct PlanReuseCheck {
  ReuseDecision decision{ReuseDecision::kReject};
  std::string message;
};
// 归单个不可变任务请求所有，仅在该请求的预检和执行之间共享。
struct TaskPlanCache {
  std::string task_id;
  std::uint64_t revision{0U};
  std::string segment_id;
  std::size_t repetition_index{0U};
  std::atomic_bool invalidated{false};
  std::size_t motion_plan_calls{0U};
  std::size_t technique_plan_calls{0U};
  std::size_t preplanned_motion_calls{0U};
  std::size_t preplanned_technique_calls{0U};
  struct Operation {
    std::string motion_key;
    std::size_t technique_index{0U};
    bool technique{false};
  };
  // 保留规划操作顺序和已确认完成的完整操作数，重建后缀时避免重放已完成运动。
  std::vector<Operation> operation_order;
  std::size_t completed_operations{0U};
  struct MotionEntry {
    massage_motion::MotionRequest request;
    massage_motion::PlanResult plan;
  };
  struct TechniqueEntry {
    massage_motion::TechniquePath path;
    massage_motion::PlanResult plan;
  };
  std::map<std::string, MotionEntry> motions;
  std::map<std::size_t, TechniqueEntry> techniques;
  // 单条执行前检查包含实际起点；后缀检查用于核对剩余路径在当前场景中是否有效。
  std::function<PlanReuseCheck(const moveit_msgs::msg::RobotTrajectory &)> check;
  std::function<PlanReuseCheck(const std::vector<moveit_msgs::msg::RobotTrajectory> &)> check_suffix;
  // 在已确认的边界同步运行，不下发运动。
  std::function<PlanReuseCheck(std::size_t)> rebuild_suffix;
  std::function<void(const std::string &)> log;
};
// 比较规划输入的几何/运动语义，不代替实时反馈和当前场景检查。
bool same_motion_geometry(const massage_motion::MotionRequest & a,
  const massage_motion::MotionRequest & b);
bool same_technique_path(const massage_motion::TechniquePath & a,
  const massage_motion::TechniquePath & b);
}
#endif
