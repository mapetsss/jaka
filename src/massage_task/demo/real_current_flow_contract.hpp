#ifndef MASSAGE_TASK__REAL_CURRENT_FLOW_CONTRACT_HPP_
#define MASSAGE_TASK__REAL_CURRENT_FLOW_CONTRACT_HPP_

#include "massage_motion/tool_orientation.hpp"
#include "massage_task/technique_task_dispatcher.hpp"

namespace massage_task::real
{
// 组合任务的work_point是经现场确认的无接触起始TCP位置（m），不是表面接触点。
// 法向/切向明确决定进场姿态；当前位置单次入口则保留实际姿态，不调用此转换。
inline TechniqueTaskDispatcher::Contracts make_current_flow_contracts(
    const massage_motion::MotionTarget &initial, double velocity_scale,
    double acceleration_scale, double planning_timeout)
{
  return [=](const TechniqueTaskRequest &task, std::size_t index, std::size_t repetition) {
    TechniqueFlowContract result;
    const auto entry = [&](std::size_t at) -> std::optional<massage_motion::MotionTarget> {
      const auto &segment = task.segments.at(at);
      if (!segment.current.enabled || segment.work_point.frame_id != "world")
        return {};
      massage_motion::ToolOrientationRequest axes;
      const auto &normal = segment.direction.surface_normal;
      const auto &tangent = segment.direction.tangent_direction;
      axes.surface_normal_world = {normal.x, normal.y, normal.z};
      axes.tangent_direction_world = {tangent.x, tangent.y, tangent.z};
      const auto orientation = massage_motion::make_surface_aligned_tool_orientation(axes);
      if (!orientation.valid)
        return {};
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = "world";
      pose.pose.position = segment.work_point.position;
      pose.pose.orientation = orientation.orientation;
      return massage_motion::PoseTarget{pose};
    };
    const auto &segment = task.segments.at(index);
    result.entry_target = entry(index);
    const bool repeated = repetition + 1U < segment.repetitions;
    const bool following = index + 1U < task.segments.size();
    const auto destination = repeated ? result.entry_target : following ? entry(index + 1U) :
        std::optional<massage_motion::MotionTarget>{initial};
    if (!result.entry_target || !destination)
    {
      result.message = "当前位置流程仅接受world无接触TCP起点及明确法向/切向，不能混用旧几何段";
      return result;
    }
    const auto leg = [&](const auto &target, const std::string &stage) {
      massage_motion::MotionRequest request;
      request.request_id = task.task_id + "/r" + std::to_string(task.revision) + "/" +
          segment.segment_id + stage;
      request.target = target;
      request.velocity_scale = velocity_scale;
      request.acceleration_scale = acceleration_scale;
      request.planning_timeout = planning_timeout;
      return request;
    };
    result.supported = true;
    result.message = "名义进出场先规划；接触加载、恒力及释放取决于实时反馈";
    result.entry_path = std::vector<massage_motion::MotionRequest>{leg(*result.entry_target, "/entry")};
    result.exit_route.local_exit_required = false; // runner先完成测量支持的局部释放。
    result.exit_route.path = std::vector<massage_motion::MotionRequest>{leg(*destination, "/exit")};
    return result;
  };
}
} // namespace massage_task::real
#endif
