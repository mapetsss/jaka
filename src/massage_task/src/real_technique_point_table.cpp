#include "massage_task/real_technique_position_backend.hpp"
#include <algorithm>
#include <cmath>

namespace massage_task::realtech
{
void PositionBackend::set_table_executor(TableExecutor execute, ForwardKinematics fk, std::function<Limits()> limits)
{
  if (!execute || !fk)
    throw std::invalid_argument("whole-table execution requires executor and model FK");
  table_limits_ = std::move(limits);
  table_executor_ = std::move(execute);
  forward_kinematics_ = std::move(fk);
}
std::optional<Result> PositionBackend::execute_precomputed(
    const Plan &plan, std::uint64_t cycles, double remainder, Cancel canceled, Progress progress)
{
  if (!table_executor_)
    return std::nullopt;
  if (compiled_.empty() || goal_identity_.empty())
    throw ContractError("TABLE_CONTEXT_MISSING", "complete preflight and Goal UUID required");
  using Point = massage_msgs::msg::CartesianTablePoint;
  std::vector<Point> single;
  double raw_total = 0;
  for (const auto &item : compiled_)
  {
    const auto &time = item.checked.trajectory.joint_trajectory.points.back().time_from_start;
    raw_total += time.sec + time.nanosec * 1e-9;
  }
  const auto check_cancel = [&] {
    if (canceled && canceled())
      throw ContractError("CANCELED", "during complete point-table construction; no formal motion submitted");
  };
  for (const auto &item : compiled_)
  {
    const auto &path = item.checked.trajectory.joint_trajectory;
    const auto seconds = [](const auto &p) { return p.time_from_start.sec + p.time_from_start.nanosec * 1e-9; };
    const double raw_duration = seconds(path.points.back());
    const double duration = plan.technique == Technique::Press ?
        std::max(raw_duration, item.nominal_duration_s) : raw_duration * std::max(1.0, plan.duration_s / raw_total);
    auto checkpoints = item.raw_checkpoints_s;
    if (checkpoints.empty()) checkpoints.push_back(raw_duration);
    double raw_start = 0;
    for (const auto raw_end : checkpoints)
    {
      const double portion = (raw_end - raw_start) / raw_duration;
      const auto slots = static_cast<std::size_t>(std::ceil(duration * portion / .008));
      if (!slots || slots > 1000000 || single.size() + slots > 1000000)
        throw ContractError("TABLE_RESOURCE_LIMIT", "complete 8 ms table exceeds one million points");
      std::size_t next = 1;
      for (std::size_t slot = single.empty() ? 0 : 1; slot <= slots; ++slot)
      {
        check_cancel();
        const double at = raw_start + (raw_end - raw_start) * double(slot) / double(slots);
        while (next + 1 < path.points.size() && seconds(path.points[next]) < at)
          ++next;
        if (path.points.size() < 2)
          throw ContractError("TABLE_PATH_INVALID", "checked path requires at least two timed states");
        const auto &a = path.points[next - 1], &b = path.points[next];
        const double from = seconds(a), until = seconds(b);
        if (until <= from || a.positions.size() != path.joint_names.size() ||
            b.positions.size() != path.joint_names.size())
          throw ContractError("TABLE_PATH_INVALID", "checked joint timing/identity invalid");
        auto joints = a.positions;
        const double u = std::clamp((at - from) / (until - from), 0.0, 1.0);
        for (std::size_t j = 0; j < joints.size(); ++j)
          joints[j] += (b.positions[j] - joints[j]) * u;
        Point point;
        point.pose_mm_rad = forward_kinematics_(path.joint_names, joints);
        point.stage = stage_name(item.stage);
        point.stage_end = slot == slots;
        single.push_back(std::move(point));
      }
      raw_start = raw_end;
    }
  }
  // Keep the original cumulative press boundary: a faster checked return leaves
  // a precomputed hold at the upper point rather than shortening the whole task.
  const double cycle_slots = std::ceil(plan.duration_s / .008);
  if (!std::isfinite(cycle_slots) || cycle_slots > 999999)
    throw ContractError("TABLE_RESOURCE_LIMIT", "single cycle exceeds the complete table budget");
  while (single.size() < static_cast<std::size_t>(cycle_slots) + 1)
  {
    check_cancel();
    auto hold = single.back();
    hold.stage_end = false;
    single.push_back(std::move(hold));
  }
  single.back().stage_end = true;
  if (single.size() < 2 || cycles > 1000000 / single.size())
    throw ContractError("TABLE_RESOURCE_LIMIT", "whole series cannot fit the point budget");
  TableAction::Goal goal;
  goal.task_id = goal_identity_;
  goal.technique = plan.technique == Technique::Press ? "press" : plan.technique == Technique::Push ? "push" : "knead";
  goal.tool_id = origin_.tool_id;
  goal.tool_tcp_mm_rad = origin_.tool_tcp_mm_rad;
  goal.translation_tolerance_mm = config_.translation_tolerance_m * 1000;
  goal.rotation_tolerance_rad = config_.rotation_tolerance_rad;
  const auto append = [&](Point point) {
    if (goal.points.size() >= 1000000)
      throw ContractError("TABLE_RESOURCE_LIMIT", "complete series and returns exceed one million points");
    goal.points.push_back(std::move(point));
  };
  for (std::uint64_t cycle = 1; cycle <= cycles; ++cycle)
  {
    check_cancel();
    for (std::size_t i = cycle == 1 ? 0 : 1; i < single.size(); ++i)
    {
      auto point = single[i]; point.cycle = cycle;
      point.cycle_end = i + 1 == single.size();
      append(std::move(point));
    }
    if (plan.technique == Technique::Push && cycle < cycles)
    {
      // Exact reversal of the already checked outgoing joint/FK path; no new planner call.
      for (std::size_t i = single.size() - 1; i-- > 0;)
      {
        auto point = single[i]; point.stage = "PUSH_RETURN"; point.cycle = cycle;
        point.cycle_end = false; point.stage_end = i == 0;
        append(std::move(point));
      }
    }
  }
  const auto waiting_slots = std::ceil(remainder / .008);
  if (waiting_slots > double(1000000 - goal.points.size()))
    throw ContractError("TABLE_RESOURCE_LIMIT", "remainder wait exceeds complete table budget");
  for (std::size_t i = 0; i < static_cast<std::size_t>(waiting_slots); ++i)
  {
    auto point = goal.points.back(); point.stage = "WAIT";
    point.stage_end = i + 1 == static_cast<std::size_t>(waiting_slots); point.cycle_end = false;
    append(std::move(point));
  }
  // Validate the *sampled* Cartesian derivatives as well as the checked joint
  // plan. Subdivision happens entirely before upload; the cabinet still only
  // indexes immutable references. Integer dilation bounds seam acceleration.
  const auto device = limits();
  double speed_ratio = 1, acceleration_ratio = 1;
  std::array<double, 3> previous_step{};
  for (std::size_t i = 0; i < goal.points.size(); ++i)
  {
    for (const auto value : goal.points[i].pose_mm_rad)
      if (!std::isfinite(value))
        throw ContractError("TABLE_POSE_INVALID", "model FK returned a non-finite pose");
    if (!i) continue;
    std::array<double, 3> step{};
    for (unsigned axis = 0; axis < 3; ++axis)
      step[axis] = (goal.points[i].pose_mm_rad[axis] - goal.points[i - 1].pose_mm_rad[axis]) * .001;
    speed_ratio = std::max(speed_ratio, std::hypot(std::hypot(step[0], step[1]), step[2]) /
        (.008 * device.velocity_m_s));
    acceleration_ratio = std::max(acceleration_ratio,
        std::hypot(std::hypot(step[0] - previous_step[0], step[1] - previous_step[1]),
                   step[2] - previous_step[2]) / (.008 * .008 * device.acceleration_m_s2));
    previous_step = step;
  }
  acceleration_ratio = std::max(acceleration_ratio,
      std::hypot(std::hypot(previous_step[0], previous_step[1]), previous_step[2]) /
      (.008 * .008 * device.acceleration_m_s2));
  const double scale = std::ceil(std::max(speed_ratio, acceleration_ratio));
  if (!std::isfinite(scale) || scale > double(999999 / (goal.points.size() - 1)))
    throw ContractError("TABLE_RESOURCE_LIMIT", "derivative-limited complete table exceeds the point budget");
  const auto dilation = static_cast<std::size_t>(scale);
  if (dilation > 1)
  {
    std::vector<Point> stretched;
    stretched.reserve((goal.points.size() - 1) * dilation + 1);
    stretched.push_back(goal.points.front());
    for (std::size_t i = 1; i < goal.points.size(); ++i)
      for (std::size_t sub = 1; sub <= dilation; ++sub)
      {
        check_cancel();
        auto point = goal.points[i];
        if (sub != dilation) point.stage_end = point.cycle_end = false;
        for (unsigned axis = 0; axis < 6; ++axis)
        {
          const double from = goal.points[i - 1].pose_mm_rad[axis];
          double delta = goal.points[i].pose_mm_rad[axis] - from;
          if (axis >= 3) delta = std::remainder(delta, 2 * M_PI);
          point.pose_mm_rad[axis] = from + delta * double(sub) / double(dilation);
        }
        stretched.push_back(std::move(point));
      }
    goal.points = std::move(stretched);
  }
  const auto before = read(true);
  // No formal point may be sent before this final measured start check.
  const auto &start = goal.points.front().pose_mm_rad;
  if (std::hypot(std::hypot(before.tcp->pose.position.x * 1000 - start[0],
                            before.tcp->pose.position.y * 1000 - start[1]),
                  before.tcp->pose.position.z * 1000 - start[2]) > goal.translation_tolerance_mm)
    throw ContractError("TABLE_START_CHANGED", "measured pose changed during complete planning");
  check_cancel();
  const auto count = goal.points.size();
  auto result = table_executor_(goal, canceled, progress);
  result.planned_duration_s = double(count - 1) * .008;
  result.planned_period_s = double(single.size() - 1) * .008 * double(dilation);
  if (dilation > 1)
  {
    result.extended = true;
    result.reasons.push_back("CARTESIAN_TABLE_RETIME: sampled velocity/acceleration required time dilation=" + std::to_string(dilation));
  }
  if (result.planned_period_s > plan.schedule.period_s + 1e-9)
  {
    result.extended = true;
    result.reasons.push_back("POINT_TABLE_TIMING: checked motion and 8 ms grid determine the precomputed period");
  }
  if (plan.technique == Technique::Push && cycles > 1)
  {
    result.extended = true;
    result.reasons.push_back("EXTERNAL_PUSH_RESET_TIME: precomputed returns remain outside effective push cycles");
  }
  if (result.evidence.stop_confirmed && !result.evidence.recovery_required)
  {
    try
    {
      read(true);
      result.evidence.actual_position_valid = true;
      result.evidence.actual_position_m = {actual_.tcp->pose.position.x, actual_.tcp->pose.position.y, actual_.tcp->pose.position.z};
    }
    catch (const std::exception &e)
    {
      result.success = false; result.evidence.actual_position_valid = false;
      result.evidence.recovery_required = true; result.message += e.what();
    }
  }
  return result;
}
}  // namespace massage_task::realtech
