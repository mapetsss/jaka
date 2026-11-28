#include "massage_msgs/knead_profile.hpp"
#include "massage_msgs/current_technique_schedule.hpp"
#include "massage_task_client/task_request_client.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <type_traits>

namespace massage_task_client
{
namespace
{

using Segment = massage_msgs::msg::TechniqueSegment;

constexpr std::size_t kMaximumSegments = 64U;
constexpr std::size_t kMaximumCycles = 20U;
constexpr std::size_t kMaximumCycleWorkload = 256U;
constexpr double kMinimumNorm = 1.0e-9;
constexpr double kOrthogonalityTolerance = 1.0e-6;
constexpr double kFutureStampToleranceSeconds = 0.25;

bool finite(double value)
{
  return std::isfinite(value);
}

bool finite_point(const geometry_msgs::msg::Point & point)
{
  return finite(point.x) && finite(point.y) && finite(point.z);
}

bool finite_vector(const geometry_msgs::msg::Vector3 & value)
{
  return finite(value.x) && finite(value.y) && finite(value.z);
}

double norm(const geometry_msgs::msg::Vector3 & value)
{
  return std::hypot(value.x, value.y, value.z);
}

double dot(
  const geometry_msgs::msg::Vector3 & left,
  const geometry_msgs::msg::Vector3 & right)
{
  return left.x * right.x + left.y * right.y + left.z * right.z;
}

bool approximately(
  const geometry_msgs::msg::Vector3 & value, double x, double y, double z)
{
  return std::abs(value.x - x) <= kOrthogonalityTolerance &&
         std::abs(value.y - y) <= kOrthogonalityTolerance &&
         std::abs(value.z - z) <= kOrthogonalityTolerance;
}

void add_issue(
  TaskRequestClient::ValidationResult & result, const std::string & issue)
{
  result.issues.push_back(issue);
}

bool stamp_is_zero(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0U;
}

void validate_work_point(
  const massage_msgs::msg::TechniqueSegment & segment,
  TaskRequestClient::ValidationResult & result,
  rclcpp::Clock * clock)
{
  const auto & point = segment.work_point;
  if (point.target_id.empty())
    add_issue(result, segment.segment_id + ": target_id 不能为空");
  if (point.revision == 0U)
    add_issue(result, segment.segment_id + ": work point revision 必须大于 0");
  if (point.frame_id != "world")
    add_issue(result, segment.segment_id + ": 工作点只接受 world 坐标系");
  if (!finite_point(point.position))
  {
    const auto check_axis = [&](const char * axis, double value) {
      if (!finite(value))
        add_issue(result, segment.segment_id + ": work_point.position." + axis +
          "=" + std::to_string(value) + " m，要求有限");
    };
    check_axis("x", point.position.x);
    check_axis("y", point.position.y);
    check_axis("z", point.position.z);
  }
  if (point.source.empty())
    add_issue(result, segment.segment_id + ": 工作点 source 不能为空");
  if (!finite(point.validity_seconds) || point.validity_seconds < 0.0)
  {
    add_issue(result, segment.segment_id + ": 工作点有效期必须是非负有限值");
  }
  if (point.validity_seconds > 0.0 && stamp_is_zero(point.stamp))
  {
    add_issue(result, segment.segment_id + ": 设置有效期时必须提供时间戳");
  }
  const bool valid_stamp = point.stamp.sec >= 0 && point.stamp.nanosec < 1000000000U;
  if (!valid_stamp)
    add_issue(result, segment.segment_id + ": stamp.sec=" + std::to_string(point.stamp.sec) +
      " stamp.nanosec=" + std::to_string(point.stamp.nanosec) + "，要求 sec >= 0 且 nanosec < 1000000000");
  if (clock != nullptr && valid_stamp && finite(point.validity_seconds) &&
    point.validity_seconds > 0.0 && !stamp_is_zero(point.stamp))
  {
    const auto now = clock->now();
    const auto stamp = rclcpp::Time(point.stamp, clock->get_clock_type());
    const double age = (now - stamp).seconds();
    if (age < -kFutureStampToleranceSeconds)
    {
      add_issue(result, segment.segment_id + ": 工作点时间戳来自未来，age=" + std::to_string(age) + " s，要求 >= -0.25 s");
    }
    else if (age > point.validity_seconds)
    {
      add_issue(result, segment.segment_id + ": 工作点已过期，age=" + std::to_string(age) +
        " s，要求 <= validity_seconds=" + std::to_string(point.validity_seconds) + " s");
    }
  }
}

bool validate_vector(const std::string & segment_id, const char * field,
  const geometry_msgs::msg::Vector3 & vector, TaskRequestClient::ValidationResult & result)
{
  const auto length = norm(vector);
  if (finite_vector(vector) && length > kMinimumNorm && finite(length))
    return true;
  std::ostringstream message;
  message << segment_id << ": " << field << "=(" << vector.x << ',' << vector.y << ',' << vector.z
          << ")，要求有限且向量长度 > " << kMinimumNorm;
  add_issue(result, message.str());
  return false;
}

void validate_direction(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  const auto & direction = segment.direction;
  if (direction.revision == 0)
    add_issue(result, segment.segment_id + ": direction.revision 必须大于 0");
  const bool valid_normal = validate_vector(segment.segment_id, "surface_normal", direction.surface_normal, result);
  const bool valid_tangent = validate_vector(segment.segment_id, "tangent_direction", direction.tangent_direction, result);
  if (valid_normal && valid_tangent &&
    std::abs(dot(direction.surface_normal, direction.tangent_direction)) > kOrthogonalityTolerance)
    add_issue(result, segment.segment_id + ": 法向与切向不正交，dot=" +
      std::to_string(dot(direction.surface_normal, direction.tangent_direction)) + "，要求绝对值 <= 1e-6");
  if (direction.profile != "world_z_y")
    add_issue(result, segment.segment_id + ": direction.profile='" + direction.profile + "'，首版要求 world_z_y");
  if (!approximately(direction.surface_normal, 0, 0, 1))
    add_issue(result, segment.segment_id + ": surface_normal 首版要求 world +Z (0,0,1)");
  if (!approximately(direction.tangent_direction, 0, 1, 0))
    add_issue(result, segment.segment_id + ": tangent_direction 首版要求 world +Y (0,1,0)");
}

// 每条问题携带字段、实际值和要求；组合输入继续收集多个独立错误。
void check_range(TaskRequestClient::ValidationResult & result, const std::string & segment_id,
  const char * field, double value, double minimum, double maximum, const char * unit = "")
{
  if (finite(value) && value >= minimum && value <= maximum)
    return;
  std::ostringstream message;
  message << segment_id << ": " << field << '=' << value << ' ' << unit
          << "，要求有限且在 [" << minimum << ", " << maximum << "] " << unit;
  add_issue(result, message.str());
}

void check_positive(TaskRequestClient::ValidationResult & result, const std::string & segment_id,
  const char * field, double value, const char * unit)
{
  if (finite(value) && value > 0)
    return;
  std::ostringstream message;
  message << segment_id << ": " << field << '=' << value << ' ' << unit << "，要求有限且 > 0 " << unit;
  add_issue(result, message.str());
}

void validate_hold(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  check_range(result, segment.segment_id, "press_hold_duration", segment.press_hold_duration, 0, 5, "s");
  if (segment.technique != Segment::TECHNIQUE_PRESS && segment.press_hold_duration != 0)
    add_issue(result, segment.segment_id + ": press_hold_duration 仅按法可非零");
}

void validate_force_parameters(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  const auto & force = segment.press_force;
  const auto & id = segment.segment_id;
  if (segment.technique != Segment::TECHNIQUE_PRESS)
    add_issue(result, id + ": 接触力控只接受 TECHNIQUE_PRESS");
  if (force.profile_id.empty())
    add_issue(result, id + ": press_force.profile_id 不能为空");
  if (force.profile_revision == 0)
    add_issue(result, id + ": press_force.profile_revision 必须大于 0");
  check_positive(result, id, "press_force.target_normal_force", force.target_normal_force, "N");
  check_range(result, id, "press_stroke", segment.press_stroke, 0, 0, "m");
  check_range(result, id, "press_cycle_duration", segment.press_cycle_duration, 0, 0, "s");
  check_range(result, id, "press_sample_period", segment.press_sample_period, 0, 0, "s");
  check_range(result, id, "press_maximum_speed", segment.press_maximum_speed, 0, 0, "m/s");
  check_range(result, id, "press_cycles 周期数", segment.press_cycles, 1, kMaximumCycles);
}

void validate_push_parameters(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  const auto & id = segment.segment_id;
  check_range(result, id, "push_cycles 周期数", segment.push_cycles, 1, kMaximumCycles);
  if (!finite(segment.push_direction_x) || !finite(segment.push_direction_y) ||
    std::hypot(segment.push_direction_x, segment.push_direction_y) <= kMinimumNorm)
    add_issue(result, id + ": push_direction=(" + std::to_string(segment.push_direction_x) + ", " +
      std::to_string(segment.push_direction_y) + ")，要求有限且向量长度 > 1e-9");
  check_positive(result, id, "push_length", segment.push_length, "m");
  check_positive(result, id, "push_speed", segment.push_speed, "m/s");
  check_positive(result, id, "push_sample_period", segment.push_sample_period, "s");
  check_positive(result, id, "push_maximum_speed", segment.push_maximum_speed, "m/s");
  check_range(result, id, "push_maximum_speed", segment.push_maximum_speed, 0, 0.5, "m/s");
  if (segment.push_speed > segment.push_maximum_speed)
    add_issue(result, id + ": push_speed=" + std::to_string(segment.push_speed) +
      " m/s，要求 <= push_maximum_speed=" + std::to_string(segment.push_maximum_speed) + " m/s");
}

void validate_press_parameters(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  const auto & id = segment.segment_id;
  check_positive(result, id, "press_stroke", segment.press_stroke, "m");
  check_positive(result, id, "press_cycle_duration", segment.press_cycle_duration, "s");
  check_range(result, id, "press_cycles 周期数", segment.press_cycles, 1, kMaximumCycles);
  check_positive(result, id, "press_sample_period", segment.press_sample_period, "s");
  check_positive(result, id, "press_maximum_speed", segment.press_maximum_speed, "m/s");
  check_range(result, id, "press_maximum_speed", segment.press_maximum_speed, 0, 0.05, "m/s");
}

void validate_knead_parameters(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  const auto & id = segment.segment_id;
  if (!finite(segment.knead_initial_direction_x) || !finite(segment.knead_initial_direction_y) ||
    std::hypot(segment.knead_initial_direction_x, segment.knead_initial_direction_y) <= kMinimumNorm)
    add_issue(result, id + ": knead_initial_direction=(" + std::to_string(segment.knead_initial_direction_x) +
      ", " + std::to_string(segment.knead_initial_direction_y) + ")，要求有限且向量长度 > 1e-9");
  check_positive(result, id, "knead_radius", segment.knead_radius, "m");
  try {
    if (massage_msgs::knead::check_profile_fields(segment.knead_profile_version,
        segment.knead_peak_speed_m_s, segment.knead_ramp_duration_s,
        segment.knead_cycle_duration, segment.knead_action_duration_s)) {
      const auto profile = massage_msgs::knead::make_profile(segment.knead_radius,
        segment.knead_peak_speed_m_s, segment.knead_ramp_duration_s,
        segment.knead_cycles, segment.knead_maximum_speed);
      massage_msgs::knead::check_action_duration(profile, segment.knead_action_duration_s);
    }
  } catch (const std::exception & e) {add_issue(result, id + ": " + e.what());}
  check_range(result, id, "knead_cycles 周期数", segment.knead_cycles, 1, kMaximumCycles);
  check_positive(result, id, "knead_sample_period", segment.knead_sample_period, "s");
  check_positive(result, id, "knead_maximum_speed", segment.knead_maximum_speed, "m/s");
  check_range(result, id, "knead_maximum_speed", segment.knead_maximum_speed, 0, 0.5, "m/s");
}

void validate_current_parameters(const Segment &segment, TaskRequestClient::ValidationResult &result)
{
  const auto &id = segment.segment_id;
  const auto &current = segment.current;
  const bool cadence = massage_msgs::current_technique::cadence_requested(
      current.frequency_per_min, current.run_duration_s);
  if (cadence)
  {
    const auto error = massage_msgs::current_technique::validate_cadence_parameters(
        current, segment.technique);
    if (!error.empty()) add_issue(result, id + ": " + error);
  }
  else
  {
    check_range(result, id, "current.cycles", current.cycles, 1, kMaximumCycleWorkload);
    if (!finite(current.force_n) || current.force_n < 0.0)
      add_issue(result, id + ": current.force_n must be finite >=0 N; 0 selects configured default");
    if (segment.technique == Segment::TECHNIQUE_PRESS &&
        current.press_mode != massage_msgs::msg::CurrentTechniqueParameters::PRESS_FORCE_ROUND_TRIP)
      add_issue(result, id + ": current.press_mode must explicitly select PRESS_FORCE_ROUND_TRIP; legacy hold is unsupported");
    if (segment.technique != Segment::TECHNIQUE_PRESS && current.press_mode != 0U)
      add_issue(result, id + ": current.press_mode applies only to PRESS");
    check_positive(result, id, "current.duration_s", current.duration_s, "s");
    check_positive(result, id, "current.speed_mm_s", current.speed_mm_s, "mm/s");
    if (!finite(current.duration_s * current.cycles))
      add_issue(result, id + ": current total duration overflows");
    if (current.stroke_mm != 0.0)
      add_issue(result, id + ": stroke_mm requires frequency_per_min and run_duration_s");
  }
  if (segment.technique > Segment::TECHNIQUE_KNEAD)
    add_issue(result, id + ": current technique is invalid");
  if (!finite(current.radius_mm) ||
      (segment.technique == Segment::TECHNIQUE_KNEAD ? current.radius_mm <= 0.0 : current.radius_mm != 0.0))
    add_issue(result, id + ": current.radius_mm must be positive for knead and zero for press/push");
  const auto &force = segment.press_force;
  if (force.enabled || !force.profile_id.empty() || force.profile_revision != 0U ||
      force.target_normal_force != 0.0)
    add_issue(result, id + ": current cannot use legacy press_force fields");
  if (segment.push_cycles > 1U)
    add_issue(result, id + ": current push_cycles only accepts neutral 0/schema-default 1");
  // 两套参数各有独立单位及次数语义；不用旧几何字段悄悄补全current请求。
  for (const auto &[field, value] : std::initializer_list<std::pair<const char *, double>>{
       {"push_direction_x", segment.push_direction_x}, {"push_direction_y", segment.push_direction_y},
       {"push_length", segment.push_length}, {"push_speed", segment.push_speed},
       {"push_sample_period", segment.push_sample_period}, {"push_maximum_speed", segment.push_maximum_speed},
       {"press_stroke", segment.press_stroke},
       {"press_hold_duration", segment.press_hold_duration}, {"press_cycle_duration", segment.press_cycle_duration},
       {"press_cycles", segment.press_cycles}, {"press_sample_period", segment.press_sample_period},
       {"press_maximum_speed", segment.press_maximum_speed},
       {"knead_initial_direction_x", segment.knead_initial_direction_x},
       {"knead_initial_direction_y", segment.knead_initial_direction_y}, {"knead_radius", segment.knead_radius},
       {"knead_cycle_duration", segment.knead_cycle_duration}, {"knead_cycles", segment.knead_cycles},
       {"knead_sample_period", segment.knead_sample_period}, {"knead_maximum_speed", segment.knead_maximum_speed},
       {"knead_profile_version", segment.knead_profile_version}, {"knead_peak_speed_m_s", segment.knead_peak_speed_m_s},
       {"knead_ramp_duration_s", segment.knead_ramp_duration_s},
       {"knead_action_duration_s", segment.knead_action_duration_s}})
    if (value != 0.0)
      add_issue(result, id + ": current has unused legacy field " + field + "; must be zero");
}

void validate_parameters(const Segment & segment, TaskRequestClient::ValidationResult & result)
{
  if (segment.current.enabled)
  {
    validate_current_parameters(segment, result);
    return;
  }
  validate_hold(segment, result);
  if (segment.press_force.enabled)
  {
    validate_force_parameters(segment, result);
    return;
  }
  const auto & force = segment.press_force;
  if (!force.profile_id.empty())
    add_issue(result, segment.segment_id + ": 禁用力控时 press_force.profile_id 必须为空");
  if (force.profile_revision != 0)
    add_issue(result, segment.segment_id + ": 禁用力控时 press_force.profile_revision 必须为 0");
  if (force.target_normal_force != 0)
    add_issue(result, segment.segment_id + ": 禁用力控时 press_force.target_normal_force 必须为 0 N");
  switch (segment.technique) {
    case Segment::TECHNIQUE_PUSH: validate_push_parameters(segment, result);
      break;
    case Segment::TECHNIQUE_PRESS: validate_press_parameters(segment, result);
      break;
    case Segment::TECHNIQUE_KNEAD: validate_knead_parameters(segment, result);
      break;
    default: add_issue(result, segment.segment_id + ": technique=" +
        std::to_string(segment.technique) + "，手法类型无效");
      break;
  }
}

void validate_segments(
  const std::vector<TaskRequestClient::Segment> & segments,
  TaskRequestClient::ValidationResult & result,
  rclcpp::Clock * clock)
{
  if (segments.empty())
  {
    add_issue(result, "段列表不能为空");
  }
  if (segments.size() > kMaximumSegments)
  {
    add_issue(result, "段数量超过 64");
  }

  std::unordered_set<std::string> segment_ids;
  std::size_t total_cycle_workload = 0U;
  for (const auto & segment : segments)
  {
    if (segment.segment_id.empty())
      add_issue(result, "段 ID 不能为空");
    if (!segment.segment_id.empty() && !segment_ids.insert(segment.segment_id).second)
    {
      add_issue(result, segment.segment_id + ": 段 ID 重复");
    }
    if (segment.transition_policy > Segment::TRANSITION_REQUIRE_RELEASE)
      add_issue(result, segment.segment_id + ": transition_policy=" +
        std::to_string(segment.transition_policy) + "，要求为 0、1 或 2");
    if (segment.repetitions != 1U)
    {
      add_issue(result, segment.segment_id + ": repetitions=" +
        std::to_string(segment.repetitions) +
        "，客户端要求段重复次数为 1；请使用对应手法的 cycles 字段");
    }
    const std::size_t current_cycles = massage_msgs::current_technique::cadence_requested(
        segment.current.frequency_per_min, segment.current.run_duration_s) ?
        massage_msgs::current_technique::schedule(segment.current.frequency_per_min,
            segment.current.run_duration_s).cycles : segment.current.cycles;
    const std::size_t cycles = segment.current.enabled ? current_cycles :
      segment.technique == Segment::TECHNIQUE_PUSH ?
      segment.push_cycles : segment.technique == Segment::TECHNIQUE_PRESS ?
      segment.press_cycles : segment.knead_cycles;
    total_cycle_workload += cycles;
    validate_work_point(segment, result, clock);
    validate_direction(segment, result);
    validate_parameters(segment, result);
  }
  if (total_cycle_workload > kMaximumCycleWorkload)
  {
    add_issue(result, "段内周期任务总工作量超过 256");
  }
}

}  // namespace

std::string TaskRequestClient::ValidationResult::message() const
{
  if (valid)
    return "任务请求有效";
  std::ostringstream stream;
  stream << "任务请求无效";
  for (const auto & issue : issues)
    stream << "; " << issue;
  return stream.str();
}

TaskRequestClient::TaskRequestClient(rclcpp::Node::SharedPtr node)
  : TaskRequestClient(std::move(node), Config{})
{
}

TaskRequestClient::TaskRequestClient(
  rclcpp::Node::SharedPtr node, Config config)
  : node_(std::move(node)), config_(std::move(config))
{
  if (!node_)
    throw std::invalid_argument("任务请求客户端必须拥有 ROS 节点");
  if (config_.discovery_timeout < std::chrono::milliseconds::zero())
  {
    throw std::invalid_argument("端点发现等待时间不能为负数");
  }
  if (config_.maximum_unanswered_probes == 0U)
  {
    throw std::invalid_argument("未回复探测上限必须大于零");
  }
  recovery_client_ = rclcpp_action::create_client<Recovery>(node_, config_.recovery_action_name);
  action_client_ = rclcpp_action::create_client<Action>(node_, config_.action_name);
  update_client_ = node_->create_client<UpdateService>(config_.update_service_name);
  state_client_ = node_->create_client<StateService>(config_.state_service_name);
}

TaskRequestClient::ValidationResult TaskRequestClient::validate_goal(
  const Action::Goal & goal, rclcpp::Clock * clock, bool offline_draft)
{
  ValidationResult result;
  if (goal.communication_probe)
  {
    add_issue(result, "通信探测必须通过 async_probe_goal_channel 发送");
  }
  if (goal.task_id.empty())
    add_issue(result, "任务 ID 不能为空");
  if (goal.revision == 0U)
    add_issue(result, "任务 revision 必须大于 0");
  if (goal.environment > Action::Goal::ENVIRONMENT_REAL)
    add_issue(result, "执行环境无效");
  if (goal.execution_mode > Action::Goal::EXECUTION_COMPLIANT_CONTACT)
  {
    add_issue(result, "执行模式无效");
  }
  if (!offline_draft && goal.execution_mode != Action::Goal::EXECUTION_PLAN_ONLY && !goal.execute)
  {
    add_issue(result, "非只规划模式必须显式 execute=true");
  }
  if (!offline_draft && goal.environment == Action::Goal::ENVIRONMENT_REAL &&
    goal.execution_mode != Action::Goal::EXECUTION_PLAN_ONLY &&
    (!goal.execute || !goal.parameters_confirmed))
  {
    add_issue(result, "真机执行必须确认 execute 和 parameters_confirmed");
  }

  const bool contact_mode = goal.execution_mode == Action::Goal::EXECUTION_COMPLIANT_CONTACT;
  const bool current_task = std::any_of(goal.segments.begin(), goal.segments.end(),
      [](const auto &segment) { return segment.current.enabled; });
  if (current_task && (!contact_mode || goal.environment != Action::Goal::ENVIRONMENT_REAL))
    add_issue(result, "current only supports real CONTACT mode; no simulation/legacy fallback");
  if (current_task && !std::all_of(goal.segments.begin(), goal.segments.end(),
      [](const auto &segment) { return segment.current.enabled; }))
    add_issue(result, "current tasks cannot mix current and legacy segments");
  for (const auto & segment : goal.segments)
  {
    const auto prefix = segment.segment_id + ": ";
    if (contact_mode && !segment.press_force.enabled && !segment.current.enabled)
      add_issue(result, prefix + "接触模式必须显式启用 press_force.enabled");
    if (segment.current.enabled && segment.transition_policy == Segment::TRANSITION_DIRECT_FREE_SPACE)
      add_issue(result, prefix + "current CONTACT does not accept DIRECT_FREE_SPACE");
    if (!segment.press_force.enabled)
      continue;
    if (goal.execution_mode == Action::Goal::EXECUTION_FREE_SPACE)
      add_issue(result, prefix + "力控按法不接受 FREE_SPACE 模式");
    if (goal.segments.size() != 1)
      add_issue(result, prefix + "首版接触仅允许一个显式力控按法段");
    if (segment.transition_policy == Segment::TRANSITION_DIRECT_FREE_SPACE)
      add_issue(result, prefix + "接触按法不接受 DIRECT_FREE_SPACE 转场");
  }
  validate_segments(goal.segments, result, clock);
  result.valid = result.issues.empty();
  return result;
}

TaskRequestClient::ValidationResult TaskRequestClient::validate_update(
  const UpdateService::Request & request, rclcpp::Clock * clock)
{
  ValidationResult result;
  if (request.task_id.empty())
    add_issue(result, "更新任务 ID 不能为空");
  if (request.expected_revision == 0U)
  {
    add_issue(result, "更新 expected_revision 必须大于 0");
  }
  for (const auto & segment : request.replacement_segments)
    if (segment.press_force.enabled)
      add_issue(result, segment.segment_id + ": 首版接触按法不支持待执行更新");
  validate_segments(request.replacement_segments, result, clock);
  result.valid = result.issues.empty();
  return result;
}

bool TaskRequestClient::wait_for_servers() const
{
  return wait_for_servers(config_.discovery_timeout);
}

bool TaskRequestClient::wait_for_servers(std::chrono::milliseconds timeout) const
{
  if (timeout < std::chrono::milliseconds::zero())
  {
    throw std::invalid_argument("端点发现等待时间不能为负数");
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  const auto remaining = [&]() {
    return std::max(std::chrono::steady_clock::duration::zero(),
             deadline - std::chrono::steady_clock::now());
  };
  return action_client_->wait_for_action_server(remaining()) &&
         update_client_->wait_for_service(remaining()) &&
         state_client_->wait_for_service(remaining());
}

TaskRequestClient::GoalFuture TaskRequestClient::async_probe_goal_channel(std::uint8_t environment)
{
  if (environment != Action::Goal::ENVIRONMENT_SIMULATION &&
    environment != Action::Goal::ENVIRONMENT_REAL)
  {
    throw std::invalid_argument("通信探测环境无效");
  }
  if (config_.expected_environment && environment != *config_.expected_environment)
  {
    throw std::invalid_argument("通信探测环境与客户端配置不匹配");
  }
  return probe_channel<Action>(action_client_, preparation_, environment);
}

template<typename ActionType>
std::shared_future<typename rclcpp_action::ClientGoalHandle<ActionType>::SharedPtr>
TaskRequestClient::probe_channel(
  const std::shared_ptr<rclcpp_action::Client<ActionType> > & client,
  const std::shared_ptr<ChannelPreparation> & preparation, std::uint8_t environment)
{
  using Handle = rclcpp_action::ClientGoalHandle<ActionType>;
  std::uint64_t generation;
  {
    std::lock_guard<std::mutex> lock(preparation->mutex);
    generation = ++preparation->generation;
    preparation->environment.reset();
    if (preparation->diagnostics.unanswered_probes >= config_.maximum_unanswered_probes)
    {
      ++preparation->diagnostics.probe_limit_rejections;
      throw std::runtime_error("未回复通信探测已达上限；禁止继续发送，须核验状态后人工重建会话");
    }
    ++preparation->diagnostics.unanswered_probes;
    ++preparation->diagnostics.probes_started;
  }
  typename ActionType::Goal probe;
  probe.communication_probe = true;
  // 恢复消息无 environment 字段；其通道仍使用独立的一次性准备状态。
  if constexpr (std::is_same_v<ActionType, Action>)
    probe.environment = environment;
  auto promise = std::make_shared<std::promise<typename Handle::SharedPtr> >();
  auto future = promise->get_future().share();
  typename rclcpp_action::Client<ActionType>::SendGoalOptions options;
  options.goal_response_callback = [preparation, generation, environment, promise](auto handle) {
    {
      std::lock_guard<std::mutex> lock(preparation->mutex);
      --preparation->diagnostics.unanswered_probes;
      ++preparation->diagnostics.probe_replies;
      // 过期尝试的迟到回复不能准备通道；接受探测属于协议错误。
      if (preparation->generation == generation && !handle)
        preparation->environment = environment;
    }
    promise->set_value(handle);
  };
  try
  {
    client->async_send_goal(probe, options);
  } catch (...)
  {
    std::lock_guard<std::mutex> lock(preparation->mutex);
    --preparation->diagnostics.unanswered_probes;
    if (preparation->generation == generation)
    {
      ++preparation->generation;
      preparation->environment.reset();
    }
    throw;
  }
  return future;
}

void TaskRequestClient::invalidate_channel(const std::shared_ptr<ChannelPreparation> & preparation)
{
  std::lock_guard<std::mutex> lock(preparation->mutex);
  ++preparation->generation;
  preparation->environment.reset();
}

TaskRequestClient::GoalChannelDiagnostics TaskRequestClient::channel_diagnostics(
  const std::shared_ptr<ChannelPreparation> & preparation)
{
  std::lock_guard<std::mutex> lock(preparation->mutex);
  return preparation->diagnostics;
}

void TaskRequestClient::invalidate_goal_channel()
{
  invalidate_channel(preparation_);
}
TaskRequestClient::GoalChannelDiagnostics TaskRequestClient::goal_channel_diagnostics() const
{
  return channel_diagnostics(preparation_);
}
void TaskRequestClient::invalidate_recovery_channel()
{
  invalidate_channel(recovery_preparation_);
}
TaskRequestClient::GoalChannelDiagnostics TaskRequestClient::recovery_channel_diagnostics() const
{
  return channel_diagnostics(recovery_preparation_);
}

bool TaskRequestClient::wait_for_recovery_server() const
{
  return recovery_client_->wait_for_action_server(config_.discovery_timeout);
}

TaskRequestClient::RecoveryFuture TaskRequestClient::async_probe_recovery_channel()
{
  return probe_channel<Recovery>(recovery_client_, recovery_preparation_,
           config_.expected_environment.value_or(Action::Goal::ENVIRONMENT_SIMULATION));
}

TaskRequestClient::ValidationResult TaskRequestClient::validate_recovery(const Recovery::Goal & goal)
{
  ValidationResult result;
  if (goal.communication_probe)
    add_issue(result, "恢复探测必须通过 async_probe_recovery_channel 发送");
  if (goal.recovery_id.empty())
    add_issue(result, "recovery_id 不能为空");
  if (goal.task_id.empty())
    add_issue(result, "task_id 不能为空，必须绑定原接触任务");
  if (goal.expected_revision == 0)
    add_issue(result, "expected_revision 必须大于 0");
  if (goal.force_session_id.empty())
    add_issue(result, "force_session_id 不能为空，必须绑定原力控会话");
  if (!goal.execute)
    add_issue(result, "恢复必须显式 execute=true");
  if (!goal.parameters_confirmed)
    add_issue(result, "恢复必须显式 parameters_confirmed=true");
  result.valid = result.issues.empty();
  return result;
}

TaskRequestClient::RecoveryFuture TaskRequestClient::async_recover_contact(const Recovery::Goal & goal,
  std::function<void(const Recovery::Feedback &)> feedback)
{
  const auto validation = validate_recovery(goal);
  if (!validation.valid)
    throw std::invalid_argument(validation.message());
  {
    std::lock_guard<std::mutex> lock(recovery_preparation_->mutex);
    if (!recovery_preparation_->environment)
      throw std::runtime_error("恢复前必须完成同通道无副作用探测");
    ++recovery_preparation_->generation;
    recovery_preparation_->environment.reset();
  }
  rclcpp_action::Client<Recovery>::SendGoalOptions options;
  options.feedback_callback = [feedback = std::move(feedback)](auto, const auto & message) {
    if (feedback)
      feedback(*message);
  };
  return recovery_client_->async_send_goal(goal, options);
}

std::shared_future<TaskRequestClient::RecoveryHandle::WrappedResult>
TaskRequestClient::async_recovery_result(const RecoveryHandle::SharedPtr & goal_handle) const
{
  if (!goal_handle)
    throw std::invalid_argument("恢复结果查询需要有效 Goal handle");
  return recovery_client_->async_get_result(goal_handle);
}

TaskRequestClient::CancelFuture TaskRequestClient::async_cancel_recovery(
  const RecoveryHandle::SharedPtr & goal_handle) const
{
  if (!goal_handle)
    throw std::invalid_argument("恢复取消需要有效 Goal handle");
  return recovery_client_->async_cancel_goal(goal_handle);
}

TaskRequestClient::GoalFuture TaskRequestClient::async_send_goal(
  const Action::Goal & goal, FeedbackCallback feedback)
{
  const auto validation = validate_goal(goal, node_->get_clock().get());
  if (!validation.valid)
    throw std::invalid_argument(validation.message());
  if (config_.expected_environment &&
    goal.environment != *config_.expected_environment)
  {
    throw std::invalid_argument("任务环境与客户端配置不匹配");
  }

  {
    std::lock_guard<std::mutex> lock(preparation_->mutex);
    if (!preparation_->environment || *preparation_->environment != goal.environment)
    {
      throw std::runtime_error("发送任务前必须完成同一 Goal 通道通信探测");
    }
    // 每个任务单独准备；发送后立即消费准备状态，不能跨任务复用。
    ++preparation_->generation;
    preparation_->environment.reset();
  }

  typename rclcpp_action::Client<Action>::SendGoalOptions options;
  options.feedback_callback = [feedback = std::move(feedback)](
    GoalHandle::SharedPtr, const std::shared_ptr<const Action::Feedback> message)
  {
    if (feedback)
      feedback(message);
  };
  return action_client_->async_send_goal(goal, options);
}

TaskRequestClient::ResultFuture TaskRequestClient::async_get_result(
  const GoalHandle::SharedPtr & goal_handle) const
{
  if (!goal_handle)
    throw std::invalid_argument("结果查询需要有效 Goal handle");
  return action_client_->async_get_result(goal_handle);
}

TaskRequestClient::CancelFuture TaskRequestClient::async_cancel_goal(
  const GoalHandle::SharedPtr & goal_handle) const
{
  if (!goal_handle)
    throw std::invalid_argument("取消需要有效 Goal handle");
  return action_client_->async_cancel_goal(goal_handle);
}

TaskRequestClient::UpdateFuture TaskRequestClient::async_update(
  const std::shared_ptr<UpdateService::Request> & request, std::int64_t * request_id) const
{
  if (!request)
    throw std::invalid_argument("更新请求不能为空");
  const auto validation = validate_update(*request, node_->get_clock().get());
  if (!validation.valid)
    throw std::invalid_argument(validation.message());
  auto pending = update_client_->async_send_request(request);
  if (request_id)
    *request_id = pending.request_id;
  return pending.future.share();
}

TaskRequestClient::StateFuture TaskRequestClient::async_get_state(
  const std::shared_ptr<StateService::Request> & request, std::int64_t * request_id) const
{
  if (!request)
    throw std::invalid_argument("状态查询请求不能为空");
  auto pending = state_client_->async_send_request(request);
  if (request_id)
    *request_id = pending.request_id;
  return pending.future.share();
}

bool TaskRequestClient::discard_update_request(std::int64_t request_id) const
{
  return update_client_->remove_pending_request(request_id);
}

bool TaskRequestClient::discard_state_request(std::int64_t request_id) const
{
  return state_client_->remove_pending_request(request_id);
}

}  // namespace massage_task_client
