/**
 * @file technique_task_types.hpp
 * @brief 定义组合任务、工作点、业务段及更新/反馈/结果数据。
 */

#ifndef MASSAGE_TASK__TECHNIQUE_TASK_TYPES_HPP_
#define MASSAGE_TASK__TECHNIQUE_TASK_TYPES_HPP_

#include <cstdint>
#include <cstddef>
#include <string>
#include <variant>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"

#include "massage_motion/technique_path_generator.hpp"
#include "massage_task/press_force_profile.hpp"
#include "massage_msgs/msg/press_contact_state.hpp"
#include "massage_msgs/msg/current_technique_parameters.hpp"

namespace massage_task
{

enum class TechniqueTaskEnvironment : std::uint8_t
{
  kSimulation = 0,
  kReal,
};

enum class TechniqueTaskExecutionMode : std::uint8_t
{
  kPlanOnly = 0,
  kFreeSpace,
  kCompliantContact,
};

enum class TechniqueTransitionPolicy : std::uint8_t
{
  kReturnToStandby = 0,
  kDirectFreeSpace,
  kRequireRelease,
};

enum class TechniqueTaskPhase : std::uint8_t
{
  kIdle = 0,
  kValidating,
  kPlanning,
  kReady,
  kRunning,
  kTransition,
  kStopping,
  kRecovering,
  kCompleted,
  kCanceled,
  kFailed,
  kBlocked,
};

// 工作点位置单位为 m；revision 标识采点版本。
// validity_seconds=0 为人工静态点；正值按节点时钟在接收、更新与执行时复核。
struct WorkPoint
{
  std::string target_id;
  std::uint64_t revision{0U};
  geometry_msgs::msg::Point position;
  std::string frame_id{"world"};
  builtin_interfaces::msg::Time stamp;
  double validity_seconds{0.0};
  std::string source;
};

// 描述工作点的表面方向；当前正式校验仅接受 world +Z 法向、+Y 切向。
struct DirectionConfig
{
  std::uint64_t revision{0U};
  geometry_msgs::msg::Vector3 surface_normal;
  geometry_msgs::msg::Vector3 tangent_direction;
  std::string profile{"world_z_y"};
};

using TechniqueParameters = std::variant<
  massage_motion::PushPathRequest,
  massage_motion::PressPathRequest,
  massage_motion::KneadPathRequest>;

// 一个工作点上的手法段；parameters 的实际类型必须与 technique 对应。
struct TechniqueSegment
{
  massage_msgs::msg::CurrentTechniqueParameters current;
  PressForceRequest press_force;
  std::string segment_id;
  massage_motion::TechniquePathType technique{
    massage_motion::TechniquePathType::kPush};
  WorkPoint work_point;
  DirectionConfig direction;
  TechniqueParameters parameters{
    std::in_place_type<massage_motion::PushPathRequest>};
  std::size_t push_cycles{1U};
  // 整段重复次数，与按压/揉法参数及 push_cycles 中的段内周期数不同。
  // 当前多周期段要求 repetitions=1，避免两个层级重复叠加。
  std::size_t repetitions{1U};
  TechniqueTransitionPolicy transition_policy{
    TechniqueTransitionPolicy::kReturnToStandby};
};

// 编排器持有请求副本，以 task_id/revision 核对更新和规划缓存身份。
struct TechniqueTaskRequest
{
  std::string task_id;
  std::uint64_t revision{0U};
  // 内部编排上下文，不暴露在 ROS Goal 消息中。
  bool skip_initial_standby{false};
  TechniqueTaskEnvironment environment{TechniqueTaskEnvironment::kSimulation};
  TechniqueTaskExecutionMode execution_mode{
    TechniqueTaskExecutionMode::kPlanOnly};
  bool execute{false};
  bool parameters_confirmed{false};
  std::vector<TechniqueSegment> segments;
};

enum class TechniqueTaskValidationCode : std::uint8_t
{
  kNone = 0,
  kEmptyTaskId,
  kEmptySegments,
  kTooManySegments,
  kInvalidSegmentId,
  kDuplicateSegmentId,
  kInvalidWorkPoint,
  kUnsupportedFrame,
  kInvalidDirection,
  kUnsupportedDirectionProfile,
  kTechniqueParameterMismatch,
  kInvalidTechniqueParameter,
  kInvalidRepetitionCount,
  kInvalidExecutionMode,
  kAuthorizationRequired,
};

struct TechniqueTaskValidationIssue
{
  TechniqueTaskValidationCode code{TechniqueTaskValidationCode::kNone};
  std::string segment_id;
  std::string message;
};

struct TechniqueTaskValidationResult
{
  bool valid{false};
  std::vector<TechniqueTaskValidationIssue> issues;

  std::string message() const;
};

// 从 first_replaced_segment（从 0 开始）替换后续段；expected_revision 防止旧客户端覆盖新版本。
struct TechniqueTaskUpdateRequest
{
  std::string task_id;
  std::uint64_t expected_revision{0U};
  std::size_t first_replaced_segment{0U};
  std::vector<TechniqueSegment> replacement_segments;
};

struct TechniqueTaskFeedback
{
  massage_msgs::msg::PressContactState contact;
  TechniqueTaskPhase phase{TechniqueTaskPhase::kIdle};
  std::string task_id;
  std::uint64_t task_revision{0U};
  std::size_t current_segment_index{0U};
  std::string current_segment_id;
  std::size_t current_repetition{0U};
  std::size_t completed_cycles{0U};
  std::size_t total_cycles{0U};
  // 为 false 时，completed_cycles/total_cycles 不能作为已确认的周期进度使用。
  bool cycle_progress_known{false};
  std::size_t completed_segments{0U};
  bool stop_confirmed{false};
  bool recovery_confirmed{false};
  std::string message;
};

// success、stop_confirmed 和 recovery_confirmed 分别表示任务成功、停止确认和恢复确认。
// 停止确认不代表已卸力脱离；recovery_required 为 true 时需先处理恢复。
struct TechniqueTaskResult
{
  massage_msgs::msg::PressContactState contact;
  bool success{false};
  TechniqueTaskPhase final_phase{TechniqueTaskPhase::kIdle};
  std::string task_id;
  std::uint64_t task_revision{0U};
  std::size_t completed_segments{0U};
  std::size_t completed_repetitions{0U};
  std::size_t completed_cycles{0U};
  // PlanOnly 的已规划周期与真实执行完成计数分开报告。
  std::size_t planned_cycles{0U};
  bool stop_confirmed{false};
  bool recovery_confirmed{false};
  bool recovery_required{false};
  std::string message;
};

}  // 命名空间 massage_task

#endif  // MASSAGE_TASK__TECHNIQUE_TASK_TYPES_HPP_
