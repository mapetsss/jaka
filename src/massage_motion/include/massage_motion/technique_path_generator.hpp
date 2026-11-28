#ifndef MASSAGE_MOTION__TECHNIQUE_PATH_GENERATOR_HPP_
#define MASSAGE_MOTION__TECHNIQUE_PATH_GENERATOR_HPP_

#include <cstdint>
#include <string>
#include <vector>
#include <array>
#include <optional>
#include "massage_msgs/knead_profile.hpp"

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace massage_motion
{

enum class TechniquePathType : std::uint8_t
{
  kPush = 0,
  kPress,
  kKnead,
};

enum class TechniquePathError : std::int32_t
{
  kNone = 0,
  kInvalidRequest,
  kPathTooLarge,
};

struct TechniquePathPoint
{
  geometry_msgs::msg::Pose pose;
  double time_from_start{0.0};
  double tangential_speed_m_s{0.0};
};

// 几何路径只描述名义工具参考，不包含 MoveIt 轨迹、关节命令或力控参数。
struct TechniqueHold
{
  std::size_t point_index{0U};  // 到位点索引；下一个点表示保持结束
  double duration{0.0};
};

struct TechniquePath
{
  TechniquePathType type{TechniquePathType::kPush};
  std::string reference_frame;
  builtin_interfaces::msg::Time reference_stamp;
  std::vector<TechniquePathPoint> points;
  double duration{0.0};
  double nominal_speed{0.0};
  double press_hold_duration{0.0};
  std::vector<TechniqueHold> holds;
  std::optional<massage_msgs::knead::Profile> knead_profile;
  // Geometric start, quarter, half, three-quarter, closure indices per circle.
  std::vector<std::array<std::size_t, 5>> knead_circle_points;
};

// 长度为 m，速度及上限为 m/s，采样周期为 s，均须有限且 >0；方向只表达参考系 XY。
struct PushPathRequest
{
  geometry_msgs::msg::PoseStamped start_pose;
  double direction_x{0.0};
  double direction_y{0.0};
  double length{0.0};
  double speed{0.0};
  double sample_period{0.0};
  double maximum_speed{0.0};
};

// stroke 为 m；cycle_duration/sample_period/hold_duration 为 s，速度上限为 m/s。
// 保持允许 [0,5] s，其余标量须有限且 >0，cycles 须 >0，法向须为非零有限向量。
struct PressPathRequest
{
  // 接触基准点。路径从该点开始，只沿 surface_normal 的反方向压入，
  // 每周期回到该接触点，不越过表面进入自由空间。
  geometry_msgs::msg::PoseStamped contact_pose;
  double surface_normal_x{0.0};
  double surface_normal_y{0.0};
  double surface_normal_z{1.0};
  double hold_duration{0.0};
  double stroke{0.0};
  double cycle_duration{0.0};
  std::size_t cycles{0U};
  double sample_period{0.0};
  double maximum_speed{0.0};
};

// radius 为 m，采样和时长为 s，速度及上限为 m/s，cycles 为 1..20。
// version 0 沿用匀速单圈 cycle_duration；version 2 的 cycle_duration 必须为 0，
// action_duration_s 描述全部圈的一次首尾包络，0 表示按峰速/ramp/圈数推导。
struct KneadPathRequest
{
  // center_pose 是揉动圆心；initial_direction_xy 决定路径首点。
  geometry_msgs::msg::PoseStamped center_pose;
  double initial_direction_x{1.0};
  double initial_direction_y{0.0};
  double radius{0.0};
  double cycle_duration{0.0};
  std::size_t cycles{0U};
  double sample_period{0.0};
  double maximum_speed{0.0};
  std::uint8_t profile_version{massage_msgs::knead::kUniform};
  double peak_speed_m_s{0.0};
  double ramp_duration_s{0.0};
  double action_duration_s{0.0};
};

struct TechniquePathResult
{
  bool success{false};
  TechniquePathError error{TechniquePathError::kNone};
  std::string message;
  TechniquePath path;
};

class TechniquePathGenerator
{
public:
  // 在 start_pose 所属参考系的 XY 平面生成定高、定姿态直线路径。
  static TechniquePathResult generate_push(const PushPathRequest & request);

  // 生成从接触基准向表面内的半余弦周期按压路径。
  static TechniquePathResult generate_press(const PressPathRequest & request);

  // 在 center_pose 所属参考系的 XY 平面生成定高、定姿态闭合圆路径。
  static TechniquePathResult generate_knead(const KneadPathRequest & request);
};

std::string to_string(TechniquePathType type);
std::string to_string(TechniquePathError error);

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__TECHNIQUE_PATH_GENERATOR_HPP_
