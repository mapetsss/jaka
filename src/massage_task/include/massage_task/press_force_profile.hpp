/**
 * @file press_force_profile.hpp
 * @brief 定义并加载恒力按压现场配置，校验参数、确认标志和保护预算。
 */

#ifndef MASSAGE_TASK__PRESS_FORCE_PROFILE_HPP_
#define MASSAGE_TASK__PRESS_FORCE_PROFILE_HPP_
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

namespace rclcpp
{
class Node;
}

namespace massage_task
{
// 业务请求只选择冻结的 profile 身份和目标力（N），不在线覆盖接触保护限值。
struct PressForceRequest
{
  bool enabled{false};
  std::string profile_id;
  std::uint64_t profile_revision{0};
  double target_normal_force{0};
};

// 统一使用 SI 单位；缺失的物理参数保持无效，
// 不回退到自由空间行程或旧示例的力参数。
struct PressForceProfile
{
  // Independent commissioning evidence, not mutually exclusive lifecycle modes.
  bool ready{false};
  bool mode_switch_confirmed{false};
  bool sensor_frame_confirmed{false};
  bool scene_confirmed{false};
  bool no_contact_confirmed{false};
  // Frozen identity of the selected physical setup.
  std::string id;
  std::string point_id;
  std::string scene_object_id;
  std::uint64_t revision{0};
  int tool_id{-1};
  // world 坐标下的表面基准和工装盒几何，单位 m。
  std::array<double, 3> surface{{NAN, NAN, NAN}};
  std::array<double, 3> fixture_center{{NAN, NAN, NAN}};
  std::array<double, 3> fixture_size{{0, 0, 0}};
  double point_tolerance{0};
  double surface_uncertainty{0};
  double tcp_uncertainty{0};
  double margin{0};
  double clearance{0};
  double position_tolerance{0};
  double minimum_clearance{0};
  // 深度、横向/总位移和释放距离使用 m；关节位移上限使用 rad。
  double maximum_depth{0};
  double maximum_lateral{0};
  double maximum_joint_displacement{0};
  double maximum_total_displacement{0};
  double maximum_release_distance{0};
  double minimum_force{0};
  double maximum_target_force{0};
  double maximum_normal_force{0};
  // 六轴顺序为 Fx/Fy/Fz/Tx/Ty/Tz，前三项 N、后三项 N·m。
  std::array<double, 6> maximum_wrench{};
  std::array<double, 6> maximum_sensor_wrench{};
  double contact_threshold{0};
  double release_threshold{0};
  double release_torque_threshold{0};
  double contact_duration{0};
  double stable_tolerance{0};
  double stable_duration{0};
  // 力容差使用 N，持续时间/宽限/超时使用 s；保持只累计满足条件的有效时间。
  double hold_tolerance{0};
  double unstable_grace{0};
  double hold_wall_margin{0};
  double release_confirmation_duration{0};
  double search_timeout{0};
  double build_timeout{0};
  double release_timeout{0};
  double session_timeout{0};
  double feedback_timeout{0};
  // 加载/释放线速度使用 m/s，加速度使用 m/s²。
  double load_speed{0};
  double load_acceleration{0};
  double release_speed{0};
  double release_acceleration{0};
  // 柔顺线速度 m/s、角速度 rad/s；damping/rebound 按柜端原生参数语义传递。
  double compliance_speed{0};
  double angular_speed{0};
  double damping{0};
  double rebound{0};
  // 前者把反馈 Fz 转为正压缩力，后者决定下发目标 Fz 的方向，须分别确认。
  double compressive_force_sign{0};
  double native_force_sign{0};
  std::uint32_t maximum_cycles{1};
  bool return_to_standby{false};
  // 空字符串表示参数和确认标志通过检查，否则返回原因；不代替现场独立核验。
  std::string validate(double target_force) const;
  std::string summary() const;
};
// 声明并读取节点的 press_force.* 参数，返回配置副本，不写入控制柜。
PressForceProfile load_press_force_profile(const std::shared_ptr<rclcpp::Node> &node);
} // namespace massage_task
#endif
