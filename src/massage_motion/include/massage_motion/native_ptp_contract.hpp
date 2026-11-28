#ifndef MASSAGE_MOTION__NATIVE_PTP_CONTRACT_HPP_
#define MASSAGE_MOTION__NATIVE_PTP_CONTRACT_HPP_

#include <string>
#include <vector>

#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace massage_motion
{

struct NativePtpConfig
{
  std::vector<std::string> joint_names{
    "joint_1", "joint_2", "joint_3",
    "joint_4", "joint_5", "joint_6"};
  double maximum_start_error{0.002};
  double maximum_path_deviation{0.002};
  double maximum_speed{0.20};
  double maximum_acceleration{0.50};
  double endpoint_tolerance{0.002};
  // JAKA joint_move 包含柜端平滑；此处理想梯形时长不涵盖柜端全部响应，需显式余量。
  double duration_safety_factor{3.0};
  double timeout_margin{15.0};
};

struct NativePtpCommand
{
  bool valid{false};
  bool already_at_target{false};
  std::vector<double> target_positions;
  double speed{0.0};
  double acceleration{0.0};
  double rapid_rate{1.0};
  double effective_speed{0.0};
  double estimated_duration{0.0};
  double effective_timeout{0.0};
  double maximum_start_error{0.0};
  double maximum_path_deviation{0.0};
  std::string message;
  // 起点门禁失败单独标记，执行适配器无需解析提示文字。
  bool start_state_mismatch{false};
};

// 验证六关节直接同步路径并生成速度 rad/s、加速度 rad/s² 和时间预算 s。
// 实时状态已到终点时返回 already_at_target，不发送命令；此检查不替代碰撞/现场保护。
NativePtpCommand make_native_ptp_command(
  const moveit_msgs::msg::RobotTrajectory & trajectory,
  const sensor_msgs::msg::JointState & current_state,
  double requested_timeout,
  const NativePtpConfig & config = NativePtpConfig{},
  double rapid_rate = 1.0);

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__NATIVE_PTP_CONTRACT_HPP_
