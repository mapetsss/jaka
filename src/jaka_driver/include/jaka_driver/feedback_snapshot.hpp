#ifndef JAKA_DRIVER__FEEDBACK_SNAPSHOT_HPP_
#define JAKA_DRIVER__FEEDBACK_SNAPSHOT_HPP_

#include <optional>
#include "jaka_driver/sensor_health.hpp"
#include "jaka_driver/controller_diagnostic.hpp"
#include <array>
#include <json/json.h>
#include "rclcpp/clock.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
#include "jaka_driver/JAKAZuRobot.h"

namespace jaka_driver
{
enum class FeedbackRead : std::size_t
{
  kJoints, kTcp, kUserFrame, kMotion, kDrag, kStatus, kProgram, kWrench,
  kForceFrameBefore, kReferenceBefore, kToolId, kToolData, kReferenceAfter,
  kForceFrameAfter, kCount
};

struct FeedbackReadTiming
{
  int64_t start_monotonic_ns{0}, end_monotonic_ns{0};
  int sdk_return_code{0};
  double duration_ms() const {return (end_monotonic_ns - start_monotonic_ns) / 1e6;}
};

struct FeedbackRobotState
{
  MotionStatus motion{};
  RobotStatus_simple status{};
  ProgramState program{PROGRAM_IDLE};
  BOOL drag{FALSE};
  int motion_state{0};
};

struct FeedbackSnapshot
{
  std::optional<geometry_msgs::msg::TwistStamped> tool;
  std::optional<sensor_msgs::msg::JointState> joints;
  std::optional<massage_msgs::msg::RobotMsg> robot_state;
  std::optional<geometry_msgs::msg::WrenchStamped> wrench;
  std::optional<geometry_msgs::msg::WrenchStamped> world_wrench;
  // Availability of this same-sensor derived output, never a new hardware sample.
  // Kept with each diagnostic so omitted world samples have an explicit reason.
  std::string world_wrench_reason{"not_reached"};
  std::optional<double> world_wrench_geometry_age_s;
  double world_wrench_maximum_skew_s{0.2};
  ControllerDiagnostic diagnostic;
  std::optional<FeedbackRobotState> raw_robot_state;
  SensorHealth sensor_health;
  int joint_error{0};
  int tool_error{0};
  int robot_state_error{0};
  // An empty entry means this SDK call was not attempted, including early failures.
  std::array<std::optional<FeedbackReadTiming>, static_cast<std::size_t>(FeedbackRead::kCount)> reads;
};

// Stamp provenance from the same host safety read; no hardware sample time is known.
void stamp_feedback_identity(FeedbackSnapshot &,uint64_t feedback_sequence,uint64_t epoch);

// Slow console/rosout logging belongs to the diagnostic worker, outside the SDK lock.
void log_feedback_robot_state(const FeedbackSnapshot & snapshot);

// Called after releasing the SDK lock and publishing the ordinary samples.
// Times cover host SDK wrappers and scheduling, not cabinet acquisition or pure network time.
Json::Value feedback_timing_json(
  const FeedbackSnapshot & snapshot, int64_t cycle_start_ns, int64_t lock_acquired_ns,
  int64_t collection_end_ns, int64_t samples_published_ns);

// Each stage requires the one SDK session lock. Release it between stages to
// hand off an immutable safety copy. Recheck login, trajectory owner and epoch
// before observations; their TCP/FT geometry reads stay in one critical section.
FeedbackSnapshot collect_safety_feedback(JAKAZuRobot & robot);
void collect_observation_feedback(
  JAKAZuRobot & robot, rclcpp::Clock & clock, FeedbackSnapshot & snapshot,
  int ft_data_type, const std::string & ft_frame_id,
  bool world_wrench_confirmed=false, double maximum_skew=0.2,
  const std::vector<int64_t> & healthy_status_codes={});

// Combined collection for callers requiring a single uninterrupted batch.
// Caller owns the one SDK session lock. This function performs reads only;
// publishing/serialization must happen after releasing that lock. Timestamps
// are host read times, not synchronized cabinet acquisition times.
FeedbackSnapshot collect_feedback(
  JAKAZuRobot & robot, rclcpp::Clock & clock,
  int ft_data_type, const std::string & ft_frame_id, bool world_wrench_confirmed=false, double maximum_skew=0.2,
  const std::vector<int64_t> & healthy_status_codes={});
}  // namespace jaka_driver
#endif
