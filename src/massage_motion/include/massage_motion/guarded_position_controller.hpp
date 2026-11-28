#ifndef MASSAGE_MOTION__GUARDED_POSITION_CONTROLLER_HPP_
#define MASSAGE_MOTION__GUARDED_POSITION_CONTROLLER_HPP_

#include <utility>
#include "massage_motion/compliance_types.hpp"

namespace massage_motion
{
// Position contact control holds a separate driver owner; it never enables FT control.
enum class GuardedPositionPurpose : std::uint8_t {kDown = 0, kReturn = 1, kFinalRelease = 2};
struct GuardedPositionRequest
{
  std::string guard_id;
  std::string task_id;
  std::uint64_t revision{0};
  double target_force_n{0};
  double contact_threshold_n{0};
  ComplianceFeedback origin;
  // Existing SI protection fields; enabled_axes/target_wrench are not control commands.
  ComplianceRequest protection;
  double maximum_down_distance_m{0};
  double down_speed_m_s{0};
  double down_acceleration_m_s2{0};
  double return_speed_m_s{0};
  double return_acceleration_m_s2{0};
  double position_tolerance_m{0};
  double rotation_tolerance_rad{0};
  double maximum_feedback_gap_s{0};
};
struct GuardedPositionState
{
  bool success{false};
  bool active{false};
  bool motion_stopped{false};
  bool completion_confirmed{false};
  bool upper_registered{false};
  bool lower_registered{false};
  std::string guard_id;
  std::string completed_guard_id;
  std::string message;
  ComplianceFeedback feedback;
  ComplianceFeedback upper_feedback;
  ComplianceFeedback lower_feedback;
};
struct GuardedPositionOperation
{
  bool success{false};
  ComplianceOperationEvidence evidence;
  GuardedPositionState state;
};
class IGuardedPositionController
{
public:
  virtual ~IGuardedPositionController() = default;
  virtual GuardedPositionOperation start(const GuardedPositionRequest &) = 0;
  // Independent same-batch physical observation, also used to reconcile unknown writes.
  virtual GuardedPositionState state() const = 0;
  virtual GuardedPositionOperation stop() = 0;
  virtual GuardedPositionOperation complete() = 0;
  // Canonical force/position witnesses, never arbitrary taught pose commands.
  virtual GuardedPositionOperation register_upper(const ComplianceFeedback &) = 0;
  virtual GuardedPositionOperation register_lower(const ComplianceFeedback &) = 0;
  virtual std::string guard_id() const = 0;
  // Local selector only. Actual admission and geometry are checked again by the driver.
  virtual void set_motion_purpose(GuardedPositionPurpose) = 0;
  virtual std::pair<std::string, std::uint8_t> motion_identity() const = 0;
};
}  // namespace massage_motion
#endif
