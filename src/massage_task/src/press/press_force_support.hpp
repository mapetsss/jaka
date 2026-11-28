#ifndef MASSAGE_TASK__PRESS_FORCE_SUPPORT_HPP_
#define MASSAGE_TASK__PRESS_FORCE_SUPPORT_HPP_

#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/press_sample_checks.hpp"
#include "massage_task/trajectory_check_policy.hpp"
#include "massage_task/press_trial_recorder.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

// 正式按压的内部规划/反馈辅助接口；不提供第二条执行或驱动通道。
namespace massage_task::press_detail
{
using Clock = std::chrono::steady_clock;
using Contact = massage_msgs::msg::PressContactState;
using massage_motion::ComplianceFeedback;
using massage_motion::IMotionPlanner;
using massage_motion::MotionRequest;
using massage_motion::MotionType;
using massage_motion::PlanResult;
using massage_motion::PoseTarget;
inline ComplianceFeedback decision_sample(ComplianceFeedback sample,Clock::time_point now=Clock::time_point{})
{
  // Sample the default use time after the caller has obtained the feedback.
  // C++ may evaluate default arguments before the feedback expression.
  if(now==Clock::time_point{})now=Clock::now();
  sample.used_monotonic_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
  const auto &b=sample.read_batch;
  if(b.feedback_source=="state_sdk" && b.host_id==massage_msgs::host_clock::host_id() &&
    b.boot_id==massage_msgs::host_clock::boot_id() && b.start_monotonic_ns>0)
    sample.age=sample.tcp_age=sample.mode_age=(sample.used_monotonic_ns-b.start_monotonic_ns)*1e-9;
  return sample;
}
inline void record_command(const MassageTaskRequest &request, const char *name,
  const massage_motion::ComplianceOperationResult &receipt)
{
  if (request.press_recorder)
    request.press_recorder->command(name, receipt);
}
// A cache marker or mode_valid bit alone cannot replace a lease observation.
inline std::optional<std::string> observed_receipt_session(
  const massage_motion::ComplianceOperationResult &receipt, const PressForceProfile &profile)
{
  const auto &source=receipt.snapshot.feedback_source;
  if (source.empty()) return std::nullopt;
  if (source == "unavailable" || source == "native_mode_cache") return std::nullopt;
  // Re-evaluate the original batch age without querying the controller.
  if (!fresh(decision_sample(receipt.snapshot), profile)) return std::nullopt;
  return receipt.snapshot.session_id;
}
inline double elapsed(Clock::time_point t)
{
  return std::chrono::duration<double>(Clock::now() - t).count();
}
// 当前分支固定沿 world -Z 压入：深度向内为正，力反馈按独立确认的符号转为正压缩力。
inline void measure(Contact &c, const ComplianceFeedback &f, const PressForceProfile &p)
{
  c.normal_force = p.compressive_force_sign * f.wrench[2];
  c.normal_displacement = p.surface[2] - f.tcp_position[2];
  c.lateral_displacement =
      std::hypot(f.tcp_position[0] - p.surface[0], f.tcp_position[1] - p.surface[1]);
  c.wrench_age = f.age;
  c.tcp_age = f.tcp_age;
  c.mode_age = f.mode_age;
  const bool valid = fresh(f, p);
  c.stop_confirmed = valid && f.stop_confirmed;
  c.force_disabled = valid && !f.force_enabled;
  c.configuration_restored = valid && f.configuration_restored;
  c.unloaded = valid && f.unloaded;
  c.separated = valid && f.separated;
}
// Peak of observed decision samples across all phases, including guard failures.
// Invalid/stale observations cannot manufacture a new measured maximum.
inline void observe_peak(MassageTaskResult &result, const ComplianceFeedback &sample,
  const PressForceProfile &profile)
{
  const double force = profile.compressive_force_sign * sample.wrench[2];
  // FORCE lifetime is checked at decision time; unrelated TCP/mode guards
  // must not suppress an otherwise fresh finite force observation.
  if (!sample.stale && std::isfinite(force) && std::isfinite(sample.age) &&
      sample.age >= 0.0 && sample.age <= profile.feedback_timeout)
    result.peak_normal_force = std::max(result.peak_normal_force, force);
}
inline void record_sample(const MassageTaskRequest &r,const ComplianceFeedback &f,
  const Contact &c,const std::string &check,const std::string &decision)
{if(r.press_recorder){auto observed=c;measure(observed,f,r.press_force_profile);r.press_recorder->observe(f,observed,check,decision);}}
enum class PressMotionPurpose
{
  kLoading,
  kOutwardRelease
};
inline MotionRequest lin_request(const MassageTaskRequest &r,
                                 const geometry_msgs::msg::PoseStamped &pose,
                                 const std::string &suffix, PressMotionPurpose purpose,
                                 const std::optional<moveit_msgs::msg::RobotState> &start = {})
{
  const bool release = purpose == PressMotionPurpose::kOutwardRelease;
  MotionRequest m;
  m.request_id = r.task_id + suffix;
  m.motion_type = MotionType::kLin;
  m.target = PoseTarget{pose};
  m.planning_timeout = r.planning_timeout;
  m.start_state = start;
  m.velocity_scale =
      (release ? r.press_force_profile.release_speed : r.press_force_profile.load_speed) /
      r.native_cartesian_max_speed;
  m.acceleration_scale = (release ? r.press_force_profile.release_acceleration
                                  : r.press_force_profile.load_acceleration) /
                         r.native_cartesian_max_acceleration;
  return m;
}
inline moveit_msgs::msg::RobotState joints(const ComplianceFeedback &f)
{
  moveit_msgs::msg::RobotState s;
  s.joint_state.name = f.joint_names;
  s.joint_state.position = f.joint_positions;
  s.is_diff = true;
  return s;
}
inline void native_segment(PlanResult &p, const MotionRequest &m, double speed)
{
  p.execution_segments = {{m.request_id, m.motion_type, m.target, p.trajectory, m.velocity_scale,
                           m.acceleration_scale, p.planner_id, speed}};
}

class ForcePressFailure : public std::runtime_error
{
public:
  ForcePressFailure(MassageTaskError value, const std::string &message)
      : std::runtime_error(message), error(value)
  {
  }
  MassageTaskError error;
};
struct ForcePressRoute
{
  massage_motion::MotionRequest approach;
  massage_motion::PlanResult approach_plan;
  geometry_msgs::msg::PoseStamped precontact, search;
  massage_motion::ToolAlignmentGateConfig alignment;
};
void validate_force_plan(const massage_motion::PlanResult &plan, const MassageTaskRequest &request,
                         IToolAlignmentValidator &alignment,
                         AlignmentCheck alignment_check = AlignmentCheck::kEverySample);
void validate_force_return(const massage_motion::PlanResult &plan,
                           const MassageTaskRequest &request,
                           IReturnTrajectorySafetyValidator &safety);
ForcePressRoute plan_force_approach(const MassageTaskRequest &request,
                                    const ComplianceFeedback &initial, IMotionPlanner &planner,
                                    IToolAlignmentValidator &alignment);
PlanResult plan_force_contact_route(const MassageTaskRequest &request, const ForcePressRoute &route,
                                    IMotionPlanner &planner, IToolAlignmentValidator &alignment);
void plan_force_return_route(const MassageTaskRequest &request, const ForcePressRoute &route,
                            const PlanResult &exit, IMotionPlanner &planner,
                            IReturnTrajectorySafetyValidator &safety);
inline std::string scene_failure_message(const std::string &operation, const IContactSceneManager &scene)
{
  const auto evidence = scene.last_operation_result();
  std::ostringstream message;
  message << operation;
  if (!evidence.operation.empty()) message << ": " << evidence.operation;
  if (!evidence.step.empty()) message << "/" << evidence.step;
  if (!evidence.message.empty()) message << ": " << evidence.message;
  message << "; outcome=" << static_cast<int>(evidence.outcome)
          << "; scene_recovery_required=" << evidence.recovery_required;
  return message.str();
}
} // namespace massage_task::press_detail
#endif
