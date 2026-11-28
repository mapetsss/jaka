#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/stop_control.hpp"

#include <chrono>
#include <exception>
#include <sstream>
#include "massage_msgs/feedback_timing_policy.hpp"

namespace jaka_driver
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr int kUnconfirmed = -10001;
bool boolean(int value) {return value == 0 || value == 1;}

struct Evidence
{
  int error{0};
  std::ostringstream log;
  template<class Call> void call(const char * name, Call invoke)
  {
    int code = kUnconfirmed;
    try {code = invoke();}
    catch (const std::exception & e) {log << name << " exception=" << e.what() << "; ";}
    catch (...) {log << name << " exception=unknown; ";}
    log << name << '=' << code << "; ";
    if (!error && code) error = code;
  }
  void require(bool condition, const char * reason)
  {
    if (!condition) {if (!error) error = kUnconfirmed; log << reason << "; ";}
  }
  StopControlResult result() {return {error == 0, error, log.str()};}
};

StopObservation stopped(Evidence & e, JAKAZuRobot & robot)
{
  MotionStatus motion{};
  motion.inpos = -1; motion.queue = motion.active_queue = -1;
  StopObservation observation;
  e.call("motion_read", [&] {
    observation.motion_code = robot.get_motion_status(&motion);
    return observation.motion_code;
  });
  observation.inpos = motion.inpos;
  observation.queue = motion.queue;
  observation.active_queue = motion.active_queue;
  e.log << "inpos=" << motion.inpos << " queue=" << motion.queue <<
    " active_queue=" << motion.active_queue << "; ";
  // Preserve the existing fields-only diagnostic: Evidence::call independently
  // retains a failed read even when the SDK happened to return idle fields.
  e.require(detail::stopped_motion_fields(observation),
    "stopped fields invalid or motion/queue remains");
  return observation;
}
void fresh(Evidence & e, Clock::time_point started)
{
  const auto age = std::chrono::duration<double>(Clock::now() - started).count();
  e.log << "read_span_s=" << age << "; ";
  e.require(age <= massage_msgs::FeedbackTimingPolicy::control_seconds,
    "stop evidence read exceeded control lifetime");
}
}  // namespace

StopControlResult read_stopped_locked(JAKAZuRobot & robot)
{
  Evidence e;
  const auto started = Clock::now();
  const auto observation = stopped(e, robot); fresh(e, started);
  auto result = e.result();
  result.confirmed = result.confirmed && is_stopped(observation);
  return result;
}

StopControlResult stop_control_locked(
  JAKAZuRobot & robot, std::atomic<ControlOwner> & owner,
  std::atomic<bool> & manual_commanded, bool disable_robot)
{
  const auto held = owner.load();
  if (held != ControlOwner::kLegacyMotion && held != ControlOwner::kToolDrive &&
    held != ControlOwner::kCompliance)
    return {false, kUnconfirmed, "owner has a separate stop/recovery contract; control retained"};

  Evidence e;
  e.call("abort", [&] {return robot.motion_abort();});
  const bool legacy = disable_robot || held == ControlOwner::kLegacyMotion;
  const bool tool = disable_robot || held == ControlOwner::kToolDrive;
  const bool force = disable_robot || held == ControlOwner::kCompliance;
  if (legacy) {
    e.call("servo_off", [&] {return jaka_driver::sdk_compat::servo_move_enable(robot, FALSE);});
    e.call("drag_off", [&] {return robot.drag_mode_enable(FALSE);});
  }
  if (tool) e.call("tool_off", [&] {return robot.enable_tool_drive(0);});
  if (force) e.call("force_off", [&] {
    const int ret = robot.disable_force_control();
    if (!ret) manual_commanded.store(false);
    return ret;
  });
  if (disable_robot) e.call("disable", [&] {return robot.disable_robot();});

  const auto started = Clock::now();
  const auto observation = stopped(e, robot);
  if (legacy) {
    BOOL servo = -1, drag = -1;
    e.call("servo_read", [&] {return jaka_driver::sdk_compat::is_in_servomove(robot, &servo);});
    e.call("drag_read", [&] {return robot.is_in_drag_mode(&drag);});
    e.log << "servo=" << servo << " drag=" << drag << "; ";
    e.require(boolean(servo) && !servo && boolean(drag) && !drag, "legacy mode exit unknown");
  }
  if (tool) {
    int enabled = -1, state = -1;
    e.call("tool_read", [&] {return robot.get_tool_drive_state(&enabled, &state);});
    e.log << "tool_enabled=" << enabled << " tool_state=" << state << "; ";
    e.require(boolean(enabled) && !enabled, "tool mode exit unknown");
  }
  if (force) {
    BOOL enabled = -1;
    e.call("force_read", [&] {return robot.get_ft_ctrl_mode(&enabled);});
    e.log << "force_enabled=" << enabled << "; ";
    e.require(boolean(enabled) && !enabled, "force mode exit unknown");
  }
  if (disable_robot) {
    RobotStatus_simple status{}; status.enabled = -1;
    e.call("disabled_read", [&] {return robot.get_robot_status_simple(&status);});
    e.log << "enabled=" << status.enabled << " controller_error=" << status.errcode << "; ";
    e.require(status.enabled == 0 && status.errcode == 0, "disabled state unknown or faulted");
  }
  fresh(e, started);
  e.require(owner.load() == held, "owner changed; release refused");
  if (!e.error && is_stopped(observation)) release_control(owner, held);
  e.log << "owner=" << control_owner_name(owner.load()) <<
    (e.error ? "; UNKNOWN; retry stop/disable; control retained" : "; stop confirmed; control released");
  auto result = e.result();
  result.confirmed = result.confirmed && is_stopped(observation);
  return result;
}
}  // namespace jaka_driver
