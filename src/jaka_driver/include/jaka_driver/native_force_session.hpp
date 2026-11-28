#ifndef JAKA_DRIVER__NATIVE_FORCE_SESSION_HPP_
#define JAKA_DRIVER__NATIVE_FORCE_SESSION_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <string>

#include "jaka_driver/control_ownership.hpp"
#include "jaka_driver/damping_window_context.hpp"

namespace jaka_driver
{

struct NativeReleaseBounds
{
  std::array<double, 3> surface_mm{};
  double uncertainty_mm{0}, clearance_mm{0}, depth_mm{0}, lateral_mm{0};
  double distance_mm{0}, speed_mm_s{0}, acceleration_mm_s2{0};
  double force_threshold{0}, torque_threshold{0}, confirmation_s{0};
  double timeout_s{0}, feedback_timeout_s{0}, compressive_sign{0};
  std::array<double, 6> maximum_world_wrench{};
};

struct NativeForceConfig
{
  int frame{0};
  std::array<bool, 6> axes{};
  std::array<double, 6> damping{};
  std::array<double, 6> rebound{};
  std::array<double, 6> target{};
  bool require_release_confirmation{false};
  NativeReleaseBounds release;
  // Internal lease kind, set only by the bounded COMMISSION service branch.
  bool commissioning{false};
};

struct NativeForceResult
{
  bool success{false};
  int code{0};
  std::string message;
};

// SDK adapters return errors independently of physical state. Every callback
// uses the driver's existing SDK object; callers hold its session mutex.
struct NativeForceCalls
{
  std::function<int(bool &)> read_enabled;
  std::function<int(const NativeForceConfig &)> configure;
  std::function<int(NativeForceConfig &)> read_config;
  std::function<int(bool)> enable;
  std::function<int()> abort;
  std::function<int(bool &)> read_stopped;
  std::function<int()> restore;
  std::function<int(int, double)> update_damping;
};

enum class NativeForceMotionPurpose
{
  kContactReference,
  kOutwardRelease
};

// Serial state machine, protected by the driver's session_mutex. A force lease
// spans several LIN/CIRC Actions. A completed reference does not disable force.
class NativeForceSession
{
public:
  using Clock = std::chrono::steady_clock;
  NativeForceSession(
      std::atomic<ControlOwner> &owner, NativeForceCalls calls,
      std::function<Clock::time_point()> now = [] { return Clock::now(); });
  NativeForceResult configure_only(const std::string &id, const NativeForceConfig &config);
  NativeForceResult start(const std::string &id, const NativeForceConfig &config);
  NativeForceResult
  begin_motion(const std::string &id,
               NativeForceMotionPurpose purpose = NativeForceMotionPurpose::kContactReference);
  NativeForceResult end_motion(const std::string &id);
  NativeForceResult update_damping(const std::string &id, int axis, double value);
  NativeForceResult arm_damping(const std::string &id, int axis, const NativeDampingBounds &bounds);
  NativeForceResult disarm_damping(const std::string &id, const std::string &window);
  NativeForceResult update_contact_damping(const std::string &id, const std::string &window,
                                           uint64_t revision, double value,
                                           Clock::time_point deadline = Clock::time_point::max());
  bool damping_window_matches(const std::string &id, const std::string &window) const;
  const std::string &damping_window() const
  {
    return damping_window_;
  }
  uint64_t damping_revision() const
  {
    return damping_context_.window ? damping_context_.window->revision : last_damping_revision_;
  }
  int damping_axis() const
  {
    return damping_context_.window ? damping_context_.window->axis : last_damping_axis_;
  }
  // Caller holds the session mutex. Unknown write outcome blocks further motion.
  NativeForceResult invalidate(const std::string &message)
  {
    return fault(-2, message);
  }
  // First aborts, then requires observed stop, then disables and reads back.
  // If stop is not yet confirmed, retains the lease and can be retried.
  NativeForceResult stop(const std::string &id);
  NativeForceResult begin_release(const std::string &id);
  NativeForceResult complete_release(const std::string &id);
  void observe_release(const std::array<double, 3> &tcp_mm,
                       const std::array<double, 6> &world_wrench, bool valid);
  bool release_active() const
  {
    return release_.active;
  }
  bool strict() const
  {
    return config_.require_release_confirmation;
  }
  bool stop_confirmed() const
  {
    return controller_.stop_confirmed;
  }
  bool force_disabled() const
  {
    return controller_.force_disabled;
  }
  bool configuration_restored() const
  {
    return controller_.configuration_restored;
  }
  bool unloaded() const
  {
    return release_.observation.unloaded;
  }
  bool separated() const
  {
    return release_.observation.separated;
  }
  bool release_expired() const
  {
    return release_.active && std::chrono::duration<double>(now_() - release_.started).count() >
                                  config_.release.timeout_s;
  }
  const std::array<double, 3> &release_origin_mm() const
  {
    return release_.origin_mm;
  }
  bool can_release(const std::string &id) const
  {
    return owns(id) && strict() && release_.active && controller_.force_disabled &&
           !motion_.fault_latched && !motion_.stop_requested && !release_expired();
  }
  bool owns(const std::string &id) const;
  bool motion_active() const
  {
    return motion_.worker_active;
  }
  bool faulted() const
  {
    return motion_.fault_latched;
  }
  bool stopping() const
  {
    return motion_.stop_requested;
  }
  bool can_continue(const std::string &id) const
  {
    return owns(id) && !release_.active && !controller_.force_disabled && !motion_.fault_latched &&
           !motion_.stop_requested;
  }
  const std::string &id() const
  {
    return id_;
  }
  const NativeForceConfig &config() const
  {
    return config_;
  }
  static NativeForceResult validate(const NativeForceConfig &config);

private:
  NativeForceResult fault(int code, const std::string &message);
  std::atomic<ControlOwner> &owner_;
  NativeForceCalls calls_;
  std::string id_;
  NativeForceConfig config_;
  NativeForceConfig initial_config_;
  // Command progress is independent of controller readback. A stop request can
  // coexist with a running worker or a latched failure.
  struct MotionProgress
  {
    bool worker_active{false};
    bool fault_latched{false};
    bool stop_requested{false};
  };

  // Each fact requires its own successful observation or backend operation.
  struct ControllerConfirmation
  {
    bool stop_confirmed{false};
    bool force_disabled{false};
    bool configuration_restored{false};
  };

  struct PhysicalReleaseObservation
  {
    bool valid{false};
    bool unloaded{false};
    bool separated{false};
    Clock::time_point sampled{};
    Clock::time_point separation_since{};
    std::array<double, 3> tcp_mm{};
  };

  struct ReleaseProgress
  {
    bool active{false};
    Clock::time_point started{};
    std::array<double, 3> origin_mm{};
    PhysicalReleaseObservation observation;
  };

  void initialize_lease(const std::string &id, const NativeForceConfig &config);
  // Named events group only the original field writes. Clock reads remain at
  // their original position within each sequence; none add SDK calls or locks.
  void open_window(int axis, const NativeDampingBounds &bounds);
  void close_window() noexcept;
  void commit_damping_readback(const NativeForceConfig &actual);
  void claim_motion() noexcept;
  void worker_stopped_issuing() noexcept;
  void observe_controller_stop() noexcept;
  void request_stop() noexcept;
  void observe_force_disabled() noexcept;
  void retain_strict_recovery() noexcept;
  void prepare_outward_release();
  void observe_physical_release(const std::array<double, 3> &tcp_mm,
                                const std::array<double, 6> &world_wrench, bool valid);
  void finish_configure_only() noexcept;
  void finish_plain_stop() noexcept;
  void finish_confirmed_release() noexcept;
  MotionProgress motion_;
  ControllerConfirmation controller_;
  ReleaseProgress release_;
  std::function<Clock::time_point()> now_;
  DampingWindowContext damping_context_;
  // Keep this string object's lifetime stable across optional Window closes.
  std::string damping_window_;
  // Historical readbacks only. Never used to authorize a closed window.
  uint64_t last_damping_revision_{0};
  int last_damping_axis_{-1};
};

} // namespace jaka_driver
#endif
