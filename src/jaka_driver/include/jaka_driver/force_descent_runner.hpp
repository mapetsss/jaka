#ifndef JAKA_DRIVER__FORCE_DESCENT_RUNNER_HPP_
#define JAKA_DRIVER__FORCE_DESCENT_RUNNER_HPP_

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <optional>
#include <string>
#include "massage_msgs/descent_force_policy.hpp"

namespace jaka_driver {

struct ForceDescentObservation {
  bool valid{false};
  bool idle{false};
  std::string error;
  std::string source;
  std::uint64_t sequence{0};
  double force_n{0.0};
  std::array<double, 6> pose_mm_rad{};
};

struct ForceDescentResult {
  bool success{false};
  std::string error_code;
  std::string message;
  bool target_reached{false};
  bool stop_confirmed{false};
  bool recovery_required{false};
  bool initial_pose_valid{false};
  bool actual_pose_valid{false};
  double initial_force_n{0.0};
  double observed_force_n{0.0};
  double peak_force_n{0.0};
  double travel_mm{0.0};
  double elapsed_s{0.0};
  std::array<double, 6> initial_pose_mm_rad{};
  std::array<double, 6> pose_mm_rad{};
};

// observe owns sampling cadence and the driver-specific health, force limit,
// timestamp and pose checks. move_reference must preserve frozen_origin's XY
// and attitude, using only Z as the moving axis; velocity is signed in base Z.
class ForceDescentIO {
public:
  virtual ~ForceDescentIO() = default;
  virtual ForceDescentObservation observe() = 0;
  virtual bool move_reference(double signed_velocity_mm_s,
    const ForceDescentObservation & frozen_origin,
    const ForceDescentObservation & current,
    std::optional<double> maximum_z_mm = std::nullopt) = 0;
  virtual bool stop() = 0;
};

class ForceDescentRunner {
public:
  using Cancel = std::function<bool()>;
  using Progress = std::function<void(double, const ForceDescentObservation &)>;

  explicit ForceDescentRunner(ForceDescentIO & io) : io_(io) {}

  ForceDescentResult run(double target_force_n, Cancel cancel = {}, Progress progress = {}) {
    using Policy = massage_msgs::DescentForcePolicy;
    const auto started = std::chrono::steady_clock::now();
    ForceDescentResult result;
    ForceDescentObservation origin, current, previous;
    bool have_origin = false, have_previous = false, may_have_moved = false;

    auto finish = [&]() {
      result.elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count();
      return result;
    };
    auto accept = [&](const ForceDescentObservation & o) -> std::string {
      if (!o.valid) return o.error.empty() ? "feedback invalid" : o.error;
      if (o.source.empty()) return "feedback source is empty";
      if (!std::isfinite(o.force_n)) return "force is not finite";
      for (double value : o.pose_mm_rad) {
        if (!std::isfinite(value)) return "pose is not finite";
      }
      if (have_previous && o.source != previous.source) return "feedback source changed";
      if (have_previous && o.sequence <= previous.sequence) return "feedback sequence did not advance";
      previous = o;
      have_previous = true;
      result.observed_force_n = o.force_n;
      if (!have_origin) result.peak_force_n = o.force_n;
      else if (o.force_n > result.peak_force_n) result.peak_force_n = o.force_n;
      if (have_origin) result.travel_mm = std::abs(o.pose_mm_rad[2] - origin.pose_mm_rad[2]);
      return {};
    };
    auto capture_pose = [&](const ForceDescentObservation & o) {
      result.pose_mm_rad = o.pose_mm_rad;
      result.actual_pose_valid = true;
    };
    // A failed run is terminal. Cleanup observations may update evidence, never
    // feed the policy or convert the original failure into target success.
    auto fail = [&](const std::string & code, const std::string & message) {
      result.success = false;
      result.target_reached = false;
      result.error_code = code;
      result.message = message;
      result.actual_pose_valid = false;
      if (may_have_moved) {
        bool stopped = false;
        try { stopped = io_.stop(); } catch (...) {}
        result.stop_confirmed = stopped;
        result.recovery_required = !stopped;
        may_have_moved = !stopped;
        if (!stopped) {
          result.message += "; stop not confirmed";
        } else {
          try {
            const auto final_observation = io_.observe();
            const auto error = accept(final_observation);
            if (error.empty() && final_observation.idle) capture_pose(final_observation);
            else result.message += error.empty() ? "; final pose is not idle" : "; " + error;
          } catch (const std::exception & e) {
            result.message += "; final observation: " + std::string(e.what());
          } catch (...) {
            result.message += "; final observation failed";
          }
        }
      }
      return finish();
    };

    try {
      // Validate policy arguments without touching the device.
      if (!std::isfinite(target_force_n) || target_force_n <= 0 || target_force_n >= 13) {
        return fail("INVALID_TARGET", "target force must be finite and in (0, 13) N");
      }
      current = io_.observe();
      auto error = accept(current);
      if (!error.empty()) return fail("FEEDBACK_INVALID", error);
      if (!current.idle) return fail("ROBOT_NOT_IDLE", "robot is not initially idle");
      origin = current;
      have_origin = true;
      result.initial_pose_mm_rad = origin.pose_mm_rad;
      result.initial_pose_valid = true;
      result.initial_force_n = current.force_n;
      result.stop_confirmed = true;
      Policy policy(target_force_n, current.force_n);
      auto decision = policy.update(current.force_n, true, current.pose_mm_rad[2]);
      while (true) {
        if (cancel && cancel()) {
          const bool already_stationary = !may_have_moved && current.idle;
          auto failed = fail("CANCELED", "force descent canceled");
          if (already_stationary && failed.stop_confirmed &&
            have_previous && previous.sequence == current.sequence)
          {
            failed.pose_mm_rad = current.pose_mm_rad;
            failed.actual_pose_valid = true;
          }
          return failed;
        }
        if (decision.complete) {
          // Policy may only complete from a valid observed stationary state.
          if (!current.idle) return fail("STOP_UNCONFIRMED", "completion without idle observation");
          capture_pose(current);
          result.success = true;
          result.target_reached = true;
          result.stop_confirmed = true;
          result.error_code = "SUCCESS";
          result.message = "target force reached at rest";
          return finish();
        }
        if (decision.mode == Policy::Mode::Stop) {
          result.actual_pose_valid = false;
          bool stopped = false;
          try { stopped = io_.stop(); } catch (...) {}
          result.stop_confirmed = stopped;
          result.recovery_required = !stopped;
          if (!stopped) {
            // This attempt already failed; do not silently retry a stop or send
            // another movement command after losing confirmed control.
            may_have_moved = false;
            return fail("STOP_UNCONFIRMED", "stop not confirmed");
          }
          may_have_moved = false;
          do {
            if (cancel && cancel()) return fail("CANCELED", "force descent canceled after stop");
            current = io_.observe();
            error = accept(current);
            if (!error.empty()) return fail("FEEDBACK_INVALID", error);
          } while (!current.idle);
          decision = policy.update(current.force_n, true, current.pose_mm_rad[2]);
          continue;
        }
        if (progress) progress(decision.signed_velocity_mm_s, current);
        // Calling an SDK adapter may send a command before throwing. Retain
        // stop responsibility from before the call, including uncertain sends.
        may_have_moved = true;
        result.stop_confirmed = false;
        result.actual_pose_valid = false;
        if (!io_.move_reference(decision.signed_velocity_mm_s, origin, current,
            policy.retreat_target_z_mm())) {
          return fail("MOVE_FAILED", "movement command failed");
        }
        if (cancel && cancel()) return fail("CANCELED", "force descent canceled");
        current = io_.observe();
        error = accept(current);
        if (!error.empty()) return fail("FEEDBACK_INVALID", error);
        decision = policy.update(current.force_n, false, current.pose_mm_rad[2]);
      }
    } catch (const std::exception & e) {
      return fail("EXCEPTION", e.what());
    } catch (...) {
      return fail("EXCEPTION", "unknown force descent exception");
    }
  }
private:
  ForceDescentIO & io_;
};
}  // namespace jaka_driver
#endif  // JAKA_DRIVER__FORCE_DESCENT_RUNNER_HPP_
