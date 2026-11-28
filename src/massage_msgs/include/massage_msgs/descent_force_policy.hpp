#ifndef MASSAGE_MSGS__DESCENT_FORCE_POLICY_HPP_
#define MASSAGE_MSGS__DESCENT_FORCE_POLICY_HPP_

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace massage_msgs {

// Pure force/position policy, with no I/O or total travel/time/retry budget.
// Axial compression is positive; Z is in base-frame mm. A zero command alone
// is not rest: direction changes require a fresh confirmed stopped observation.
class DescentForcePolicy {
public:
  enum class Mode { MovingDown, MovingUp, Stop, Complete };
  struct Decision {
    Mode mode;
    double signed_velocity_mm_s;  // +Z retreat, -Z descent; zero requests stop.
    bool complete;
  };

  DescentForcePolicy(double target_force_n, double initial_force_n)
  : target_force_n_(target_force_n),
    // Low targets cannot cross the contact threshold before reaching their goal.
    // Start them slowly rather than creating a fast approach all the way to target.
    contact_phase_(initial_force_n > kContactForceN || target_force_n <= kContactForceN ||
      target_force_n - initial_force_n <= 2.0),
    contact_start_force_n_(initial_force_n),
    previous_down_speed_mm_s_(contact_phase_ ? 5.0 : kFastDownSpeedMmS)
  {
    if (!std::isfinite(target_force_n) || target_force_n <= 0.0 ||
      target_force_n >= 13.0)
    {
      throw std::invalid_argument("target force must be finite and in (0, 13) N");
    }
    require_finite_force(initial_force_n);
  }

  // The lower rebound tolerance is retained; the upper tolerance is the
  // user-confirmed absolute 1 N, shared with technique preparation.
  static bool stopped_force_acceptable(double target_force_n, double force_n)
  {
    return std::isfinite(force_n) && force_n >= 0.95 * target_force_n &&
      force_n <= target_force_n + 1.0;
  }

  std::optional<double> retreat_target_z_mm() const { return retreat_target_z_mm_; }

  Decision update(double force_n, bool stopped, double z_mm = 0.0)
  {
    require_finite_force(force_n);
    if (!std::isfinite(z_mm)) throw std::invalid_argument("Z must be finite");
    if (mode_ == Mode::Complete) {
      return decision(0.0);
    }
    // A transient overshoot must not disappear while waiting for the stop.
    if (mode_ != Mode::MovingUp && force_n > target_force_n_ + 1.0)
      overforce_pending_ = true;
    if (mode_ == Mode::MovingDown) {
      if (force_n >= target_force_n_) {
        mode_ = Mode::Stop;
        return decision(0.0);
      }
      return descend(force_n);
    }
    if (mode_ == Mode::MovingUp) {
      if (z_mm >= *retreat_target_z_mm_) {
        mode_ = Mode::Stop;
        return decision(0.0);
      }
      return decision(5.0);
    }

    // Never change direction or report completion until rest is confirmed.
    if (!stopped) {
      return decision(0.0);
    }
    if (retreat_target_z_mm_ && z_mm < *retreat_target_z_mm_) {
      mode_ = Mode::MovingUp;
      return decision(5.0);
    }
    retreat_target_z_mm_.reset();
    if (overforce_pending_) {
      overforce_pending_ = false;
      initial_ = false;
      retreat_target_z_mm_ = z_mm + 10.0; // User-requested fixed 1 cm retreat.
      mode_ = Mode::MovingUp;
      return decision(5.0);
    }
    // On the initial approach, a force below the target still needs descent.
    // Following a stop, the closed acceptance interval is sufficient.
    if (force_n >= (initial_ ? target_force_n_ : 0.95 * target_force_n_)) {
      initial_ = false;
      mode_ = Mode::Complete;
      return decision(0.0);
    }
    if (!initial_) {
      previous_down_speed_mm_s_ = 3.0;
    }
    initial_ = false;
    mode_ = Mode::MovingDown;
    return descend(force_n);
  }

private:
  static constexpr double kContactForceN = 3.0;
  static constexpr double kFastDownSpeedMmS = 15.0;

  static void require_finite_force(double force_n)
  {
    if (!std::isfinite(force_n)) {
      throw std::invalid_argument("force must be finite");
    }
  }

  Decision decision(double velocity) const
  {
    return {mode_, velocity, mode_ == Mode::Complete};
  }

  Decision descend(double force_n)
  {
    // A newly detected contact starts a separate 5 -> 3 mm/s ramp. Using the
    // distant 15 mm/s ramp here would stay pinned at the contact cap instead
    // of progressively slowing through the contact phase.
    if (!contact_phase_ && force_n > kContactForceN) {
      contact_phase_ = true;
      contact_start_force_n_ = force_n;
    }
    double speed = kFastDownSpeedMmS;
    if (contact_phase_) {
      const double gap = target_force_n_ - contact_start_force_n_;
      const double fraction = gap > 0.0 ?
        std::clamp((force_n - contact_start_force_n_) / gap, 0.0, 1.0) : 1.0;
      speed = 3.0 + 2.0 * (1.0 - fraction);
    }
    // Once slowed, a decrease in measured force never reaccelerates descent.
    previous_down_speed_mm_s_ = std::min(previous_down_speed_mm_s_, speed);
    return decision(-previous_down_speed_mm_s_);
  }

  const double target_force_n_;
  bool contact_phase_;
  double contact_start_force_n_;
  double previous_down_speed_mm_s_;
  Mode mode_{Mode::Stop};
  bool initial_{true};
  bool overforce_pending_{false};
  std::optional<double> retreat_target_z_mm_;
};

}  // namespace massage_msgs
#endif  // MASSAGE_MSGS__DESCENT_FORCE_POLICY_HPP_
