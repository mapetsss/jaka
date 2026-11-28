#ifndef MASSAGE_TASK__FT_BASELINE_MONITOR_HPP_
#define MASSAGE_TASK__FT_BASELINE_MONITOR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>

namespace massage_task
{
struct FtBaselineConfig
{
  std::string expected_frame;
  double maximum_force_bias_n;
  double maximum_torque_bias_nm;
  std::size_t required_samples;
  double maximum_age_seconds{0.2};
};

struct FtBaselineResult
{
  bool success;
  std::string message;
  // Legacy diagnostic: maximum absolute component, mixing N and N*m.
  // This value is retained for interface compatibility, never used as a limit.
  double maximum_component;
};

// Deterministic sampling policy. Timestamps use the same system-clock epoch,
// in nanoseconds. The adapter owns locking, waiting and the FT zero service.
class FtBaselineMonitor
{
public:
  explicit FtBaselineMonitor(FtBaselineConfig config) : config_(std::move(config)) {}

  // Call only after a successful zero response. Keep the last accepted stamp:
  // duplicate/out-of-order messages remain invalid across acquisition windows.
  void begin_after_zero(std::int64_t completed_ns)
  {
    zero_completed_ns_ = completed_ns;
    accepted_samples_ = 0U;
    maximum_component_ = maximum_force_n_ = maximum_torque_nm_ = 0.0;
  }

  bool observe(std::int64_t stamp_ns, std::int64_t now_ns, const std::string &frame,
               const std::array<double, 6> &wrench)
  {
    if (stamp_ns <= zero_completed_ns_ || stamp_ns <= last_sample_ns_ || now_ns < stamp_ns ||
        (now_ns - stamp_ns) * 1e-9 > config_.maximum_age_seconds)
      return false;

    last_sample_ns_ = stamp_ns;
    latest_frame_ = frame;
    latest_wrench_ = wrench;
    if (frame != config_.expected_frame)
      maximum_component_ = std::numeric_limits<double>::infinity();
    maximum_force_n_ = std::max(maximum_force_n_, norm(wrench, 0U));
    maximum_torque_nm_ = std::max(maximum_torque_nm_, norm(wrench, 3U));
    for (const double value : wrench)
      maximum_component_ = !std::isfinite(value) ? std::numeric_limits<double>::infinity()
                                                 : std::max(maximum_component_, std::abs(value));
    ++accepted_samples_;
    return true;
  }

  bool has_required_samples() const
  {
    return accepted_samples_ >= config_.required_samples;
  }

  FtBaselineResult result() const
  {
    if (!has_required_samples())
      return {false, "timed out waiting for world-frame FT feedback", 0.0};
    if (latest_frame_ != config_.expected_frame)
      return {false, "unexpected FT frame: " + latest_frame_, 0.0};
    for (const double value : latest_wrench_)
      if (!std::isfinite(value))
        return {false, "FT feedback contains a non-finite value", maximum_component_};
    const bool passed = std::isfinite(maximum_component_) &&
                        maximum_force_n_ <= config_.maximum_force_bias_n &&
                        maximum_torque_nm_ <= config_.maximum_torque_bias_nm;
    return {passed, passed ? "real FT baseline passed" : "real FT baseline exceeded",
            maximum_component_};
  }

private:
  static double norm(const std::array<double, 6> &wrench, std::size_t offset)
  {
    return std::hypot(std::hypot(wrench[offset], wrench[offset + 1U]), wrench[offset + 2U]);
  }

  FtBaselineConfig config_;
  std::int64_t zero_completed_ns_{0};
  std::int64_t last_sample_ns_{0};
  std::size_t accepted_samples_{0U};
  std::string latest_frame_;
  std::array<double, 6> latest_wrench_{};
  double maximum_component_{0.0};
  double maximum_force_n_{0.0};
  double maximum_torque_nm_{0.0};
};
} // namespace massage_task
#endif
