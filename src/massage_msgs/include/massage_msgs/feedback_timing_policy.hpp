#ifndef MASSAGE_MSGS__FEEDBACK_TIMING_POLICY_HPP_
#define MASSAGE_MSGS__FEEDBACK_TIMING_POLICY_HPP_
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace massage_msgs {
// Host evidence budgets, never sleeps or per-hop allowances. Geometry is independent.
struct FeedbackTimingPolicy {
  static constexpr const char *version="feedback-unified-200-v1";
  static constexpr int64_t control_ns=200000000LL;
  static constexpr int64_t observation_ns=200000000LL;
  static constexpr int64_t state_response_wait_ns=200000000LL;
  static constexpr double control_seconds=0.200;
  static constexpr double observation_seconds=0.200;
  static constexpr double state_response_wait_seconds=0.200;
  int64_t control_limit_ns{control_ns};
  int64_t observation_limit_ns{observation_ns};
  int64_t response_wait_ns{state_response_wait_ns};
  static int64_t nanoseconds(double seconds) {
    if(!std::isfinite(seconds) || seconds<=0 || seconds>60)
      throw std::invalid_argument("feedback budget must be finite and positive");
    return std::llround(seconds*1e9);
  }
  static bool accepts(int64_t age,int64_t limit) {return age>=0 && age<=limit;}
};
}
#endif
