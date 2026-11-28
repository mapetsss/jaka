#ifndef JAKA_DRIVER__GUARDED_POSITION_SESSION_HPP_
#define JAKA_DRIVER__GUARDED_POSITION_SESSION_HPP_
#include "jaka_driver/control_ownership.hpp"
#include "massage_msgs/srv/guarded_position_control.hpp"
#include <array>
#include <atomic>
#include <deque>
#include <functional>
#include <string>
#include <unordered_set>
namespace jaka_driver
{
// Serialized by the single SDK mutex. This class never enables FT control.
class GuardedPositionSession
{
public:
  using Service = massage_msgs::srv::GuardedPositionControl;
  using Batch = massage_msgs::msg::FeedbackReadBatch;
  struct Result
  {
    bool success{false};
    std::string message;
  };
  GuardedPositionSession(std::atomic<ControlOwner> &owner, std::function<int()> abort,
                         std::function<int64_t()> now);
  Result start(const Service::Request &, const Batch &, const std::array<double, 6> &);
  // Each observation is an independent immutable SDK batch; gaps include LIN intervals.
  Result observe(const Batch &, const std::array<double, 6> &);
  Result stop(const std::string &);
  Result register_endpoint(const std::string &, bool upper, const Batch &);
  bool intentional_stop() const
  {
    return stop_pending_ && !motion_fault_;
  }
  Result complete(const std::string &, const Batch &, const std::array<double, 6> &);
  Result begin_motion(const std::string &, uint8_t, const std::string &,
                      const std::array<double, 6> &target, double speed_mm_s,
                      double acceleration_mm_s2, double rapid, double translation_tolerance_mm,
                      double rotation_tolerance_rad);
  Result check_motion(const std::string &, uint8_t) const;
  Result end_motion(const std::string &);
  Result invalidate(const std::string &);
  void fill(Service::Response &) const;
  const std::string &id() const
  {
    return id_;
  }
  const Service::Request &settings() const
  {
    return settings_;
  }
  bool active() const
  {
    return !id_.empty();
  }

private:
  Result fail(const std::string &, bool latch = true);
  std::string physical_problem(const Batch &, const std::array<double, 6> &, bool initial) const;
  bool at_origin(const Batch &) const;
  bool low(const std::array<double, 6> &) const;
  bool same_configuration(const Batch &) const;
  std::atomic<ControlOwner> &owner_;
  std::function<int()> abort_;
  std::function<int64_t()> now_;
  Service::Request settings_;
  Batch origin_, last_;
  std::array<double, 6> world_{};
  std::string id_, completed_, fault_;
  bool moving_{false}, stopped_{false}, motion_fault_{false}, stop_pending_{false};
  uint8_t purpose_{0};
  int64_t started_{0}, last_end_{0}, stop_requested_{0}, low_since_{0}, completed_at_{0},
      recovery_started_{0};
  std::unordered_set<std::string> motion_commands_;
  struct Witness
  {
    Batch batch{};
    std::array<double, 6> world{};
  };
  std::deque<Witness> history_;
  Batch upper_, lower_;
  Witness contact_candidate_, target_candidate_;
  std::array<double, 6> upper_world_{}, lower_world_{};
};
} // namespace jaka_driver
#endif
