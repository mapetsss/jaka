#ifndef JAKA_DRIVER__CABINET_EXECUTOR_HPP_
#define JAKA_DRIVER__CABINET_EXECUTOR_HPP_

#include "protocol.hpp"
#include <atomic>
#include <functional>
#include <vector>

namespace jaka_driver::cabinet
{
struct Sample
{
  bool valid{false}, idle{false}, powered{false}, enabled{false}, motion_allowed{false};
  bool mode_valid{false}, force_enabled{false}, servo_enabled{false};
  int tool_id{-1}, user_frame_id{-1}, force_frame{-1}, torque_reference{-1};
  int controller_code{0}, collision_state{0};
  std::uint64_t sequence{0};
  std::int64_t start_ns{0}, end_ns{0};
  std::string source, error;
  std::array<double, 6> pose{}, joints{}, wrench{}, raw_wrench{}, tool{};
};
struct Point
{
  std::array<double, 6> pose{};
  std::string stage;
  std::uint64_t cycle{0};
  bool stage_end{false}, cycle_end{false};
};
struct Table
{
  std::string task_id, technique;
  int tool_id{-1};
  std::array<double, 6> tool{};
  double translation_tolerance_mm{0}, rotation_tolerance_rad{0};
  std::vector<Point> points;
};
struct Profile
{
  bool force_enabled{false};
  double target_force_n{0}, native_force_sign{0}, damping{0}, compliance_speed_mm_s{0}, approach_speed_mm_s{0};
  double maximum_displacement_mm{0}, maximum_reference_lead_mm{0};
  double endpoint_timeout_s{2}, feedback_timeout_s{.15};
  double acceleration_mm_s2{0};
  std::array<double, 6> maximum_wrench{}, maximum_sensor_wrench{};
  std::int64_t fixed_delay_ns{0};
};
struct Trace
{
  std::uint64_t index{0};
  std::int64_t planned_ns{0}, call_start_ns{0}, call_end_ns{0};
  Sample feedback;
};
struct Outcome
{
  bool success{false}, stop_confirmed{false}, force_disabled{false};
  bool configuration_restored{false}, control_released{false}, recovery_required{false};
  std::uint64_t submitted{0}, completed_cycles{0};
  double peak_force_n{0};
  std::string error, message, stage;
  bool endpoint_confirmed{false};
  Sample actual;
};
// SDK implementation and mock share this boundary. No planning operation is exposed.
class IO
{
public:
  virtual ~IO() = default;
  virtual std::int64_t now_ns() const = 0;
  virtual void wait_until(std::int64_t) = 0;
  virtual Sample observe() = 0;
  virtual void begin(const Profile &) = 0;
  virtual void send(const std::array<double, 6> &) = 0;
  virtual Outcome finish() = 0;
  virtual Json::Value rapid_rate() { throw std::runtime_error("rapid-rate read unsupported"); }
  virtual Json::Value prepare(double, const Profile &, const std::function<bool()> &,
                              const std::function<void(const Sample &)> &)
  { throw std::runtime_error("preparation unsupported"); }
  virtual Outcome move(const Json::Value &, const Profile &, const std::function<bool()> &,
                       const std::function<void(const Sample &)> &)
  { throw std::runtime_error("preparation LIN unsupported"); }
};
std::unique_ptr<IO> make_device(const std::string &);
Table parse_table(const Json::Value &);
Json::Value table_json(const Table &);
Json::Value sample_json(const Sample &);
Json::Value outcome_json(const Outcome &);
Profile parse_profile(const Json::Value &, bool force_enabled);
Outcome execute(const Table &, const Profile &, IO &, const std::function<bool()> &,
                std::vector<Trace> &, const std::function<void(const Outcome &)> & = {});
}  // namespace jaka_driver::cabinet
#endif
