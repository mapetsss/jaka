// Linked ONLY into cabinet_mock_server. No manufacturer library or SDK headers.
#include "executor.hpp"
#include <chrono>
#include <thread>

namespace jaka_driver::cabinet
{
class MockDevice final : public IO
{
public:
  std::int64_t now_ns() const override
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  void wait_until(std::int64_t at) override
  { std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(at))); }
  Sample observe() override
  {
    Sample s; s.start_ns = now_ns(); s.end_ns = now_ns(); s.sequence = ++sequence_;
    s.source = "mock-cabinet"; s.valid = s.mode_valid = s.powered = s.enabled = s.motion_allowed = true;
    s.idle = !running_; s.force_enabled = force_; s.servo_enabled = running_;
    s.tool_id = 1; s.user_frame_id = 0; s.force_frame = s.torque_reference = 1;
    s.pose = pose_; s.wrench[2] = s.raw_wrench[2] = 1;
    return s;
  }
  void begin(const Profile &p) override { running_ = true; force_ = p.force_enabled; }
  void send(const std::array<double, 6> &p) override { pose_ = p; }
  Outcome finish() override
  {
    running_ = force_ = false;
    Outcome r;
    r.stop_confirmed = r.force_disabled = r.configuration_restored = r.control_released = true;
    r.actual = observe(); return r;
  }
  Json::Value rapid_rate() override
  { Json::Value v; v["rapid_rate"] = 1.; v["linear"] = 3000.; v["angular"] = 1.; return v; }
private:
  std::uint64_t sequence_{0};
  bool running_{false}, force_{false};
  std::array<double, 6> pose_{};
};
std::unique_ptr<IO> make_device(const std::string &) { return std::make_unique<MockDevice>(); }
}  // namespace jaka_driver::cabinet
