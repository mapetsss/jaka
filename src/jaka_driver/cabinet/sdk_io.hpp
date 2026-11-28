#ifndef JAKA_DRIVER__CABINET_SDK_IO_HPP_
#define JAKA_DRIVER__CABINET_SDK_IO_HPP_
#include "executor.hpp"
#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/force_descent_runner.hpp"
#include <chrono>
#include <thread>

namespace jaka_driver::cabinet
{
class SdkIO final : public IO
{
public:
  explicit SdkIO(const std::string &ip);
  ~SdkIO() override;
  std::int64_t now_ns() const override;
  void wait_until(std::int64_t) override;
  Sample observe() override;
  void begin(const Profile &) override;
  void send(const std::array<double, 6> &) override;
  Outcome finish() override;
  ForceDescentResult descend(double, const Profile &, const std::function<bool()> &,
                             const std::function<void(const Sample &)> &);
  Json::Value rapid_rate() override;
  Json::Value prepare(double, const Profile &, const std::function<bool()> &,
                      const std::function<void(const Sample &)> &) override;
  Outcome move(const Json::Value &, const Profile &, const std::function<bool()> &,
               const std::function<void(const Sample &)> &) override;
private:
  JAKAZuRobot robot_;
  std::uint64_t sequence_{0};
  std::string source_;
  bool touched_{false}, servo_debt_{false};
  Sample preparation_initial_, preparation_actual_, last_observation_;
  std::array<double, 6> reference_{};
  double linear_limit_mm_s_{0}, feedback_timeout_s_{.15};
  RobotAdmitCtrl axes_{};
  FTFrameType frame_{FTFrame_Tool};
  FTxyz soft_limits_{};
  double compliance_speed_{0}, compliance_angular_{0}, approach_speed_{0}, approach_angular_{0};
};
}  // namespace jaka_driver::cabinet
#endif
