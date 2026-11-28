#include "massage_task/press_sample_checks.hpp"
#include <gtest/gtest.h>

namespace
{
using massage_motion::ComplianceFeedback;
using massage_task::PressForceProfile;
namespace checks = massage_task::press_detail;

PressForceProfile limits()
{
  PressForceProfile p;
  p.surface = {0, 0, 0};
  p.feedback_timeout = 0.1;
  p.maximum_normal_force = 5;
  p.maximum_wrench = {5, 5, 5, 1, 1, 1};
  p.maximum_depth = 0.005;
  p.maximum_lateral = 0.002;
  p.release_threshold = 0.1;
  p.release_torque_threshold = 0.1;
  return p;
}

ComplianceFeedback sample()
{
  ComplianceFeedback f;
  f.stale = false;
  f.mode_valid = true;
  f.age = f.tcp_age = f.mode_age = 0.01;
  f.wrench_stamp_nanoseconds = 1;
  f.joint_names = {"joint1"};
  f.joint_positions = {0};
  f.tcp_position = {0, 0, 0.01};
  return f;
}

TEST(PressSampleChecks, EachIndependentFeedbackClockMustBeFresh)
{
  const auto p = limits();
  for (double ComplianceFeedback::*age :
       {&ComplianceFeedback::age, &ComplianceFeedback::tcp_age, &ComplianceFeedback::mode_age})
  {
    auto f = sample();
    f.*age = 0.1;
    EXPECT_TRUE(checks::check_fresh(f, p));
    for (const double invalid : {0.100001, -0.001, std::numeric_limits<double>::infinity()})
    {
      f.*age = invalid;
      EXPECT_FALSE(checks::check_fresh(f, p));
    }
  }
}

TEST(PressSampleChecks, InvalidJointOrWrenchCannotPassProtection)
{
  auto f = sample();
  const auto p = limits();
  f.joint_positions[0] = NAN;
  EXPECT_FALSE(checks::check_protected_sample(f, p));
  f = sample();
  f.wrench[4] = NAN;
  EXPECT_FALSE(checks::check_protected_sample(f, p));
  f = sample();
  f.wrench[2] = -5.01;
  const auto check = checks::check_protected_sample(f, p);
  EXPECT_FALSE(check);
  EXPECT_EQ(check.error, massage_task::MassageTaskError::kForceLimitExceeded);
}

TEST(PressSampleChecks, NoContactRequiresGapAndBothForceAndTorqueLimits)
{
  auto f = sample();
  const auto p = limits();
  EXPECT_TRUE(checks::check_no_contact(f, p, 0.01));
  f.force_enabled = true;
  EXPECT_FALSE(checks::check_no_contact(f, p, 0.01));
  f = sample();
  f.tcp_position[2] = 0.009;
  EXPECT_FALSE(checks::check_no_contact(f, p, 0.01));
  f = sample();
  f.wrench[0] = 0.101;
  EXPECT_FALSE(checks::check_no_contact(f, p, 0.01));
  f = sample();
  f.wrench[3] = 0.101;
  EXPECT_FALSE(checks::check_no_contact(f, p, 0.01));
}

TEST(PressSampleChecks, MissingPhysicalConfigurationRemainsUnconfirmed)
{
  const PressForceProfile p;
  EXPECT_FALSE(p.ready);
  EXPECT_FALSE(p.mode_switch_confirmed);
  EXPECT_FALSE(p.no_contact_confirmed);
  EXPECT_TRUE(std::isnan(p.surface[2]));
}
} // namespace
