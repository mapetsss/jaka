#include <gtest/gtest.h>
#include <limits>
#include <utility>

#include "real_task_node_config.hpp"

using massage_task::real::RealTaskNodeConfig;

TEST(RealTaskNodeConfig, FreeSpaceDefaultsHaveExplicitUnitsAndPassValidation)
{
  const RealTaskNodeConfig config;
  EXPECT_TRUE(config.validate().empty());
  EXPECT_DOUBLE_EQ(config.native_ptp_max_speed, 1.0);         // rad/s
  EXPECT_DOUBLE_EQ(config.native_cartesian_max_speed, 500.0); // mm/s
  EXPECT_FALSE(config.enable_whole_task_preplanning);
}

TEST(RealTaskNodeConfig, InvalidLimitsAreRejectedBeforeBackendConstruction)
{
  RealTaskNodeConfig config;
  config.native_ptp_max_speed = 1.1;
  EXPECT_NE(config.validate().find("native_ptp_max_speed"), std::string::npos);
  config.native_ptp_max_speed = 1.0;
  config.free_space_acceleration_scale = 0.0;
  EXPECT_NE(config.validate().find("free_space_acceleration_scale"), std::string::npos);
  config.free_space_acceleration_scale = 0.6;
  config.robot_state_timeout = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NE(config.validate().find("robot_state_timeout"), std::string::npos);
}

TEST(RealTaskNodeConfig, DeferredMotionSettingsAlsoFailDuringStartupValidation)
{
  using Member = double RealTaskNodeConfig::*;
  const std::pair<const char *, Member> settings[] = {
      {"whole_task_planning_timeout", &RealTaskNodeConfig::whole_task_planning_timeout},
      {"work_ready_clearance", &RealTaskNodeConfig::work_ready_clearance},
      {"native_cartesian_orientation_speed_rad_s",
       &RealTaskNodeConfig::native_cartesian_orientation_speed},
      {"native_cartesian_orientation_acceleration_rad_s2",
       &RealTaskNodeConfig::native_cartesian_orientation_acceleration},
      {"native_cartesian_translation_tolerance_mm",
       &RealTaskNodeConfig::native_cartesian_translation_tolerance},
      {"native_cartesian_rotation_tolerance_rad",
       &RealTaskNodeConfig::native_cartesian_rotation_tolerance}};
  for (const auto &setting : settings)
  {
    for (const double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()})
    {
      RealTaskNodeConfig config;
      config.*setting.second = invalid;
      EXPECT_NE(config.validate().find(setting.first), std::string::npos);
    }
  }
  RealTaskNodeConfig config;
  config.whole_task_planning_timeout = 86400.0;
  EXPECT_TRUE(config.validate().empty());
  config.whole_task_planning_timeout = 86401.0;
  EXPECT_NE(config.validate().find("whole_task_planning_timeout"), std::string::npos);
}
