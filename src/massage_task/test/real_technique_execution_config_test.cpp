#include <gtest/gtest.h>
#include <limits>
#include "real_technique_execution_config.hpp"
#include "massage_task/real_technique_core.hpp"

using namespace massage_task::realtech;
TEST(RealTechniqueExecutionConfig, MissingSiteAccelerationStillDerivesTaskDynamics)
{
  const auto native=technique_execution_config(std::nullopt, "");
  Context c;c.origin_m={0,0,0};c.translation_tolerance_m=.001;c.maximum_points=20000;
  const Limits limits{native.maximum_linear_speed_mm_s*.001,
    native.maximum_linear_acceleration_mm_s2*.001,"catalogue speed","existing driver software bound"};
  const auto slow=make_plan(PushInput{5,60,30,20,0},c,limits);
  const auto fast=make_plan(PushInput{5,60,60,20,0},c,limits);
  // A 20 mm quintic stroke has derivative peaks 1.875 L/T and (10/sqrt(3)) L/T^2.
  EXPECT_NEAR(slow.velocity_coefficient_m/slow.duration_s,.01875,1e-12);
  EXPECT_NEAR(slow.acceleration_coefficient_m/(slow.duration_s*slow.duration_s),.0288675134594813,1e-12);
  EXPECT_NEAR(fast.velocity_coefficient_m/fast.duration_s,.0375,1e-12);
  EXPECT_NEAR(fast.acceleration_coefficient_m/(fast.duration_s*fast.duration_s),.115470053837925,1e-12);
  const auto limited=make_plan(PushInput{5,60,6000,20,0},c,limits);
  EXPECT_EQ(limited.schedule.requested_cycles,6000U);
  EXPECT_GT(limited.duration_s,.01);
  EXPECT_LE(limited.acceleration_coefficient_m/(limited.duration_s*limited.duration_s),
    native.programmed_linear_acceleration_limit_mm_s2*.001+1e-12);
  EXPECT_FALSE(limited.extension_reasons.empty());
}
TEST(RealTechniqueExecutionConfig, ExistingLowerBoundIsRespectedWithoutPhysicalPeakClaim)
{
  const auto native=technique_execution_config(100., "");
  EXPECT_DOUBLE_EQ(native.maximum_linear_acceleration_mm_s2,100.);
  EXPECT_DOUBLE_EQ(native.programmed_linear_acceleration_limit_mm_s2,100.);
}
TEST(RealTechniqueExecutionConfig, RaisingLegacyBoundRequiresExistingEvidence)
{
  EXPECT_THROW(technique_execution_config(3000., ""),std::invalid_argument);
  EXPECT_DOUBLE_EQ(technique_execution_config(3000., "existing controller evidence").maximum_linear_acceleration_mm_s2,3000.);
}
TEST(RealTechniqueExecutionConfig, InvalidExplicitBoundNeverFallsBack)
{
  EXPECT_THROW(technique_execution_config(0., ""),std::invalid_argument);
  EXPECT_THROW(technique_execution_config(-1., ""),std::invalid_argument);
  EXPECT_THROW(technique_execution_config(std::numeric_limits<double>::infinity(), "evidence"),std::invalid_argument);
  EXPECT_THROW(technique_execution_config(std::numeric_limits<double>::quiet_NaN(), "evidence"),std::invalid_argument);
}
