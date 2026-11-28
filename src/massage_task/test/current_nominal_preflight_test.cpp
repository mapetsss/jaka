#include <gtest/gtest.h>
#include "current_technique_test_support.hpp"
TEST(CurrentNominalPreflight, ChecksWholeCycleResourcesWithoutInventingMeasurement)
{
  flow_test::Rig rig;
  current_test::identify(rig);
  auto config = current_test::config();
  config.maximum_points = 100; // Each leg fits, their complete cycle does not.
  auto backend = std::make_shared<current_test::Backend>(rig);
  massage_task::CurrentTechniqueRunner runner(rig.flow(), config, backend);
  auto nominal = rig.actual;
  nominal.valid = false;
  nominal.source.clear();
  nominal.sequence = 0;
  auto request = current_test::request(massage_motion::TechniquePathType::kPush);
  request.duration_s = 1.0; // every individual path fits 100 points; combined lifecycle does not
  const auto error = runner.preflight_at(request, nominal);
  EXPECT_NE(error.find("整周期"), std::string::npos) << error;
  EXPECT_TRUE(backend->stages.empty());
  EXPECT_TRUE(rig.executions.empty());
}
