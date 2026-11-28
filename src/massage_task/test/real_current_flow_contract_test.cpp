#include <gtest/gtest.h>
#include "real_current_flow_contract.hpp"
using namespace massage_task;
namespace {
TechniqueTaskRequest task()
{
  TechniqueTaskRequest request;
  request.task_id = "composite";
  request.revision = 2;
  for (double x : {.1, .2})
  {
    TechniqueSegment segment;
    segment.segment_id = std::to_string(x);
    segment.current.enabled = true;
    segment.work_point.position.x = x;
    segment.direction.surface_normal.z = 1;
    segment.direction.tangent_direction.y = 1;
    request.segments.push_back(segment);
  }
  return request;
}
}
TEST(RealCurrentFlowContract, ConnectsOrderedNoContactStartPosesAndFinalInitial)
{
  auto request = task();
  auto contracts = real::make_current_flow_contracts(massage_motion::JointTarget{{.3}}, .1, .2, 4);
  const auto first = contracts(request, 0, 0);
  ASSERT_TRUE(first.supported);
  EXPECT_DOUBLE_EQ(std::get<massage_motion::PoseTarget>(*first.entry_target).pose.pose.position.x, .1);
  EXPECT_DOUBLE_EQ(std::get<massage_motion::PoseTarget>(first.exit_route.path->back().target).pose.pose.position.x, .2);
  EXPECT_FALSE(first.exit_route.local_exit_required);
  const auto last = contracts(request, 1, 0);
  ASSERT_TRUE(last.supported);
  EXPECT_DOUBLE_EQ(std::get<massage_motion::JointTarget>(last.exit_route.path->back().target).positions[0], .3);
}
TEST(RealCurrentFlowContract, RejectsFrameAndUnrelatedLegacyEntriesBeforeMotion)
{
  auto request = task();
  auto contracts = real::make_current_flow_contracts(massage_motion::JointTarget{{.3}}, .1, .2, 4);
  request.segments[1].work_point.frame_id = "unresolved";
  EXPECT_FALSE(contracts(request, 0, 0).supported);
  request.segments[1].work_point.frame_id = "world";
  request.segments[1].current.enabled = false;
  EXPECT_FALSE(contracts(request, 0, 0).supported);
}
