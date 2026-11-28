#include <thread>

#include "gtest/gtest.h"
#include "motion_flow_test_support.hpp"

using massage_task::FlowError;

TEST(MotionFlow, RejectsPowerEnableInvalidStaleAndModeState)
{
  for (int condition = 0; condition < 8; ++condition)
  {
    flow_test::Rig rig;
    if (condition == 0)
      rig.actual.powered = false;
    if (condition == 1)
      rig.actual.enabled = false;
    if (condition == 2)
      rig.actual.valid = false;
    if (condition == 3)
      rig.stale = true;
    if (condition == 4)
      rig.actual.mode_valid = false;
    if (condition == 5)
      rig.actual.force_disabled = false;
    if (condition == 6)
      rig.actual.recovery_required = true;
    if (condition == 7)
      rig.actual.idle = false;
    auto flow = rig.flow();
    auto owner = flow->acquire();
    ASSERT_TRUE(owner);
    EXPECT_FALSE(flow->current_to_initial(*owner).success) << condition;
    EXPECT_TRUE(rig.plans.empty());
    EXPECT_TRUE(rig.executions.empty());
  }
}

TEST(MotionFlow, InitialAndReadyUseMeasuredStartAndIndependentConfirmation)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  ASSERT_TRUE(flow->current_to_initial(*owner).success);
  ASSERT_EQ(rig.plans.size(), 1U);
  EXPECT_EQ(rig.plans[0].start_state->joint_state.position, (std::vector<double>{0.7, 0.8}));
  ASSERT_TRUE(flow->initial_to_ready(*owner).success);
  ASSERT_EQ(rig.executions.size(), 2U);
  EXPECT_EQ(rig.actual.state.joint_state.position, (std::vector<double>{0.3, 0.4}));
  EXPECT_FALSE(flow->initial_to_ready(*owner).success);
  EXPECT_EQ(rig.executions.size(), 2U);
}

TEST(MotionFlow, AlreadyInitialDoesNotSubmitMotion)
{
  flow_test::Rig rig;
  rig.actual.state.joint_state.position = {0.1, 0.2};
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_TRUE(flow->current_to_initial(*owner).success);
  EXPECT_TRUE(flow->confirm_initial(*owner).success);
  EXPECT_TRUE(rig.executions.empty());
  EXPECT_TRUE(rig.plans.empty());
}

TEST(MotionFlow, SuccessfulMoveRetainsActualExecutionStopEvidence)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  const auto moved = flow->current_to_initial(*owner);
  ASSERT_TRUE(moved.success) << moved.message;
  EXPECT_EQ(moved.execution.evidence.submission, massage_motion::MotionSubmission::Submitted);
  EXPECT_TRUE(moved.execution.stop_confirmed());
  const auto observed = flow->confirm_initial(*owner);
  ASSERT_TRUE(observed.success);
  EXPECT_EQ(observed.execution.evidence.submission, massage_motion::MotionSubmission::NotSubmitted);
  EXPECT_FALSE(observed.execution.stop_confirmed());
}

TEST(MotionFlow, FinalConfirmationPreservesReturnExecutionStopEvidence)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  massage_task::FlowExitRoute exit;
  exit.local_exit_required = false;
  exit.path = std::vector<massage_motion::MotionRequest>{flow_test::leg(0.1, 0.2)};
  const auto returned = flow->finish_return(*owner, rig.handoff(), exit);
  ASSERT_TRUE(returned.success) << returned.message;
  EXPECT_EQ(returned.execution.evidence.submission, massage_motion::MotionSubmission::Submitted);
  EXPECT_TRUE(returned.execution.stop_confirmed());
}

TEST(MotionFlow, AlreadyReadyDoesNotSubmitItsMotion)
{
  flow_test::Rig rig;
  rig.config.ready_target = rig.config.initial_target;
  rig.actual.state.joint_state.position = {0.1, 0.2};
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_TRUE(flow->initial_to_ready(*owner).success);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, RequiresInitialBeforeReadyAndExplicitReadyTarget)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_FALSE(flow->initial_to_ready(*owner).success);
  owner.reset();
  rig.config.ready_target.reset();
  flow = rig.flow();
  owner = flow->acquire();
  EXPECT_EQ(flow->initial_to_ready(*owner).error, FlowError::kNotConfigured);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, InvalidPlanAndPlanningFailureNeverExecute)
{
  for (bool invalid : {false, true})
  {
    flow_test::Rig rig;
    rig.planning_fails = !invalid;
    rig.invalid_path = invalid;
    auto flow = rig.flow();
    auto owner = flow->acquire();
    EXPECT_EQ(flow->current_to_initial(*owner).error, FlowError::kPlanningFailed);
    EXPECT_TRUE(rig.executions.empty());
  }
}

TEST(MotionFlow, MotionSuccessWithoutActualArrivalFails)
{
  flow_test::Rig rig;
  rig.miss_endpoint = true;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_EQ(flow->current_to_initial(*owner).error, FlowError::kFeedbackInvalid);
  EXPECT_TRUE(flow->blocked());
}

TEST(MotionFlow, ReusedFeedbackCannotConfirmAlreadyAtTarget)
{
  flow_test::Rig rig;
  rig.actual.state.joint_state.position = {0.1, 0.2};
  rig.frozen_sample = true;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_EQ(flow->current_to_initial(*owner).error, FlowError::kFeedbackInvalid);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, CanceledPlanningDoesNotSubmit)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  rig.on_plan = [&](const auto &) { flow->cancel(); };
  EXPECT_EQ(flow->current_to_initial(*owner).error, FlowError::kCanceled);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, PlanningTimeoutDoesNotSubmit)
{
  flow_test::Rig rig;
  rig.config.operation_timeout_s = 0.002;
  rig.on_plan = [](const auto &) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); };
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_EQ(flow->current_to_initial(*owner).error, FlowError::kTimeout);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, UnconfirmedStopBlocksReuse)
{
  flow_test::Rig rig;
  rig.execution_fails = true;
  rig.stop_confirmed = false;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_FALSE(flow->current_to_initial(*owner).success);
  EXPECT_TRUE(flow->blocked());
  owner.reset();
  EXPECT_FALSE(flow->acquire());
}

TEST(MotionFlow, SingleOwnerCoversAllModules)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_FALSE(flow->acquire());
  owner.reset();
  EXPECT_TRUE(flow->acquire());
}

TEST(MotionFlow, ActualExitTransfersDirectlyWithoutGlobalReturn)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  const auto previous = rig.handoff();
  const auto current = rig.contract(0.5, 0.6, 0.9, 1.0);
  const auto next = rig.contract(0.9, 1.0, 0.1, 0.2);
  ASSERT_TRUE(flow->transition(*owner, previous, current.exit_route, next).success);
  ASSERT_EQ(rig.plans.size(), 1U);
  EXPECT_EQ(rig.plans[0].start_state->joint_state.position, (std::vector<double>{0.7, 0.8}));
  EXPECT_EQ(rig.actual.state.joint_state.position, (std::vector<double>{0.9, 1.0}));
}

TEST(MotionFlow, MissingReleaseOrOwnershipEvidenceRejects)
{
  for (int missing = 0; missing < 8; ++missing)
  {
    flow_test::Rig rig;
    auto flow = rig.flow();
    auto owner = flow->acquire();
    auto previous = rig.handoff();
    previous.release_required = true;
    previous.unloaded = previous.separated = true;
    if (missing == 0)
      previous.control_released = false;
    if (missing == 1)
      previous.motion_ended = false;
    if (missing == 2)
      previous.configuration_restored = false;
    if (missing == 3)
      previous.unloaded = false;
    if (missing == 4)
      previous.separated = false;
    if (missing == 5)
      previous.actual_exit.valid = false;
    if (missing == 6)
      previous.recovery_required = true;
    if (missing == 7)
      previous.stop_confirmed = false;
    auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
    EXPECT_FALSE(flow->finish_return(*owner, previous, exit).success) << missing;
    EXPECT_TRUE(rig.executions.empty());
  }
}

TEST(MotionFlow, MissingPathDirectionOrClearanceRejects)
{
  for (int missing = 0; missing < 4; ++missing)
  {
    flow_test::Rig rig;
    auto flow = rig.flow();
    auto owner = flow->acquire();
    auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
    exit.local_exit_required = true;
    geometry_msgs::msg::Vector3Stamped direction;
    direction.header.frame_id = "world";
    direction.vector.y = 1.0;
    exit.direction = direction;
    exit.clearance_m = 0.01;
    if (missing == 0)
      exit.path.reset();
    if (missing == 1)
      exit.direction.reset();
    if (missing == 2)
      exit.clearance_m.reset();
    if (missing == 3)
      exit.direction->header.frame_id.clear();
    EXPECT_FALSE(flow->finish_return(*owner, rig.handoff(), exit).success) << missing;
    EXPECT_TRUE(rig.executions.empty());
  }
}

TEST(MotionFlow, LocalExitUsesConfiguredFrameAndDirection)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
  exit.local_exit_required = true;
  geometry_msgs::msg::Vector3Stamped direction;
  direction.header.frame_id = "world";
  direction.vector.y = 1.0;
  exit.direction = direction;
  exit.clearance_m = 0.02;
  ASSERT_TRUE(flow->finish_return(*owner, rig.handoff(), exit).success);
  ASSERT_EQ(rig.executions.size(), 2U);
  const auto &pose = std::get<massage_motion::PoseTarget>(rig.executions[0].motion_target).pose;
  EXPECT_DOUBLE_EQ(pose.pose.position.x, 0.7);
  EXPECT_DOUBLE_EQ(pose.pose.position.y, 0.82);
  EXPECT_DOUBLE_EQ(pose.pose.position.z, 0.0);
  EXPECT_EQ(pose.header.frame_id, "world");
}

TEST(MotionFlow, WrongExitFrameAndWrongDestinationRejectBeforeMovement)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
  exit.local_exit_required = true;
  geometry_msgs::msg::Vector3Stamped direction;
  direction.header.frame_id = "tool";
  direction.vector.x = 1.0;
  exit.direction = direction;
  exit.clearance_m = 0.01;
  EXPECT_FALSE(flow->finish_return(*owner, rig.handoff(), exit).success);
  exit.local_exit_required = false;
  exit.path = std::vector<massage_motion::MotionRequest>{flow_test::leg(0.3, 0.4)};
  EXPECT_FALSE(flow->finish_return(*owner, rig.handoff(), exit).success);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, RepeatedReturnOnlyConfirmsInitial)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
  ASSERT_TRUE(flow->finish_return(*owner, rig.handoff(), exit).success);
  EXPECT_TRUE(flow->finish_return(*owner, rig.handoff(), exit).success);
  EXPECT_EQ(rig.executions.size(), 1U);
}

TEST(MotionFlow, PowerLostWhilePlanningPreventsSubmission)
{
  flow_test::Rig rig;
  rig.on_plan = [&](const auto &) { rig.actual.enabled = false; };
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_EQ(flow->current_to_initial(*owner).error, FlowError::kPrecondition);
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, StaleOrMovedActualExitNeverAuthorizesReturn)
{
  for (bool stale : {false, true})
  {
    flow_test::Rig rig;
    auto flow = rig.flow();
    auto owner = flow->acquire();
    auto previous = rig.handoff();
    if (stale)
      previous.actual_exit.sampled_at -= std::chrono::seconds(1);
    else
      rig.actual.state.joint_state.position[0] += 0.1;
    const auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
    EXPECT_EQ(flow->finish_return(*owner, previous, exit).error, FlowError::kFeedbackInvalid);
    EXPECT_TRUE(rig.executions.empty());
  }
}

TEST(MotionFlow, RepeatedOldHandoffCannotTriggerAnotherReturn)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  const auto previous = rig.handoff();
  const auto exit = rig.contract(0.5, 0.6, 0.1, 0.2).exit_route;
  ASSERT_TRUE(flow->finish_return(*owner, previous, exit).success);
  EXPECT_FALSE(flow->finish_return(*owner, previous, exit).success);
  EXPECT_EQ(rig.executions.size(), 1U);
}

TEST(MotionFlow, FeedbackSourceChangeBetweenLegsRejectsBeforeNextSubmission)
{
  flow_test::Rig rig;
  std::size_t observations_after_first = 0U;
  auto flow = std::make_shared<massage_task::MotionFlow>(rig.config, rig.planner, rig.executor, [&] {
    auto value = rig.observe();
    if (rig.executions.size() == 1U && observations_after_first++ > 0U)
      value.source = "restarted_fixture_source";
    return value;
  });
  auto owner = flow->acquire();
  auto exit = rig.contract(0.5, 0.6, 0.9, 1.0).exit_route;
  exit.path = std::vector<massage_motion::MotionRequest>{flow_test::leg(0.3, 0.4), flow_test::leg(0.9, 1.0)};
  const auto next = rig.contract(0.9, 1.0, 0.1, 0.2);
  EXPECT_EQ(flow->transition(*owner, rig.handoff(), exit, next).error, FlowError::kFeedbackInvalid);
  EXPECT_EQ(rig.executions.size(), 1U);
  EXPECT_TRUE(flow->blocked());
}

TEST(MotionFlow, RecoveryRequiresReleaseEvidenceAndFreshIndependentState)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  flow->block();
  auto owner = flow->acquire(true);
  ASSERT_TRUE(owner);
  massage_msgs::msg::PressContactState evidence;
  EXPECT_FALSE(flow->confirm_recovery(*owner, evidence).success);
  EXPECT_TRUE(flow->blocked());
  evidence.stage = massage_msgs::msg::PressContactState::SEPARATED;
  evidence.stop_confirmed = true;
  evidence.force_disabled = true;
  evidence.configuration_restored = true;
  evidence.unloaded = true;
  evidence.separated = true;
  rig.actual.mode_valid = false;
  EXPECT_FALSE(flow->confirm_recovery(*owner, evidence).success);
  EXPECT_TRUE(flow->blocked());
  rig.actual.mode_valid = true;
  EXPECT_TRUE(flow->confirm_recovery(*owner, evidence).success);
  EXPECT_FALSE(flow->blocked());
  EXPECT_TRUE(rig.executions.empty());
}

TEST(MotionFlow, UnconfirmedStopCannotBeOverriddenBySuccessFlag)
{
  flow_test::Rig rig;
  rig.stop_confirmed = false;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_FALSE(flow->current_to_initial(*owner).success);
  EXPECT_TRUE(flow->blocked());
  EXPECT_EQ(rig.executions.size(), 1U);
}

TEST(MotionFlow, CurrentToReadyUsesInitialThenIndependentReadyTarget)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  auto owner = flow->acquire();
  ASSERT_TRUE(flow->current_to_ready(*owner).success);
  ASSERT_EQ(rig.plans.size(), 2U);
  EXPECT_EQ(rig.plans[0].start_state->joint_state.position, (std::vector<double>{0.7, 0.8}));
  EXPECT_EQ(std::get<massage_motion::JointTarget>(rig.plans[0].target).positions,
            (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(rig.plans[1].start_state->joint_state.position, (std::vector<double>{0.1, 0.2}));
  EXPECT_EQ(rig.actual.state.joint_state.position, (std::vector<double>{0.3, 0.4}));
}

TEST(MotionFlow, CurrentToReadyRejectsMissingReadyBeforeAnyMovement)
{
  flow_test::Rig rig;
  rig.config.ready_target.reset();
  auto flow = rig.flow();
  auto owner = flow->acquire();
  EXPECT_EQ(flow->current_to_ready(*owner).error, FlowError::kNotConfigured);
  EXPECT_TRUE(rig.plans.empty());
}

TEST(MotionFlow, CurrentToReadyCancellationBetweenTargetsNeverSubmitsReady)
{
  flow_test::Rig rig;
  auto flow = rig.flow();
  rig.on_execute = [&](const auto &) { flow->cancel(); };
  auto owner = flow->acquire();
  EXPECT_EQ(flow->current_to_ready(*owner).error, FlowError::kCanceled);
  EXPECT_EQ(rig.executions.size(), 1U);
}
