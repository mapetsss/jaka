#include "gtest/gtest.h"
#include "isolated_ros_test.hpp"
#include "motion_flow_test_support.hpp"
#include "real_motion_flow.hpp"

namespace
{
class UnsupportedDispatcher final : public massage_task::ITechniqueSegmentDispatcher
{
public:
  massage_task::TechniqueSegmentDispatchResult execute(
      const massage_task::TechniqueTaskRequest &, const massage_task::TechniqueSegment &,
      std::size_t, massage_task::TechniqueSegmentExecutionOptions) override
  {
    massage_task::TechniqueSegmentDispatchResult result;
    return result;
  }
  bool cancel() override
  {
    return false;
  }
  bool reset_after_segment() override
  {
    return false;
  }
};

class RealMotionFlowTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    (void)massage_task::test::isolated_domain();
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

// 服务入口使用六关节离线反馈、规划器和执行器，不创建驱动或 SDK 会话。
class InitialReturnServiceTest : public RealMotionFlowTest
{
protected:
  using Trigger = std_srvs::srv::Trigger;

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("initial_return_service_fixture");
    initial_.assign(massage_motion::kMassageHomeJointPositions.begin(),
                    massage_motion::kMassageHomeJointPositions.end());
    rig_.config.initial_target = massage_motion::JointTarget{initial_};
    auto ready = initial_;
    ready[1] += 0.1;  // 仅用于测试衔接，不是实机预备位配置。
    rig_.config.ready_target = massage_motion::JointTarget{ready};
    rig_.config.operation_timeout_s = 0.1;
    rig_.config.joint_names = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
    rig_.actual.state.joint_state.name = rig_.config.joint_names;
    rig_.actual.state.joint_state.position = initial_;
    rig_.actual.state.joint_state.position[1] += 0.2;
    runtime_.flow = rig_.flow();
    runtime_.free_space_confirmed = true;
    orchestrator_ = std::make_shared<massage_task::TechniqueTaskOrchestrator>(
        std::make_shared<UnsupportedDispatcher>(), false, node_->get_clock(), runtime_.flow);
    massage_task::real::attach_motion_flow_services(node_, runtime_, orchestrator_);
    executor_.add_node(node_);
  }

  void TearDown() override
  {
    executor_.remove_node(node_);
  }

  Trigger::Response::SharedPtr call(bool prepare = false)
  {
    return call_endpoint(prepare ? "/massage_task/initial_to_ready" : "/massage_task/return_to_initial");
  }

  Trigger::Response::SharedPtr call_endpoint(const std::string &endpoint)
  {
    auto client = node_->create_client<Trigger>(endpoint);
    if (!client->wait_for_service(std::chrono::seconds(1)))
    {
      ADD_FAILURE() << "离线服务未就绪";
      return {};
    }
    auto pending = client->async_send_request(std::make_shared<Trigger::Request>());
    if (executor_.spin_until_future_complete(pending, std::chrono::seconds(2)) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
      ADD_FAILURE() << "离线服务未返回";
      return {};
    }
    return pending.get();
  }

  flow_test::Rig rig_;
  std::vector<double> initial_;
  rclcpp::Node::SharedPtr node_;
  massage_task::real::RealMotionFlow runtime_;
  std::shared_ptr<massage_task::TechniqueTaskOrchestrator> orchestrator_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(InitialReturnServiceTest, ReturnToReadyUsesBothConfiguredTargets)
{
  const auto response = call_endpoint("/massage_task/return_to_ready");
  ASSERT_TRUE(response);
  ASSERT_TRUE(response->success) << response->message;
  ASSERT_EQ(rig_.executions.size(), 2U);
  EXPECT_EQ(std::get<massage_motion::JointTarget>(rig_.executions.front().motion_target).positions,
            initial_);
  EXPECT_EQ(rig_.actual.state.joint_state.position,
            std::get<massage_motion::JointTarget>(*rig_.config.ready_target).positions);
}

TEST_F(InitialReturnServiceTest, CancelMotionFlowLatchesIntentWithoutClaimingStop)
{
  auto owner = runtime_.flow->acquire();
  ASSERT_TRUE(owner);
  const auto response = call_endpoint("/massage_task/cancel_motion_flow");
  ASSERT_TRUE(response);
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(owner->cancellation->canceled());
  EXPECT_FALSE(runtime_.flow->current_to_initial(*owner).success);
  EXPECT_TRUE(rig_.executions.empty());
}

TEST_F(InitialReturnServiceTest, ReturnsMeasuredSixJointStartToInitialAndRepeatOnlyConfirms)
{
  const auto measured_start = rig_.actual.state.joint_state.position;
  const auto response = call();
  ASSERT_TRUE(response);
  ASSERT_TRUE(response->success) << response->message;
  ASSERT_EQ(rig_.plans.size(), 1U);
  EXPECT_EQ(rig_.plans[0].start_state->joint_state.position, measured_start);
  EXPECT_EQ(std::get<massage_motion::JointTarget>(rig_.plans[0].target).positions, initial_);
  EXPECT_EQ(rig_.actual.state.joint_state.position, initial_);
  EXPECT_EQ(rig_.executions.size(), 1U);

  const auto repeated = call();
  ASSERT_TRUE(repeated);
  EXPECT_TRUE(repeated->success) << repeated->message;
  EXPECT_EQ(rig_.plans.size(), 1U);
  EXPECT_EQ(rig_.executions.size(), 1U);
}

TEST_F(InitialReturnServiceTest, ReadyRechecksActualInitialInsteadOfEarlierSuccess)
{
  const auto returned = call();
  ASSERT_TRUE(returned && returned->success);
  rig_.actual.state.joint_state.position[1] += 0.02;
  const auto rejected = call(true);
  ASSERT_TRUE(rejected);
  EXPECT_FALSE(rejected->success);
  EXPECT_EQ(rig_.executions.size(), 1U);

  const auto returned_again = call();
  ASSERT_TRUE(returned_again && returned_again->success);
  const auto ready = call(true);
  ASSERT_TRUE(ready);
  EXPECT_TRUE(ready->success) << ready->message;
  EXPECT_EQ(rig_.actual.state.joint_state.position,
            std::get<massage_motion::JointTarget>(*rig_.config.ready_target).positions);
  EXPECT_EQ(rig_.executions.size(), 3U);
}

TEST_F(InitialReturnServiceTest, RejectsUnsafeUnknownStaleOrUnreleasedFeedback)
{
  const auto original = rig_.actual;
  for (int condition = 0; condition < 9; ++condition)
  {
    SCOPED_TRACE(condition);
    rig_.actual = original;
    rig_.stale = condition == 3;
    if (condition == 0)
      rig_.actual.powered = false;
    if (condition == 1)
      rig_.actual.enabled = false;
    if (condition == 2)
      rig_.actual.valid = false;
    if (condition == 4)
      rig_.actual.mode_valid = false;
    if (condition == 5)
      rig_.actual.force_disabled = false;
    if (condition == 6)
      rig_.actual.recovery_required = true;
    if (condition == 7)
      rig_.actual.idle = false;
    if (condition == 8)
      rig_.actual.motion_allowed = false;
    const auto response = call();
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
  }
  EXPECT_TRUE(rig_.plans.empty());
  EXPECT_TRUE(rig_.executions.empty());
}

TEST_F(InitialReturnServiceTest, PlanningFailureAndInvalidPathNeverExecute)
{
  for (bool invalid_path : {false, true})
  {
    rig_.planning_fails = !invalid_path;
    rig_.invalid_path = invalid_path;
    const auto response = call();
    ASSERT_TRUE(response);
    EXPECT_FALSE(response->success);
  }
  EXPECT_TRUE(rig_.executions.empty());
}

TEST_F(InitialReturnServiceTest, ExecutionFailureCannotReportSuccess)
{
  rig_.execution_fails = true;
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_NE(rig_.actual.state.joint_state.position, initial_);
}

TEST_F(InitialReturnServiceTest, ExecutorSuccessWithoutActualArrivalBlocksFurtherMotion)
{
  rig_.miss_endpoint = true;
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(runtime_.flow->blocked());
  const auto repeated = call();
  ASSERT_TRUE(repeated);
  EXPECT_FALSE(repeated->success);
  EXPECT_EQ(rig_.executions.size(), 1U);
}

TEST_F(InitialReturnServiceTest, MissingStopConfirmationBlocksAnotherReturn)
{
  rig_.stop_confirmed = false;
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(runtime_.flow->blocked());
  const auto repeated = call();
  ASSERT_TRUE(repeated);
  EXPECT_FALSE(repeated->success);
  EXPECT_EQ(rig_.executions.size(), 1U);
}

TEST_F(InitialReturnServiceTest, OccupiedMotionOwnerRejectsWithoutSubmission)
{
  auto owner = runtime_.flow->acquire();
  ASSERT_TRUE(owner);
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(rig_.plans.empty());
  EXPECT_TRUE(rig_.executions.empty());
}

TEST_F(InitialReturnServiceTest, CancellationWhilePlanningDoesNotSubmit)
{
  rig_.on_plan = [&](const auto &) { runtime_.flow->cancel(); };
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(rig_.executions.empty());
}

TEST_F(InitialReturnServiceTest, CancellationDuringExecutionPropagatesStopAndBlocksReturn)
{
  rig_.on_execute = [&](const auto &) { runtime_.flow->cancel(); };
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(rig_.cancel_calls, 1U);
  EXPECT_TRUE(runtime_.flow->blocked());
  const auto repeated = call();
  ASSERT_TRUE(repeated);
  EXPECT_FALSE(repeated->success);
  EXPECT_EQ(rig_.executions.size(), 1U);
}

TEST_F(InitialReturnServiceTest, PlanningTimeoutDoesNotSubmit)
{
  rig_.on_plan = [](const auto &) {
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
  };
  const auto response = call();
  ASSERT_TRUE(response);
  EXPECT_FALSE(response->success);
  EXPECT_TRUE(rig_.executions.empty());
}

TEST_F(InitialReturnServiceTest, EmptyTaskUsesSameInitialWithoutEnteringReady)
{
  massage_task::TechniqueTaskRequest request;
  request.task_id = "offline_empty_initial_return";
  request.revision = 1U;
  request.execution_mode = massage_task::TechniqueTaskExecutionMode::kFreeSpace;
  request.execute = true;
  massage_task::TechniqueTaskResult result;
  const auto started = orchestrator_->start(request, {}, [&](const auto &value) { result = value; });
  ASSERT_TRUE(started.accepted) << started.message;
  orchestrator_->wait();
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_EQ(result.task_revision, request.revision);
  EXPECT_EQ(rig_.actual.state.joint_state.position, initial_);
  ASSERT_EQ(rig_.executions.size(), 1U);
  EXPECT_EQ(std::get<massage_motion::JointTarget>(rig_.executions[0].motion_target).positions,
            initial_);
}

TEST_F(RealMotionFlowTest, MissingSiteParametersKeepReadyAndFreeSpaceUnconfirmed)
{
  rclcpp::NodeOptions options;
  // 用户现场文件可以改变；缺项默认值的测试不依赖可变现场确认。
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("flow_config_fixture", options);
  flow_test::Rig rig;
  auto runtime = massage_task::real::make_real_motion_flow(node, rig.planner, rig.executor, 5.0);
  EXPECT_FALSE(runtime.free_space_confirmed);
  EXPECT_TRUE(runtime.flow->validate_start(false).success);
  EXPECT_EQ(runtime.flow->validate_start(true).error, massage_task::FlowError::kNotConfigured);
  EXPECT_TRUE(rig.executions.empty());
}

TEST_F(RealMotionFlowTest, RealServiceEndpointsRejectUnconfirmedMotionWithoutCallingBackend)
{
  auto node = std::make_shared<rclcpp::Node>("flow_service_fixture");
  flow_test::Rig rig;
  auto runtime = massage_task::real::make_real_motion_flow(node, rig.planner, rig.executor, 5.0);
  auto dispatcher = std::make_shared<UnsupportedDispatcher>();
  auto orchestrator = std::make_shared<massage_task::TechniqueTaskOrchestrator>(
      dispatcher, false, node->get_clock(), runtime.flow);
  massage_task::real::attach_motion_flow_services(node, runtime, orchestrator);
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  for (const std::string endpoint : {"/massage_task/initial_to_ready", "/massage_task/return_to_initial", "/massage_task/return_to_ready"})
  {
    auto client = node->create_client<Trigger>(endpoint);
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(1)));
    auto pending = client->async_send_request(std::make_shared<Trigger::Request>());
    ASSERT_EQ(executor.spin_until_future_complete(pending, std::chrono::seconds(1)),
              rclcpp::FutureReturnCode::SUCCESS);
    const auto response = pending.get();
    EXPECT_FALSE(response->success);
    EXPECT_NE(response->message.find("flow_free_space_confirmed"), std::string::npos);
  }
  EXPECT_TRUE(rig.plans.empty());
  EXPECT_TRUE(rig.executions.empty());
  executor.remove_node(node);
}

TEST_F(RealMotionFlowTest, InvalidReadyDimensionsFailBeforeRobotObservation)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("flow_ready_joint_positions", std::vector<double>{0.1, 0.2})});
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("flow_bad_ready_fixture", options);
  flow_test::Rig rig;
  auto runtime = massage_task::real::make_real_motion_flow(node, rig.planner, rig.executor, 5.0);
  EXPECT_EQ(runtime.flow->validate_start(true).error, massage_task::FlowError::kNotConfigured);
  EXPECT_TRUE(rig.plans.empty());
}
}  // namespace
