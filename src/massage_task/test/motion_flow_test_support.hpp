#ifndef MASSAGE_TASK_TEST__MOTION_FLOW_TEST_SUPPORT_HPP_
#define MASSAGE_TASK_TEST__MOTION_FLOW_TEST_SUPPORT_HPP_

#include "massage_task/motion_flow.hpp"

namespace flow_test
{
// 全部位置为离线测试合成数据，不用于实机配置。
inline massage_motion::MotionTarget target(double x, double y)
{
  return massage_motion::JointTarget{{x, y}};
}

inline massage_motion::MotionRequest leg(double x, double y)
{
  massage_motion::MotionRequest request;
  request.request_id = "offline_flow";
  request.target = target(x, y);
  return request;
}

struct Rig
{
  class Planner final : public massage_motion::IMotionPlanner
  {
  public:
    explicit Planner(Rig &rig) : rig_(rig) {}
    massage_motion::PlanResult plan(const massage_motion::MotionRequest &request) override
    {
      rig_.plans.push_back(request);
      if (rig_.on_plan)
        rig_.on_plan(request);
      massage_motion::PlanResult result;
      result.success = !rig_.planning_fails;
      result.planner_id = "offline_fixture";
      auto &trajectory = result.trajectory.joint_trajectory;
      trajectory.joint_names = rig_.config.joint_names;
      trajectory.points.resize(2U);
      trajectory.points[0].positions = request.start_state->joint_state.position;
      if (const auto *joint = std::get_if<massage_motion::JointTarget>(&request.target))
        trajectory.points[1].positions = joint->positions;
      else
      {
        const auto &pose = std::get<massage_motion::PoseTarget>(request.target).pose;
        trajectory.points[1].positions = {pose.pose.position.x, pose.pose.position.y};
      }
      trajectory.points[1].time_from_start.sec = 1;
      if (rig_.invalid_path)
        trajectory.points.clear();
      return result;
    }
  private:
    Rig &rig_;
  };

  class Executor final : public massage_motion::ITrajectoryExecutor
  {
  public:
    explicit Executor(Rig &rig) : rig_(rig) {}
    massage_motion::ExecutionResult execute(const massage_motion::ExecutionRequest &request) override
    {
      rig_.executions.push_back(request);
      if (rig_.on_execute)
        rig_.on_execute(request);
      massage_motion::ExecutionResult result;
      result.success = !rig_.execution_fails;
      result.error = result.success ? massage_motion::ExecutionError::kNone :
                                     massage_motion::ExecutionError::kExecutionFailed;
      result.status = result.success ? massage_motion::ExecutionStatus::kSucceeded :
                                      massage_motion::ExecutionStatus::kFailed;
      result.evidence.submission = massage_motion::MotionSubmission::Submitted;
      result.evidence.stop = rig_.stop_confirmed ? massage_motion::StopEvidence::Confirmed :
                                                 massage_motion::StopEvidence::Unconfirmed;
      result.responsibility = rig_.pending ? massage_motion::ExecutionResponsibility::Pending :
                                            massage_motion::ExecutionResponsibility::None;
      if (result.success && !rig_.miss_endpoint)
      {
        if (const auto *joint = std::get_if<massage_motion::JointTarget>(&request.motion_target))
        {
          rig_.actual.state.joint_state.position = joint->positions;
          rig_.actual.tcp->pose.position.x = joint->positions[0];
          rig_.actual.tcp->pose.position.y = joint->positions[1];
        }
        else
        {
          rig_.actual.tcp = std::get<massage_motion::PoseTarget>(request.motion_target).pose;
          rig_.actual.state.joint_state.position = {
            rig_.actual.tcp->pose.position.x, rig_.actual.tcp->pose.position.y};
        }
      }
      return result;
    }
    massage_motion::CancelRequestResult request_cancel() override
    {
      ++rig_.cancel_calls;
      return {massage_motion::CancelPropagation::Requested, massage_motion::ExecutionError::kNone, 0, {}};
    }
    massage_motion::ExecutionResponsibility execution_responsibility() const override
    {
      return rig_.pending ? massage_motion::ExecutionResponsibility::Pending :
                            massage_motion::ExecutionResponsibility::None;
    }
    massage_motion::ExecutionStatus status() const override
    {
      return massage_motion::ExecutionStatus::kIdle;
    }
  private:
    Rig &rig_;
  };

  Rig()
  {
    config.initial_target = target(0.1, 0.2);
    config.ready_target = target(0.3, 0.4);
    config.joint_names = {"joint_1", "joint_2"};
    actual.valid = actual.powered = actual.enabled = actual.motion_allowed = actual.idle = true;
    actual.mode_valid = actual.force_disabled = true;
    actual.recovery_required = false;
    actual.source = "offline_source";
    actual.state.is_diff = false;
    actual.state.joint_state.name = config.joint_names;
    actual.state.joint_state.position = {0.7, 0.8};
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "world";
    pose.pose.position.x = 0.7;
    pose.pose.position.y = 0.8;
    pose.pose.orientation.w = 1.0;
    actual.tcp = pose;
    planner = std::make_shared<Planner>(*this);
    executor = std::make_shared<Executor>(*this);
  }

  massage_task::FlowObservation observe()
  {
    auto result = actual;
    result.sequence = frozen_sample ? 1U : ++sequence;
    result.sampled_at = frozen_sample ? frozen_at : std::chrono::steady_clock::now();
    if (stale)
      result.sampled_at -= std::chrono::seconds(1);
    return result;
  }
  std::shared_ptr<massage_task::MotionFlow> flow()
  {
    return std::make_shared<massage_task::MotionFlow>(config, planner, executor,
        [this] { return observe(); });
  }
  massage_task::TechniqueHandoff handoff()
  {
    massage_task::TechniqueHandoff value;
    value.success = value.motion_ended = value.control_released = value.configuration_restored = true;
    value.stop_confirmed = true;
    value.release_required = false;
    value.recovery_required = false;
    value.actual_exit = observe();
    return value;
  }
  massage_task::TechniqueFlowContract contract(double x, double y, double to_x, double to_y)
  {
    massage_task::TechniqueFlowContract value;
    value.supported = true;
    value.entry_target = target(x, y);
    value.entry_path = std::vector<massage_motion::MotionRequest>{leg(x, y)};
    value.exit_route.local_exit_required = false;
    value.exit_route.path = std::vector<massage_motion::MotionRequest>{leg(to_x, to_y)};
    return value;
  }
  massage_task::MotionFlowConfig config;
  massage_task::FlowObservation actual;
  std::shared_ptr<Planner> planner;
  std::shared_ptr<Executor> executor;
  std::vector<massage_motion::MotionRequest> plans;
  std::vector<massage_motion::ExecutionRequest> executions;
  std::function<void(const massage_motion::MotionRequest &)> on_plan;
  std::function<void(const massage_motion::ExecutionRequest &)> on_execute;
  std::chrono::steady_clock::time_point frozen_at{std::chrono::steady_clock::now()};
  std::uint64_t sequence{0U};
  bool stale{false};
  bool frozen_sample{false};
  bool planning_fails{false};
  bool invalid_path{false};
  bool execution_fails{false};
  bool miss_endpoint{false};
  bool stop_confirmed{true};
  bool pending{false};
  std::size_t cancel_calls{0U};
};
}  // namespace flow_test
#endif  // MASSAGE_TASK_TEST__MOTION_FLOW_TEST_SUPPORT_HPP_
