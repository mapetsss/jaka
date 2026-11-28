#include "technique_sim_fixture_support.hpp"
#include "technique_task_sim_runtime.hpp"
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace
{
class TracingTrajectoryExecutor final : public massage_motion::ITrajectoryExecutor
{
public:
  TracingTrajectoryExecutor(
    std::shared_ptr<massage_motion::ITrajectoryExecutor> delegate,
    rclcpp::Logger logger)
  : delegate_(std::move(delegate)), logger_(logger)
  {
    if (!delegate_)
    {
      throw std::invalid_argument("仿真轨迹执行器缺少底层 MoveIt 执行器");
    }
  }

  massage_motion::ExecutionResult execute(
    const massage_motion::ExecutionRequest & request) override
  {
    const int active = active_executions_.fetch_add(1) + 1;
    int observed = maximum_concurrent_.load();
    while (active > observed &&
      !maximum_concurrent_.compare_exchange_weak(observed, active))
    {
    }
    RCLCPP_INFO(
      logger_, "TECHNIQUE_EXECUTION_BEGIN request=%s motion=%s active=%d",
      request.request_id.c_str(),
      massage_motion::to_string(request.motion_type).c_str(), active);
    if (const auto * target = std::get_if<massage_motion::PoseTarget>(&request.motion_target);
      target && target->linear_hold_duration > 0.0)
    {
      const auto & points = request.robot_trajectory.joint_trajectory.points;
      unsigned int cycle = 0U;
      for (std::size_t i = 1U; i < points.size(); ++i)
      {
        const double begin = points[i-1].time_from_start.sec + points[i-1].time_from_start.nanosec * 1e-9;
        const double end = points[i].time_from_start.sec + points[i].time_from_start.nanosec * 1e-9;
        if (points[i].positions == points[i-1].positions && end > begin &&
          std::abs(end - begin - target->linear_hold_duration) < 2e-9)
          RCLCPP_INFO(logger_, "SIM_PRESS_HOLD_INTERVAL request=%s cycle=%u begin=%.9f end=%.9f duration=%.9f",
            request.request_id.c_str(), ++cycle, begin, end, end - begin);
      }
    }
    const auto result = delegate_->execute(request);
    const int remaining = active_executions_.fetch_sub(1) - 1;
    RCLCPP_INFO(
      logger_, "TECHNIQUE_EXECUTION_END request=%s motion=%s success=%s "
      "status=%d active=%d",
      request.request_id.c_str(),
      massage_motion::to_string(request.motion_type).c_str(),
      result.success ? "true" : "false",
      static_cast<int>(result.status), remaining);
    return result;
  }

  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return delegate_->execution_responsibility();}
  massage_motion::CancelRequestResult request_cancel() override
  {return delegate_->request_cancel();}
  bool cancel() override
  {
    return delegate_->cancel();
  }

  massage_motion::ExecutionStatus status() const override
  {
    return delegate_->status();
  }

  int maximum_concurrent() const
  {
    return maximum_concurrent_.load();
  }

private:
  std::shared_ptr<massage_motion::ITrajectoryExecutor> delegate_;
  rclcpp::Logger logger_;
  std::atomic_int active_executions_{0};
  std::atomic_int maximum_concurrent_{0};
};

}  // 匿名命名空间

int run_observed_technique_sim(int argc, char ** argv, bool inject_suffix)
{
  const char * raw_domain = std::getenv("ROS_DOMAIN_ID");
  const char * localhost = std::getenv("ROS_LOCALHOST_ONLY");
  const std::string_view domain_text(raw_domain ? raw_domain : "");
  int domain = 0;
  const auto parsed = std::from_chars(
    domain_text.data(), domain_text.data() + domain_text.size(), domain);
  if (parsed.ec != std::errc{} || parsed.ptr != domain_text.data() + domain_text.size() ||
    domain < 1 || domain > 101 || domain == 66 ||
    !localhost || std::string_view(localhost) != "1")
  {
    std::cerr << "Simulation fixture requires an explicitly isolated non-hardware "
      "ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1; ROS was not initialized.\n";
    return 2;
  }
  massage_task::TechniqueSimAssembly assembly;
  std::shared_ptr<TracingTrajectoryExecutor> tracing;
  assembly.decorate_executor = [&](auto executor, auto logger) {
    tracing = std::make_shared<TracingTrajectoryExecutor>(std::move(executor), logger);
    return tracing;
  };
  assembly.on_shutdown = [&](auto logger) {
    RCLCPP_INFO(logger, "TECHNIQUE_TASK_SIM_STOP max_concurrent_execution=%d",
      tracing->maximum_concurrent());
  };
  if (inject_suffix)
  {
    assembly.decorate_cache_check = [](auto real_check, auto logger) {
      auto count = std::make_shared<std::size_t>(0U);
      return [real_check, logger, count](const moveit_msgs::msg::RobotTrajectory & trajectory) {
        auto checked = real_check(trajectory);
        if (++*count == 5U && checked.decision == massage_task::ReuseDecision::kReuse)
        {
          RCLCPP_INFO(logger, "SIM_TEST_INJECT_CACHE_REPLAN confirmed boundary before push return");
          checked.decision = massage_task::ReuseDecision::kReplan;
          checked.message = "隔离夹具：使未执行后缀失效";
        }
        return checked;
      };
    };
  }
  return massage_task::run_technique_sim_node(argc, argv, assembly);
}
