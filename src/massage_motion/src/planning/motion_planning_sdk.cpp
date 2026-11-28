#include "massage_motion/motion_planning_sdk.hpp"

namespace massage_motion
{

MotionPlanningSdk::MotionPlanningSdk(
        const rclcpp::Node::SharedPtr & node,
        const PlannerConfig & planner_config)
{
    planners_.emplace(
        MotionType::kPtp,
        std::make_unique<PtpPlanner>(node, planner_config)
    );

    planners_.emplace(
        MotionType::kLin,
        std::make_unique<LinPlanner>(node, planner_config)
    );

    planners_.emplace(
        MotionType::kCirc,
        std::make_unique<CircPlanner>(node, planner_config)
    );
}

PlanResult MotionPlanningSdk::plan(const MotionRequest & request)
{
    const auto iterator = planners_.find(request.motion_type);
    if (iterator == planners_.end() || !iterator->second)
    {
        PlanResult result;
        result.error = MotionError::kUnsupportedMotion;
        result.message = "request=" + request.request_id +
            " stage=dispatch 未注册动作类型=" + to_string(request.motion_type);
        return result;
    }

    return iterator->second->plan(request);
}

}
