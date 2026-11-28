#ifndef MOTION_PLANNING_SDK_HPP_
#define MOTION_PLANNING_SDK_HPP_

#include <map>
#include <memory>

#include "massage_motion/motion_types.hpp"
#include "massage_motion/lin_planner.hpp"
#include "massage_motion/circ_planner.hpp"
#include "massage_motion/ptp_planner.hpp"

namespace massage_motion
{

// 按运动类型分派，不保存业务任务进度。各后端自行保护同一实例的规划状态。
class MotionPlanningSdk final : public IMotionPlanner
{
public:
    MotionPlanningSdk(
        const rclcpp::Node::SharedPtr & node,
        const PlannerConfig & planner_config);

    PlanResult plan(const MotionRequest & request) override;

private:
    std::map<MotionType, std::unique_ptr<IMotionPlanner>> planners_;
};

} // namespace massage_motion


#endif // MOTION_PLANNING_SDK_HPP_