#ifndef CIRC_PLANNER_HPP_
#define CIRC_PLANNER_HPP_

#include <string>
#include "massage_motion/moveit_planner_base.hpp"
#include <variant>

namespace massage_motion
{

// 单段 Pilz CIRC；完整圆须由手法规划器检查全圆，不能复用半圆结果。
class CircPlanner : public MoveItPlannerBase
{
public:
    using MoveItPlannerBase::MoveItPlannerBase;

protected:
    MotionType supported_motion_type() const override;
    std::string planner_id() const override;
    ValidationResult configure_target(
        const MotionRequest & request) override;
};


}

#endif // CIRC_PLANNER_HPP_
