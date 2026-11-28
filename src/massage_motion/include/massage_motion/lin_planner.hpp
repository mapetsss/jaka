#ifndef LIN_PLANNER_HPP_
#define LIN_PLANNER_HPP_


#include <string>
#include <variant>
#include "massage_motion/moveit_planner_base.hpp"

namespace massage_motion
{

// 单段 Pilz LIN；周期往返和保持须由手法规划器完整展开。
class LinPlanner : public MoveItPlannerBase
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

#endif // LIN_PLANNER_HPP_
