#pragma once
#include "massage_motion/execution_types.hpp"

namespace massage_bringup
{
// Private serial R10 owner: a clean unsent attempt still reaches the ordinary
// success/failure branch, without claiming an observed physical stop.
inline bool r10_requires_executor_retention(const massage_motion::ExecutionResult & result)
{
  const bool clean_no_motion =
    result.responsibility == massage_motion::ExecutionResponsibility::None &&
    result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted &&
    result.evidence.stop == massage_motion::StopEvidence::Unobserved;
  return result.responsibility == massage_motion::ExecutionResponsibility::Pending ||
    (!result.stop_confirmed() && !clean_no_motion);
}
}  // namespace massage_bringup
