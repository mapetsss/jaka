#ifndef MASSAGE_TASK__TASK_ERROR_HPP_
#define MASSAGE_TASK__TASK_ERROR_HPP_
#include <cstdint>
namespace massage_task
{
enum class MassageTaskError : std::int32_t
{
  kNone = 0,
  kBusy,
  kInvalidRequest,
  kAuthorizationRequired,
  kSceneFailed,
  kPlanningFailed,
  kExecutionFailed,
  kToolAlignmentFailed,
  kFtValidationFailed,
  kComplianceFailed,
  kUnsupportedComplianceMode,
  kContactNotDetected,
  kTargetForceNotReached,
  kForceLimitExceeded,
  kCanceled,
  kRecoveryFailed,
};
}
#endif
