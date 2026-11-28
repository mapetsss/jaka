#ifndef MASSAGE_TASK__TRAJECTORY_CHECK_POLICY_HPP_
#define MASSAGE_TASK__TRAJECTORY_CHECK_POLICY_HPP_

namespace massage_task
{
// Entry PTP may rotate toward alignment; contact/retreat paths must keep it.
enum class AlignmentCheck
{
  kNone,
  kEndpoint,
  kEverySample
};
} // namespace massage_task

#endif
