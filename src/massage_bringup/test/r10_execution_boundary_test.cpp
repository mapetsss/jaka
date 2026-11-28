#include <gtest/gtest.h>
#include "massage_bringup/r10_execution_boundary.hpp"

// Mutation: requiring success to classify clean zero-dispatch makes failed and
// canceled unsent attempts retain the field executor forever. Call the actual
// production decision; never launch the field program or reproduce its loop.
TEST(R10ExecutionBoundary, CleanFailureDoesNotRetainExecutorAndPendingMotionDoes)
{
  using namespace massage_motion;
  struct Case {
    const char * name;
    bool success;
    MotionSubmission submission;
    StopEvidence stop;
    ExecutionResponsibility responsibility;
    bool retain;
  };
  const Case cases[] = {
    {"clean rejected before send", false, MotionSubmission::NotSubmitted,
      StopEvidence::Unobserved, ExecutionResponsibility::None, false},
    {"clean canceled before send", false, MotionSubmission::NotSubmitted,
      StopEvidence::Unobserved, ExecutionResponsibility::None, false},
    {"clean successful no-op", true, MotionSubmission::NotSubmitted,
      StopEvidence::Unobserved, ExecutionResponsibility::None, false},
    {"successful completed motion", true, MotionSubmission::Submitted,
      StopEvidence::Confirmed, ExecutionResponsibility::None, false},
    {"stopped failed motion", false, MotionSubmission::Submitted,
      StopEvidence::Confirmed, ExecutionResponsibility::None, false},
    {"busy request retains older owner", false, MotionSubmission::NotSubmitted,
      StopEvidence::Unobserved, ExecutionResponsibility::Pending, true},
    {"unconfirmed backend completion", false, MotionSubmission::Submitted,
      StopEvidence::Unconfirmed, ExecutionResponsibility::Pending, true},
    {"ambiguous send", false, MotionSubmission::Unknown,
      StopEvidence::Unconfirmed, ExecutionResponsibility::Pending, true}
  };
  for (const auto & item : cases) {
    SCOPED_TRACE(item.name);
    const ExecutionResult result{item.success,
      item.success ? ExecutionError::kNone : ExecutionError::kRejected, 0,
      item.name, item.success ? ExecutionStatus::kSucceeded : ExecutionStatus::kFailed,
      {item.submission, item.stop}, item.responsibility};
    EXPECT_EQ(massage_bringup::r10_requires_executor_retention(result), item.retain);
    EXPECT_EQ(result.evidence.submission, item.submission);
    EXPECT_EQ(result.evidence.stop, item.stop);
    EXPECT_EQ(result.responsibility, item.responsibility);
    EXPECT_EQ(result.success, item.success);
  }
}
