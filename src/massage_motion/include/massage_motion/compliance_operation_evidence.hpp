#ifndef MASSAGE_MOTION__COMPLIANCE_OPERATION_EVIDENCE_HPP_
#define MASSAGE_MOTION__COMPLIANCE_OPERATION_EVIDENCE_HPP_
#include <optional>
#include <string>

namespace massage_motion
{
enum class CommandDelivery { kNotSent, kReplyReceived, kUnknown };
enum class CommandOutcome { kNotAttempted, kRejected, kSucceeded, kFailed, kUnknown };
// Missing identity is unavailable, never an inferred empty/idle session.
struct CommandIdentity
{
  std::optional<std::string> logical_request_id;
  std::optional<std::string> target_session_id;
};
struct ComplianceOperationEvidence
{
  std::string operation;
  CommandDelivery delivery{CommandDelivery::kUnknown};
  CommandOutcome outcome{CommandOutcome::kUnknown};
  std::string reason;
  bool recovery_required{false};
  CommandIdentity command_identity;
};
}  // namespace massage_motion
#endif
