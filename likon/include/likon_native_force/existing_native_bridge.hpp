#ifndef LIKON_NATIVE_FORCE__EXISTING_NATIVE_BRIDGE_HPP_
#define LIKON_NATIVE_FORCE__EXISTING_NATIVE_BRIDGE_HPP_

#include "likon_native_force/control.hpp"
#include "massage_motion/compliance_controller.hpp"

#include <memory>

namespace likon_native_force
{
struct BridgeOperation
{
  Receipt receipt;
  std::optional<massage_motion::ComplianceOperationResult> native_operation;
};

// Mapping/cleanup boundary for an EXISTING native controller owned by the caller.
// Never constructs an SDK, node or session. No continuous execution is enabled:
// the current driver does not implement the required local contracts.
class ExistingNativeBridge
{
public:
  ExistingNativeBridge(std::shared_ptr<massage_motion::IComplianceController> native,
                       std::string owned_session_id);
  Capabilities capabilities() const;
  Result make_start_request(const Request &request,
                            const massage_motion::ComplianceRequest &verified_policy,
                            double cabinet_force_sign,
                            massage_motion::ComplianceRequest &output) const;
  // Only STOP/BEGIN_RELEASE/COMPLETE_RELEASE bind current public operations.
  // Their original receipt and physical snapshot remain intact for the caller.
  BridgeOperation execute(const Command &command);

private:
  std::shared_ptr<massage_motion::IComplianceController> native_;
  std::string owned_session_id_;
  std::uint64_t last_sequence_{0U};
};
} // namespace likon_native_force
#endif // LIKON_NATIVE_FORCE__EXISTING_NATIVE_BRIDGE_HPP_
