#include "likon_native_force/existing_native_bridge.hpp"

#include <chrono>
#include <cmath>

namespace likon_native_force
{
namespace
{
double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
} // namespace

ExistingNativeBridge::ExistingNativeBridge(
    std::shared_ptr<massage_motion::IComplianceController> native, std::string owned_session_id)
: native_(std::move(native)), owned_session_id_(std::move(owned_session_id))
{
}

Capabilities ExistingNativeBridge::capabilities() const
{
  Capabilities value;
  value.native_lifecycle = native_ && native_->capabilities().force_target_management;
  // Hold triggering needs the separately leased Cartesian action. Acquisition
  // timestamps, event-scoped bounds and local watchdog/reverse are not supplied
  // by the current public controller contract. Do not turn these on by config.
  return value;
}

Result ExistingNativeBridge::make_start_request(
    const Request &request, const massage_motion::ComplianceRequest &verified_policy,
    double cabinet_force_sign, massage_motion::ComplianceRequest &output) const
{
  const auto valid = validate(request);
  if (!valid.success)
    return valid;
  if (!native_ || !native_->capabilities().force_target_management)
    return {false, "native force controller unavailable"};
  if (cabinet_force_sign != -1.0 && cabinet_force_sign != 1.0)
    return {false, "verified cabinet_force_sign must be +/-1"};
  if (request.inward_normal != Vector3{0.0, 0.0, -1.0})
    return {false, "existing strict native adapter only binds world -Z approach/release"};
  if (!verified_policy.require_release_confirmation || !verified_policy.mode_switch_confirmed ||
      !verified_policy.sensor_frame_confirmed || verified_policy.expected_tool_id < 0)
    return {false, "existing strict release/tool/frame policy missing; no inferred confirmations"};
  if (verified_policy.request_id != request.session_id || request.session_id != owned_session_id_)
    return {false, "task and existing native policy/ownership session mismatch"};
  // Existing max_linear_displacement/timeout cover the WHOLE session. Preserve
  // the independently verified policy; do not reinterpret them as 40 mm/5 s.
  if (!std::isfinite(verified_policy.max_linear_displacement) ||
      verified_policy.max_linear_displacement <= 0.0 ||
      !std::isfinite(verified_policy.timeout) || verified_policy.timeout <= 0.0)
    return {false, "existing whole-session displacement/timeout policy required"};
  auto candidate = verified_policy;
  candidate.enabled_axes = {false, false, true, false, false, false};
  candidate.target_wrench = {0.0, 0.0, cabinet_target(request.target.contact_n, cabinet_force_sign),
                             0.0, 0.0, 0.0};
  // Speed belongs to JakaNativeForceConfig in the current implementation;
  // configure THAT object from request.speed_m_s * 1000 at future merge time.
  // This mapping alone is deliberately not an execution permission.
  output = std::move(candidate);
  return {true, "parameter mapping only; continuous preflight remains unsupported"};
}

BridgeOperation ExistingNativeBridge::execute(const Command &command)
{
  BridgeOperation operation;
  operation.receipt.command = command;
  operation.receipt.submitted_s = steady_seconds();
  const auto reject = [&](const std::string &reason) {
    operation.receipt.outcome = Outcome::kRejected;
    operation.receipt.message = reason;
    operation.receipt.returned_s = steady_seconds();
    return operation;
  };
  if (!native_ || owned_session_id_.empty() || command.session_id != owned_session_id_ ||
      native_->force_session_id() != owned_session_id_)
    return reject("foreign/unconfirmed existing native session; no call sent");
  if (command.sequence == 0U || command.sequence <= last_sequence_)
    return reject("duplicate/old sequence; no call sent");
  const double submitted_s = operation.receipt.submitted_s;
  if (command.task_id.empty() || command.revision == 0U || !std::isfinite(command.issued_s) ||
      !std::isfinite(command.deadline_s) || submitted_s < command.issued_s ||
      submitted_s >= command.deadline_s)
    return reject("missing task identity or expired command; no call sent");
  if (command.kind != CommandKind::kStopNative && command.kind != CommandKind::kBeginRelease &&
      command.kind != CommandKind::kCompleteRelease)
    return reject("unsupported/unbound motion/target/local protection operation; no call sent");
  // One serialized call through the existing controller. This adapter never
  // tries another thread/session to bypass a blocking operation.
  last_sequence_ = command.sequence;
  try
  {
    if (command.kind == CommandKind::kStopNative)
      operation.native_operation = native_->stop();
    else if (command.kind == CommandKind::kBeginRelease)
      operation.native_operation = native_->begin_release();
    else
      operation.native_operation = native_->complete_release();
    const auto &native = *operation.native_operation;
    using Delivery = massage_motion::CommandDelivery;
    using NativeOutcome = massage_motion::CommandOutcome;
    const bool unknown = native.evidence.delivery == Delivery::kUnknown ||
                         native.evidence.outcome == NativeOutcome::kUnknown;
    const bool accepted = native.result.success &&
                          native.evidence.delivery == Delivery::kReplyReceived &&
                          native.evidence.outcome == NativeOutcome::kSucceeded;
    operation.receipt.outcome = unknown ? Outcome::kUnknown :
        (accepted ? Outcome::kAccepted : Outcome::kRejected);
    operation.receipt.backend_error = native.result.backend_error_code;
    operation.receipt.message = native.result.message;
  }
  catch (const std::exception &error)
  {
    operation.receipt.outcome = Outcome::kUnknown;
    operation.receipt.message =
        std::string("existing native operation exception; recovery retained: ") + error.what();
  }
  operation.receipt.returned_s = steady_seconds();
  return operation;
}
} // namespace likon_native_force
