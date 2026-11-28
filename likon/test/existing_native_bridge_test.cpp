#include "likon_native_force/existing_native_bridge.hpp"
#include "test_support.hpp"

#include <chrono>

namespace likon_native_force::test
{
class NativeDouble final : public massage_motion::IComplianceController
{
public:
  int calls{0};
  std::string id{"offline_fixture/1"};
  massage_motion::ComplianceOperationResult result;

  NativeDouble()
  {
    result.result.success = true;
    result.result.message = "test receipt; physical stop deliberately absent";
    result.evidence.delivery = massage_motion::CommandDelivery::kReplyReceived;
    result.evidence.outcome = massage_motion::CommandOutcome::kSucceeded;
  }

  massage_motion::ComplianceCapabilities capabilities() const override
  {
    return {false, true};
  }

  massage_motion::ComplianceOperationResult
  start(const massage_motion::ComplianceRequest &) override
  {
    ++calls;
    return result;
  }

  massage_motion::ComplianceOperationResult stop() override
  {
    ++calls;
    return result;
  }

  massage_motion::ComplianceOperationResult begin_release() override
  {
    ++calls;
    return result;
  }

  massage_motion::ComplianceOperationResult complete_release() override
  {
    ++calls;
    return result;
  }

  std::string force_session_id() const override
  {
    return id;
  }

  massage_motion::ComplianceFeedback feedback() const override
  {
    return result.snapshot;
  }

  massage_motion::ComplianceStatus status() const override
  {
    return massage_motion::ComplianceStatus::kIdle;
  }
};

Command cleanup_command(CommandKind kind)
{
  Command value;
  value.kind = kind;
  value.task_id = "offline_fixture";
  value.revision = 1U;
  value.session_id = "offline_fixture/1";
  value.sequence = 1U;
  value.issued_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  value.deadline_s = value.issued_s + 1.0;
  return value;
}

TEST(ExistingBridge, ContinuousExecutionRejectedWithoutCallingUnderlyingController)
{
  const auto native = std::make_shared<NativeDouble>();
  ExistingNativeBridge bridge(native, native->id);
  EXPECT_TRUE(bridge.capabilities().native_lifecycle);
  EXPECT_FALSE(preflight(request(), bridge.capabilities()).success);
  for (auto kind : {CommandKind::kStartNative, CommandKind::kApproach,
                    CommandKind::kInstallSchedule, CommandKind::kMassage, CommandKind::kRecover,
                    CommandKind::kStopMotion, CommandKind::kUnload, CommandKind::kRetreat})
  {
    EXPECT_EQ(bridge.execute(cleanup_command(kind)).receipt.outcome, Outcome::kRejected);
  }
  EXPECT_EQ(native->calls, 0);
}

TEST(ExistingBridge, OriginalEvidenceAndBackendErrorSurviveStop)
{
  const auto native = std::make_shared<NativeDouble>();
  ExistingNativeBridge bridge(native, native->id);
  auto receipt = bridge.execute(cleanup_command(CommandKind::kStopNative));
  ASSERT_TRUE(receipt.native_operation);
  EXPECT_EQ(receipt.receipt.outcome, Outcome::kAccepted);
  EXPECT_FALSE(receipt.native_operation->snapshot.stop_confirmed);
  EXPECT_FALSE(receipt.native_operation->snapshot.separated);
  native->result.result.success = false;
  native->result.result.backend_error_code = -83;
  native->result.evidence.outcome = massage_motion::CommandOutcome::kFailed;
  auto next = cleanup_command(CommandKind::kBeginRelease);
  next.sequence = 2U;
  receipt = bridge.execute(next);
  EXPECT_EQ(receipt.receipt.outcome, Outcome::kRejected);
  EXPECT_EQ(receipt.receipt.backend_error, -83);
}

TEST(ExistingBridge, DuplicateForeignAndExpiredCleanupNeverCallsSdk)
{
  const auto native = std::make_shared<NativeDouble>();
  ExistingNativeBridge bridge(native, native->id);
  auto command = cleanup_command(CommandKind::kStopNative);
  ASSERT_EQ(bridge.execute(command).receipt.outcome, Outcome::kAccepted);
  EXPECT_EQ(bridge.execute(command).receipt.outcome, Outcome::kRejected);
  command.sequence = 2U;
  command.session_id = "foreign";
  EXPECT_EQ(bridge.execute(command).receipt.outcome, Outcome::kRejected);
  command.session_id = native->id;
  command.deadline_s = command.issued_s - 1.0;
  EXPECT_EQ(bridge.execute(command).receipt.outcome, Outcome::kRejected);
  EXPECT_EQ(native->calls, 1);
}

TEST(ExistingBridge, UnknownDeliveryIsNeverRewrittenAsSuccess)
{
  const auto native = std::make_shared<NativeDouble>();
  native->result.evidence.delivery = massage_motion::CommandDelivery::kUnknown;
  ExistingNativeBridge bridge(native, native->id);
  EXPECT_EQ(bridge.execute(cleanup_command(CommandKind::kStopNative)).receipt.outcome,
            Outcome::kUnknown);
}

TEST(ExistingBridge, MappingPreservesWholeSessionBoundsAndStrictPolicy)
{
  const auto native = std::make_shared<NativeDouble>();
  ExistingNativeBridge bridge(native, native->id);
  massage_motion::ComplianceRequest policy;
  massage_motion::ComplianceRequest output;
  EXPECT_FALSE(bridge.make_start_request(request(), policy, -1.0, output).success);
  policy.request_id = request().session_id;
  policy.require_release_confirmation = true;
  policy.mode_switch_confirmed = true;
  policy.sensor_frame_confirmed = true;
  policy.expected_tool_id = 7;
  policy.max_linear_displacement = 0.012;  // Fixture only; not broadened to 40 mm.
  policy.timeout = 12.0;                  // Fixture only; not reset to 5 s.
  ASSERT_TRUE(bridge.make_start_request(request(), policy, -1.0, output).success);
  EXPECT_DOUBLE_EQ(output.target_wrench[2], -4.0);
  EXPECT_DOUBLE_EQ(output.max_linear_displacement, 0.012);
  EXPECT_DOUBLE_EQ(output.timeout, 12.0);
  EXPECT_TRUE(output.require_release_confirmation);
  EXPECT_EQ(native->calls, 0);
}
} // namespace likon_native_force::test
