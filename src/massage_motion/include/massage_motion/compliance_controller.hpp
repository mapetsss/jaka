#ifndef MASSAGE_MOTION__COMPLIANCE_CONTROLLER_HPP_
#define MASSAGE_MOTION__COMPLIANCE_CONTROLLER_HPP_

#include "massage_motion/compliance_types.hpp"
#include <chrono>
#include <thread>

namespace massage_motion
{

// 柔顺控制器与轨迹规划器是并列能力，不存在继承关系。
// 仿真控制器和 JAKA 真机适配器都必须遵守此接口。
class IComplianceController
{
public:
    virtual ~IComplianceController() = default;

    virtual ComplianceCapabilities capabilities() const
    {
        return {};
    }

    // start/stop/release 可能阻塞等待后端确认；调用者必须保证节点回调可独立调度。
    // start 取得柔顺控制权；stop 成功不自动意味着卸力、脱离或恢复完成。
    virtual ComplianceOperationResult start(
        const ComplianceRequest & request) = 0;

    virtual ComplianceOperationResult stop() = 0;
    virtual ComplianceOperationResult begin_release()
    {return unsupported_operation("BEGIN_RELEASE", "guarded release unsupported");}
    virtual ComplianceOperationResult complete_release()
    {return unsupported_operation("COMPLETE_RELEASE", "measured separation unsupported");}
    virtual std::string force_session_id() const {return {};}

    // Legacy bool callers consume only this operation's result, never a second read.
    virtual bool update_reference(const ComplianceReference & reference)
    {return update_reference_with_result(reference).result.success;}

    // Backends must override the atomic operation; an old bool override cannot
    // provide its missing command evidence/snapshot through a neighboring query.
    virtual ComplianceOperationResult update_reference_with_result(const ComplianceReference &)
    {return unsupported_operation("REFERENCE", "reference tracking unsupported");}

    virtual ComplianceFeedback feedback() const = 0;

    // Task workers can wait for a new physical batch without repeatedly polling latest.
    // The bound also lets cancellation/stale deadlines progress when no sample arrives.
    virtual void wait_for_feedback(int64_t, double maximum_wait_s) const
    {std::this_thread::sleep_for(std::chrono::duration<double>(maximum_wait_s));}

    virtual bool reset() {return reset_with_result().result.success;}

    // 只复位软件状态；严格接触租约仍在时必须拒绝，不能借复位解除恢复门禁。
    virtual ComplianceOperationResult reset_with_result()
    {return unsupported_operation("RESET", "backend reset unsupported");}

    virtual ComplianceStatus status() const = 0;

private:
    static ComplianceOperationResult unsupported_operation(
        const char * operation, const char * reason)
    {
        ComplianceOperationResult value;
        value.result = {false, ComplianceError::kUnsupportedOperation, 0, reason};
        value.evidence = {operation, CommandDelivery::kNotSent, CommandOutcome::kRejected,
            reason, false, {}};
        return value;
    }

};

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__COMPLIANCE_CONTROLLER_HPP_
