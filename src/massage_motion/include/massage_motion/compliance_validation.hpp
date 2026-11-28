#ifndef MASSAGE_MOTION__COMPLIANCE_VALIDATION_HPP_
#define MASSAGE_MOTION__COMPLIANCE_VALIDATION_HPP_

#include "massage_motion/compliance_types.hpp"

namespace massage_motion
{

// 不访问硬件；严格释放只在 require_release_confirmation=true 时校验。
// 普通会话未使用的释放字段可为 0，后端还须核对支持能力和现场反馈。
ComplianceValidationResult validate_compliance_request(
    const ComplianceRequest & request);

// 独立 commissioning 操作的保守软件包络；不产生模式回切的物理证据。
ComplianceValidationResult validate_force_commissioning_request(
    const ComplianceRequest & request);

}  // namespace massage_motion

#endif  // MASSAGE_MOTION__COMPLIANCE_VALIDATION_HPP_
