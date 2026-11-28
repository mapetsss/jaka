#ifndef MASSAGE_MOTION__FORCE_CONTROL_PREPARATION_HPP_
#define MASSAGE_MOTION__FORCE_CONTROL_PREPARATION_HPP_
#include "massage_motion/compliance_controller.hpp"
#include "massage_motion/execution_types.hpp"
#include <functional>
namespace massage_motion {
// A preparation substate of the existing task owner; it never starts force or motion.
class IForceControlPreparation {
public:
  // Synchronous, per call, never retained. Observers copy the returned value and
  // must not reenter the controller or preparation owner.
  using ConfigurationObserver=std::function<void(const ComplianceOperationResult &)>;
  virtual ~IForceControlPreparation()=default;
  virtual ComplianceResult prepare(const ComplianceRequest &,
    const std::shared_ptr<ExecutionCancellation> &,
    const ConfigurationObserver &observer = {})=0;
};
}
#endif
