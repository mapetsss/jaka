#ifndef JAKA_DRIVER__COMPLIANCE_SDK_HPP_
#define JAKA_DRIVER__COMPLIANCE_SDK_HPP_
#include "jaka_driver/compliance_operation.hpp"
#include "jaka_driver/JAKAZuRobot.h"
namespace jaka_driver {
class JakaComplianceDevice final : public ComplianceDevice {
public:
  explicit JakaComplianceDevice(JAKAZuRobot & robot, ComplianceJson runtime_identity);
  std::vector<ComplianceRead> reads() override;
  std::vector<ComplianceWrite> writes(const ComplianceJson &) override;
  ComplianceJson identity() const override;
  std::string compatibility_rejection() const override;
private:
  JAKAZuRobot & robot_;
  ComplianceJson identity_;
};
ComplianceJson compliance_runtime_identity(const std::string & assembly_file);
}
#endif
