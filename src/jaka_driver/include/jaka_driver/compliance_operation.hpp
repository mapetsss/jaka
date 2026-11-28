#ifndef JAKA_DRIVER__COMPLIANCE_OPERATION_HPP_
#define JAKA_DRIVER__COMPLIANCE_OPERATION_HPP_
#include <jsoncpp/json/json.h>
#include "massage_msgs/feedback_timing_policy.hpp"
#include <atomic>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include "jaka_driver/controller_diagnostic.hpp"
#include "jaka_driver/control_ownership.hpp"
namespace jaka_driver {
using ComplianceJson = Json::Value;
std::string compliance_json_text(const ComplianceJson &);
ComplianceJson compliance_parse_json(const std::string &);
int64_t compliance_now_ns();
ComplianceJson diagnostic_json(const ControllerDiagnostic &);
// One mutually exclusive conclusion. Acknowledged is deliberately not an observed success.
enum class ComplianceResult {Preparing, Rejected, Acknowledged, Observed, AdoptedWithDiagnostic,
  Partial, Uncertain, ObservationIncomplete};
const char * compliance_result_name(ComplianceResult);
struct ComplianceRead {
  std::string name;
  std::function<int(ComplianceJson &)> invoke;
  std::function<bool()> prerequisite=[] {return true;};
};
struct ComplianceWrite {
  std::string name;
  ComplianceJson parameters;
  std::function<int()> invoke;
};
class ComplianceDevice {
public:
  virtual ~ComplianceDevice() = default;
  // Fixed compliance-context getters. Each return is journaled independently.
  virtual std::vector<ComplianceRead> reads() = 0;
  virtual std::vector<ComplianceWrite> writes(const ComplianceJson &) = 0;
  virtual ComplianceJson identity() const = 0;
  virtual std::string compatibility_rejection() const = 0;
};
class ComplianceJournal {
public:
  explicit ComplianceJournal(const std::filesystem::path & directory);
  void put(const std::string & name, const ComplianceJson & value) const;
  const std::filesystem::path & directory() const {return directory_;}
private:
  std::filesystem::path directory_;
};
// This module owns only the three-step compliance configuration path, not motion or calibration.
class ComplianceOperations {
public:
  ComplianceOperations(ComplianceDevice &, std::mutex & sdk_mutex,
    const std::atomic<bool> & logged_in, std::atomic<ControlOwner> & owner,
    std::filesystem::path root, double observation_seconds=5.0,
    double maximum_host_gap_seconds=massage_msgs::FeedbackTimingPolicy::observation_seconds, std::size_t history_capacity=512,
    std::function<int64_t()> now=compliance_now_ns);
  ComplianceJson configure(const ComplianceJson & request);
  ComplianceJson query(const std::string & operation_id);
  ComplianceJson read_context();
  ComplianceJson ingest(ControllerDiagnostic frame);
  void interrupt(const std::string & reason);
  void new_session();
  bool blocks_configuration() const;
  uint64_t feedback_epoch() const {return epoch_.load();}
private:
  struct Operation;
  ComplianceJson read_locked(Operation * operation, const std::string & phase, const std::string & only="");
  ComplianceJson response_locked(const Operation &) const;
  void conclude_locked(Operation &, ComplianceResult, const std::string & reason);
  void save_locked(Operation &, const std::string &, const ComplianceJson &);
  void apply_interrupt_locked(Operation &);
  ComplianceDevice & device_;
  std::mutex & sdk_mutex_;
  const std::atomic<bool> & logged_in_;
  std::atomic<ControlOwner> & owner_;
  std::filesystem::path root_;
  int64_t observation_ns_, maximum_gap_ns_;
  std::size_t capacity_;
  std::function<int64_t()> now_;
  mutable std::mutex mutex_;
  std::mutex configure_mutex_;
  std::atomic<uint64_t> interrupt_counter_{0};
  std::shared_ptr<const std::string> interrupt_reason_;
  uint64_t sequence_{0}, counter_{0};
  std::atomic<uint64_t> epoch_{1};
  std::deque<ControllerDiagnostic> history_;
  std::map<std::string,std::shared_ptr<Operation>> operations_;
  std::shared_ptr<Operation> active_;
};
bool compliance_request_valid(const ComplianceJson &, std::string & reason);
ComplianceJson compliance_configuration(const ComplianceJson & context);
bool compliance_matches(const ComplianceJson &, const ComplianceJson &, std::string & reason);
}
#endif
