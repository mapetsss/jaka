#ifndef MASSAGE_TASK__REAL_TECHNIQUE_COORDINATOR_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_COORDINATOR_HPP_
#include <functional>
#include "massage_task/real_technique_core.hpp"

namespace massage_task::realtech
{
using Cancel=std::function<bool()>;
using StageProgress=std::function<void(StageKind)>;
struct Receipt
{
  bool success{false},stop_confirmed{false},recovery_required{false};
  bool actual_position_valid{false};
  Vec3 actual_position_m{};
  std::optional<double> observed_peak_force_n;
  std::string message,control_identity;
  std::vector<std::string> limiting_reasons;
};
struct Result
{
  bool success{false},extended{false};
  bool preparation_succeeded{false},preparation_force_applied{false};
  double preparation_duration_s{0};
  std::string error_code,message;
  std::uint64_t requested_cycles{0},completed_cycles{0};
  double requested_duration_s{0},planned_duration_s{0},actual_duration_s{0};
  double requested_period_s{0},planned_period_s{0};
  double requested_maximum_force_n{0};
  ForceRole force_role{ForceRole::DepthReference};
  std::vector<std::string> reasons;
  Receipt evidence;
};
using Progress = std::function<void(const Result &, StageKind)>;
// Caller holds the common MotionFlow ownership throughout this interface.
// No power/enable, contact search, force target, release or SDK-session methods.
class IModuleBackend
{
public:
  virtual ~IModuleBackend()=default;
  virtual void set_goal_identity(const std::string &) {}
  virtual std::optional<Result> execute_precomputed(const Plan &, std::uint64_t, double,
                                                   Cancel, Progress) { return std::nullopt; }
  virtual Context context()=0;
  virtual Limits limits() const=0;
  // May extend timing from complete planned joint paths; never change geometry/counts.
  virtual std::string preflight(Plan &,const Context &,Cancel)=0;
  virtual Receipt execute_once(const Plan &,Cancel,StageProgress)=0;
  virtual bool has_push_reset() const {return false;}
  virtual Receipt reset_push(const Plan &,Cancel)
  {Receipt r;r.message="external push reset not installed";return r;}
  // Waiting still owns live position responsibility; a bool cannot preserve
  // loss of feedback, owner identity or an unconfirmed stop.
  virtual Receipt wait(double seconds,Cancel)=0;
  virtual double now_s() const=0;
  virtual Receipt confirm()=0;
};
// The primitive entry never repeats; the separate outer coordinator owns count/time.
Result run_single(const Input &,IModuleBackend &,Cancel,Progress={});
Result run_series(const Input &,IModuleBackend &,Cancel,Progress={});
}  // namespace massage_task::realtech
#endif
