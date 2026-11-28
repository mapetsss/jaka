#ifndef MASSAGE_TASK__REAL_TECHNIQUE_PREPARATION_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_PREPARATION_HPP_
#include "massage_msgs/action/descend_to_force.hpp"
#include "massage_task/real_technique_position_backend.hpp"

namespace massage_task::realtech
{
struct PreparationResult
{
  bool success{false},force_applied{false};
  // Explicit no-dispatch evidence; an unknown/custom preparation keeps this false.
  bool motion_not_started{false};
  double elapsed_s{0};
  std::string error_code,message;
  Receipt evidence;
  // Held by the outer coordinator until the whole series has finished.
  std::shared_ptr<void> scope;
};
using Prepare=std::function<PreparationResult(const Input &,
  std::shared_ptr<massage_motion::ExecutionCancellation>)>;

// Called inside an already acquired MotionFlow session. Never calls the public
// task Action recursively and never acquires a second MotionFlow/SDK session.
class TechniquePreparation
{
public:
  using DescentResult=massage_msgs::action::DescendToForce::Result;
  using Descend=std::function<DescentResult(double,
    std::shared_ptr<massage_motion::ExecutionCancellation>)>;
  TechniquePreparation(std::shared_ptr<PositionBackend>,Descend);
  PreparationResult prepare(const Input &,
    std::shared_ptr<massage_motion::ExecutionCancellation>);
private:
  std::shared_ptr<PositionBackend> backend_;
  Descend descend_;
};

Result run_prepared_series(const Input &,IModuleBackend &,
  std::shared_ptr<massage_motion::ExecutionCancellation>,const Prepare &,Progress={});
}
#endif
