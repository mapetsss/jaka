#include "current_technique_geometry.hpp"

namespace massage_task
{
std::string prepare_press(const CurrentTechniqueRequest &request,
                          const CurrentTechniqueConfig &config, CurrentTechniquePlan &plan)
{
  if (!plan.origin.tcp || !config.normal)
    return "按法缺少实测入口或明确法向";
  if (request.press_mode != 1U)
    return "PRESS requires explicit press_mode=PRESS_FORCE_ROUND_TRIP; legacy hold rejected";
  if (!current_detail::positive(config.press_maximum_travel_m))
    return "press_maximum_travel_m 必须显式配置为正数";
  // The trigger determines the turnaround point. No nominal full-depth endpoint
  // may be interpreted as proof of the measured down/return cycle.
  CurrentStagePlan cycle;
  cycle.stage = CurrentTechniqueStage::kPressRoundTrip;
  cycle.requested_duration_s = request.duration_s;
  cycle.speed_limit_m_s = request.speed_m_s;
  plan.cycle.push_back(cycle);
  return {};
}
}  // namespace massage_task
