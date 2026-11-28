#include "current_technique_geometry.hpp"

namespace massage_task
{
std::string prepare_push(const CurrentTechniqueRequest &request,
                         const CurrentTechniqueConfig &config, CurrentTechniquePlan &plan)
{
  using namespace current_detail;
  if (!plan.origin.tcp || !config.normal || !config.tangent)
    return "推法缺少实测入口、法向或切向";
  const double length_m = push_length(request, config);
  if (!positive(length_m))
    return "推行长度 push_length_m 缺失或无效(m)，禁止猜测";
  CurrentStagePlan push;
  push.stage = CurrentTechniqueStage::kPush;
  auto error = timed_path(push, config, request.duration_s,
      request.adaptive_motion ? request.adaptive_motion->speed_limit_m_s : request.speed_m_s,
      length_m, 0.0, 2.0, [&](double q) {
        return offset(*plan.origin.tcp, *config.tangent, length_m * q);
      }, request.adaptive_motion.has_value());
  if (!error.empty())
    return error;
  plan.cycle.push_back(push);
  return {};
}
}  // namespace massage_task
