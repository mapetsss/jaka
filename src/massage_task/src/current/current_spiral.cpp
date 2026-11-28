#include "current_technique_geometry.hpp"

namespace massage_task
{
std::string prepare_spiral(const CurrentTechniqueRequest &request,
                           const CurrentTechniqueConfig &config, CurrentTechniquePlan &plan)
{
  using namespace current_detail;
  if (!plan.origin.tcp || !config.normal || !config.tangent)
    return "揉法缺少实测入口、法向或切向";
  if (!positive(config.spiral_turns))
    return "螺旋圈数 spiral_turns 缺失或无效，与完整揉法次数分开";
  const auto v = cross(*config.normal, *config.tangent);
  // spiral_turns 是外展及内收各自的圈数；q=0..1 覆盖整个有效往返。
  // r=R sin²(πq) 在中点平滑转为内收，角度保持单向增加，不以抬升回程代替。
  const double angle = 4.0 * kPi * config.spiral_turns;
  const double first = request.radius_m * std::hypot(kPi, angle);
  // 对 q 的二阶导数模长平方是 c=cos(2πq) 的二次式，取闭区间最大值。
  const double a = 2.0 * kPi * kPi + angle * angle / 2.0;
  const double b = -angle * angle / 2.0;
  const double c = 2.0 * kPi * angle;
  const auto curvature_squared = [&](double cosine) {
    return (a * cosine + b) * (a * cosine + b) + c * c * (1.0 - cosine * cosine);
  };
  double second_squared = std::max(curvature_squared(-1.0), curvature_squared(1.0));
  if (a * a < c * c)
  {
    const double vertex = -a * b / (a * a - c * c);
    if (std::abs(vertex) < 1.0)
      second_squared = std::max(second_squared, curvature_squared(vertex));
  }
  const double second = request.radius_m * std::sqrt(second_squared);
  CurrentStagePlan spiral;
  spiral.stage = CurrentTechniqueStage::kSpiral;
  auto error = timed_path(spiral, config, request.duration_s,
      request.adaptive_motion ? request.adaptive_motion->speed_limit_m_s : request.speed_m_s,
      first, second, config.spiral_turns * (request.adaptive_motion ? 60.0 : 256.0), [&](double q) {
        const double radial = std::sin(kPi * q);
        const double radius = request.radius_m * radial * radial;
        auto pose = offset(*plan.origin.tcp, *config.tangent, radius * std::cos(angle * q));
        return offset(pose, v, (config.spiral_clockwise ? -1.0 : 1.0) *
            radius * std::sin(angle * q));
      }, request.adaptive_motion.has_value());
  if (!error.empty())
    return error;
  plan.cycle.push_back(spiral);
  return {};
}
}  // namespace massage_task
