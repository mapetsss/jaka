#ifndef MASSAGE_TASK__REAL_TECHNIQUE_CORE_HPP_
#define MASSAGE_TASK__REAL_TECHNIQUE_CORE_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace massage_task::realtech
{
// Public technique inputs only. No default arguments or optional technique values.
struct PressInput {double maximum_force_n, duration_s, frequency_per_min;};
struct PushInput {double maximum_force_n, duration_s, frequency_per_min, stroke_mm, direction_deg;};
struct KneadInput {double maximum_force_n, duration_s, frequency_per_min, radius_mm;};
using Input = std::variant<PressInput, PushInput, KneadInput>;
using Vec3 = std::array<double, 3>;
enum class Technique {Press, Push, Knead};
enum class ForceRole {DepthReference, ReservedUnused};
enum class StageKind {PressDown, PressReturn, Push, Expand, Outer, Contract};

struct ContractError : std::runtime_error
{
  std::string code;
  ContractError(std::string key, const std::string &detail)
    : std::runtime_error(key + ": " + detail), code(std::move(key)) {}
};
struct Cadence
{
  double period_s;
  std::uint64_t requested_cycles;
  double remainder_s;
  double requested_duration_s;
};
struct DepthEvidence
{
  double maximum_force_n;
  Vec3 upper_m, deepest_m;
  std::string provenance;
};
// Derived measurement and device context, never additional CLI/Action fields.
struct Context
{
  Vec3 origin_m{};
  std::optional<DepthEvidence> depth;
  double translation_tolerance_m{0};
  std::size_t maximum_points{0};
};
struct Limits
{
  double velocity_m_s, acceleration_m_s2;
  std::string velocity_source, acceleration_source;
};
struct Stage
{
  StageKind kind;
  double start_progress, end_progress;
};
struct Plan
{
  Technique technique;
  ForceRole force_role;
  double requested_maximum_force_n;
  Cadence schedule;
  Vec3 origin_m, lower_m, direction;
  double radius_m, stroke_m, duration_s;
  // Analytic conservative derivative bounds for normalized time u in [0,1].
  double velocity_coefficient_m, acceleration_coefficient_m;
  // Normalized geometric progress q, used for chord-error sampling.
  double geometric_second_derivative_m;
  std::vector<Stage> stages;
  std::vector<std::string> extension_reasons;
  // Series-only absolute steady-clock boundary; never changes the checked downstroke.
  std::optional<double> press_deadline_s;
};
struct Reference
{
  Vec3 position_m;
  double time_s, progress;
};

Cadence cadence(const Input &);
Plan make_plan(const Input &, const Context &, const Limits &);
double path_progress(double normalized_time);
double time_at_progress(double progress);
Vec3 position_at(const Plan &, double normalized_time);
Vec3 position_at_progress(const Plan &, double progress);
double unwrapped_angle(const Plan &, double normalized_time);
std::vector<Reference> references(const Plan &, const Context &);
const char *stage_name(StageKind);
}  // namespace massage_task::realtech
#endif
