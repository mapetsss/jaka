#include "massage_task/real_technique_core.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <limits>
#include <type_traits>

namespace massage_task::realtech
{
namespace
{
constexpr double pi = 3.14159265358979323846;
// Public fixed technique definition chosen under the user's delegated geometry choice:
// 2 clockwise expansion turns, 1 outer circle, 2 contraction turns; first radius +X.
constexpr double total_angle = 10.0 * pi;
constexpr double expand_end = 2.0 / 5.0;
constexpr double contract_start = 3.0 / 5.0;
constexpr double h1 = 15.0 / 8.0;
const double h2 = 10.0 / std::sqrt(3.0);
bool positive(double x) {return std::isfinite(x) && x > 0;}
bool finite(const Vec3 &p)
{return std::all_of(p.begin(),p.end(),[](double x){return std::isfinite(x);});}
double distance(const Vec3 &a, const Vec3 &b)
{return std::hypot(std::hypot(a[0]-b[0],a[1]-b[1]),a[2]-b[2]);}
void fail(const std::string &key, const std::string &detail) {throw ContractError(key,detail);}
double unit(double x)
{
  if(!std::isfinite(x) || x<0 || x>1) fail("INVALID_PROGRESS","expected [0,1]");
  return x;
}
}

Cadence cadence(const Input &input)
{
  return std::visit([](const auto &r) {
    if(!positive(r.maximum_force_n)) fail("INVALID_MAXIMUM_FORCE","maximum_force_n must be finite > 0 N");
    if(!positive(r.duration_s)) fail("INVALID_DURATION","duration_s must be finite > 0 s");
    if(!positive(r.frequency_per_min)) fail("INVALID_FREQUENCY","frequency_per_min must be finite > 0");
    using T=std::decay_t<decltype(r)>;
    if constexpr(std::is_same_v<T,PushInput>)
    {
      if(!positive(r.stroke_mm)) fail("INVALID_STROKE","stroke_mm must be finite > 0 mm");
      if(!std::isfinite(r.direction_deg) || r.direction_deg<0 || r.direction_deg>359)
        fail("INVALID_DIRECTION","direction_deg must be in [0,359]; no modulo conversion");
    }
    if constexpr(std::is_same_v<T,KneadInput>)
      if(!positive(r.radius_mm)) fail("INVALID_RADIUS","radius_mm must be finite > 0 mm");
    const double period=60.0/r.frequency_per_min;
    if(!positive(period)) fail("UNREPRESENTABLE_PERIOD","60/frequency_per_min is not representable");
    const double quotient=r.duration_s/period;
    if(!std::isfinite(quotient) || quotient>=static_cast<double>(std::numeric_limits<std::uint64_t>::max()))
      fail("CYCLE_COUNT_OVERFLOW","requested cycle count cannot be represented");
    const double nearest=std::round(quotient);
    const double corrected=std::abs(quotient-nearest)<=8*std::numeric_limits<double>::epsilon()*std::max(1.,quotient)
      ? nearest:quotient;
    const auto count=static_cast<std::uint64_t>(std::floor(corrected));
    if(!count) fail("INCOMPLETE_PERIOD","duration_s must cover at least one complete module");
    return Cadence{period,count,std::max(0.,r.duration_s-double(count)*period),r.duration_s};
  },input);
}

double path_progress(double u)
{
  unit(u);
  return u*u*u*(10+u*(-15+6*u));
}
double time_at_progress(double q)
{
  unit(q);
  if(q==0 || q==1) return q;
  double lo=0,hi=1;
  while(std::nextafter(lo,hi)<hi)
  {
    const double mid=(lo+hi)/2;
    if(mid==lo || mid==hi) break;
    if(path_progress(mid)<q) lo=mid; else hi=mid;
  }
  return (lo+hi)/2;
}

Plan make_plan(const Input &input,const Context &c,const Limits &limits)
{
  auto schedule=cadence(input);
  if (std::holds_alternative<PressInput>(input))
  {
    schedule.period_s = schedule.requested_duration_s / double(schedule.requested_cycles);
    schedule.remainder_s = 0.0;
  }
  if(!finite(c.origin_m) || !positive(c.translation_tolerance_m) || c.maximum_points<3)
    fail("POSITION_CONTEXT_MISSING","current pose, existing tolerance or resource budget missing");
  if(!positive(limits.velocity_m_s) || limits.velocity_source.empty())
    fail("DEVICE_VELOCITY_UNCONFIRMED","effective velocity and source required");
  if(!positive(limits.acceleration_m_s2) || limits.acceleration_source.empty())
    fail("DEVICE_ACCELERATION_UNCONFIRMED","effective acceleration and source required; no guessed value");
  Plan p{};p.schedule=schedule;p.origin_m=c.origin_m;p.lower_m=c.origin_m;
  p.requested_maximum_force_n=std::visit([](const auto &r){return r.maximum_force_n;},input);
  p.force_role=ForceRole::DepthReference;
  std::visit([&](const auto &r){
    using T=std::decay_t<decltype(r)>;
    if constexpr(std::is_same_v<T,PushInput>)
    {
      p.technique=Technique::Push;p.force_role=ForceRole::ReservedUnused;
      const double theta=r.direction_deg*pi/180.;
      p.direction={std::cos(theta),std::sin(theta),0};p.stroke_m=r.stroke_mm*.001;
      p.velocity_coefficient_m=h1*p.stroke_m;p.acceleration_coefficient_m=h2*p.stroke_m;
      p.stages={{StageKind::Push,0,1}};
    }
    else
    {
      if(!c.depth || c.depth->provenance.empty())
        fail("DEPTH_EVIDENCE_MISSING","external measured depth for this force/location/tool is required");
      const auto &d=*c.depth;
      if(!finite(d.upper_m) || !finite(d.deepest_m) || !positive(d.maximum_force_n) ||
        std::abs(d.maximum_force_n-r.maximum_force_n)>8*std::numeric_limits<double>::epsilon()*std::max(d.maximum_force_n,r.maximum_force_n))
        fail("DEPTH_EVIDENCE_MISMATCH","measured reference force does not match request");
      if(std::hypot(d.upper_m[0]-d.deepest_m[0],d.upper_m[1]-d.deepest_m[1])>c.translation_tolerance_m)
        fail("DEPTH_AXIS_MISMATCH","measured depth points must share the fixed XY center");
      if constexpr(std::is_same_v<T,PressInput>)
      {
        p.technique=Technique::Press;
        if(d.deepest_m[2]>=d.upper_m[2])
          fail("DEPTH_AXIS_MISMATCH","fixed-plane press depth must be measured along world -Z with a nonzero stroke");
        if(distance(c.origin_m,d.upper_m)>c.translation_tolerance_m || d.deepest_m[2]>=c.origin_m[2])
          fail("PRESS_ENTRY_MISMATCH","external preparation must place the tool at the measured upper point above deepest");
        p.lower_m=d.deepest_m;
        p.lower_m[0]=p.origin_m[0];p.lower_m[1]=p.origin_m[1];
        const double length=distance(p.origin_m,p.lower_m);
        p.velocity_coefficient_m=2*h1*length;p.acceleration_coefficient_m=4*h2*length;
        p.stages={{StageKind::PressDown,0,.5},{StageKind::PressReturn,.5,1}};
      }
      else
      {
        p.technique=Technique::Knead;p.radius_m=r.radius_mm*.001;
        if(distance(c.origin_m,d.deepest_m)>c.translation_tolerance_m)
          fail("KNEAD_ENTRY_MISMATCH","external preparation must establish current depth at the measured center");
        const double radial_first=p.radius_m*h1/expand_end;
        const double radial_second=p.radius_m*h2/(expand_end*expand_end);
        const double b1=std::hypot(radial_first,total_angle*p.radius_m);
        const double b2=std::hypot(radial_second+total_angle*total_angle*p.radius_m,2*total_angle*radial_first);
        p.velocity_coefficient_m=h1*b1;
        p.acceleration_coefficient_m=h1*h1*b2+h2*b1;
        p.geometric_second_derivative_m=b2;
        p.stages={{StageKind::Expand,0,expand_end},{StageKind::Outer,expand_end,contract_start},
                  {StageKind::Contract,contract_start,1}};
      }
    }
  },input);
  const double velocity_time=p.velocity_coefficient_m/limits.velocity_m_s;
  const double acceleration_time=std::sqrt(p.acceleration_coefficient_m/limits.acceleration_m_s2);
  p.duration_s=std::max({schedule.period_s,velocity_time,acceleration_time});
  const double clock_room=std::chrono::duration<double>(std::chrono::steady_clock::time_point::max()-std::chrono::steady_clock::now()).count();
  if(!positive(p.duration_s) || p.duration_s>clock_room)
    fail("TIMING_OVERFLOW","input geometry/time exceeds monotonic-clock representation");
  if(velocity_time>schedule.period_s) p.extension_reasons.push_back("DEVICE_VELOCITY: "+limits.velocity_source);
  if(acceleration_time>schedule.period_s) p.extension_reasons.push_back("DEVICE_ACCELERATION: "+limits.acceleration_source);
  return p;
}

Vec3 position_at_progress(const Plan &p,double q)
{
  unit(q);auto point=p.origin_m;
  if(p.technique==Technique::Push)
    for(int j=0;j<3;++j) point[j]+=p.stroke_m*q*p.direction[j];
  else if(p.technique==Technique::Press)
  {
    // Each half is a complete smooth down/return, no static force hold.
    const double u=time_at_progress(q);
    const double fraction=u<=.5 ? path_progress(2*u):1-path_progress(2*u-1);
    for(int j=0;j<3;++j) point[j]+=(p.lower_m[j]-p.origin_m[j])*fraction;
  }
  else
  {
    double radius=p.radius_m;
    if(q<expand_end) radius*=path_progress(q/expand_end);
    else if(q>contract_start) radius*=1-path_progress((q-contract_start)/(1-contract_start));
    const double angle=-total_angle*q;
    point[0]+=radius*std::cos(angle);point[1]+=radius*std::sin(angle);
  }
  return point;
}
Vec3 position_at(const Plan &p,double u) {return position_at_progress(p,path_progress(u));}
double unwrapped_angle(const Plan &p,double u)
{return p.technique==Technique::Knead ? -total_angle*path_progress(u):0.;}

std::vector<Reference> references(const Plan &p,const Context &c)
{
  if(!positive(c.translation_tolerance_m) || c.maximum_points<3)
    fail("SAMPLING_CONTEXT_MISSING","existing tolerance/resource budget required");
  std::vector<double> knots{0,1};
  if(p.technique==Technique::Press) knots.push_back(.5);
  if(p.technique==Technique::Knead)
  {
    // Chord error alone can erase entire turns when R is below the existing
    // position tolerance. Also keep at least four directions per revolution;
    // this geometric sampling rule preserves winding, not a motion-speed cap.
    const double n=std::max(std::ceil(std::sqrt(p.geometric_second_derivative_m/(8*c.translation_tolerance_m))),
      std::ceil(total_angle/(std::acos(-1.0)/2)));
    if(!std::isfinite(n) || n+3>double(c.maximum_points))
      fail("TRAJECTORY_RESOURCE_LIMIT","existing maximum_points budget cannot represent requested geometry");
    for(std::size_t i=1;i<static_cast<std::size_t>(n);++i)knots.push_back(double(i)/n);
    knots.push_back(expand_end);knots.push_back(contract_start);
  }
  std::sort(knots.begin(),knots.end());
  knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
  std::vector<Reference> result;
  for(double q:knots) result.push_back({position_at_progress(p,q),p.duration_s*time_at_progress(q),q});
  return result;
}
const char *stage_name(StageKind kind)
{
  switch(kind)
  {
    case StageKind::PressDown:return "PRESS_DOWN";
    case StageKind::PressReturn:return "PRESS_RETURN";
    case StageKind::Push:return "PUSH";
    case StageKind::Expand:return "KNEAD_EXPAND";
    case StageKind::Outer:return "KNEAD_OUTER";
    case StageKind::Contract:return "KNEAD_CONTRACT";
  }
  return "INVALID";
}
}  // namespace massage_task::realtech
