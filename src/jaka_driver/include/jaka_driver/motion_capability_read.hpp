#ifndef JAKA_DRIVER__MOTION_CAPABILITY_READ_HPP_
#define JAKA_DRIVER__MOTION_CAPABILITY_READ_HPP_
#include <cmath>
namespace jaka_driver
{
struct MotionCapabilityRead
{
  bool rate_valid{false},approach_valid{false};
  int rate_error{0},approach_error{0};
  double rapid_rate{0},approach_mm_s{0},approach_angular_rad_s{0};
};
template<class RateRead,class ApproachRead>
MotionCapabilityRead read_motion_capability(RateRead rate,ApproachRead approach)
{
  MotionCapabilityRead r;
  r.rate_error=rate(&r.rapid_rate);
  r.rate_valid=r.rate_error==0 && std::isfinite(r.rapid_rate) && r.rapid_rate>=0 && r.rapid_rate<=1;
  r.approach_error=approach(&r.approach_mm_s,&r.approach_angular_rad_s);
  // These modules keep orientation fixed. The actual linear limit is the fact
  // needed here; an unused angular setting must not impose a new restriction.
  r.approach_valid=r.approach_error==0 && std::isfinite(r.approach_mm_s) && r.approach_mm_s>0;
  return r;
}
}
#endif
