#ifndef JAKA_DRIVER__CIRCULAR_PROGRESS_HPP_
#define JAKA_DRIVER__CIRCULAR_PROGRESS_HPP_
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace jaka_driver
{
// Read-only winding witness for an ordinary position-controlled full CIRC.
// Geometry is inferred from the actual start and the two SDK defining points.
// Units are mm, s. Resolution/tolerance come from the existing native monitor;
// neither is a new technique parameter or a motion-performance restriction.
class CircularProgress
{
public:
  using Point=std::array<double,3>;
  CircularProgress(Point start,Point middle,Point end,double count,
      double programmed_speed,double tolerance,double resolution)
    :required_(2*pi*count),speed_(programmed_speed),tolerance_(tolerance)
  {
    const auto a=sub(middle,start),b=sub(end,start),n=cross(a,b);
    const double nn=dot(n,n);
    if(!finite(start) || !finite(middle) || !finite(end) || !(nn>0) || !std::isfinite(nn) ||
       !positive(count) || !positive(speed_) || !positive(tolerance_) || !positive(resolution))
      throw std::invalid_argument("CIRCLE_GEOMETRY_INVALID: finite noncollinear circle/read configuration required");
    center_=add(start,mul(add(mul(cross(b,n),dot(a,a)),mul(cross(n,a),dot(b,b))),1/(2*nn)));
    const auto radial=sub(start,center_);radius_=std::sqrt(dot(radial,radial));
    if(!finite(center_) || !positive(radius_))
      throw std::invalid_argument("CIRCLE_GEOMETRY_INVALID: circle arithmetic not representable");
    normal_=mul(n,1/std::sqrt(nn));u_=mul(radial,1/radius_);v_=cross(normal_,u_);
    angular_resolution_=2*std::asin(std::min(1.,resolution/(2*radius_)));
    if(angular_resolution_>=pi/2)
      throw std::invalid_argument("CIRCLE_PROGRESS_UNOBSERVABLE: existing monitor progress epsilon cannot distinguish closure from a missing quadrant");
  }
  // Quarter-turn acquisition target. If reads cannot resolve even a half-turn
  // at the programmed speed, fail evidence instead of guessing missed turns.
  double maximum_sample_period_s() const {return pi*radius_/(2*speed_);}
  std::string observe(const Point &point,double elapsed_s)
  {
    if(!fault_.empty())return fault_;
    const auto fail=[this](const std::string &why){fault_=why;return fault_;};
    if(!finite(point) || !std::isfinite(elapsed_s) || elapsed_s<=last_time_)
      return fail("CIRCLE_PROGRESS_INVALID: nonfinite or nonmonotonic observation");
    if((elapsed_s-last_time_)*speed_/radius_>=pi)
      return fail("CIRCLE_PROGRESS_UNOBSERVABLE: feedback gap can hide a half-turn or more");
    const auto r=sub(point,center_);
    const double x=dot(r,u_),y=dot(r,v_),radial=std::hypot(x,y);
    if(!positive(radial) || std::abs(radial-radius_)>tolerance_ || std::abs(dot(r,normal_))>tolerance_)
      return fail("CIRCLE_PROGRESS_OFF_PATH: measured TCP not on the checked circle within existing tolerance");
    const double angle=std::atan2(y,x),step=std::remainder(angle-last_angle_,2*pi);
    if(step < -angular_resolution_-roundoff())
      return fail("CIRCLE_PROGRESS_WRONG_DIRECTION: measured winding reverses the SDK circle direction");
    // Signed accumulation avoids counting position noise as forward travel.
    travelled_+=step;last_angle_=angle;last_time_=elapsed_s;
    if(travelled_>required_+angular_resolution_+roundoff())
      return fail("CIRCLE_PROGRESS_EXCESS: measured travel exceeds requested complete circles");
    return {};
  }
  bool complete() const
  {
    // Independent winding must enter the last quadrant. Closure uncertainty is
    // derived from the existing monitor epsilon, never the potentially huge
    // endpoint tolerance; small negative final read residuals are admissible.
    return fault_.empty() && travelled_>required_-pi/2 &&
      travelled_+angular_resolution_+roundoff()>=required_;
  }
  double angle_rad() const {return travelled_;}
private:
  static constexpr double pi=3.14159265358979323846;
  static bool positive(double x){return std::isfinite(x) && x>0;}
  static bool finite(const Point &p){return std::all_of(p.begin(),p.end(),[](double x){return std::isfinite(x);});}
  static Point add(Point a,Point b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
  static Point sub(Point a,Point b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
  static Point mul(Point a,double x){return {a[0]*x,a[1]*x,a[2]*x};}
  static double dot(Point a,Point b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
  static Point cross(Point a,Point b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
  double roundoff() const {return 64*std::numeric_limits<double>::epsilon()*std::max(1.,required_);}
  Point center_{},normal_{},u_{},v_{};
  double required_,speed_,tolerance_,radius_{0},angular_resolution_{0};
  double travelled_{0},last_angle_{0},last_time_{0};
  std::string fault_;
};
}
#endif
