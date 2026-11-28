#ifndef MASSAGE_TASK_COMMISSIONING_EVIDENCE_HPP_
#define MASSAGE_TASK_COMMISSIONING_EVIDENCE_HPP_
#include "press/press_force_support.hpp"
#include "press/press_read_continuity.hpp"
namespace massage_task::press_detail {
// Evidence of one actual loaded force-off interval, tied to the retained lease.
// This is an observed commissioning result, never a prediction of later runs.
class ModeSwitchEvidence {
 public:
  ModeSwitchEvidence(std::string session,double z,int64_t after)
    : session_(std::move(session)),z_(z),after_(after) {}
  bool observe(const ComplianceFeedback &f,const PressForceProfile &p) {
    const auto check=check_protected_sample(f,p);
    if(!check || f.force_enabled || !f.release_active || !f.stop_confirmed || f.session_id!=session_)
      throw std::runtime_error("force-off observation invalid: "+check.message());
    const auto delta=f.tcp_position[2]-z_;
    minimum_delta_=std::min(minimum_delta_,delta);
    if(delta < -p.position_tolerance)
      throw std::runtime_error("inward return after force-off exceeds position_tolerance");
    const auto interval=reads_.accept(f,p.feedback_timeout);
    if(interval.continuity==ReadContinuity::kInvalid)throw std::runtime_error("force-off batch identity/order invalid");
    if(interval.continuity==ReadContinuity::kGap)since_.reset();
    if(interval.is_new() && interval.read_ns>=after_) {
      if(!since_)since_=interval.read_ns;
      duration_=read_seconds_since(*since_,interval.read_ns);
    }
    return duration_>=1.0;
  }
  double duration()const{return duration_;}
  double minimum_delta()const{return minimum_delta_;}
 private:
  std::string session_;double z_,minimum_delta_{0},duration_{0};int64_t after_;
  PressReadCursor reads_;std::optional<int64_t> since_;
};
inline bool commissioning_release_complete(const ComplianceFeedback &f,const PressForceProfile &p) {
  return bool(check_protected_sample(f,p)) &&
    bool(check_no_contact(f,p,p.minimum_clearance+p.surface_uncertainty+p.tcp_uncertainty)) && !f.release_active &&
    f.stop_confirmed && f.unloaded && f.separated && f.configuration_restored && f.session_id.empty();
}
}
#endif
