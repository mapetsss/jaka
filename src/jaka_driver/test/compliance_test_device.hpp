#pragma once
#include <limits>
#include "jaka_driver/compliance_operation.hpp"
namespace compliance_test {
using namespace jaka_driver;
ComplianceJson request() {ComplianceJson r;r["sensor_compensation"]=1;r["compliance_type"]=0;
 r["compliance_linear_speed_limit_mm_s"]=2.0;r["compliance_angular_speed_limit_rad_s"]=0.1;
 r["approach_linear_speed_limit_mm_s"]=3.0;r["approach_angular_speed_limit_rad_s"]=0.2;return r;}
class Device:public ComplianceDevice {
public:
 ComplianceJson state=request();std::vector<std::string> writes_seen;
 std::atomic<unsigned> total_writes{0};
 int fail_write=0;bool read_fail=false,mismatch=false,nonfinite=false,status_fault=false;
 std::string rejection;std::function<void()> at_write,at_read;
 Device(){state["sensor_compensation"]=0;}
 std::vector<ComplianceRead> reads() override {
  std::vector<ComplianceRead> calls;
  for(const auto & name:{"get_compliant_type","get_compliant_speed_limit","get_approach_speed_limit","get_ft_ctrl_mode","get_tool_id","get_payload","get_robot_status_simple","get_motion_status"}) {
   calls.push_back({name,[this,name](ComplianceJson & v){
    if(at_read) at_read();
    std::string n=name;
    if(n=="get_compliant_type"){v["sensor_compensation"]=state["sensor_compensation"];v["compliance_type"]=state["compliance_type"];}
    else if(n=="get_compliant_speed_limit"){v["compliance_linear_speed_limit_mm_s"]=mismatch&&!writes_seen.empty()?999.:state["compliance_linear_speed_limit_mm_s"].asDouble();v["compliance_angular_speed_limit_rad_s"]=state["compliance_angular_speed_limit_rad_s"];}
    else if(n=="get_approach_speed_limit"){v["approach_linear_speed_limit_mm_s"]=state["approach_linear_speed_limit_mm_s"];v["approach_angular_speed_limit_rad_s"]=state["approach_angular_speed_limit_rad_s"];}
    else if(n=="get_ft_ctrl_mode")v["enabled"]=false;
    else if(n=="get_tool_id")v["tool_id"]=1;
    else if(n=="get_payload"){v["mass_kg"]=nonfinite?std::numeric_limits<double>::quiet_NaN():.077;v["centroid_mm"]=22.26429077;}
    else if(n=="get_robot_status_simple"){v["controller_code"]=status_fault?983151:0;v["powered_on"]=true;v["enabled"]=true;}
    else {v["inpos"]=true;v["estop"]=false;v["on_limit"]=false;v["collision"]=false;v["queue"]=0;v["active_queue"]=0;}
    return read_fail&&!writes_seen.empty()&&n=="get_compliant_type"?7:0;}});
  }return calls;
 }
 std::vector<ComplianceWrite> writes(const ComplianceJson & r) override {
  std::vector<ComplianceWrite> calls;
  for(const auto & n:{"set_compliant_speed_limit","set_approach_speed_limit","set_compliant_type"}) {
   bool selected=!r.isMember("selected_groups");for(const auto & g:r["selected_groups"])if(g.asString()==n)selected=true;
   if(selected)calls.push_back({n,r,[this,r,n]{writes_seen.push_back(n);total_writes.fetch_add(1);if(at_write)at_write();
    if(static_cast<int>(writes_seen.size())==fail_write)return 77;
    std::string group=n;
    if(group=="set_compliant_type"){state["sensor_compensation"]=r["sensor_compensation"];state["compliance_type"]=r["compliance_type"];}
    else for(const auto & k:r.getMemberNames())if(k.find(group=="set_compliant_speed_limit"?"compliance_":"approach_")==0 && k!="compliance_type")state[k]=r[k];
    return 0;}});
  }return calls;
 }
 ComplianceJson identity()const override {ComplianceJson j;j["source"]="synthetic SDK stub, no cabinet";return j;}
 std::string compatibility_rejection()const override{return rejection;}
};
}
