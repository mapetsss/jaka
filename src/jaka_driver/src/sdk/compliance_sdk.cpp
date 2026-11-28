#include "jaka_driver/compliance_sdk.hpp"
#include <openssl/evp.h>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <unistd.h>
namespace jaka_driver {
namespace {
ComplianceJson array(std::initializer_list<double> values) {ComplianceJson j(Json::arrayValue);for(auto x:values)j.append(x);return j;}
ComplianceJson payload(const PayLoad & p) {ComplianceJson j;j["mass_kg"]=p.mass;j["centroid_mm"]=array({p.centroid.x,p.centroid.y,p.centroid.z});return j;}
std::string file_sha(const std::string & p) {
  std::ifstream f(p,std::ios::binary);if(!f)return "";
  auto context=std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)>(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  if (!context || EVP_DigestInit_ex(context.get(),EVP_sha256(),nullptr)!=1) return "";
  char b[65536];
  while(f.read(b,sizeof(b)) || f.gcount()) {
    if (EVP_DigestUpdate(context.get(),b,f.gcount())!=1) return "";
  }
  if (!f.eof()) return "";
  unsigned char digest[32];unsigned size=0;
  if (EVP_DigestFinal_ex(context.get(),digest,&size)!=1 || size!=32) return "";
  std::ostringstream s;for(auto c:digest)s<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<unsigned>(c);return s.str();
}
}
ComplianceJson compliance_runtime_identity(const std::string & assembly) {
  ComplianceJson j;char exe[4096]{};auto n=readlink("/proc/self/exe",exe,sizeof(exe)-1);
  if(n>=0){j["executable_path"]=std::string(exe,n);j["executable_sha256"]=file_sha("/proc/self/exe");}
  // Resolve a symbol from the library actually loaded by this process, not a candidate on disk.
  Dl_info info{};void * symbol=dlsym(RTLD_DEFAULT,"_ZN11JAKAZuRobot15get_sdk_versionEPc");
  if(symbol && dladdr(symbol,&info) && info.dli_fname){j["sdk_library_path"]=info.dli_fname;j["sdk_library_sha256"]=file_sha(info.dli_fname);}
  else {j["sdk_library_path"]=Json::nullValue;j["sdk_library_sha256"]=Json::nullValue;}
  j["tool_assembly_source"]=assembly;j["tool_assembly_sha256"]=file_sha(assembly);
  j["firmware_version"]=Json::nullValue;j["firmware_reason"]="No verified firmware-version getter in selected public SDK; requires version-matched external/read-only evidence";
  j["host_pid"]=static_cast<int>(getpid());j["identity_read_monotonic_ns"]=Json::Int64(compliance_now_ns());
  j["physical_assembly_binding"]="configured source identity, not independent live physical confirmation";
  return j;
}
JakaComplianceDevice::JakaComplianceDevice(JAKAZuRobot & robot,ComplianceJson identity):robot_(robot),identity_(std::move(identity)) {}
ComplianceJson JakaComplianceDevice::identity() const {
  auto current=identity_;
  // Stable startup identity plus current source files: later external changes
  // must invalidate an explicit restore plan, not disappear behind cached SHAs.
  const auto assembly=identity_["tool_assembly_source"];
  current["tool_assembly_current_sha256"]=assembly.isString()?ComplianceJson(file_sha(assembly.asString())):ComplianceJson();
  const auto library=identity_["sdk_library_path"];
  current["sdk_library_current_file_sha256"]=library.isString()?ComplianceJson(file_sha(library.asString())):ComplianceJson();
  return current;
}
std::string JakaComplianceDevice::compatibility_rejection() const {
  return "compensation API compatibility unverified for current firmware (recorded983151); legacy set_compliant_type path disabled pending version-matched manufacturer evidence; flag1 is not proof";
}
std::vector<ComplianceRead> JakaComplianceDevice::reads() {
  auto id=std::make_shared<std::optional<int>>();
  return {
    {"get_tool_id",[this,id](ComplianceJson & j){int v=-1;int r=robot_.get_tool_id(&v);if(!r){*id=v;j["tool_id"]=v;}return r;}},
    {"get_tool_data",[this,id](ComplianceJson & j){CartesianPose p{};int r=robot_.get_tool_data(**id,&p);j["tcp_mm"]=array({p.tran.x,p.tran.y,p.tran.z});j["tcp_rpy_rad"]=array({p.rpy.rx,p.rpy.ry,p.rpy.rz});return r;},[id]{return id->has_value();}},
    {"get_payload",[this](ComplianceJson & j){PayLoad p{};int r=robot_.get_payload(&p);j=payload(p);return r;}},
    {"get_torq_sensor_tool_payload",[this](ComplianceJson & j){PayLoad p{};int r=robot_.get_torq_sensor_tool_payload(&p);j=payload(p);return r;}},
    {"get_ft_ctrl_frame",[this](ComplianceJson & j){FTFrameType v{};int r=robot_.get_ft_ctrl_frame(&v);j["force_frame"]=static_cast<int>(v);return r;}},
    {"get_torque_ref_point",[this](ComplianceJson & j){int v=-1;int r=robot_.get_torque_ref_point(&v);j["torque_reference"]=v;return r;}},
    {"get_compliant_type",[this](ComplianceJson & j){int a=-1,b=-1;int r=robot_.get_compliant_type(&a,&b);j["sensor_compensation"]=a;j["compliance_type"]=b;return r;}},
    {"get_compliant_speed_limit",[this](ComplianceJson & j){double a=0,b=0;int r=robot_.get_compliant_speed_limit(&a,&b);j["compliance_linear_speed_limit_mm_s"]=a;j["compliance_angular_speed_limit_rad_s"]=b;return r;}},
    {"get_approach_speed_limit",[this](ComplianceJson & j){double a=0,b=0;int r=robot_.get_approach_speed_limit(&a,&b);j["approach_linear_speed_limit_mm_s"]=a;j["approach_angular_speed_limit_rad_s"]=b;return r;}},
    {"get_torque_sensor_soft_limit",[this](ComplianceJson & j){FTxyz p{};int r=robot_.get_torque_sensor_soft_limit(&p);j["limits_N_Nm"]=array({p.fx,p.fy,p.fz,p.tx,p.ty,p.tz});return r;}},
    {"get_admit_ctrl_config",[this](ComplianceJson & j){RobotAdmitCtrl p{};int r=robot_.get_admit_ctrl_config(&p);j=ComplianceJson(Json::arrayValue);for(const auto & a:p.admit_ctrl){ComplianceJson x;x["option"]=a.opt;x["maximum_speed_wrench"]=a.ft_user;x["constant_wrench"]=a.ft_constant;x["normal_track"]=a.ft_normal_track;x["rebound_wrench"]=a.ft_rebound;j.append(x);}return r;}},
    {"get_ft_ctrl_mode",[this](ComplianceJson & j){BOOL v=0;int r=robot_.get_ft_ctrl_mode(&v);j["enabled"]=v!=0;return r;}},
    {"get_robot_status_simple",[this](ComplianceJson & j){RobotStatus_simple s{};int r=robot_.get_robot_status_simple(&s);j["controller_code"]=s.errcode;j["controller_text"]=std::string(s.errmsg,strnlen(s.errmsg,sizeof(s.errmsg)));j["powered_on"]=s.powered_on!=0;j["enabled"]=s.enabled!=0;return r;}},
    {"is_in_drag_mode",[this](ComplianceJson & j){BOOL v=TRUE;int r=robot_.is_in_drag_mode(&v);j["enabled"]=v!=0;return r;}},
    {"get_program_state",[this](ComplianceJson & j){ProgramState v=PROGRAM_RUNNING;int r=robot_.get_program_state(&v);j["raw"]=static_cast<int>(v);j["idle"]=v==PROGRAM_IDLE;return r;}},
    {"get_motion_status",[this](ComplianceJson & j){MotionStatus s{};int r=robot_.get_motion_status(&s);j["inpos"]=s.inpos!=0;j["estop"]=s.isInEstop!=0;j["on_limit"]=s.isOnLimit!=0;j["collision"]=s.isInCollision!=0;j["queue"]=s.queue;j["active_queue"]=s.active_queue;return r;}},
    {"get_sdk_version",[this](ComplianceJson & j){char v[256]{};int r=robot_.get_sdk_version(v);j["sdk_version"]=std::string(v,strnlen(v,sizeof(v)));return r;}}
  };
}
std::vector<ComplianceWrite> JakaComplianceDevice::writes(const ComplianceJson & r) {
  std::vector<ComplianceWrite> calls;
  const auto add=[&](const std::string & name,ComplianceJson parameters,std::function<int()> fn) {
    bool selected=!r.isMember("selected_groups");for(const auto & g:r["selected_groups"])if(g.asString()==name)selected=true;
    if(selected)calls.push_back({name,parameters,std::move(fn)});
  };
  auto a=r["compliance_linear_speed_limit_mm_s"].asDouble(),b=r["compliance_angular_speed_limit_rad_s"].asDouble();
  add("set_compliant_speed_limit",array({a,b}),[this,a,b]{return robot_.set_compliant_speed_limit(a,b);});
  a=r["approach_linear_speed_limit_mm_s"].asDouble();b=r["approach_angular_speed_limit_rad_s"].asDouble();
  add("set_approach_speed_limit",array({a,b}),[this,a,b]{return robot_.set_approach_speed_limit(a,b);});
  const auto sc=r["sensor_compensation"].asInt(),ct=r["compliance_type"].asInt();
  add("set_compliant_type",array({static_cast<double>(sc),static_cast<double>(ct)}),[this,sc,ct]{return robot_.set_compliant_type(sc,ct);});
  return calls;
}
}
