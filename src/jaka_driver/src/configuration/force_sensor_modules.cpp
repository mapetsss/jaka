#include "jaka_driver/force_sensor_modules.hpp"
#include "jaka_driver/sdk_compat.hpp"
#include "jaka_driver/sensor_health.hpp"
#include <json/json.h>
#include <array>
#include <cmath>
#include <limits>

namespace jaka_driver {
namespace {
using Response=std_srvs::srv::Trigger::Response;
using JsonValue=Json::Value;

Response finish(JsonValue & document,bool success,const std::string & code,const std::string & message) {
  document["error_code"]=code;document["message"]=message;
  Json::StreamWriterBuilder writer;writer["indentation"]="";writer["precision"]=17;
  Response response;response.success=success;response.message=Json::writeString(writer,document);return response;
}

JsonValue base_document(const ForceSensorResources & r,const char * operation) {
  JsonValue document(Json::objectValue);
  document["operation"]=operation;document["logged_in"]=r.logged_in.load();
  document["control_owner"]=control_owner_name(r.owner.load());
  document["healthy_status_codes"]=JsonValue(Json::arrayValue);
  for(const auto status:r.healthy_status_codes)document["healthy_status_codes"].append(Json::Int64(status));
  document["health_policy_configured"]=!r.healthy_status_codes.empty();
  document["wrench_order"]="fx,fy,fz,tx,ty,tz";
  document["force_unit"]="N";document["torque_unit"]="N*m";
  if(r.read_identity) {
    document["reader_instance_id"]=r.read_identity->measurement_instance_id();
    document["sensor_calibration_epoch"]=Json::UInt64(r.read_identity->sensor_calibration_epoch.load());
  }
  return document;
}

template<class Call> bool sdk_read(JsonValue & evidence,Call call) {
  evidence=JsonValue(Json::objectValue);evidence["sdk_return"]=JsonValue();
  evidence["host_start_monotonic_ns"]=Json::Int64(massage_msgs::host_clock::monotonic_ns());
  bool success=false;
  try {const int ret=call();evidence["sdk_return"]=ret;success=ret==0;}
  catch(const std::exception & e) {evidence["exception"]=e.what();}
  catch(...) {evidence["exception"]="unknown SDK exception";}
  evidence["host_end_monotonic_ns"]=Json::Int64(massage_msgs::host_clock::monotonic_ns());
  return success;
}

void read_wrench(ForceSensorResources & r,int type,JsonValue & evidence) {
  TorqSensorData data{};
  data.status=data.errorCode=std::numeric_limits<int>::min();
  const auto invalid=std::numeric_limits<double>::quiet_NaN();
  data.data={invalid,invalid,invalid,invalid,invalid,invalid};
  const bool read=sdk_read(evidence,[&]{return r.robot.get_torque_sensor_data(type,&data);});
  evidence["data_type"]=type;evidence["status"]=JsonValue();evidence["error_code"]=JsonValue();
  evidence["wrench"]=JsonValue();
  const std::array<double,6> values={data.data.fx,data.data.fy,data.data.fz,data.data.tx,data.data.ty,data.data.tz};
  bool valid=read && data.status!=std::numeric_limits<int>::min() && data.errorCode!=std::numeric_limits<int>::min();
  for(double value:values)valid=valid && std::isfinite(value);
  if(read) {
    if(data.status!=std::numeric_limits<int>::min())evidence["status"]=data.status;
    if(data.errorCode!=std::numeric_limits<int>::min())evidence["error_code"]=data.errorCode;
  }
  evidence["data_valid"]=valid;
  if(valid) {
    evidence["wrench"]=JsonValue(Json::arrayValue);
    for(double value:values)evidence["wrench"].append(value);
  }
}

JsonValue read_sensor(ForceSensorResources & r) {
  JsonValue snapshot(Json::objectValue);int mode=-1;
  bool mode_valid=sdk_read(snapshot["sensor_mode_read"],[&]{return r.robot.get_torque_sensor_mode(&mode);});
  mode_valid=mode_valid && (mode==0 || mode==1);
  snapshot["sensor_mode"]=mode_valid ? JsonValue(mode):JsonValue();
  snapshot["sensor_enabled"]=mode_valid ? JsonValue(mode==1):JsonValue();
  read_wrench(r,2,snapshot["original"]);read_wrench(r,3,snapshot["compensated"]);
  const bool valid=mode_valid && snapshot["original"]["data_valid"].asBool() &&
    snapshot["compensated"]["data_valid"].asBool();
  snapshot["read_success"]=valid;snapshot["health_known"]=false;snapshot["healthy"]=JsonValue();
  snapshot["health_state"]="UNKNOWN";snapshot["health_reason"]="healthy_status_codes_not_configured";
  if(!valid) {snapshot["health_state"]="READ_ERROR";snapshot["health_reason"]="sensor_read_failed_or_invalid";}
  else if(mode==0) {
    snapshot["health_known"]=true;snapshot["healthy"]=false;
    snapshot["health_state"]="DISABLED";snapshot["health_reason"]="sensor_disabled";
  } else {
    bool known=true,healthy=true;
    for(const char * key:{"original","compensated"}) {
      const auto & value=snapshot[key];
      const auto h=sensor_health(0,value["status"].asInt(),value["error_code"].asInt(),r.healthy_status_codes);
      known=known && h.available;healthy=healthy && h.healthy;
      // An explicitly reported error is still known when the other read has
      // no configured health mapping. Do not hide it behind UNKNOWN.
      if(h.available && !h.healthy) {
        snapshot["health_known"]=true;snapshot["healthy"]=false;
        snapshot["health_state"]="FAULT";snapshot["health_reason"]=h.reason;return snapshot;
      }
    }
    if(known && healthy) {
      snapshot["health_known"]=true;snapshot["healthy"]=true;
      snapshot["health_state"]="HEALTHY";snapshot["health_reason"]="explicit_healthy_status";
    }
  }
  return snapshot;
}

struct ScopedOwner {
  std::atomic<ControlOwner> & owner;
  ControlOwner requested;
  bool acquired;
  ScopedOwner(std::atomic<ControlOwner> & value,ControlOwner kind):
    owner(value),requested(kind),acquired(try_acquire_control(owner,kind)) {}
  ~ScopedOwner() {if(acquired)release_control(owner,requested);}
};

// These are existing device-state requirements, not force tolerances. Nothing
// here powers/enables the robot, changes a mode or submits a motion.
std::string zero_admission(ForceSensorResources & r,JsonValue & evidence) {
  BOOL force=TRUE,servo=TRUE,drag=TRUE;MotionStatus motion{};RobotStatus_simple status{};
  ProgramState program=PROGRAM_RUNNING;
  if(!sdk_read(evidence["force_mode"],[&]{return r.robot.get_ft_ctrl_mode(&force);}))return "get_ft_ctrl_mode failed";
  evidence["force_mode"]["enabled"]=int(force);
  if(force!=FALSE)return "force control must be disabled";
  if(!sdk_read(evidence["servo_mode"],[&]{return sdk_compat::is_in_servomove(r.robot,&servo);}))return "is_in_servomove failed";
  evidence["servo_mode"]["enabled"]=int(servo);
  if(servo!=FALSE)return "servo mode must be disabled";
  if(!sdk_read(evidence["motion"],[&]{return r.robot.get_motion_status(&motion);}))return "get_motion_status failed";
  auto & m=evidence["motion"];m["inpos"]=int(motion.inpos);m["queue"]=motion.queue;
  m["active_queue"]=motion.active_queue;m["paused"]=int(motion.paused);
  m["collision"]=int(motion.isInCollision);m["estop"]=int(motion.isInEstop);m["limit"]=int(motion.isOnLimit);
  if(motion.inpos!=TRUE || motion.queue!=0 || motion.active_queue!=0 || motion.paused!=FALSE ||
     motion.isInCollision!=FALSE || motion.isInEstop!=FALSE || motion.isOnLimit!=FALSE)
    return "robot must be stopped with empty queues, no paused motion, collision, estop or limit";
  if(!sdk_read(evidence["robot"],[&]{return r.robot.get_robot_status_simple(&status);}))return "get_robot_status_simple failed";
  evidence["robot"]["error_code"]=status.errcode;evidence["robot"]["powered_on"]=status.powered_on;
  evidence["robot"]["enabled"]=status.enabled;
  if(status.errcode || status.powered_on!=1 || status.enabled!=1)return "robot must be powered, enabled and without a controller error";
  if(!sdk_read(evidence["drag_mode"],[&]{return r.robot.is_in_drag_mode(&drag);}))return "is_in_drag_mode failed";
  evidence["drag_mode"]["enabled"]=int(drag);
  if(drag!=FALSE)return "drag mode must be disabled";
  if(!sdk_read(evidence["program"],[&]{return r.robot.get_program_state(&program);}))return "get_program_state failed";
  evidence["program"]["state"]=int(program);
  if(program!=PROGRAM_IDLE)return "robot program must be idle";
  return {};
}
} // namespace

Response check_force_sensor(ForceSensorResources r) {
  auto document=base_document(r,"get_ft_sensor_status");
  if(!r.logged_in.load())return finish(document,false,"NOT_LOGGED_IN","SDK is not logged in");
  // Passive polling holds the SDK mutex without owning an active operation.
  // Reserve first, then wait for that read; a second operation still gets BUSY.
  ScopedOwner owner(r.owner,ControlOwner::kFeedbackDiagnostic);
  if(!owner.acquired)return finish(document,false,"BUSY","Control is owned by "+std::string(control_owner_name(r.owner.load())));
  std::unique_lock<std::mutex> lock(r.mutex);
  if(!r.logged_in.load())return finish(document,false,"NOT_LOGGED_IN","SDK logged out while waiting for the session");
  document=base_document(r,"get_ft_sensor_status");
  document["control_owner"]=control_owner_name(ControlOwner::kIdle);
  const auto readings=read_sensor(r);
  for(const auto & name:readings.getMemberNames())document[name]=readings[name];
  const bool success=readings["read_success"].asBool();
  return finish(document,success,success ? "OK":"SENSOR_READ_FAILED",
    success ? "Sensor readings acquired; see health_state for health evidence":"Sensor read failed or returned invalid data");
}

Response zero_force_sensor(ForceSensorResources r) {
  auto document=base_document(r,"zero_ft_sensor");
  document["zero_attempted"]=false;document["zero_sdk_return"]=JsonValue();
  document["zero_command_succeeded"]=JsonValue();document["zero_outcome_unknown"]=false;
  document["baseline_changed"]=false;document["task_node_restart_required"]=false;
  document["zero_residual_within_tolerance"]=JsonValue();
  if(!r.logged_in.load())return finish(document,false,"NOT_LOGGED_IN","SDK is not logged in");
  ScopedOwner owner(r.owner,ControlOwner::kConfiguration);
  if(!owner.acquired)return finish(document,false,"BUSY","Control is owned by "+std::string(control_owner_name(r.owner.load())));
  std::unique_lock<std::mutex> lock(r.mutex);
  if(!r.logged_in.load())return finish(document,false,"NOT_LOGGED_IN","SDK logged out while waiting for the session; zero was not submitted");
  document["control_owner"]=control_owner_name(ControlOwner::kIdle);
  if(!r.read_identity)return finish(document,false,"BASELINE_IDENTITY_MISSING","Canonical measurement identity is unavailable");
  document["reader_instance_id"]=r.read_identity->measurement_instance_id();
  document["sensor_calibration_epoch"]=Json::UInt64(r.read_identity->sensor_calibration_epoch.load());
  const auto admission=zero_admission(r,document["preconditions"]);
  if(!admission.empty())return finish(document,false,"ZERO_PRECONDITION_FAILED",admission);
  document["before"]=read_sensor(r);
  if(!document["before"]["read_success"].asBool())return finish(document,false,"SENSOR_READ_FAILED","Pre-zero sensor readings are invalid");
  const auto health=document["before"]["health_state"].asString();
  if(health=="FAULT" || health=="DISABLED")return finish(document,false,"SENSOR_NOT_READY",document["before"]["health_reason"].asString());
  document["reader_instance_id_before"]=r.read_identity->measurement_instance_id();
  // Invalidate before dispatch: an SDK error/exception cannot prove that the
  // sensor did not change its baseline. Zero is never retried automatically.
  r.read_identity->invalidate_sensor_calibration();
  document["reader_instance_id_after"]=r.read_identity->measurement_instance_id();
  document["reader_instance_id"]=r.read_identity->measurement_instance_id();
  document["sensor_calibration_epoch"]=Json::UInt64(r.read_identity->sensor_calibration_epoch.load());
  document["baseline_changed"]=true;document["task_node_restart_required"]=true;
  document["zero_attempted"]=true;
  int ret;
  try {ret=r.robot.zero_end_sensor();}
  catch(const std::exception & e) {
    document["zero_outcome_unknown"]=true;return finish(document,false,"ZERO_OUTCOME_UNKNOWN",e.what());
  } catch(...) {
    document["zero_outcome_unknown"]=true;return finish(document,false,"ZERO_OUTCOME_UNKNOWN","SDK zero call threw; outcome is unknown");
  }
  document["zero_sdk_return"]=ret;document["zero_command_succeeded"]=ret==0;
  if(ret!=0) {
    document["zero_outcome_unknown"]=true;
    return finish(document,false,"ZERO_SDK_ERROR","zero_end_sensor returned "+std::to_string(ret)+"; baseline outcome unconfirmed, no retry");
  }
  document["after"]=read_sensor(r);
  if(!document["after"]["read_success"].asBool())
    return finish(document,false,"POST_ZERO_READ_FAILED","SDK acknowledged zero, but post-zero readings are invalid");
  if(document["after"]["health_state"].asString()=="FAULT" || document["after"]["health_state"].asString()=="DISABLED")
    return finish(document,false,"POST_ZERO_SENSOR_FAULT","SDK acknowledged zero, but sensor is not ready");
  return finish(document,true,"OK","SDK zero acknowledged; measured before/after values are reported without a residual tolerance judgement");
}
} // namespace jaka_driver
