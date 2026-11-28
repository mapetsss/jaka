#include "jaka_driver/sdk_diagnostic.hpp"
#include "jaka_driver/feedback_snapshot.hpp"

#include <cmath>
#include <chrono>
#include <cstring>
#include "jaka_driver/native_force_geometry.hpp"
#include "massage_msgs/host_read_clock.hpp"

namespace jaka_driver
{
namespace {
constexpr std::array<const char *, static_cast<std::size_t>(FeedbackRead::kCount)> feedback_read_names{
    "get_joint_position", "get_tcp_position", "get_user_frame_id", "get_motion_status",
    "is_in_drag_mode", "get_robot_status_simple", "get_program_state", "get_torque_sensor_data",
    "get_ft_ctrl_frame_before", "get_torque_ref_point_before", "get_tool_id", "get_tool_data",
    "get_torque_ref_point_after", "get_ft_ctrl_frame_after"};

void diagnostic_time(FeedbackSnapshot & snapshot)
{
  snapshot.diagnostic.read_monotonic_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  snapshot.diagnostic.read_unix_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

template<typename Read>
int timed_read(FeedbackSnapshot & snapshot, FeedbackRead index, Read read)
{
  const auto start = std::chrono::steady_clock::now();
  const int result = read();
  const auto end = std::chrono::steady_clock::now();
  snapshot.reads[static_cast<std::size_t>(index)] = FeedbackReadTiming{
    std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count(),
    std::chrono::duration_cast<std::chrono::nanoseconds>(end.time_since_epoch()).count(), result};
  return result;
}
}

Json::Value feedback_timing_json(
  const FeedbackSnapshot & snapshot, int64_t cycle_start_ns, int64_t lock_acquired_ns,
  int64_t collection_end_ns, int64_t samples_published_ns)
{

  Json::Value timing(Json::objectValue);
  timing["schema_version"] = 1;
  timing["clock"] = "host_steady";
  timing["hardware_sample_time_known"] = false;
  timing["cycle_start_monotonic_ns"] = Json::Int64(cycle_start_ns);
  timing["lock_acquired_monotonic_ns"] = Json::Int64(lock_acquired_ns);
  timing["collection_end_monotonic_ns"] = Json::Int64(collection_end_ns);
  timing["samples_published_monotonic_ns"] = samples_published_ns ? Json::Value(Json::Int64(samples_published_ns)) : Json::Value();
  timing["lock_wait_ms"] = (lock_acquired_ns - cycle_start_ns) / 1e6;
  timing["collection_ms"] = (collection_end_ns - lock_acquired_ns) / 1e6;
  // Includes operation ingestion and sample publications, excludes this diagnostic's own publish.
  timing["post_collection_ms"] = samples_published_ns ? Json::Value((samples_published_ns - collection_end_ns) / 1e6) : Json::Value();
  double sdk_ms = 0.0;
  Json::Value reads(Json::arrayValue);
  for (std::size_t index = 0; index < snapshot.reads.size(); ++index) {
    Json::Value read(Json::objectValue);
    read["name"] = feedback_read_names[index];
    read["attempted"] = snapshot.reads[index].has_value();
    read["start_monotonic_ns"] = Json::nullValue;
    read["end_monotonic_ns"] = Json::nullValue;
    read["duration_ms"] = Json::nullValue;
    read["sdk_return_code"] = Json::nullValue;
    if (snapshot.reads[index]) {
      const auto & value = *snapshot.reads[index];
      read["start_monotonic_ns"] = Json::Int64(value.start_monotonic_ns);
      read["end_monotonic_ns"] = Json::Int64(value.end_monotonic_ns);
      read["duration_ms"] = value.duration_ms();
      read["sdk_return_code"] = value.sdk_return_code;
      sdk_ms += value.duration_ms();
    }
    reads.append(read);
  }
  timing["sdk_wrappers_ms"] = sdk_ms;
  timing["other_collection_ms"] = timing["collection_ms"].asDouble() - sdk_ms;
  timing["reads"] = reads;
  Json::Value world(Json::objectValue);
  world["available"] = snapshot.world_wrench.has_value();
  world["reason"] = snapshot.world_wrench_reason;
  world["geometry_age_clock"] = "host_ros";
  world["geometry_age_s"] = snapshot.world_wrench_geometry_age_s &&
    std::isfinite(*snapshot.world_wrench_geometry_age_s) ?
    Json::Value(*snapshot.world_wrench_geometry_age_s) : Json::Value(Json::nullValue);
  world["maximum_geometry_skew_s"] = std::isfinite(snapshot.world_wrench_maximum_skew_s) ?
    Json::Value(snapshot.world_wrench_maximum_skew_s) : Json::Value(Json::nullValue);
  timing["world_wrench"] = world;
  Json::Value health(Json::objectValue);
  health["available"]=snapshot.sensor_health.available;health["healthy"]=snapshot.sensor_health.healthy;
  health["sensor_status"]=snapshot.sensor_health.status;health["sensor_error_code"]=snapshot.sensor_health.error_code;
  health["reason"]=snapshot.sensor_health.reason;timing["sensor_health"]=health;
  return timing;
}

void stamp_feedback_identity(FeedbackSnapshot &s,uint64_t sequence,uint64_t epoch)
{
  s.diagnostic.session_epoch=epoch;
  if(!s.robot_state)return;
  auto &r=*s.robot_state;
  r.host_id=massage_msgs::host_clock::host_id();r.boot_id=massage_msgs::host_clock::boot_id();
  r.reader_instance_id=massage_msgs::host_clock::feedback_reader_id();
  r.session_epoch=epoch;r.feedback_sequence=sequence;
  const auto &first=s.reads[static_cast<std::size_t>(FeedbackRead::kMotion)];
  const auto &last=s.reads[static_cast<std::size_t>(FeedbackRead::kProgram)];
  r.read_start_monotonic_ns=first ? first->start_monotonic_ns : 0;
  r.read_end_monotonic_ns=last ? last->end_monotonic_ns : 0;
  r.safety_valid=s.diagnostic.valid && first && last;
  r.controller_code=s.diagnostic.controller_code;r.sdk_read_error=s.robot_state_error;
}

void log_feedback_robot_state(const FeedbackSnapshot &snapshot)
{
  for(std::size_t i=0;i<snapshot.reads.size();++i) {
    if(snapshot.reads[i] && snapshot.reads[i]->sdk_return_code)
      record_sdk_call(rclcpp::get_logger("jaka_feedback"),feedback_read_names[i],
        snapshot.reads[i]->sdk_return_code,__FILE__,__LINE__,"feedback");
  }
  if(!snapshot.raw_robot_state)return;
  const auto &raw=*snapshot.raw_robot_state;
  const auto &motion=raw.motion;
  const auto &status=raw.status;
  JAKA_CONTROLLER_ERROR(rclcpp::get_logger("jaka_feedback"), "feedback", status.errcode);
  const int length=static_cast<int>(strnlen(status.errmsg,sizeof(status.errmsg)));
  RCLCPP_INFO(rclcpp::get_logger("jaka_feedback"),
    "JAKA_RAW_ROBOT_STATE motion_line=%d motion_line_sdk=%d inpos=%d "
    "err_add_line=%d queue=%d active_queue=%d queue_full=%d paused=%d paused_available=0 "
    "isOnLimit=%d isInEstop=%d isInCollision=%d program_state=%d drag=%d "
    "status_errcode=%d powered_on=%d enabled=%d motion_state=%d "
    "status_errmsg_length=%d status_errmsg=%.*s",
    motion.motion_line,motion.motion_line_sdk,motion.inpos,motion.err_add_line,
    motion.queue,motion.active_queue,motion.queue_full,motion.paused,
    motion.isOnLimit,motion.isInEstop,motion.isInCollision,
    static_cast<int>(raw.program),raw.drag,status.errcode,status.powered_on,
    status.enabled,raw.motion_state,length,length,status.errmsg);
}

FeedbackSnapshot collect_safety_feedback(JAKAZuRobot & robot)
{
  FeedbackSnapshot snapshot;
  diagnostic_time(snapshot);
  RobotStatus_simple status{};
  ProgramState program = PROGRAM_IDLE;
  MotionStatus motion{};
  BOOL drag = FALSE;
  // A failed safety-state read must not be published as a normal/idle state.
  int & state_error = snapshot.robot_state_error;
  if ((state_error = timed_read(snapshot, FeedbackRead::kMotion, [&] {return (robot.get_motion_status(&motion));})) == 0 &&
    (state_error = timed_read(snapshot, FeedbackRead::kDrag, [&] {return (robot.is_in_drag_mode(&drag));})) == 0 &&
    (state_error = timed_read(snapshot, FeedbackRead::kStatus, [&] {
      const int result=(robot.get_robot_status_simple(&status));
      if (result==0) {
        diagnostic_time(snapshot);
        snapshot.diagnostic.controller_status_valid=true;
        snapshot.diagnostic.controller_code=status.errcode;
        snapshot.diagnostic.controller_text=std::string(status.errmsg,strnlen(status.errmsg,sizeof(status.errmsg)));
      }
      return result;
    })) == 0 &&
    (state_error = timed_read(snapshot, FeedbackRead::kProgram, [&] {return (robot.get_program_state(&program));})) == 0)
  {
    snapshot.robot_state.emplace();
    auto & message = *snapshot.robot_state;
    if (motion.isInEstop) message.motion_state = 2;
    else if (status.errcode || motion.isOnLimit) message.motion_state = 4;
    else if (program == PROGRAM_PAUSED) message.motion_state = 1;
    // The deployed SDK's TCP path does not fill MotionStatus::paused. Keep
    // that raw field for diagnostics only; get_program_state supplies the
    // pause state, and idle still requires the complete stopped snapshot.
    else if (motion.inpos && motion.queue == 0 && motion.active_queue == 0 &&
      !motion.isInCollision && program == PROGRAM_IDLE && !drag) message.motion_state = 0;
    else message.motion_state = 3;
    message.power_state = status.powered_on ? 1 : 0;
    message.servo_state = status.enabled ? 1 : 0;
    message.collision_state = motion.isInCollision ? 1 : 0;
    diagnostic_time(snapshot);
    snapshot.diagnostic.valid=true;
    snapshot.diagnostic.controller_code=status.errcode;
    snapshot.diagnostic.controller_text=std::string(status.errmsg,strnlen(status.errmsg,sizeof(status.errmsg)));
    snapshot.diagnostic.motion_state=message.motion_state;
    snapshot.diagnostic.power_state=message.power_state;
    snapshot.diagnostic.servo_state=message.servo_state;
    snapshot.diagnostic.collision_state=message.collision_state;
    // These are the raw values from this successful safety read, not SDK error
    // codes. Preserve every field, including a bounded controller message.
    snapshot.raw_robot_state=FeedbackRobotState{motion,status,program,drag,message.motion_state};
  }

  if(state_error!=0){diagnostic_time(snapshot);snapshot.diagnostic.sdk_read_error=state_error;}

  return snapshot;
}

void collect_observation_feedback(
  JAKAZuRobot & robot, rclcpp::Clock & clock, FeedbackSnapshot & snapshot,
  int ft_data_type, const std::string & ft_frame_id, bool world_wrench_confirmed, double maximum_skew,
  const std::vector<int64_t> & healthy_status_codes)
{
  snapshot.world_wrench_maximum_skew_s = maximum_skew;
  // Keep TCP and its FT geometry together. No read is removed or cached.
  // Safety metadata belongs to the earlier stage and must not be refreshed.
  CartesianPose tcp{};
  snapshot.tool_error = timed_read(snapshot, FeedbackRead::kTcp, [&] {return (robot.get_tcp_position(&tcp));});
  if (snapshot.tool_error == 0) {
    snapshot.tool.emplace();
    auto & message = *snapshot.tool;
    message.header.stamp = clock.now();
    message.twist.linear.x = tcp.tran.x;
    message.twist.linear.y = tcp.tran.y;
    message.twist.linear.z = tcp.tran.z;
    message.twist.angular.x = tcp.rpy.rx * 180.0 / M_PI;
    message.twist.angular.y = tcp.rpy.ry * 180.0 / M_PI;
    message.twist.angular.z = tcp.rpy.rz * 180.0 / M_PI;
    int frame = -1;
    if (timed_read(snapshot, FeedbackRead::kUserFrame, [&] {return (robot.get_user_frame_id(&frame));}) == 0) {
      message.header.frame_id = "jaka_user_frame_" + std::to_string(frame);
    }
  }

  FTFrameType frame_before=FTFrame_Tool;
  int reference_before=-1;
  const bool geometry_requested=world_wrench_confirmed && ft_data_type==3;
  const bool source_geometry_valid=geometry_requested &&
    timed_read(snapshot, FeedbackRead::kForceFrameBefore, [&] {return (robot.get_ft_ctrl_frame(&frame_before));})==0 &&
    timed_read(snapshot, FeedbackRead::kReferenceBefore, [&] {return (robot.get_torque_ref_point(&reference_before));})==0;
  snapshot.world_wrench_reason = !world_wrench_confirmed ? "not_requested" :
    ft_data_type!=3 ? "requires_compensated_type3" :
    !source_geometry_valid ? "source_geometry_read_failed" :
    !snapshot.tool ? "tcp_read_failed" :
    snapshot.tool->header.frame_id!="jaka_user_frame_0" ? "tcp_not_world_frame" :
    "tool_geometry_read_failed";
  TorqSensorData data{};
  const auto wrench_error = timed_read(snapshot, FeedbackRead::kWrench, [&] {
    return (robot.get_torque_sensor_data(ft_data_type, &data));
  });
  snapshot.sensor_health = sensor_health(wrench_error,data.status,data.errorCode,healthy_status_codes);
  if (wrench_error == 0) {
    snapshot.wrench.emplace();
    auto & message = *snapshot.wrench;
    message.header.stamp = clock.now();
    message.header.frame_id = ft_frame_id;
    if (source_geometry_valid && snapshot.tool && snapshot.tool->header.frame_id=="jaka_user_frame_0") {
      int tool_id=-1,reference=-1;CartesianPose tool{};
      FTFrameType frame_after=FTFrame_Tool;
      if (timed_read(snapshot, FeedbackRead::kToolId, [&] {return (robot.get_tool_id(&tool_id));})==0 &&
        timed_read(snapshot, FeedbackRead::kToolData, [&] {return (robot.get_tool_data(tool_id,&tool));})==0 &&
        timed_read(snapshot, FeedbackRead::kReferenceAfter, [&] {return (robot.get_torque_ref_point(&reference));})==0 &&
        timed_read(snapshot, FeedbackRead::kForceFrameAfter, [&] {return (robot.get_ft_ctrl_frame(&frame_after));})==0) {
        const double age=(clock.now()-rclcpp::Time(snapshot.tool->header.stamp,clock.get_clock_type())).seconds();
        snapshot.world_wrench_geometry_age_s=age;
        const bool stable=reference==reference_before && frame_after==frame_before;
        const bool valid_age=std::isfinite(age) && age>=0 && std::isfinite(maximum_skew) && maximum_skew>=0;
        const std::array<double,6> source{data.data.fx,data.data.fy,data.data.fz,data.data.tx,data.data.ty,data.data.tz};
        const auto values=configured_wrench_at_tcp(tcp,source,static_cast<int>(frame_after),reference);
        snapshot.world_wrench_reason=!stable ? "source_geometry_changed" :
          !valid_age ? "geometry_age_invalid" : age>maximum_skew ? "geometry_age_exceeded" :
          !values ? "unsupported_source_geometry" : "available";
        if (stable && valid_age && age<=maximum_skew && values) {
          snapshot.world_wrench.emplace();auto & world=*snapshot.world_wrench;
          // Conservative time is the earlier TCP read, bounding both host-read ages.
          world.header.stamp=snapshot.tool->header.stamp;world.header.frame_id="massage_tool_tip_world_aligned";
          message.header.frame_id=frame_after==FTFrame_World ? world.header.frame_id : "massage_tool_tip";
          world.wrench.force.x=(*values)[0];world.wrench.force.y=(*values)[1];world.wrench.force.z=(*values)[2];
          world.wrench.torque.x=(*values)[3];world.wrench.torque.y=(*values)[4];world.wrench.torque.z=(*values)[5];
        }
      }
    }
    message.wrench.force.x = data.data.fx;
    message.wrench.force.y = data.data.fy;
    message.wrench.force.z = data.data.fz;
    message.wrench.torque.x = data.data.tx;
    message.wrench.torque.y = data.data.ty;
    message.wrench.torque.z = data.data.tz;
  } else {
    snapshot.world_wrench_reason="native_wrench_read_failed";
  }
  // Read joints immediately before handoff, once per cycle. Earlier status and
  // tool/FT reads must not age this independent planning observation before it
  // can be published. All SDK calls remain serialized under the caller's lock;
  // strict force protection batches are a separate, unchanged acquisition path.
  JointValue joints{};
  snapshot.joint_error = timed_read(snapshot, FeedbackRead::kJoints, [&] {return (robot.get_joint_position(&joints));});
  if (snapshot.joint_error != 0) {
    // Keep the previous fail-closed output contract, while retaining the real
    // timings of the reads already attempted earlier in this cycle.
    snapshot.tool.reset(); snapshot.robot_state.reset(); snapshot.wrench.reset();
    snapshot.world_wrench.reset(); snapshot.raw_robot_state.reset();
    snapshot.world_wrench_geometry_age_s.reset();
    snapshot.diagnostic.valid=false;
    snapshot.diagnostic.sdk_read_error=snapshot.joint_error;
    snapshot.world_wrench_reason="joint_read_failed";
    return;
  }
  snapshot.joints.emplace();
  snapshot.joints->header.stamp = clock.now();
  for (int index = 0; index < 6; ++index) {
    snapshot.joints->name.push_back("joint_" + std::to_string(index + 1));
    snapshot.joints->position.push_back(joints.jVal[index]);
  }

}

FeedbackSnapshot collect_feedback(
  JAKAZuRobot & robot, rclcpp::Clock & clock,
  int ft_data_type, const std::string & ft_frame_id, bool world_wrench_confirmed, double maximum_skew,
  const std::vector<int64_t> & healthy_status_codes)
{
  auto snapshot = collect_safety_feedback(robot);
  collect_observation_feedback(
    robot, clock, snapshot, ft_data_type, ft_frame_id, world_wrench_confirmed, maximum_skew, healthy_status_codes);
  return snapshot;
}
}  // namespace jaka_driver
