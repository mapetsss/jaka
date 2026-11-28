// Private source-first contract tests. The tests-only stage intentionally has
// no typed_transport_payload.hpp; root owns that missing-implementation build RED.
#include "typed_transport_payload.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>

namespace {
using a2::transport::typed_payload;
namespace srv = massage_msgs::srv;
Json::Value literal(const char * text) {
  Json::Value value;
  std::istringstream input(text);
  input >> value;
  return value;
}
void expect_payload(const Json::Value & actual, const char * expected) {
  ASSERT_TRUE(actual.isObject());
  Json::StreamWriterBuilder writer;
  // JSON integer tokens are compared exactly, without signed/unsigned storage
  // tag differences for positive literals or conversion through double.
  EXPECT_EQ(Json::writeString(writer, literal(expected)), Json::writeString(writer, actual));
}
massage_msgs::msg::FeedbackReadBatch batch_fixture() {
  massage_msgs::msg::FeedbackReadBatch value;
  value.host_id="host-A"; value.boot_id="boot-B"; value.reader_instance_id="reader-C";
  value.feedback_source="source-D"; value.session_id="lease-E";
  value.batch_id=std::numeric_limits<std::uint64_t>::max(); value.valid=true;
  value.start_monotonic_ns=-9007199254740993LL; value.end_monotonic_ns=9007199254740995LL;
  value.start_unix_ns=-9007199254740997LL; value.end_unix_ns=9007199254740999LL;
  value.lock_wait_ns=9007199254741001LL;
  value.signal_names={"mode", "tcp", "joints"};
  value.signal_start_monotonic_ns={-9007199254741003LL, 9007199254741005LL, -7};
  value.signal_end_monotonic_ns={9007199254741007LL, -9007199254741009LL, 11};
  value.signal_error_codes={-13, 0, 17};
  value.mode_valid=false; value.force_enabled=true; value.force_frame=-19; value.torque_reference=23;
  value.compensated_wrench_raw={1.25, -2.25, 3.25, -4.25, 5.25, -6.25};
  value.tcp_raw_mm_rad={7.25, -8.25, 9.25, -10.25, 11.25, -12.25};
  value.joints_valid=true; value.joint_position_rad={13.25, -14.25, 15.25, -16.25, 17.25, -18.25};
  value.sensor_time_available=false; value.sensor_time_ns=std::numeric_limits<std::int64_t>::min();
  value.sensor_clock_domain="unavailable-but-retained"; value.sensor_sequence_available=true;
  value.sensor_sequence=9007199254740993ULL;
  return value;
}
constexpr const char * kBatchExpected=R"json({
  "host_id":"host-A","boot_id":"boot-B","reader_instance_id":"reader-C",
  "feedback_source":"source-D","session_id":"lease-E","batch_id":18446744073709551615,
  "valid":true,"start_monotonic_ns":-9007199254740993,"end_monotonic_ns":9007199254740995,
  "start_unix_ns":-9007199254740997,"end_unix_ns":9007199254740999,"lock_wait_ns":9007199254741001,
  "signal_names":["mode","tcp","joints"],"signal_start_monotonic_ns":[-9007199254741003,9007199254741005,-7],
  "signal_end_monotonic_ns":[9007199254741007,-9007199254741009,11],"signal_error_codes":[-13,0,17],
  "mode_valid":false,"force_enabled":true,"force_frame":-19,"torque_reference":23,
  "compensated_wrench_raw":[1.25,-2.25,3.25,-4.25,5.25,-6.25],
  "tcp_raw_mm_rad":[7.25,-8.25,9.25,-10.25,11.25,-12.25],"joints_valid":true,
  "joint_position_rad":[13.25,-14.25,15.25,-16.25,17.25,-18.25],
  "sensor_time_available":false,"sensor_time_ns":-9223372036854775808,
  "sensor_clock_domain":"unavailable-but-retained","sensor_sequence_available":true,"sensor_sequence":9007199254740993
})json";

TEST(A2TypedTransportPayload, NativeRequestRetainsEveryDistinctControlAndReleaseField) {
  srv::NativeForceControl::Request value;
  value.command=7; value.session_id="native-request-session"; value.frame=-3;
  value.enabled_axes={true,false,true,false,false,true};
  value.damping={1.25,2.25,3.25,4.25,5.25,6.25};
  value.rebound={7.25,8.25,9.25,10.25,11.25,12.25};
  value.target_wrench={-13.25,-14.25,-15.25,-16.25,-17.25,-18.25};
  value.maximum_world_wrench={19.25,20.25,21.25,22.25,23.25,24.25};
  value.maximum_absolute_wrench={25.25,26.25,27.25,28.25,29.25,30.25};
  value.compliance_speed_mm_s=31.25; value.compliance_angular_speed_rad_s=32.25;
  value.approach_speed_mm_s=33.25; value.approach_angular_speed_rad_s=34.25;
  value.maximum_displacement_mm=35.25; value.timeout=36.25;
  value.require_release_confirmation=true; value.mode_switch_confirmed=false; value.sensor_frame_confirmed=true;
  value.expected_tool_id=-37; value.surface_position_mm={38.25,-39.25,40.25};
  value.surface_uncertainty_mm=41.25; value.minimum_release_clearance_mm=42.25;
  value.maximum_press_depth_mm=43.25; value.maximum_lateral_displacement_mm=44.25;
  value.maximum_release_distance_mm=45.25; value.release_speed_mm_s=46.25;
  value.release_acceleration_mm_s2=47.25; value.release_force_threshold=48.25;
  value.release_torque_threshold=49.25; value.release_confirmation_duration=50.25;
  value.release_timeout=51.25; value.feedback_timeout=52.25; value.compressive_force_sign=-1.0;
  expect_payload(typed_payload(value),R"json({
    "command":7,"session_id":"native-request-session","frame":-3,"enabled_axes":[true,false,true,false,false,true],
    "damping":[1.25,2.25,3.25,4.25,5.25,6.25],"rebound":[7.25,8.25,9.25,10.25,11.25,12.25],
    "target_wrench":[-13.25,-14.25,-15.25,-16.25,-17.25,-18.25],
    "maximum_world_wrench":[19.25,20.25,21.25,22.25,23.25,24.25],
    "maximum_absolute_wrench":[25.25,26.25,27.25,28.25,29.25,30.25],
    "compliance_speed_mm_s":31.25,"compliance_angular_speed_rad_s":32.25,
    "approach_speed_mm_s":33.25,"approach_angular_speed_rad_s":34.25,
    "maximum_displacement_mm":35.25,"timeout":36.25,"require_release_confirmation":true,
    "mode_switch_confirmed":false,"sensor_frame_confirmed":true,"expected_tool_id":-37,
    "surface_position_mm":[38.25,-39.25,40.25],"surface_uncertainty_mm":41.25,
    "minimum_release_clearance_mm":42.25,"maximum_press_depth_mm":43.25,
    "maximum_lateral_displacement_mm":44.25,"maximum_release_distance_mm":45.25,
    "release_speed_mm_s":46.25,"release_acceleration_mm_s2":47.25,"release_force_threshold":48.25,
    "release_torque_threshold":49.25,"release_confirmation_duration":50.25,"release_timeout":51.25,
    "feedback_timeout":52.25,"compressive_force_sign":-1.0
  })json");
}

TEST(A2TypedTransportPayload, FeedbackBatchKeepsAllFieldsIncludingUnavailableWideClockValues) {
  const auto payload=typed_payload(batch_fixture());
  expect_payload(payload,kBatchExpected);
  EXPECT_EQ(payload["batch_id"].asUInt64(),std::numeric_limits<std::uint64_t>::max());
  EXPECT_EQ(payload["sensor_sequence"].asUInt64(),9007199254740993ULL);
  EXPECT_EQ(payload["sensor_time_ns"].asInt64(),std::numeric_limits<std::int64_t>::min());
  EXPECT_EQ(payload["signal_start_monotonic_ns"][0].asInt64(),-9007199254741003LL);
  // A validity flag is evidence, not permission to erase its actual raw fields.
  EXPECT_FALSE(payload["sensor_time_available"].asBool());
  EXPECT_EQ(payload["sensor_clock_domain"].asString(),"unavailable-but-retained");
}

TEST(A2TypedTransportPayload, NativeResponseKeepsIndependentFlagsAndNestedReadIdentity) {
  srv::NativeForceControl::Response value;
  value.success=false; value.error_code=-41; value.message="native reply\nwith detail";
  value.session_id="native-response-session"; value.mode_valid=true; value.force_control_enabled=false;
  value.motion_active=true; value.faulted=false; value.stopping=true; value.release_active=false;
  value.recovery_required=true; value.stop_confirmed=false; value.force_disabled=true;
  value.configuration_restored=false; value.unloaded=true; value.separated=false;
  value.sampled_at_unix_ns=-9007199254740995LL; value.read_batch=batch_fixture();
  value.response_send_monotonic_ns=9007199254740997LL;
  value.response_send_unix_ns=std::numeric_limits<std::int64_t>::max();
  value.tcp_position_mm={-1.25,2.25,-3.25}; value.world_wrench={4.25,-5.25,6.25,-7.25,8.25,-9.25};
  auto expected=literal(R"json({
    "success":false,"error_code":-41,"message":"native reply\nwith detail","session_id":"native-response-session",
    "mode_valid":true,"force_control_enabled":false,"motion_active":true,"faulted":false,"stopping":true,
    "release_active":false,"recovery_required":true,"stop_confirmed":false,"force_disabled":true,
    "configuration_restored":false,"unloaded":true,"separated":false,
    "sampled_at_unix_ns":-9007199254740995,"response_send_monotonic_ns":9007199254740997,
    "response_send_unix_ns":9223372036854775807,"tcp_position_mm":[-1.25,2.25,-3.25],
    "world_wrench":[4.25,-5.25,6.25,-7.25,8.25,-9.25]
  })json");
  expected["read_batch"]=literal(kBatchExpected); // independently specified nested expected values
  const auto actual=typed_payload(value);
  Json::StreamWriterBuilder writer;
  EXPECT_EQ(Json::writeString(writer,expected),Json::writeString(writer,actual));
  EXPECT_EQ(actual["response_send_unix_ns"].asInt64(),std::numeric_limits<std::int64_t>::max());
  EXPECT_EQ(actual["read_batch"]["batch_id"].asUInt64(),std::numeric_limits<std::uint64_t>::max());
}

TEST(A2TypedTransportPayload, LegacyRequestsPreserveLimitsAxisAndFrameWithoutCoercion) {
  srv::SetTorqueSensorSoftLimit::Request limits;
  limits.limits={1.25,-2.25,3.25,-4.25,5.25,-6.25};
  expect_payload(typed_payload(limits),R"({"limits":[1.25,-2.25,3.25,-4.25,5.25,-6.25]})");
  srv::SetAdmittanceConfig::Request axis;
  axis.axis=-2; axis.option=7; axis.maximum_speed_wrench=1.25; axis.constant_wrench=-2.25;
  axis.normal_track=-3; axis.rebound_wrench=4.25;
  expect_payload(typed_payload(axis),R"({"axis":-2,"option":7,"maximum_speed_wrench":1.25,"constant_wrench":-2.25,"normal_track":-3,"rebound_wrench":4.25})");
  srv::SetForceControlFrame::Request frame; frame.frame=-5;
  expect_payload(typed_payload(frame),R"({"frame":-5})");
}

TEST(A2TypedTransportPayload, AdmittanceReadbackPreservesEveryValidityOwnerSpeedAndAxisField) {
  srv::GetAdmittanceState::Response value;
  value.success=true; value.error_code=-43; value.message="admittance raw";
  value.force_control_enabled=true; value.manual_admittance_commanded=false; value.control_idle=true;
  value.force_control_frame=-2; value.sensor_compensation=3; value.compliance_type=-4;
  value.compliance_linear_speed_limit_mm_s=5.25; value.compliance_angular_speed_limit_rad_s=6.25;
  value.approach_linear_speed_limit_mm_s=7.25; value.approach_angular_speed_limit_rad_s=8.25;
  value.control_owner="admittance-owner"; value.soft_limits={9.25,10.25,11.25,12.25,13.25,14.25};
  value.axis_options={-1,2,-3,4,-5,6}; value.maximum_speed_wrench={15.25,16.25,17.25,18.25,19.25,20.25};
  value.constant_wrench={-21.25,-22.25,-23.25,-24.25,-25.25,-26.25};
  value.normal_track={7,-8,9,-10,11,-12}; value.rebound_wrench={27.25,28.25,29.25,30.25,31.25,32.25};
  expect_payload(typed_payload(value),R"json({
    "success":true,"error_code":-43,"message":"admittance raw","force_control_enabled":true,
    "manual_admittance_commanded":false,"control_idle":true,"force_control_frame":-2,
    "sensor_compensation":3,"compliance_type":-4,"compliance_linear_speed_limit_mm_s":5.25,
    "compliance_angular_speed_limit_rad_s":6.25,"approach_linear_speed_limit_mm_s":7.25,
    "approach_angular_speed_limit_rad_s":8.25,"control_owner":"admittance-owner",
    "soft_limits":[9.25,10.25,11.25,12.25,13.25,14.25],"axis_options":[-1,2,-3,4,-5,6],
    "maximum_speed_wrench":[15.25,16.25,17.25,18.25,19.25,20.25],
    "constant_wrench":[-21.25,-22.25,-23.25,-24.25,-25.25,-26.25],"normal_track":[7,-8,9,-10,11,-12],
    "rebound_wrench":[27.25,28.25,29.25,30.25,31.25,32.25]
  })json");
}

TEST(A2TypedTransportPayload, ToolRequestsKeepAxisOptionsAndDistinctTuning) {
  srv::SetToolDriveConfig::Request config;
  config.axis=-1; config.option=2; config.rebound=-3.25; config.rigidity=4.25;
  expect_payload(typed_payload(config),R"({"axis":-1,"option":2,"rebound":-3.25,"rigidity":4.25})");
  srv::SetToolDriveFrame::Request frame; frame.frame=-7;
  expect_payload(typed_payload(frame),R"({"frame":-7})");
  srv::SetToolDriveTuning::Request tuning; tuning.sensitivity_level=-11; tuning.warning_range=13;
  expect_payload(typed_payload(tuning),R"({"sensitivity_level":-11,"warning_range":13})");
}

TEST(A2TypedTransportPayload, ToolReadbackKeepsErrorValidityOwnershipAndAllAxisValues) {
  srv::GetToolDriveState::Response value;
  value.success=false; value.error_code=-47; value.message="tool warning"; value.enabled=true;
  value.warning_state=-2; value.frame=3; value.control_owner="tool-owner";
  value.sensitivity_level=-5; value.warning_range=7; value.axis_options={-1,2,-3,4,-5,6};
  value.rebound={1.25,2.25,3.25,4.25,5.25,6.25}; value.rigidity={-7.25,-8.25,-9.25,-10.25,-11.25,-12.25};
  expect_payload(typed_payload(value),R"json({
    "success":false,"error_code":-47,"message":"tool warning","enabled":true,"warning_state":-2,
    "frame":3,"control_owner":"tool-owner","sensitivity_level":-5,"warning_range":7,
    "axis_options":[-1,2,-3,4,-5,6],"rebound":[1.25,2.25,3.25,4.25,5.25,6.25],
    "rigidity":[-7.25,-8.25,-9.25,-10.25,-11.25,-12.25]
  })json");
}

template<class Response> void expect_command_reply() {
  Response response; response.success=true; response.error_code=-53; response.message="command reply\nnot success-only";
  expect_payload(typed_payload(response),R"({"success":true,"error_code":-53,"message":"command reply\nnot success-only"})");
}
TEST(A2TypedTransportPayload, EveryCommandResponseRetainsErrorAndMessageEvenWhenSuccessIsTrue) {
  expect_command_reply<srv::SetTorqueSensorSoftLimit::Response>();
  expect_command_reply<srv::SetAdmittanceConfig::Response>();
  expect_command_reply<srv::SetForceControlFrame::Response>();
  expect_command_reply<srv::SetToolDriveConfig::Response>();
  expect_command_reply<srv::SetToolDriveFrame::Response>();
  expect_command_reply<srv::SetToolDriveTuning::Response>();
}

TEST(A2TypedTransportPayload, SetBoolKeepsOriginalEnableAndReplyValuesForBothBackends) {
  std_srvs::srv::SetBool::Request request; request.data=true;
  expect_payload(typed_payload(request),R"({"data":true})");
  request.data=false; expect_payload(typed_payload(request),R"({"data":false})");
  std_srvs::srv::SetBool::Response response; response.success=true; response.message="held true later replied";
  expect_payload(typed_payload(response),R"({"success":true,"message":"held true later replied"})");
}

TEST(A2TypedTransportPayload, EmptyStateRequestsAreObjectsWithNoSyntheticGeneratedMember) {
  const auto admittance=typed_payload(srv::GetAdmittanceState::Request{});
  const auto tool=typed_payload(srv::GetToolDriveState::Request{});
  ASSERT_TRUE(admittance.isObject()); EXPECT_EQ(admittance.size(),0U);
  ASSERT_TRUE(tool.isObject()); EXPECT_EQ(tool.size(),0U);
}

TEST(A2TypedTransportPayload, NonFiniteAndNegativeZeroSurviveScalarsFixedAndNestedArrays) {
  const auto infinity=std::numeric_limits<double>::infinity();
  srv::NativeForceControl::Request request;
  request.timeout=std::numeric_limits<double>::quiet_NaN(); request.feedback_timeout=-0.0;
  request.damping={infinity,-infinity,-0.0,1.25,2.25,3.25};
  auto encoded=typed_payload(request);
  EXPECT_EQ(encoded["timeout"].asString(),"NaN");
  EXPECT_EQ(encoded["damping"][0].asString(),"positive_infinity");
  EXPECT_EQ(encoded["damping"][1].asString(),"negative_infinity");
  EXPECT_TRUE(std::signbit(encoded["feedback_timeout"].asDouble()));
  EXPECT_TRUE(std::signbit(encoded["damping"][2].asDouble()));
  srv::NativeForceControl::Response response;
  response.world_wrench[0]=infinity; response.read_batch.tcp_raw_mm_rad[1]=-infinity;
  response.read_batch.compensated_wrench_raw[2]=std::numeric_limits<double>::quiet_NaN();
  response.read_batch.joint_position_rad[3]=-0.0;
  encoded=typed_payload(response);
  EXPECT_EQ(encoded["world_wrench"][0].asString(),"positive_infinity");
  EXPECT_EQ(encoded["read_batch"]["tcp_raw_mm_rad"][1].asString(),"negative_infinity");
  EXPECT_EQ(encoded["read_batch"]["compensated_wrench_raw"][2].asString(),"NaN");
  EXPECT_TRUE(std::signbit(encoded["read_batch"]["joint_position_rad"][3].asDouble()));
  Json::StreamWriterBuilder writer;
  const auto roundtrip=literal(Json::writeString(writer,encoded).c_str());
  EXPECT_EQ(roundtrip["read_batch"]["tcp_raw_mm_rad"][1].asString(),"negative_infinity");
}
} // namespace
