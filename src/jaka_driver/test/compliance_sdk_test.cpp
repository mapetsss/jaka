#include <gtest/gtest.h>
#include <cstring>
#include "jaka_driver/compliance_sdk.hpp"
namespace {int setters=0;}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_tool_id(int * v) {*v=2;return 0;}
errno_t JAKAZuRobot::get_tool_data(int,CartesianPose * v) {*v={};v->tran.z=60;return 0;}
errno_t JAKAZuRobot::get_payload(PayLoad * v) {*v={};v->mass=.077;v->centroid.z=22.26429077;return 0;}
errno_t JAKAZuRobot::get_torq_sensor_tool_payload(PayLoad * v) {*v={};v->mass=.031;v->centroid.z=17;return 0;}
errno_t JAKAZuRobot::get_ft_ctrl_frame(FTFrameType * v) {*v=FTFrame_World;return 0;}
errno_t JAKAZuRobot::get_torque_ref_point(int * v) {*v=1;return 0;}
errno_t JAKAZuRobot::get_compliant_type(int * a,int * b) {*a=1;*b=0;return 0;}
errno_t JAKAZuRobot::get_compliant_speed_limit(double * a,double * b) {*a=2;*b=.1;return 0;}
errno_t JAKAZuRobot::get_approach_speed_limit(double * a,double * b) {*a=3;*b=.2;return 0;}
errno_t JAKAZuRobot::get_torque_sensor_soft_limit(FTxyz * v) {*v={};v->fz=5;v->tz=1;return 0;}
errno_t JAKAZuRobot::get_admit_ctrl_config(RobotAdmitCtrl * v) {*v={};return 0;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL * v) {*v=FALSE;return 0;}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple * v) {*v={};v->enabled=v->powered_on=TRUE;return 0;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus * v) {*v={};v->inpos=TRUE;return 0;}
errno_t JAKAZuRobot::get_sdk_version(char * v) {std::strcpy(v,"SYNTHETIC_VERSION");return 0;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL * v) {*v=FALSE;return 0;}
errno_t JAKAZuRobot::get_program_state(ProgramState * v) {*v=PROGRAM_IDLE;return 0;}
errno_t JAKAZuRobot::set_compliant_speed_limit(double,double) {++setters;return 0;}
errno_t JAKAZuRobot::set_approach_speed_limit(double,double) {++setters;return 0;}
errno_t JAKAZuRobot::set_compliant_type(int,int) {++setters;return 0;}
TEST(ComplianceSdkAdapter, DistinctPayloadsAndUnitsArePreservedWithoutHostCompensation) {
 JAKAZuRobot robot;jaka_driver::JakaComplianceDevice adapter(robot,Json::Value());
 Json::Value context;
 for(auto read:adapter.reads()){Json::Value value;ASSERT_TRUE(read.prerequisite());ASSERT_EQ(read.invoke(value),0);context[read.name]=value;}
 EXPECT_DOUBLE_EQ(context["get_tool_data"]["tcp_mm"][2].asDouble(),60);
 EXPECT_DOUBLE_EQ(context["get_payload"]["mass_kg"].asDouble(),.077);
 EXPECT_DOUBLE_EQ(context["get_torq_sensor_tool_payload"]["mass_kg"].asDouble(),.031);
 EXPECT_DOUBLE_EQ(context["get_payload"]["centroid_mm"][2].asDouble(),22.26429077);
 EXPECT_EQ(context["get_ft_ctrl_frame"]["force_frame"],1);
 EXPECT_EQ(context["get_torque_ref_point"]["torque_reference"],1);
 EXPECT_EQ(context["get_sdk_version"]["sdk_version"],"SYNTHETIC_VERSION");
 EXPECT_FALSE(adapter.compatibility_rejection().empty());EXPECT_EQ(setters,0);
}
TEST(ComplianceSdkAdapter, RuntimeIdentityLeavesUnavailableFirmwareAndLoadedSdkUnknown) {
 const auto j=jaka_driver::compliance_runtime_identity("");
 EXPECT_TRUE(j["firmware_version"].isNull());EXPECT_TRUE(j["sdk_library_sha256"].isNull());
 EXPECT_EQ(j["executable_sha256"].asString().size(),64u);
}
