// No SDK linked: fake controller records the real Action server's commands.
#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include <algorithm>
#include <deque>
#include <cmath>
#include <future>
#include <vector>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include "jaka_driver/native_cartesian_move_server.hpp"
#include "massage_msgs/knead_profile.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "jaka_driver/native_force_control_server.hpp"
#include "jaka_driver/native_force_commissioning.hpp"
#include "jaka_driver/native_joint_move_server.hpp"
#include "jaka_driver/lifecycle_preparation_server.hpp"
#include "jaka_driver/force_descent_server.hpp"
#include <stdexcept>
using namespace jaka_driver;
using namespace std::chrono_literals;
namespace {
bool descent_test_mode=false,descent_servo_on=false,descent_abort_throws=false,descent_mode_throws=false;
int descent_servo_off_error=0,descent_servo_on_calls=0,descent_servo_off_calls=0;
int descent_servo_delay_ms=0;
double descent_abort_pose_z=0,descent_abort_pose_x=0,descent_abort_pose_rx=0,descent_drift_x=0,descent_drift_rx=0;
bool descent_lagged_tcp=false,descent_force_by_direction=false;
double descent_tracking_fraction{1.0};
CartesianPose descent_previous_pose{};
std::deque<double> descent_force_after_servo;
std::vector<CartesianPose> descent_references;
std::vector<CartesianPose> descent_measured_poses;
std::vector<std::chrono::steady_clock::time_point> descent_sent_times,descent_force_sample_times,descent_return_times;
CartesianPose pose{};
JointValue joint_pose{};
int calls=0, aborts=0, active_reads=0;
int controller_error_after_start{0};
std::string controller_message_after_start;
int sensor_status=0,sensor_error_code=0;
bool lifecycle_power=true,lifecycle_enabled=true;
int lifecycle_power_calls=0,lifecycle_enable_calls=0,program_read_error=0;
int pose_read_error=0, pose_read_delay_ms=0;
std::vector<std::chrono::steady_clock::time_point> linear_sent_times;
double circles=0, programmed_speed=0, programmed_acceleration=0;
CartesianPose programmed_end{}, programmed_mid{};
int mode=0;
bool stay_busy=false, queued_linear=false, retained_paused=false, collision_after_start=false;
bool ignore_abort=false;
bool stationary_circle=false,partial_circle=false,circle_trace_active=false;
int circle_step=0;
double circle_final_residual=0;
int queue_reads=0, full_reads=0, fail_call=0;
int rapid_delay_ms=0;
double rapid_rate_value=1;
int sensor_delay_ms=0;
int damping_delay_ms=0, damping_writes=0;
double sensor_force_z=0;
std::vector<std::chrono::steady_clock::time_point> sensor_starts;
std::deque<CartesianPose> pending;
std::vector<CartesianPose> sent_poses;
std::vector<double> tolerances;
int force_mode_writes=0;
bool force_enabled=false;
int force_frame=0, force_enable_error=0, force_config_error=0, force_abort_error=0;
int torque_reference=1;
RobotAdmitCtrl force_config{};
FTxyz force_limits{};
double force_speed=1, force_angular=.1, approach_speed=100, approach_angular=.5;
double force_offset_x=0, force_offset_z=0;
int tool_reads=0,tool_data_reads=0,tool_read_error=0;
bool change_tool=false,change_tool_data=false;
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::power_on(){++lifecycle_power_calls;return 0;}
errno_t JAKAZuRobot::enable_robot(){++lifecycle_enable_calls;return 0;}
errno_t JAKAZuRobot::servo_speed_foresight(int,double){return 0;}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple *s)
{
  *s = {};
  s->powered_on = lifecycle_power;
  s->enabled = lifecycle_enabled;
  if (calls > 0 && controller_error_after_start != 0)
  {
    s->errcode = controller_error_after_start;
    std::copy_n(controller_message_after_start.data(),
                std::min(controller_message_after_start.size(), sizeof(s->errmsg)), s->errmsg);
    // Only one read sees the fault, as with a controller alarm cleared by stopping.
    controller_error_after_start = 0;
    controller_message_after_start.clear();
  }
  return 0;
}
errno_t JAKAZuRobot::get_motion_status(MotionStatus *s){
 *s={};s->inpos=TRUE;s->paused=retained_paused;s->isInCollision=collision_after_start && calls>0;
 if(queued_linear){
   if(!pending.empty() && !stay_busy && ++queue_reads%3==0){pose=pending.front();pending.pop_front();}
   s->queue=static_cast<int>(pending.size());s->queue_full=pending.size()>=2;
   s->inpos=pending.empty();if(s->queue_full)++full_reads;
 } else if(circle_trace_active && !stay_busy){
   ++circle_step;++active_reads;
   const double angle=partial_circle ? (circle_step==1 ? M_PI/4 : circle_step==2 ? M_PI/2 : circle_step==3 ? M_PI/4 : 0) :
     circle_step*M_PI/8+(circle_step==int(16*circles) ? circle_final_residual:0);
   pose.tran.x=1-std::cos(angle);pose.tran.y=std::sin(angle);pose.tran.z=0;
   if(circle_step<(partial_circle ? 4 : int(16*circles)))s->active_queue=1;
   else circle_trace_active=false;
 } else if(calls && (stay_busy || active_reads++<3))s->active_queue=1;
 return 0;
}
errno_t JAKAZuRobot::get_program_state(ProgramState *s){*s=PROGRAM_IDLE;return program_read_error;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL *s){*s=FALSE;return 0;}
errno_t JAKAZuRobot::get_rapidrate(double *s){if(rapid_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(rapid_delay_ms));*s=rapid_rate_value;return 0;}
errno_t JAKAZuRobot::get_approach_speed_limit(double *v,double *w){*v=approach_speed;*w=approach_angular;return 0;}
errno_t JAKAZuRobot::get_tcp_position(CartesianPose *s){if(pose_read_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(pose_read_delay_ms));*s=descent_test_mode && descent_servo_on && descent_lagged_tcp ? descent_previous_pose:pose;return pose_read_error;}
errno_t JAKAZuRobot::motion_abort(){++aborts;if(descent_test_mode){if(descent_abort_throws)throw std::runtime_error("injected abort exception");pose.tran.z+=descent_abort_pose_z;pose.tran.x+=descent_abort_pose_x;pose.rpy.rx+=descent_abort_pose_rx;}if(force_abort_error)return force_abort_error;if(ignore_abort)return 0;pending.clear();circle_trace_active=false;stay_busy=false;active_reads=4;return 0;}
errno_t JAKAZuRobot::get_joint_position(JointValue *value){*value=joint_pose;return 0;}
errno_t JAKAZuRobot::joint_move(const JointValue *value,MoveMode,BOOL,double,double,double,const OptionalCond*){
 ++calls;joint_pose=*value;return 0;
}
errno_t JAKAZuRobot::set_ft_ctrl_mode(BOOL value){++force_mode_writes;force_enabled=value;return force_enable_error;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *value){*value=force_enabled;return 0;}
errno_t JAKAZuRobot::set_ft_ctrl_config(AdmitCtrlType value){
 if(force_enabled){++damping_writes;if(damping_delay_ms){
   const auto delay=damping_delay_ms;damping_delay_ms=0;
   std::this_thread::sleep_for(std::chrono::milliseconds(delay));}}
 force_config.admit_ctrl[value.axis]=value;return force_config_error;
}
errno_t JAKAZuRobot::get_ft_ctrl_config(RobotAdmitCtrl *value){*value=force_config;return 0;}
errno_t JAKAZuRobot::set_ft_ctrl_frame(FTFrameType value){force_frame=value;return 0;}
errno_t JAKAZuRobot::get_ft_ctrl_frame(FTFrameType *value){*value=static_cast<FTFrameType>(force_frame);return 0;}
errno_t JAKAZuRobot::set_compliant_speed_limit(double v,double w){force_speed=v;force_angular=w;return 0;}
errno_t JAKAZuRobot::get_compliant_speed_limit(double *v,double *w){*v=force_speed;*w=force_angular;return 0;}
errno_t JAKAZuRobot::set_approach_speed_limit(double v,double w){approach_speed=v;approach_angular=w;return 0;}
errno_t JAKAZuRobot::set_torque_sensor_soft_limit(FTxyz value){force_limits=value;return 0;}
errno_t JAKAZuRobot::get_torque_sensor_soft_limit(FTxyz *value){*value=force_limits;return 0;}
errno_t JAKAZuRobot::get_torque_sensor_data(int,TorqSensorData *value){sensor_starts.push_back(std::chrono::steady_clock::now());if(sensor_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(sensor_delay_ms));*value={};value->status=sensor_status;value->errorCode=sensor_error_code;value->data.fz=sensor_force_z;return 0;}
errno_t JAKAZuRobot::linear_move(const CartesianPose *p,MoveMode,BOOL,double,double,double tol,const OptionalCond*,double,double){
 ++calls;if(calls==fail_call)return -77;
 if(queued_linear){if(pending.size()>=2)return -88;pending.push_back(*p);}else pose=*p;
 linear_sent_times.push_back(std::chrono::steady_clock::now());
 sent_poses.push_back(*p);tolerances.push_back(tol);return 0;
}
errno_t JAKAZuRobot::circular_move(const CartesianPose* p,const CartesianPose* mid,MoveMode,BOOL,double speed,double acceleration,double,const OptionalCond*,double n,int m){
 ++calls;if(n==0)pose=*p;
 // Known 1mm-radius clockwise fixture. Queue activity alone is a separate
 // stationary fault mode; this trace supplies actual intermediate TCP reads.
 circle_trace_active=n>0 && !force_enabled && !stationary_circle &&
   p->tran.x==2 && p->tran.y==0 && p->tran.z==0 && mid->tran.x==1 && mid->tran.y==1 && mid->tran.z==0;
 circle_step=0;
 if(force_enabled){pose.tran.x+=force_offset_x;pose.tran.z+=force_offset_z;}
 circles=n;mode=m;programmed_speed=speed;programmed_acceleration=acceleration;programmed_end=*p;programmed_mid=*mid;return 0;}
class NativeCircleTest:public ::testing::Test {
protected:
using A=massage_msgs::action::ExecuteCartesianMove;
rclcpp::Node::SharedPtr node;
std::unique_ptr<JAKAZuRobot> robot;
std::shared_ptr<NativeCartesianMoveServer> server;
std::shared_ptr<NativeForceControlServer> force_server;
std::shared_ptr<GuardedPositionControlServer> position_guard;
std::shared_ptr<DriverReadIdentity> read_identity;
std::atomic<bool> logged{true};std::atomic<ControlOwner> owner{ControlOwner::kIdle};std::mutex mutex;
rclcpp::executors::SingleThreadedExecutor executor;
rclcpp::CallbackGroup::SharedPtr response_group;
virtual double progress_timeout() const {return 10.0;}
virtual std::vector<int64_t> healthy_codes() const {return {0};}
virtual bool guarded_position_enabled() const {return false;}
virtual bool damping_probe() const {return false;}
virtual bool online_damping() const {return false;}
void SetUp() override {
 descent_test_mode=descent_servo_on=descent_abort_throws=descent_mode_throws=false;
 descent_servo_off_error=descent_servo_on_calls=descent_servo_off_calls=0;
 descent_abort_pose_z=descent_abort_pose_x=descent_abort_pose_rx=descent_drift_x=descent_drift_rx=0;
 descent_lagged_tcp=false;descent_previous_pose={};descent_sent_times.clear();descent_force_sample_times.clear();
 descent_tracking_fraction=1.0;descent_measured_poses.clear();
 descent_return_times.clear();descent_servo_delay_ms=0;descent_force_by_direction=false;
 descent_force_after_servo.clear();descent_references.clear();
 tool_reads=tool_data_reads=tool_read_error=0;change_tool=change_tool_data=false;
 program_read_error=0;
 lifecycle_power=lifecycle_enabled=true;lifecycle_power_calls=lifecycle_enable_calls=0;
 pose_read_error=pose_read_delay_ms=0;linear_sent_times.clear();
 calls=aborts=active_reads=mode=0;circles=0;pose={};stay_busy=false;
 controller_error_after_start = 0;
 controller_message_after_start.clear();
 joint_pose={};ignore_abort=false;
 stationary_circle=partial_circle=circle_trace_active=false;circle_step=0;
 circle_final_residual=0;
 rapid_delay_ms=0;rapid_rate_value=1;
 sensor_delay_ms=0;sensor_status=sensor_error_code=0;
 damping_delay_ms=damping_writes=0;sensor_force_z=0;
 sensor_starts.clear();
 queued_linear=false;retained_paused=false;collision_after_start=false;queue_reads=full_reads=fail_call=0;pending.clear();sent_poses.clear();tolerances.clear();
 force_mode_writes=0;force_enabled=false;force_frame=force_enable_error=force_config_error=force_abort_error=0;
 torque_reference=1;
 force_config={};force_limits={};force_speed=1;force_angular=.1;approach_speed=100;approach_angular=.5;
 force_offset_x=force_offset_z=0;
 node=std::make_shared<rclcpp::Node>("native_circle_test",rclcpp::NodeOptions().parameter_overrides(
   {rclcpp::Parameter("ft_healthy_status_codes",healthy_codes()),
    rclcpp::Parameter("guarded_position_enabled",guarded_position_enabled()),
    rclcpp::Parameter("native_cartesian_move_progress_timeout",progress_timeout()),
    rclcpp::Parameter("native_force_damping_probe_enabled",damping_probe()),
    rclcpp::Parameter("native_force_online_damping_enabled",online_damping())}));robot=std::make_unique<JAKAZuRobot>();
 read_identity=std::make_shared<DriverReadIdentity>();
 force_server=std::make_shared<NativeForceControlServer>(node,*robot,logged,owner,mutex,read_identity);
 if(guarded_position_enabled())position_guard=std::make_shared<GuardedPositionControlServer>(node,*robot,logged,owner,mutex,read_identity);
 server=std::make_shared<NativeCartesianMoveServer>(node,*robot,logged,owner,mutex,"/test_circle",force_server->session(),position_guard);executor.add_node(node);
}
void TearDown() override {
 // Humble's executor retains weak callback-group entries. Detach the node while
 // the groups still exist, before destroying the force server's private group.
 executor.remove_node(node);server.reset();position_guard.reset();force_server.reset();response_group.reset();
 node.reset();robot.reset();
}
void check_graph(){jaka::test::require_graph(node,{"native_circle_test"},{{"/jaka_driver/native_force_control","native_circle_test"},{"/test_circle/_action/send_goal","native_circle_test"}});}
A::Goal goal(){A::Goal g;g.motion_type=g.CIRCULAR;g.has_midpoint=true;g.target_pose={2,0,0,0,0,0};g.midpoint_pose={1,1,0,0,0,0};g.speed=20;g.acceleration=100;g.orientation_speed=1;g.orientation_acceleration=1;g.translation_tolerance=.5;g.rotation_tolerance=.01;g.timeout=3;return g;}
// Action results may arrive before the worker releases control.
void expect_idle(){
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(owner.load()!=ControlOwner::kIdle && std::chrono::steady_clock::now()<deadline)
   std::this_thread::sleep_for(1ms);
 EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
template<class F> void wait(F &f){ASSERT_EQ(executor.spin_until_future_complete(f,3s),rclcpp::FutureReturnCode::SUCCESS);}
using Force=massage_msgs::srv::NativeForceControl;
Force::Response::SharedPtr force_request(int command,double timeout=10,double target=-2){
 auto client=node->create_client<Force>("/jaka_driver/native_force_control");
 if(!client->wait_for_service(1s))return {};
 auto r=std::make_shared<Force::Request>();r->command=command;r->session_id="force_test";
 r->frame=1;r->enabled_axes[2]=true;r->damping[2]=10;r->target_wrench[2]=target;
 r->maximum_absolute_wrench={10,10,10,2,2,2};r->compliance_speed_mm_s=1;
 r->compliance_angular_speed_rad_s=.1;r->approach_speed_mm_s=2;r->approach_angular_speed_rad_s=.1;
 r->maximum_displacement_mm=20;r->timeout=timeout;
 auto f=(check_graph(),client)->async_send_request(r);
 if(executor.spin_until_future_complete(f,2s)!=rclcpp::FutureReturnCode::SUCCESS)return {};
 return f.get();
}
Force::Response::SharedPtr strict_request(int command){
 auto client=node->create_client<Force>("/jaka_driver/native_force_control");
 if(!client->wait_for_service(1s))return {};
 auto r=std::make_shared<Force::Request>();r->command=command;r->session_id="strict_test";
 r->frame=1;r->enabled_axes[2]=true;r->damping[2]=10;r->target_wrench[2]=-2;
 r->maximum_absolute_wrench={10,10,10,2,2,2};r->maximum_world_wrench={10,10,10,2,2,2};
 r->compliance_speed_mm_s=1;r->compliance_angular_speed_rad_s=.1;
 r->approach_speed_mm_s=1;r->approach_angular_speed_rad_s=.1;
 r->maximum_displacement_mm=20;r->timeout=10;
 r->require_release_confirmation=true;r->mode_switch_confirmed=true;r->sensor_frame_confirmed=true;
 r->expected_tool_id=1;r->surface_position_mm={0,0,0};r->minimum_release_clearance_mm=3;
 r->maximum_press_depth_mm=4;r->maximum_lateral_displacement_mm=2;
 r->maximum_release_distance_mm=10;r->release_speed_mm_s=1;r->release_acceleration_mm_s2=5;
 r->release_force_threshold=.5;r->release_torque_threshold=.1;
 r->release_confirmation_duration=.01;r->release_timeout=2;r->feedback_timeout=1;
 r->compressive_force_sign=1;
 auto f=(check_graph(),client)->async_send_request(r);
 if(executor.spin_until_future_complete(f,2s)!=rclcpp::FutureReturnCode::SUCCESS)return {};
 return f.get();
}
void finish_strict(){
 sensor_force_z=0;force_frame=1;
 const auto begin=strict_request(Force::Request::BEGIN_RELEASE);
 ASSERT_TRUE(begin && begin->success);
 Force::Response::SharedPtr result;
 const auto deadline=std::chrono::steady_clock::now()+1s;
 do {
   std::this_thread::sleep_for(20ms);
   result=strict_request(Force::Request::COMPLETE_RELEASE);
 } while(result && !result->success && std::chrono::steady_clock::now()<deadline);
 ASSERT_TRUE(result && result->success);
 EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
Force::Request commissioning_request(){
 Force::Request r;r.command=r.COMMISSION;r.session_id="commissioning_test";
 r.frame=1;r.enabled_axes[2]=true;r.damping[2]=20;r.target_wrench[2]=-2;
 r.maximum_absolute_wrench=r.maximum_world_wrench={5,5,5,1,1,1};
 r.compliance_speed_mm_s=1;r.approach_speed_mm_s=2;
 r.compliance_angular_speed_rad_s=r.approach_angular_speed_rad_s=.01;
 r.maximum_displacement_mm=10;r.timeout=25;r.require_release_confirmation=true;
 r.sensor_frame_confirmed=true;r.expected_tool_id=1;r.surface_position_mm={0,0,0};
 r.surface_uncertainty_mm=(.001+.0002)*1000;r.minimum_release_clearance_mm=2;
 r.maximum_press_depth_mm=2;r.maximum_lateral_displacement_mm=1;
 r.maximum_release_distance_mm=12;r.release_speed_mm_s=8;r.release_acceleration_mm_s2=60;
 r.release_force_threshold=1;r.release_torque_threshold=.1;
 r.release_confirmation_duration=.3;r.release_timeout=5;r.feedback_timeout=.200;
 r.compressive_force_sign=1;return r;
}
Force::Response::SharedPtr send_force(const Force::Request &r){
 auto c=node->create_client<Force>("/jaka_driver/native_force_control");
 if(!c->wait_for_service(1s))return {};
 check_graph();auto f=c->async_send_request(std::make_shared<Force::Request>(r));
 if(executor.spin_until_future_complete(f,2s)!=rclcpp::FutureReturnCode::SUCCESS)return {};
 return f.get();
}
void finish_commissioning(){
 sensor_force_z=0;pose.tran.z=5;joint_pose={};
 auto r=commissioning_request();r.command=r.BEGIN_RELEASE;
 auto reply=send_force(r);ASSERT_TRUE(reply && reply->success);
 r.command=r.COMPLETE_RELEASE;
 const auto deadline=std::chrono::steady_clock::now()+1s;
 do {std::this_thread::sleep_for(20ms);reply=send_force(r);}
 while(reply && !reply->success && std::chrono::steady_clock::now()<deadline);
 ASSERT_TRUE(reply && reply->success);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
};

class UnknownSensorHealthTest : public NativeCircleTest {
 std::vector<int64_t> healthy_codes() const override {return {};}
};
TEST_F(UnknownSensorHealthTest, StrictStartRejectsUnconfiguredHealthWithoutModeWrite)
{
 const auto result=strict_request(Force::Request::START);
 ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
TEST_F(NativeCircleTest, StrictStartRejectsSensorInternalFaultWithoutModeWrite)
{
 sensor_error_code=712;
 const auto result=strict_request(Force::Request::START);
 ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}

TEST_F(UnknownSensorHealthTest, OrdinaryStateKeepsUnknownHealthAndSameBatchRobotEvidence)
{
 sensor_status=73;
 auto result=strict_request(Force::Request::STATE);ASSERT_TRUE(result);EXPECT_TRUE(result->success);
 const auto &b=result->read_batch;EXPECT_TRUE(b.valid);EXPECT_FALSE(b.sensor_health_available);
 EXPECT_FALSE(b.sensor_healthy);EXPECT_EQ(b.sensor_status,73);EXPECT_EQ(b.sensor_error_code,0);
 EXPECT_TRUE(b.robot_state_valid);EXPECT_TRUE(b.robot_powered);EXPECT_TRUE(b.robot_enabled);
 EXPECT_TRUE(b.robot_motion_allowed);EXPECT_TRUE(b.robot_idle);
 EXPECT_FALSE(b.sensor_time_available);EXPECT_FALSE(b.sensor_sequence_available);
}
TEST_F(NativeCircleTest, StrictStartRejectsUnlistedSensorStatusAndReportsRawCode)
{
 sensor_status=53;
 const auto result=strict_request(Force::Request::START);ASSERT_TRUE(result);
 EXPECT_FALSE(result->success);EXPECT_FALSE(force_enabled);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 EXPECT_TRUE(result->read_batch.sensor_health_available);EXPECT_FALSE(result->read_batch.sensor_healthy);
 EXPECT_EQ(result->read_batch.sensor_status,53);
 EXPECT_NE(result->message.find("53"),std::string::npos);
}
TEST_F(NativeCircleTest, ObservationCannotInventRobotReadinessWhenSameBatchStateReadFails)
{
 program_read_error=-17;
 auto result=strict_request(Force::Request::STATE);ASSERT_TRUE(result);
 EXPECT_FALSE(result->read_batch.robot_state_valid);EXPECT_FALSE(result->read_batch.robot_powered);
 EXPECT_FALSE(result->read_batch.robot_enabled);EXPECT_FALSE(result->read_batch.robot_motion_allowed);
 EXPECT_FALSE(result->read_batch.robot_idle);
 const auto &b=result->read_batch;
 auto where=std::find(b.signal_names.begin(),b.signal_names.end(),"get_program_state");
 ASSERT_NE(where,b.signal_names.end());
 EXPECT_EQ(b.signal_error_codes[std::distance(b.signal_names.begin(),where)],-17);
}
TEST_F(NativeCircleTest, InvalidParametersStillPreserveOriginalSdkReadOrderAndRawFailure)
{
 auto request=commissioning_request();request.timeout=std::numeric_limits<double>::quiet_NaN();
 pose_read_error=-17;
 auto result=send_force(request);ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_EQ(result->error_code,-17);EXPECT_FALSE(force_enabled);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 EXPECT_NE(result->message.find("-17"),std::string::npos);
}
TEST_F(NativeCircleTest, SensorFaultDuringStrictContactStopsAndRetainsRecoveryResponsibility)
{
 auto result=strict_request(Force::Request::START);ASSERT_TRUE(result && result->success);
 sensor_error_code=912;
 const auto deadline=std::chrono::steady_clock::now()+1s;
 do {executor.spin_some();std::this_thread::sleep_for(5ms);}
 while(force_enabled && std::chrono::steady_clock::now()<deadline);
 result=strict_request(Force::Request::STATE);ASSERT_TRUE(result);
 EXPECT_FALSE(force_enabled);EXPECT_TRUE(result->recovery_required);EXPECT_TRUE(result->faulted);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeForceControl);
 EXPECT_TRUE(result->read_batch.sensor_health_available);EXPECT_FALSE(result->read_batch.sensor_healthy);
 EXPECT_EQ(result->read_batch.sensor_error_code,912);
 EXPECT_FALSE(result->read_batch.valid);EXPECT_FALSE(result->unloaded);
 sensor_error_code=0;pose.tran.z=4;finish_strict();
}
TEST_F(NativeCircleTest, CommissioningDoesNotOpenOrdinaryEvidenceGate)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);
 auto r=commissioning_request();
 for(auto command:{Force::Request::START,Force::Request::CONFIGURE}){
  r.command=command;const auto s=send_force(r);ASSERT_TRUE(s);EXPECT_FALSE(s->success);
  EXPECT_FALSE(force_enabled);EXPECT_EQ(force_frame,0);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 }
}

TEST_F(NativeCircleTest, CommissioningRejectsCapsAndPrecontactMismatchBeforeConfiguration)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);
 const auto good=commissioning_request();
 std::vector<Force::Request> bad;
 auto r=good;r.target_wrench[2]=-10;bad.push_back(r);
 r=good;r.require_release_confirmation=false;bad.push_back(r);
 r=good;r.frame=0;bad.push_back(r);
 r=good;r.mode_switch_confirmed=true;bad.push_back(r);
 r=good;r.maximum_press_depth_mm=2.01;bad.push_back(r);
 r=good;r.feedback_timeout=.201;bad.push_back(r);
 r=good;r.release_confirmation_duration=.29;bad.push_back(r);
 r=good;r.compliance_speed_mm_s=NAN;bad.push_back(r);
 r=good;r.maximum_world_wrench[2]=6;bad.push_back(r);
 r=good;r.target_wrench[2]=NAN;bad.push_back(r);
 for(const auto &request:bad){auto s=send_force(request);ASSERT_TRUE(s);EXPECT_FALSE(s->success);}
 pose.tran.x=94;auto s=send_force(good);ASSERT_TRUE(s);EXPECT_FALSE(s->success);
 pose.tran.x=0;pose.tran.z=295;s=send_force(good);ASSERT_TRUE(s);EXPECT_FALSE(s->success);
 pose.tran.z=5;pose.rpy.rx=0;s=send_force(good);ASSERT_TRUE(s);EXPECT_FALSE(s->success);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(force_frame,0);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}

TEST_F(NativeCircleTest, CommissioningRejectsSlowInitialPhysicalBatchBeforeConfiguration)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);sensor_delay_ms=201;
 auto s=send_force(commissioning_request());ASSERT_TRUE(s);EXPECT_FALSE(s->success);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(force_frame,0);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}

TEST_F(NativeCircleTest, CommissioningOriginRejectsStaleForeignOrNonfiniteEvidence)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);
 auto request=commissioning_request();request.command=request.STATE;
 const auto s=send_force(request);ASSERT_TRUE(s && s->success);
 const auto now=massage_msgs::host_clock::monotonic_ns();
 const auto b=s->read_batch;const std::array<double,6> w{};
 ASSERT_TRUE(commissioning_origin_valid(request,b,w,now));
 auto bad=b;bad.start_monotonic_ns=now-200000000;
 EXPECT_TRUE(commissioning_origin_valid(request,bad,w,now));
 bad.start_monotonic_ns=now-200000001;
 EXPECT_FALSE(commissioning_origin_valid(request,bad,w,now));
 bad=b;bad.boot_id="foreign";EXPECT_FALSE(commissioning_origin_valid(request,bad,w,now));
 bad=b;bad.end_monotonic_ns=now+1;EXPECT_FALSE(commissioning_origin_valid(request,bad,w,now));
 bad=b;bad.session_id="foreign";EXPECT_FALSE(commissioning_origin_valid(request,bad,w,now));
 bad=b;bad.joint_position_rad[0]=NAN;EXPECT_FALSE(commissioning_origin_valid(request,bad,w,now));
 auto force=w;force[2]=1.01;EXPECT_FALSE(commissioning_origin_valid(request,b,force,now));
}

TEST_F(NativeCircleTest, CommissioningRetainsStrictRecoveryUntilFreshUnloadedSeparation)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);
 auto r=commissioning_request();auto s=send_force(r);ASSERT_TRUE(s && s->success);
 EXPECT_TRUE(s->force_control_enabled);EXPECT_TRUE(s->recovery_required);
 sensor_force_z=2;pose.tran.z=-.5;
 r.command=r.STOP;s=send_force(r);ASSERT_TRUE(s && s->success);
 EXPECT_FALSE(force_enabled);EXPECT_TRUE(s->recovery_required);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeForceControl);
 r.command=r.COMPLETE_RELEASE;s=send_force(r);ASSERT_TRUE(s);EXPECT_FALSE(s->success);
 r.command=r.BEGIN_RELEASE;r.session_id="foreign";
 s=send_force(r);ASSERT_TRUE(s);EXPECT_FALSE(s->success);
 finish_commissioning();EXPECT_FALSE(force_enabled);
}

TEST_F(NativeCircleTest, CommissioningDriverJointGuardStopsButRetainsRecovery)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);
 auto r=commissioning_request();auto s=send_force(r);ASSERT_TRUE(s && s->success);
 joint_pose.jVal[0]=.041;r.command=r.STATE;
 const auto deadline=std::chrono::steady_clock::now()+500ms;
 do {s=send_force(r);std::this_thread::sleep_for(10ms);}
 while(force_enabled && std::chrono::steady_clock::now()<deadline);
 EXPECT_FALSE(force_enabled);ASSERT_TRUE(s);EXPECT_TRUE(s->recovery_required);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeForceControl);finish_commissioning();
}

TEST_F(NativeCircleTest, CommissioningReferenceEnforcesSingleBoundedNormalLin)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);
 auto r=commissioning_request();auto s=send_force(r);ASSERT_TRUE(s && s->success);
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(1s));
 A::Goal g;g.motion_type=g.LINEAR;g.force_session_id=r.session_id;
 g.target_pose={0,0,-2,std::acos(-1.0),0,0};g.speed=2;g.acceleration=60;
 g.orientation_speed=.01;g.orientation_acceleration=.06;
 g.translation_tolerance=.5;g.rotation_tolerance=.01;g.timeout=5;
 std::vector<A::Goal> bad;
 auto b=g;b.speed=2.01;bad.push_back(b);
 b=g;b.acceleration=60.01;bad.push_back(b);
 b=g;b.target_pose[0]=.01;bad.push_back(b);
 b=g;b.target_pose[3]+=.02;bad.push_back(b);
 b=g;b.target_pose[2]=6;bad.push_back(b);
 b=g;b.force_session_id="foreign";bad.push_back(b);
 for(const auto &request:bad) {
  auto f=(check_graph(),client)->async_send_goal(request);wait(f);
  EXPECT_FALSE(f.get());EXPECT_EQ(calls,0);
 }
 auto accepted=(check_graph(),client)->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
 auto done=client->async_get_result(accepted.get());wait(done);
 ASSERT_TRUE(done.get().result->success);EXPECT_EQ(calls,1);EXPECT_TRUE(force_enabled);
 finish_commissioning();
}

TEST_F(NativeCircleTest, StrictForceRequiresTcpReferenceBeforeAnyConfigurationWrite)
{
 torque_reference=0;
 auto result=strict_request(Force::Request::CONFIGURE);
 ASSERT_TRUE(result);EXPECT_FALSE(result->success);EXPECT_EQ(force_frame,0);
 EXPECT_EQ(owner.load(),ControlOwner::kIdle);EXPECT_FALSE(force_enabled);
 torque_reference=1;
 result=strict_request(Force::Request::CONFIGURE);
 ASSERT_TRUE(result);EXPECT_TRUE(result->success);EXPECT_EQ(force_frame,0);
 EXPECT_EQ(owner.load(),ControlOwner::kIdle);EXPECT_FALSE(force_enabled);
}
TEST_F(NativeCircleTest, StrictWorldSnapshotDoesNotRotateWorldForceForInvertedTool)
{
 pose.tran.z=5;pose.rpy.rx=std::acos(-1.0);sensor_force_z=2;
 auto result=strict_request(Force::Request::START);
 ASSERT_TRUE(result && result->success);
 EXPECT_DOUBLE_EQ(result->world_wrench[2],2);
 finish_strict();
}
TEST_F(NativeCircleTest, StrictFrameChangeInvalidatesSnapshotAndStopsForce)
{
 pose.tran.z=5;sensor_force_z=2;
 auto result=strict_request(Force::Request::START);
 ASSERT_TRUE(result && result->success);
 force_frame=0;
 const auto deadline=std::chrono::steady_clock::now()+1s;
 do {
   std::this_thread::sleep_for(20ms);
   result=strict_request(Force::Request::STATE);
 } while(result && !result->faulted && std::chrono::steady_clock::now()<deadline);
 ASSERT_TRUE(result);EXPECT_TRUE(result->faulted);EXPECT_FALSE(result->success);
 EXPECT_EQ(result->sampled_at_unix_ns,0);EXPECT_TRUE(std::isnan(result->world_wrench[2]));
 EXPECT_FALSE(force_enabled);
 finish_strict();
}

TEST_F(NativeCircleTest, StateBatchKeepsRealIntervalsAndIdleReadCannotReuseFinishedSession)
{
 pose.tran.z=5;sensor_force_z=2;
 auto start=strict_request(Force::Request::START);ASSERT_TRUE(start && start->success);
 const auto batch=start->read_batch;ASSERT_TRUE(batch.valid);EXPECT_TRUE(batch.joints_valid);
 EXPECT_EQ(batch.session_id,"strict_test");EXPECT_EQ(batch.feedback_source,"state_sdk");
 EXPECT_GT(batch.start_monotonic_ns,0);EXPECT_GE(batch.end_monotonic_ns,batch.start_monotonic_ns);
 EXPECT_EQ(batch.signal_names.size(),batch.signal_error_codes.size());
 EXPECT_EQ(batch.signal_names.size(),batch.signal_start_monotonic_ns.size());
 auto state=strict_request(Force::Request::STATE);ASSERT_TRUE(state && state->success);
 // No fresh read is required for STATE; repeated replies keep watchdog ID.
 if(state->read_batch.batch_id==batch.batch_id) {
   EXPECT_EQ(state->read_batch.start_monotonic_ns,batch.start_monotonic_ns);
   EXPECT_EQ(state->read_batch.end_monotonic_ns,batch.end_monotonic_ns);
 }
 finish_strict();force_enabled=true;sensor_force_z=0;pose.tran.z=6;
 state=strict_request(Force::Request::STATE);ASSERT_TRUE(state && state->success);
 EXPECT_TRUE(state->force_control_enabled);EXPECT_TRUE(state->read_batch.force_enabled);
 EXPECT_TRUE(state->read_batch.valid);EXPECT_TRUE(state->read_batch.session_id.empty());
 EXPECT_GT(state->read_batch.batch_id,batch.batch_id);EXPECT_DOUBLE_EQ(state->tcp_position_mm[2],6);
 force_enabled=false;
}

TEST_F(NativeCircleTest, IdleStateCarriesMeasuredToolAndFrameIdentity)
{
  auto state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_TRUE(state->read_batch.valid);
  EXPECT_TRUE(state->read_batch.tool_valid);
  EXPECT_EQ(state->read_batch.tool_id, 1);
  EXPECT_EQ(state->read_batch.user_frame_id, 0);
  EXPECT_DOUBLE_EQ(state->read_batch.tool_tcp_mm_rad[2], 50.0);
  EXPECT_EQ(calls, 0);
}

TEST_F(NativeCircleTest, StopReceiptCannotReplaceGlobalOwnershipOrPhysicalState)
{
  auto state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_EQ(state->stop_move_response_monotonic_ns, 0);
  EXPECT_TRUE(state->control_released);
  const auto before = massage_msgs::host_clock::monotonic_ns();
  force_server->record_stop_move_response(true);
  state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_GT(state->stop_move_response_monotonic_ns, before);
  owner = ControlOwner::kNativeMotion;
  state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->control_released);
  EXPECT_GT(state->stop_move_response_monotonic_ns, before);
  force_server->record_stop_move_response(false);
  state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_EQ(state->stop_move_response_monotonic_ns, 0);
  release_control(owner, ControlOwner::kNativeMotion);
}

TEST_F(NativeCircleTest, ToolChangeAcrossTcpReadInvalidatesIdleBatch)
{
  change_tool = true;
  auto state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->read_batch.valid);
  EXPECT_FALSE(state->read_batch.tool_valid);
  EXPECT_EQ(calls, 0);
}

TEST_F(NativeCircleTest, ToolDefinitionChangeOrReadFailureCannotBecomeCurrentPoseEvidence)
{
  change_tool_data = true;
  auto state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->read_batch.valid);
  EXPECT_FALSE(state->read_batch.tool_valid);
  change_tool_data = false;
  tool_read_error = -2;
  state = strict_request(Force::Request::STATE);
  ASSERT_TRUE(state);
  EXPECT_FALSE(state->read_batch.valid);
  EXPECT_FALSE(state->read_batch.tool_valid);
  EXPECT_EQ(calls, 0);
}

TEST_F(NativeCircleTest, SlowMonitorDoesNotStarveStopService)
{
 auto start=force_request(Force::Request::START,10,0);ASSERT_TRUE(start && start->success);
 sensor_delay_ms=35;
 auto client=node->create_client<Force>("/jaka_driver/native_force_control");
 ASSERT_TRUE(client->wait_for_service(1s));
 std::this_thread::sleep_for(30ms);
 auto req=std::make_shared<Force::Request>();req->command=Force::Request::STOP;req->session_id="force_test";
 auto f=(check_graph(),client)->async_send_request(req);
 const auto status=executor.spin_until_future_complete(f,500ms);
 EXPECT_EQ(status,rclcpp::FutureReturnCode::SUCCESS);
 if(status==rclcpp::FutureReturnCode::SUCCESS){EXPECT_TRUE(f.get()->success);}
 sensor_delay_ms=0;sensor_status=sensor_error_code=0;
}

TEST_F(NativeCircleTest, SlowMonitorYieldsInsteadOfRunningCatchupSamples)
{
 auto start=force_request(Force::Request::START,10,0);ASSERT_TRUE(start && start->success);
 sensor_delay_ms=35;sensor_starts.clear();
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(sensor_starts.size()<3 && std::chrono::steady_clock::now()<deadline)executor.spin_once(100ms);
 EXPECT_GE(sensor_starts.size(),3U);
 for(size_t i=1;i<sensor_starts.size();++i) {
   const double gap=std::chrono::duration<double,std::milli>(sensor_starts[i]-sensor_starts[i-1]).count();
   EXPECT_GE(gap,50.);
 }
 sensor_delay_ms=0;sensor_status=sensor_error_code=0;
 EXPECT_TRUE(force_request(Force::Request::STOP)->success);
}

TEST_F(NativeCircleTest, DampingProbeDisabledByDefault)
{
 auto start=force_request(Force::Request::START,10,0);ASSERT_TRUE(start && start->success);
 using D=massage_msgs::srv::NativeForceDamping;
 auto client=node->create_client<D>("/jaka_driver/native_force_damping");ASSERT_TRUE(client->wait_for_service(1s));
 auto req=std::make_shared<D::Request>();req->session_id="force_test";req->axis=2;req->damping=11;
 auto f=(check_graph(),client)->async_send_request(req);wait(f);EXPECT_FALSE(f.get()->success);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_user,10);
 EXPECT_TRUE(force_request(Force::Request::STOP)->success);
}

class NativeDampingTest : public NativeCircleTest {
 protected: bool damping_probe() const override {return true;}
};
TEST_F(NativeDampingTest, SameSessionDampingUpdateReadsBackAndRestores)
{
 auto start=force_request(Force::Request::START,10,0);ASSERT_TRUE(start && start->success);
 using D=massage_msgs::srv::NativeForceDamping;
 auto client=node->create_client<D>("/jaka_driver/native_force_damping");ASSERT_TRUE(client->wait_for_service(1s));
 auto req=std::make_shared<D::Request>();req->session_id="force_test";req->axis=2;req->damping=11;
 auto f=(check_graph(),client)->async_send_request(req);wait(f);const auto response=f.get();ASSERT_TRUE(response->success);
 EXPECT_DOUBLE_EQ(response->damping_readback,11);EXPECT_TRUE(response->force_control_enabled);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_constant,0);
 EXPECT_DOUBLE_EQ(force_speed,1);EXPECT_DOUBLE_EQ(approach_speed,2);EXPECT_EQ(force_frame,1);
 EXPECT_TRUE(force_request(Force::Request::STOP)->success);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_user,0);EXPECT_FALSE(force_enabled);
}

TEST_F(NativeCircleTest, NativeForceServiceAndCircleShareLease)
{
 auto start=force_request(Force::Request::START);ASSERT_TRUE(start);ASSERT_TRUE(start->success);
 EXPECT_TRUE(start->mode_valid);EXPECT_TRUE(start->force_control_enabled);
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(1s));
 auto g=goal();g.circle_count=2;g.force_session_id="wrong";
 auto rejected=(check_graph(),client)->async_send_goal(g);wait(rejected);EXPECT_FALSE(rejected.get());EXPECT_EQ(calls,0);
 g.force_session_id="force_test";auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);ASSERT_TRUE(result.get().result->success);
 EXPECT_EQ(circles,2);EXPECT_EQ(owner,ControlOwner::kNativeForceControl);EXPECT_TRUE(force_enabled);
 auto stop=force_request(Force::Request::STOP);ASSERT_TRUE(stop);EXPECT_TRUE(stop->success);
 EXPECT_FALSE(stop->force_control_enabled);expect_idle();
 EXPECT_DOUBLE_EQ(approach_speed,100);EXPECT_DOUBLE_EQ(approach_angular,.5);
 EXPECT_DOUBLE_EQ(force_speed,1);EXPECT_EQ(force_frame,0);
}

TEST_F(NativeCircleTest, ConfigureOnlyRestoresWithoutEnablingOrKeepingLease)
{
 auto configured=force_request(Force::Request::CONFIGURE);
 ASSERT_TRUE(configured);ASSERT_TRUE(configured->success);
 EXPECT_TRUE(configured->mode_valid);EXPECT_FALSE(configured->force_control_enabled);
 EXPECT_TRUE(configured->session_id.empty());EXPECT_EQ(owner,ControlOwner::kIdle);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_user,0);
 EXPECT_DOUBLE_EQ(approach_speed,100);EXPECT_DOUBLE_EQ(approach_angular,.5);
 EXPECT_DOUBLE_EQ(force_speed,1);EXPECT_EQ(force_frame,0);EXPECT_EQ(aborts,0);
}

TEST_F(NativeCircleTest, StrictConfigureDoesNotConstrainSubsequentUnleasedFreeSpaceMove)
{
 auto configured=strict_request(Force::Request::CONFIGURE);
 ASSERT_TRUE(configured && configured->success);
 // Deliberately outside the saved 2mm lateral envelope, with no active lease.
 pose.tran.x=100;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(1s));
 auto g=goal();g.motion_type=g.LINEAR;g.has_midpoint=false;g.target_pose={101,0,0,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 ASSERT_TRUE(result.get().result);EXPECT_TRUE(result.get().result->success)<<result.get().result->message;
 EXPECT_EQ(calls,1);
}

TEST_F(NativeCircleTest, ForceStartFailureNeverSubmitsMotion)
{
 force_config_error=-51;
 auto start=force_request(Force::Request::START);ASSERT_TRUE(start);EXPECT_FALSE(start->success);
 EXPECT_EQ(start->error_code,-51);EXPECT_EQ(calls,0);EXPECT_FALSE(force_enabled);
}

TEST_F(NativeCircleTest, ForceNormalOffsetRetainsTangentialCompletionContract)
{
 auto start=force_request(Force::Request::START);ASSERT_TRUE(start);ASSERT_TRUE(start->success);
 force_offset_z=2;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(1s));
 auto g=goal();g.circle_count=1;g.force_session_id="force_test";
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 EXPECT_TRUE(result.get().result->success);EXPECT_DOUBLE_EQ(result.get().result->translation_error,2);
 auto stop=force_request(Force::Request::STOP);ASSERT_TRUE(stop);EXPECT_TRUE(stop->success);
}

TEST_F(NativeCircleTest, ForceModeDoesNotHideTangentialEndpointError)
{
 auto start=force_request(Force::Request::START);ASSERT_TRUE(start);ASSERT_TRUE(start->success);
 force_offset_x=2;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(1s));
 auto g=goal();g.circle_count=1;g.force_session_id="force_test";
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 EXPECT_FALSE(result.get().result->success);EXPECT_DOUBLE_EQ(result.get().result->translation_error,2);
 auto stop=force_request(Force::Request::STOP);ASSERT_TRUE(stop);EXPECT_TRUE(stop->success);
}

TEST_F(NativeCircleTest, ForceSessionWatchdogCoversIdleBetweenActions)
{
 auto start=force_request(Force::Request::START,.05);ASSERT_TRUE(start);ASSERT_TRUE(start->success);
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(owner!=ControlOwner::kIdle && std::chrono::steady_clock::now()<deadline){
   executor.spin_some();std::this_thread::sleep_for(5ms);
 }
 EXPECT_EQ(owner,ControlOwner::kIdle);EXPECT_FALSE(force_enabled);EXPECT_GT(aborts,0);EXPECT_EQ(calls,0);
}

TEST_F(NativeCircleTest, ForceCancelStopsReferenceAndRetainsModeForTaskCleanup)
{
 auto start=force_request(Force::Request::START);ASSERT_TRUE(start);ASSERT_TRUE(start->success);
 stay_busy=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(1s));
 auto g=goal();g.circle_count=1;g.force_session_id="force_test";
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());auto cancel=client->async_cancel_goal(sent.get());wait(cancel);wait(result);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
 EXPECT_EQ(owner,ControlOwner::kNativeForceControl);EXPECT_TRUE(force_enabled);
 auto stop=force_request(Force::Request::STOP);ASSERT_TRUE(stop);EXPECT_TRUE(stop->success);expect_idle();
}
TEST_F(NativeCircleTest, PassesCountAndModeAndWaitsForActiveQueue){
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.circle_count=2;g.circle_mode=0;auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);EXPECT_TRUE(result.get().result->success);EXPECT_EQ(circles,2);EXPECT_EQ(mode,0);EXPECT_GE(active_reads,4);EXPECT_EQ(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, InvalidCircleContractRejectsWithoutMotion){
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 for(int which=0;which<3;++which){auto g=goal();if(which==0)g.circle_count=-1;if(which==1)g.circle_mode=4;if(which==2){g.motion_type=g.LINEAR;g.circle_count=1;}
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);EXPECT_FALSE(sent.get());}EXPECT_EQ(calls,0);
}
TEST_F(NativeCircleTest, CancelStopsEvenAtEndpointWhileControllerActive){
 stay_busy=true;auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 std::promise<void> feedback_seen;auto ready=feedback_seen.get_future();bool notified=false;
 rclcpp_action::Client<A>::SendGoalOptions options;
 options.feedback_callback=[&](auto,auto){if(!notified){notified=true;feedback_seen.set_value();}};
 auto g=goal();g.circle_count=2;auto sent=(check_graph(),client)->async_send_goal(g,options);wait(sent);ASSERT_TRUE(sent.get());auto result=client->async_get_result(sent.get());wait(ready);auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);EXPECT_GT(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, CancelBeforeSdkSubmissionDoesNotBecomeFailure){
 rapid_delay_ms=100;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto sent=(check_graph(),client)->async_send_goal(goal());wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());auto canceled=client->async_cancel_goal(sent.get());
 wait(canceled);wait(result);EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
 EXPECT_EQ(calls,0);EXPECT_EQ(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, FreeSpaceCancelWaitsForActualStopAndRetainsOwnerIfStillMoving){
 stay_busy=true;ignore_abort=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 std::promise<void> seen;auto ready=seen.get_future();bool notified=false;
 rclcpp_action::Client<A>::SendGoalOptions options;
 options.feedback_callback=[&](auto,auto){if(!notified){notified=true;seen.set_value();}};
 auto sent=(check_graph(),client)->async_send_goal(goal(),options);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(ready);
 auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);
 ASSERT_TRUE(result.get().result);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
 EXPECT_FALSE(result.get().result->stop_confirmed);
 EXPECT_EQ(owner,ControlOwner::kNativeCartesianMotion);
 {std::lock_guard<std::mutex> lock(mutex);ignore_abort=false;stay_busy=false;active_reads=4;}
}
TEST_F(NativeCircleTest, JointCancelReportsStopReadback){
 auto joint_server=std::make_shared<NativeJointMoveServer>(node,*robot,logged,owner,mutex,"/test_joint");
 using J=massage_msgs::action::ExecuteJointMove;
 auto client=rclcpp_action::create_client<J>(node,"/test_joint");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 stay_busy=true;
 J::Goal goal;goal.request_id="cancel_joint";goal.target_positions={.01,0,0,0,0,0};
 goal.speed=.1;goal.acceleration=.2;goal.endpoint_tolerance=.001;goal.timeout=3;
 std::promise<void> seen;auto ready=seen.get_future();bool notified=false;
 rclcpp_action::Client<J>::SendGoalOptions options;
 options.feedback_callback=[&](auto,auto){if(!notified){notified=true;seen.set_value();}};
 auto sent=(check_graph(),client)->async_send_goal(goal,options);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(ready);
 auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);
 ASSERT_TRUE(result.get().result);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
 EXPECT_TRUE(result.get().result->stop_confirmed);expect_idle();
}
class JointFaultDiagnosticTest : public NativeCircleTest
{
protected:
  void check_fault_message(const std::string &message)
  {
    auto joint_server = std::make_shared<NativeJointMoveServer>(
        node, *robot, logged, owner, mutex, "/test_joint");
    using JointAction = massage_msgs::action::ExecuteJointMove;
    auto client = rclcpp_action::create_client<JointAction>(node, "/test_joint");
    ASSERT_TRUE(client->wait_for_action_server(2s));
    controller_error_after_start = 17760287;
    controller_message_after_start = message;
    JointAction::Goal request;
    request.request_id = "joint_controller_fault";
    request.target_positions = {.01, 0, 0, 0, 0, 0};
    request.speed = .1;
    request.acceleration = .2;
    request.endpoint_tolerance = .001;
    request.timeout = 3;
    auto sent = client->async_send_goal(request);
    ASSERT_EQ(executor.spin_until_future_complete(sent, 3s), rclcpp::FutureReturnCode::SUCCESS);
    ASSERT_TRUE(sent.get());
    auto result = client->async_get_result(sent.get());
    ASSERT_EQ(executor.spin_until_future_complete(result, 3s), rclcpp::FutureReturnCode::SUCCESS);
    const auto receipt = result.get();
    ASSERT_TRUE(receipt.result);
    EXPECT_EQ(receipt.code, rclcpp_action::ResultCode::ABORTED);
    EXPECT_FALSE(receipt.result->success);
    EXPECT_EQ(receipt.result->sdk_error_code, 17760287);
    const std::string prefix = ", errmsg=";
    const auto message_start = receipt.result->message.find(prefix);
    ASSERT_NE(message_start, std::string::npos);
    EXPECT_EQ(receipt.result->message.substr(message_start + prefix.size()), message);
    EXPECT_NE(receipt.result->message.find("collision=0, estop=0"), std::string::npos);
    EXPECT_TRUE(receipt.result->stop_confirmed);
    EXPECT_EQ(calls, 1);
    EXPECT_GT(aborts, 0);
    EXPECT_EQ(controller_error_after_start, 0);
    expect_idle();
  }
};
TEST_F(JointFaultDiagnosticTest, PreservesTransientControllerMessageAfterStopping)
{
  check_fault_message("[17760287] injected controller diagnostic");
}
TEST_F(JointFaultDiagnosticTest, BoundsControllerMessageWithoutNullTerminator)
{
  RobotStatus_simple status{};
  check_fault_message(std::string(sizeof(status.errmsg), 'x'));
}
TEST_F(NativeCircleTest, JointAbortReturnZeroDoesNotProveStopped){
 auto joint_server=std::make_shared<NativeJointMoveServer>(node,*robot,logged,owner,mutex,"/test_joint");
 using J=massage_msgs::action::ExecuteJointMove;
 auto client=rclcpp_action::create_client<J>(node,"/test_joint");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 stay_busy=true;ignore_abort=true;
 J::Goal goal;goal.request_id="cancel_joint";goal.target_positions={.01,0,0,0,0,0};
 goal.speed=.1;goal.acceleration=.2;goal.endpoint_tolerance=.001;goal.timeout=3;
 std::promise<void> seen;auto ready=seen.get_future();bool notified=false;
 rclcpp_action::Client<J>::SendGoalOptions options;
 options.feedback_callback=[&](auto,auto){if(!notified){notified=true;seen.set_value();}};
 auto sent=(check_graph(),client)->async_send_goal(goal,options);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(ready);
 auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);
 ASSERT_TRUE(result.get().result);
 EXPECT_FALSE(result.get().result->stop_confirmed);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
 EXPECT_EQ(owner,ControlOwner::kNativeMotion);
 {std::lock_guard<std::mutex> lock(mutex);ignore_abort=false;stay_busy=false;active_reads=4;}
}
TEST_F(NativeCircleTest, LinearCyclesRespectQueueCapacityAndKeepExactDepth){
 queued_linear=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=3;g.target_pose={0,0,-4,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 ASSERT_TRUE(result.get().result->success);EXPECT_EQ(calls,6);EXPECT_TRUE(pending.empty());EXPECT_GT(full_reads,0);
 ASSERT_EQ(sent_poses.size(),6U);
 for(size_t i=0;i<sent_poses.size();++i){EXPECT_DOUBLE_EQ(sent_poses[i].tran.z,i%2==0?-4.:0.);EXPECT_DOUBLE_EQ(tolerances[i],0.);}
 EXPECT_EQ(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, LinearCyclesContinueWithRetainedPausedFlag){
 queued_linear=true;retained_paused=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=3;g.target_pose={0,0,-4,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 EXPECT_TRUE(result.get().result->success);EXPECT_EQ(calls,6);EXPECT_TRUE(pending.empty());
 EXPECT_DOUBLE_EQ(pose.tran.z,0.);EXPECT_EQ(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, LinearCyclesStillAbortCollisionWithRetainedPausedFlag){
 queued_linear=true;retained_paused=true;collision_after_start=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=3;g.target_pose={0,0,-4,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 EXPECT_FALSE(result.get().result->success);EXPECT_EQ(calls,1);EXPECT_GT(aborts,0);
 EXPECT_NE(result.get().result->message.find("collision=1"),std::string::npos);
 EXPECT_NE(result.get().result->message.find("paused=1"),std::string::npos);
 EXPECT_TRUE(pending.empty());expect_idle();
}
TEST_F(NativeCircleTest, LinearQueueFailureAbortsRemainingCommands){
 queued_linear=true;fail_call=3;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=10;g.target_pose={0,0,-4,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());auto result=client->async_get_result(sent.get());wait(result);
 EXPECT_FALSE(result.get().result->success);EXPECT_EQ(result.get().result->sdk_error_code,-77);
 EXPECT_EQ(calls,3);EXPECT_GT(aborts,0);EXPECT_TRUE(pending.empty());expect_idle();
}
TEST_F(NativeCircleTest, CancelClearsPreloadedLinearQueue){
 queued_linear=true;stay_busy=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 rclcpp_action::Client<A>::SendGoalOptions options;
 std::promise<void> preloaded;bool notified=false;auto ready=preloaded.get_future();
 options.feedback_callback=[&](auto,auto feedback){if(feedback->queue_depth>=2 && !notified){notified=true;preloaded.set_value();}};
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=10;g.target_pose={0,0,-4,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g,options);wait(sent);ASSERT_TRUE(sent.get());auto result=client->async_get_result(sent.get());wait(ready);
 auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);EXPECT_GT(aborts,0);EXPECT_TRUE(pending.empty());EXPECT_LT(calls,20);expect_idle();
}
class NativeOnlineDampingTest : public NativeCircleTest {
protected:
 bool online_damping() const override {return true;}
 using Update=massage_msgs::srv::NativeForceDampingUpdate;
 std::string window;
 uint64_t revision=0;
 static int64_t system_ns() {
   return std::chrono::duration_cast<std::chrono::nanoseconds>(
     std::chrono::system_clock::now().time_since_epoch()).count();
 }
 Update::Request request(uint8_t command) {
   Update::Request req;
   req.command=command;req.session_id="force_test";req.window_id=window;
   req.expected_revision=revision;req.axis=2;req.minimum_damping=8;req.maximum_damping=12;
   req.maximum_step=.5;req.maximum_rate=10;req.minimum_interval_s=.02;
   req.window_duration_s=5;req.damping=10.1;
   return req;
 }
 Update::Response::SharedPtr update(Update::Request req, bool stamp=true) {
   auto client=node->create_client<Update>("/jaka_driver/native_force_damping_update");
   if(!client->wait_for_service(1s))return {};
   if(stamp)req.issued_at_unix_ns=system_ns();
   auto future=(check_graph(),client)->async_send_request(std::make_shared<Update::Request>(req));
   if(executor.spin_until_future_complete(future,2s)!=rclcpp::FutureReturnCode::SUCCESS)return {};
   return future.get();
 }
 void arm() {
   auto start=force_request(Force::Request::START);ASSERT_TRUE(start && start->success);
   auto response=update(request(Update::Request::ARM));ASSERT_TRUE(response && response->success);
   window=response->window_id;revision=response->revision;ASSERT_FALSE(window.empty());
   std::this_thread::sleep_for(25ms);
 }
};

TEST_F(NativeCircleTest, NonzeroDampingInterfaceDisabledByDefault)
{
 using Update=massage_msgs::srv::NativeForceDampingUpdate;
 auto client=node->create_client<Update>("/jaka_driver/native_force_damping_update");
 ASSERT_TRUE(client->wait_for_service(1s));
 auto req=std::make_shared<Update::Request>();req->command=req->ARM;req->session_id="force_test";
 req->issued_at_unix_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
   std::chrono::system_clock::now().time_since_epoch()).count();
 auto future=(check_graph(),client)->async_send_request(req);wait(future);
 EXPECT_FALSE(future.get()->success);EXPECT_EQ(damping_writes,0);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(owner,ControlOwner::kIdle);
}

TEST_F(NativeOnlineDampingTest, NonzeroDampingUpdateAndDisarmPreserveTargetAndRestoreAtStop)
{
 arm();ASSERT_FALSE(window.empty());
 auto response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response && response->success);
 EXPECT_EQ(response->revision,1U);EXPECT_DOUBLE_EQ(response->damping_readback,10.1);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_constant,-2);
 EXPECT_EQ(damping_writes,1);EXPECT_EQ(aborts,0);EXPECT_TRUE(force_enabled);
 EXPECT_DOUBLE_EQ(force_speed,1);EXPECT_DOUBLE_EQ(approach_speed,2);EXPECT_EQ(force_frame,1);
 auto closed=update(request(Update::Request::DISARM));ASSERT_TRUE(closed && closed->success);
 EXPECT_TRUE(closed->window_id.empty());EXPECT_TRUE(force_enabled);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_user,10.1);
 response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(damping_writes,1);
 auto stop=force_request(Force::Request::STOP);ASSERT_TRUE(stop && stop->success);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_user,0);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_constant,0);EXPECT_FALSE(force_enabled);
}

TEST_F(NativeOnlineDampingTest, RejectsMissingFutureStaleForeignAndReplayedRequests)
{
 arm();ASSERT_FALSE(window.empty());
 for(int which=0;which<3;++which) {
   auto req=request(Update::Request::UPDATE);
   if(which==1)req.issued_at_unix_ns=system_ns()+1000000000LL;
   if(which==2)req.issued_at_unix_ns=system_ns()-1000000000LL;
   auto response=update(req,false);ASSERT_TRUE(response);EXPECT_FALSE(response->success);
 }
 auto req=request(Update::Request::UPDATE);req.window_id="foreign";
 auto response=update(req);ASSERT_TRUE(response);EXPECT_FALSE(response->success);
 EXPECT_EQ(damping_writes,0);
 response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response && response->success);
 response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(damping_writes,1);
 EXPECT_TRUE(force_request(Force::Request::STOP)->success);
}

TEST_F(NativeOnlineDampingTest, BusySessionRejectsInsteadOfWaitingToWrite)
{
 arm();ASSERT_FALSE(window.empty());
 // Another thread owns the SDK mutex, modelling a worker or STOP in progress.
 std::promise<void> acquired, release;
 auto ready=acquired.get_future();auto finish=release.get_future();
 std::thread holder([&] {std::lock_guard<std::mutex> lock(mutex);acquired.set_value();finish.wait();});
 ready.wait();
 // Call the new callback in a separate executor thread while the test releases
 // the mutex independently; timers may also be waiting on it.
 response_group=node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
 auto client=node->create_client<Update>("/jaka_driver/native_force_damping_update",
   rmw_qos_profile_services_default,response_group);
 const bool available=client->wait_for_service(1s);
 auto req=request(Update::Request::UPDATE);req.issued_at_unix_ns=system_ns();
 auto future=(check_graph(),client)->async_send_request(std::make_shared<Update::Request>(req));
 executor.remove_node(node);
 rclcpp::executors::MultiThreadedExecutor multi(rclcpp::ExecutorOptions(),3);
 multi.add_node(node);std::thread spin([&] {multi.spin();});
 const auto status=future.wait_for(150ms);
 release.set_value();holder.join();multi.cancel();spin.join();
 multi.remove_node(node);executor.add_node(node);
 ASSERT_TRUE(available);ASSERT_EQ(status,std::future_status::ready);
 auto response=future.get();EXPECT_FALSE(response->success);
 EXPECT_NE(response->message.find("busy"),std::string::npos);
 EXPECT_EQ(damping_writes,0);
 EXPECT_TRUE(force_request(Force::Request::STOP)->success);
}

TEST_F(NativeOnlineDampingTest, FreshGuardRejectsOverForceBeforeParameterWrite)
{
 arm();ASSERT_FALSE(window.empty());sensor_force_z=11;
 auto response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(damping_writes,0);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(owner,ControlOwner::kIdle);
}

TEST_F(NativeOnlineDampingTest, FreshGuardRejectsSlowSampleAndNonfinitePose)
{
 arm();ASSERT_FALSE(window.empty());sensor_delay_ms=250;
 auto response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(damping_writes,0);
 sensor_delay_ms=0;sensor_status=sensor_error_code=0;EXPECT_TRUE(force_request(Force::Request::STOP)->success || owner==ControlOwner::kIdle);
 arm();ASSERT_FALSE(window.empty());pose.tran.z=std::numeric_limits<double>::quiet_NaN();
 response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(damping_writes,0);EXPECT_FALSE(force_enabled);
 pose={};
}

TEST_F(NativeOnlineDampingTest, WriteErrorAttemptsCleanupAndRetainsLeaseOnRestoreFailure)
{
 arm();ASSERT_FALSE(window.empty());force_config_error=-51;
 auto response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(response->error_code,-51);
 EXPECT_TRUE(response->cleanup_required);EXPECT_EQ(owner,ControlOwner::kNativeForceControl);
 EXPECT_FALSE(force_enabled);EXPECT_TRUE(response->window_id.empty());
 force_config_error=0;auto stop=force_request(Force::Request::STOP);
 ASSERT_TRUE(stop && stop->success);EXPECT_EQ(owner,ControlOwner::kIdle);
}

TEST_F(NativeOnlineDampingTest, SlowSdkWriteIsFailureEvenIfItApplied)
{
 arm();ASSERT_FALSE(window.empty());damping_delay_ms=250;
 auto response=update(request(Update::Request::UPDATE));ASSERT_TRUE(response);
 EXPECT_FALSE(response->success);EXPECT_EQ(damping_writes,1);
 EXPECT_FALSE(force_enabled);EXPECT_EQ(owner,ControlOwner::kIdle);
 EXPECT_DOUBLE_EQ(force_config.admit_ctrl[2].ft_user,0);
}

TEST_F(NativeOnlineDampingTest, StopAndRestartSameSessionLabelInvalidateOldWindow)
{
 arm();ASSERT_FALSE(window.empty());const auto old_window=window;
 ASSERT_TRUE(force_request(Force::Request::STOP)->success);
 arm();ASSERT_NE(window,old_window);
 auto req=request(Update::Request::UPDATE);req.window_id=old_window;
 auto response=update(req);ASSERT_TRUE(response);EXPECT_FALSE(response->success);
 EXPECT_EQ(damping_writes,0);EXPECT_TRUE(force_request(Force::Request::STOP)->success);
}


TEST_F(NativeCircleTest, PositiveHoldIsBarrierForEveryCycle) {
 queued_linear=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=2;g.linear_hold_duration=2;g.target_pose={0,0,-4,0,0,0};
 std::vector<double> held;bool in_hold=false;
 rclcpp_action::Client<A>::SendGoalOptions options;
 options.feedback_callback=[&](auto,auto f){
   std::lock_guard<std::mutex> lock(mutex);
   if(f->phase==f->PHASE_HOLDING){
     // Feedback delivery may lag the worker; command timestamps prove the barrier.
     if(!in_hold){held.push_back(f->elapsed);in_hold=true;}
   } else in_hold=false;
 };
 auto sent=(check_graph(),client)->async_send_goal(g,options);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());
 ASSERT_EQ(executor.spin_until_future_complete(result,8s),rclcpp::FutureReturnCode::SUCCESS);
 ASSERT_TRUE(result.get().result->success) << result.get().result->message;
 ASSERT_EQ(held.size(),2U);ASSERT_EQ(linear_sent_times.size(),4U);
 for(size_t i=0;i<4;i+=2){
   EXPECT_GE(std::chrono::duration<double>(linear_sent_times[i+1]-linear_sent_times[i]).count(),2.0);
   EXPECT_DOUBLE_EQ(sent_poses[i].tran.z,-4);EXPECT_DOUBLE_EQ(sent_poses[i+1].tran.z,0);
 }
 EXPECT_EQ(aborts,0);expect_idle();
}
class NativePressHoldTest : public NativeCircleTest {
 protected: double progress_timeout() const override {return .2;}
};
TEST_F(NativePressHoldTest, FiveSecondHoldDoesNotTriggerMotionProgressOrSettleTimeout) {
 queued_linear=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=1;g.linear_hold_duration=5;g.target_pose={0,0,-4,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());
 ASSERT_EQ(executor.spin_until_future_complete(result,8s),rclcpp::FutureReturnCode::SUCCESS);
 EXPECT_TRUE(result.get().result->success) << result.get().result->message;EXPECT_EQ(calls,2);EXPECT_EQ(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, CancelInsideHoldNeverSubmitsReturnAndNextGoalCanRun) {
 queued_linear=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=2;g.linear_hold_duration=5;g.target_pose={0,0,-4,0,0,0};
 bool holding=false;rclcpp_action::Client<A>::SendGoalOptions options;
 options.feedback_callback=[&](auto,auto f){holding=holding || f->phase==f->PHASE_HOLDING;};
 auto sent=(check_graph(),client)->async_send_goal(g,options);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());
 const auto deadline=std::chrono::steady_clock::now()+2s;
 while(!holding && std::chrono::steady_clock::now()<deadline)executor.spin_once(20ms);
 ASSERT_TRUE(holding);const auto cancel_at=std::chrono::steady_clock::now();
 auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);
 EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now()-cancel_at).count(),.5);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
 EXPECT_TRUE(result.get().result->stop_confirmed);EXPECT_EQ(calls,1);expect_idle();
 g.linear_hold_duration=0;g.target_pose={0,0,-8,0,0,0};g.linear_cycle_count=1;
 auto next=(check_graph(),client)->async_send_goal(g);wait(next);ASSERT_TRUE(next.get());
 auto next_result=client->async_get_result(next.get());wait(next_result);
 EXPECT_TRUE(next_result.get().result->success);expect_idle();
}
TEST_F(NativeCircleTest, HoldFaultsAbortWithoutReturn) {
 for(int fault=0;fault<4;++fault){
   pose={};pose_read_error=pose_read_delay_ms=0;collision_after_start=false;queued_linear=true;calls=aborts=queue_reads=0;
   auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
   auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=1;g.linear_hold_duration=5;g.target_pose={0,0,-4,0,0,0};
   bool injected=false;rclcpp_action::Client<A>::SendGoalOptions options;
   options.feedback_callback=[&](auto,auto f){if(!injected && f->phase==f->PHASE_HOLDING){
     std::lock_guard<std::mutex> lock(mutex);injected=true;
     if(fault==0)pose.tran.z+=2;else if(fault==1)pose_read_error=-99;else if(fault==2)collision_after_start=true;else pose_read_delay_ms=300;
   }};
   auto sent=(check_graph(),client)->async_send_goal(g,options);wait(sent);ASSERT_TRUE(sent.get());
   auto result=client->async_get_result(sent.get());wait(result);
   EXPECT_TRUE(injected);EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
   EXPECT_FALSE(result.get().result->success);EXPECT_EQ(calls,1);EXPECT_GT(aborts,0);expect_idle();
 }
}
TEST_F(NativeCircleTest, InvalidHoldGoalNeverCallsSdkMotion) {
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.motion_type=g.LINEAR;g.linear_cycle_count=1;g.target_pose={0,0,-4,0,0,0};
 for(double h:{-1.,5.001,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){
   g.linear_hold_duration=h;auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);EXPECT_FALSE(sent.get());
 }
 g.linear_hold_duration=1;g.linear_cycle_count=0;
 auto single=(check_graph(),client)->async_send_goal(g);wait(single);EXPECT_FALSE(single.get());
 g=goal();g.linear_hold_duration=1;auto circ=(check_graph(),client)->async_send_goal(g);wait(circ);EXPECT_FALSE(circ.get());
 EXPECT_EQ(calls,0);expect_idle();
}


TEST_F(NativeCircleTest, ProfileWholeActionReachesStubOnceAndConfirmsStoppedQueue) {
 pose.tran.x=12.5;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.profile_version=massage_msgs::knead::kWholeAction;
 g.circle_count=3;g.expected_rapid_rate=1;g.profile_ramp_duration_s=.2;
 g.speed=50;g.acceleration=250;g.target_pose={-12.5,0,0,0,0,0};g.midpoint_pose={0,12.5,0,0,0,0};
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 ASSERT_TRUE(result.get().result->success);EXPECT_TRUE(result.get().result->stop_confirmed);
 EXPECT_EQ(calls,1);EXPECT_EQ(circles,3);EXPECT_EQ(mode,0);EXPECT_DOUBLE_EQ(programmed_speed,50);
 EXPECT_DOUBLE_EQ(programmed_acceleration,250);EXPECT_DOUBLE_EQ(programmed_end.tran.x,-12.5);
 EXPECT_DOUBLE_EQ(programmed_mid.tran.y,12.5);EXPECT_GE(active_reads,4);expect_idle();
}
TEST_F(NativeCircleTest, ProfileChangedRapidOrApproachLimitRejectsBeforeCircularMove) {
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 for (int fault : {0,1,2}) {
   auto g=goal();g.profile_version=massage_msgs::knead::kWholeAction;
   g.circle_count=3;g.expected_rapid_rate=fault==0 ? .5 : 1;
   g.profile_ramp_duration_s=.2;g.speed=50;g.acceleration=250;
   approach_speed=fault==0 ? 100 : fault==1 ? 40 : std::numeric_limits<double>::quiet_NaN();
   auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
   auto result=client->async_get_result(sent.get());wait(result);
   EXPECT_FALSE(result.get().result->success);EXPECT_EQ(calls,0);expect_idle();
 }
}
TEST_F(NativeCircleTest, WholeActionCancelNeverContinuesOrReportsIntermediateCircle) {
 pose.tran.x=12.5;stay_busy=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.profile_version=massage_msgs::knead::kWholeAction;
 g.circle_count=3;g.expected_rapid_rate=1;g.profile_ramp_duration_s=.2;
 g.speed=50;g.acceleration=250;g.target_pose={-12.5,0,0,0,0,0};g.midpoint_pose={0,12.5,0,0,0,0};
 std::promise<void> feedback_seen;auto ready=feedback_seen.get_future();bool announced=false;
 rclcpp_action::Client<A>::SendGoalOptions options;
 options.feedback_callback=[&](auto,const auto feedback){
   EXPECT_EQ(feedback->current_cycle,0U);
   if(!announced){announced=true;feedback_seen.set_value();}
 };
 auto sent=(check_graph(),client)->async_send_goal(g,options);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(ready);
 auto canceled=client->async_cancel_goal(sent.get());wait(canceled);wait(result);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::CANCELED);
 EXPECT_FALSE(result.get().result->success);EXPECT_TRUE(result.get().result->stop_confirmed);
 EXPECT_EQ(calls,1);EXPECT_EQ(circles,3);EXPECT_GT(aborts,0);expect_idle();
}
TEST_F(NativeCircleTest, RetiredOrUnversionedProfileIsRejectedBeforeSdk) {
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 for(std::uint8_t version : {massage_msgs::knead::kUniform,massage_msgs::knead::kPerCircle}) {
   auto g=goal();g.profile_version=version;g.circle_count=3;
   g.expected_rapid_rate=1;g.profile_ramp_duration_s=.2;g.speed=50;g.acceleration=250;
   auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);EXPECT_FALSE(sent.get());
 }
 EXPECT_EQ(calls,0);expect_idle();
}
int main(int argc,char **argv){
 unsigned domain;
 try {domain=jaka::test::isolated_domain();} catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 2;}
 rclcpp::InitOptions options;options.set_domain_id(static_cast<size_t>(domain));
 rclcpp::init(argc,argv,options);::testing::InitGoogleTest(&argc,argv);
 const int result=RUN_ALL_TESTS();rclcpp::shutdown();return result;
}

errno_t JAKAZuRobot::get_torque_ref_point(int * value) {*value=torque_reference;return 0;}
errno_t JAKAZuRobot::get_tool_id(int * value) {
 *value=(change_tool && ++tool_reads>1)?2:1;return tool_read_error;
}
errno_t JAKAZuRobot::get_tool_data(int,CartesianPose * value) {
 *value={};value->tran.z=(change_tool_data && ++tool_data_reads>1)?51:50;return 0;
}
errno_t JAKAZuRobot::get_user_frame_id(int * value) {*value=0;return 0;}

TEST_F(NativeCircleTest, LifecycleCompletionIsStateDrivenAndCanceledWritesAreNotReplayed) {
 auto lifecycle=std::make_shared<LifecyclePreparationServer>(node,*robot,logged,owner,mutex);
 using S=std_srvs::srv::Trigger;
 auto power_client=node->create_client<S>("/jaka_driver/power_on");
 auto enable_client=node->create_client<S>("/jaka_driver/enable_robot");
 ASSERT_TRUE(power_client->wait_for_service(1s));ASSERT_TRUE(enable_client->wait_for_service(1s));
 lifecycle_power=false;lifecycle_enabled=false;
 auto power_future=power_client->async_send_request(std::make_shared<S::Request>());
 EXPECT_EQ(executor.spin_until_future_complete(power_future,100ms),rclcpp::FutureReturnCode::TIMEOUT);
 EXPECT_EQ(lifecycle_power_calls,1);EXPECT_EQ(owner.load(),ControlOwner::kPreparation);
 lifecycle_power=true;
 ASSERT_EQ(executor.spin_until_future_complete(power_future,1s),rclcpp::FutureReturnCode::SUCCESS);
 EXPECT_TRUE(power_future.get()->success);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 auto already=power_client->async_send_request(std::make_shared<S::Request>());wait(already);
 EXPECT_TRUE(already.get()->success);EXPECT_EQ(lifecycle_power_calls,1);
 auto enable_future=enable_client->async_send_request(std::make_shared<S::Request>());
 EXPECT_EQ(executor.spin_until_future_complete(enable_future,100ms),rclcpp::FutureReturnCode::TIMEOUT);
 lifecycle->cancel("test cancel");wait(enable_future);EXPECT_FALSE(enable_future.get()->success);
 EXPECT_EQ(owner.load(),ControlOwner::kPreparation);
 EXPECT_FALSE(try_acquire_control(owner,ControlOwner::kNativeMotion));
 auto uncertain=enable_client->async_send_request(std::make_shared<S::Request>());wait(uncertain);
 EXPECT_FALSE(uncertain.get()->success);EXPECT_EQ(lifecycle_enable_calls,1);
 lifecycle_enabled=true;
 auto reconciled=enable_client->async_send_request(std::make_shared<S::Request>());wait(reconciled);
 EXPECT_TRUE(reconciled.get()->success);EXPECT_EQ(lifecycle_enable_calls,1);
 executor.remove_node(node);lifecycle.reset();executor.add_node(node);
}

// Fourth-round stop evidence implementation: unrelated generic stop branches
// must never be called by these native Cartesian/force tests.
errno_t JAKAZuRobot::servo_move_enable(BOOL enabled){
 if(!descent_test_mode){ADD_FAILURE();return -1;}
 if(enabled){++descent_servo_on_calls;descent_servo_on=true;return 0;}
 ++descent_servo_off_calls;if(descent_servo_off_error)return descent_servo_off_error;
 descent_servo_on=false;return 0;
}
errno_t JAKAZuRobot::drag_mode_enable(BOOL){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::enable_tool_drive(int){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_force_control(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_robot(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::is_in_servomove(BOOL *enabled){
 if(!descent_test_mode){ADD_FAILURE();return -1;}
 if(descent_mode_throws)throw std::runtime_error("injected servo mode read exception");
 *enabled=descent_servo_on;return 0;
}
errno_t JAKAZuRobot::servo_p(const CartesianPose *target,MoveMode movement,unsigned int steps){
 if(!descent_test_mode){ADD_FAILURE();return -1;}
 EXPECT_TRUE(descent_servo_on);EXPECT_EQ(movement,MoveMode::ABS);EXPECT_EQ(steps,1u);
 descent_references.push_back(*target);descent_previous_pose=pose;pose=*target;
 descent_measured_poses.push_back(descent_previous_pose);
 pose.tran.z=descent_previous_pose.tran.z+
   descent_tracking_fraction*(target->tran.z-descent_previous_pose.tran.z);
 descent_sent_times.push_back(std::chrono::steady_clock::now());
 descent_force_sample_times.push_back(sensor_starts.back());
 pose.tran.x+=descent_drift_x;pose.rpy.rx+=descent_drift_rx;
 if(!descent_force_after_servo.empty()){
   sensor_force_z=descent_force_after_servo.front();descent_force_after_servo.pop_front();
 }
 if(descent_force_by_direction)sensor_force_z=target->tran.z>descent_previous_pose.tran.z ? 0.:5.;
 if(descent_servo_delay_ms)std::this_thread::sleep_for(std::chrono::milliseconds(descent_servo_delay_ms));
 descent_return_times.push_back(std::chrono::steady_clock::now());
 return 0;
}
errno_t JAKAZuRobot::kine_inverse(const JointValue *reference,const CartesianPose *,JointValue *solution){
 if(!descent_test_mode){ADD_FAILURE();return -1;}
 *solution=*reference;return 0;
}
errno_t JAKAZuRobot::get_tool_drive_state(int *,int *){ADD_FAILURE();return -1;}

TEST_F(NativeCircleTest, FreeSpaceAbortErrorRetainsDespiteLaterStoppedFields) {
 collision_after_start=true;force_abort_error=-3;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 auto sent=(check_graph(),client)->async_send_goal(goal());wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
 EXPECT_FALSE(result.get().result->stop_confirmed);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeCartesianMotion);
 EXPECT_FALSE(try_acquire_control(owner,ControlOwner::kNativeMotion));
}

// New position-contact guard tests execute only this file's fake SDK methods.
class GuardedPositionServerTest : public NativeCircleTest {
protected:
  bool guarded_position_enabled()const override{return true;}
  using Guard=massage_msgs::srv::GuardedPositionControl;
  Guard::Response::SharedPtr send_guard(Guard::Request request){
    auto client=node->create_client<Guard>("/jaka_driver/guarded_position_control");
    if(!client->wait_for_service(1s))return {};
    check_graph();
    auto f=client->async_send_request(std::make_shared<Guard::Request>(request));
    if(executor.spin_until_future_complete(f,2s)!=rclcpp::FutureReturnCode::SUCCESS)return {};
    return f.get();
  }
  Guard::Request guarded_start(){
    pose.tran.z=5;
    Guard::Request state;state.command=state.STATE;
    const auto observation=send_guard(state);
    EXPECT_TRUE(observation&&observation->read_batch.valid);
    Guard::Request r;r.command=r.START;r.guard_id="position_guard";r.task_id="press";r.revision=1;
    if(observation)r.origin=observation->read_batch;
    r.contact_threshold_n=.5;r.target_force_n=1;r.compressive_force_sign=1;
    r.mode_switch_confirmed=r.sensor_frame_confirmed=true;r.expected_tool_id=1;
    r.maximum_sensor_wrench=r.maximum_world_wrench={3,3,3,1,1,1};
    r.minimum_release_clearance_m=.001;r.maximum_press_depth_m=.02;
    r.maximum_lateral_displacement_m=.01;r.maximum_linear_displacement_m=.03;
    r.maximum_joint_displacement_rad=.1;r.timeout_s=10;r.feedback_timeout_s=.5;r.maximum_feedback_gap_s=.5;
    r.maximum_down_distance_m=.01;r.down_speed_m_s=.001;r.down_acceleration_m_s2=.01;
    r.return_speed_m_s=.002;r.return_acceleration_m_s2=.02;
    r.position_tolerance_m=.0001;r.rotation_tolerance_rad=.001;
    r.release_force_threshold=.2;r.release_torque_threshold=.1;r.release_confirmation_duration_s=.01;r.release_timeout_s=1;
    authorize(r);return r;
  }
  void authorize(Guard::Request&r){
    r.host_id=massage_msgs::host_clock::host_id();r.boot_id=massage_msgs::host_clock::boot_id();
    r.issued_monotonic_ns=massage_msgs::host_clock::monotonic_ns();r.deadline_monotonic_ns=r.issued_monotonic_ns+500000000;
    r.command_id=massage_msgs::host_clock::instance_id();
  }
};
TEST_F(GuardedPositionServerTest, ReadOnlyStateRequiresNoWriteTokenAndPreservesCanonicalEvidence){
  Guard::Request state;state.command=state.STATE;
  const auto first=send_guard(state);const auto second=send_guard(state);
  ASSERT_TRUE(first&&second);EXPECT_TRUE(first->success);EXPECT_TRUE(second->success);
  EXPECT_GT(second->read_batch.batch_id,first->read_batch.batch_id);
  EXPECT_TRUE(second->read_batch.sensor_health_available);EXPECT_TRUE(second->read_batch.sensor_healthy);
  EXPECT_FALSE(second->read_batch.force_enabled);EXPECT_TRUE(second->read_batch.session_id.empty());
  EXPECT_EQ(owner,ControlOwner::kIdle);EXPECT_EQ(calls,0);EXPECT_EQ(aborts,0);EXPECT_EQ(force_mode_writes,0);
}
TEST_F(GuardedPositionServerTest, ExpiredStartCannotCreateLateResponsibility){
  auto request=guarded_start();request.deadline_monotonic_ns=request.issued_monotonic_ns+10000000;
  pose_read_delay_ms=30;
  const auto result=send_guard(request);pose_read_delay_ms=0;
  ASSERT_TRUE(result);EXPECT_FALSE(result->success);EXPECT_FALSE(result->active);
  EXPECT_EQ(owner,ControlOwner::kIdle);EXPECT_FALSE(force_enabled);EXPECT_EQ(calls,0);
}
TEST_F(GuardedPositionServerTest, StartCommandIsDeduplicatedAndLinRetainsGuardOwner){
  auto request=guarded_start();const auto started=send_guard(request);ASSERT_TRUE(started&&started->success);
  const auto duplicate=send_guard(request);ASSERT_TRUE(duplicate);EXPECT_EQ(duplicate->read_batch.batch_id,started->read_batch.batch_id);
  EXPECT_EQ(owner,ControlOwner::kGuardedPosition);EXPECT_FALSE(force_enabled);
  auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(1s));
  auto free=goal();free.motion_type=free.LINEAR;free.has_midpoint=false;free.target_pose={0,0,3,0,0,0};
  auto rejected=client->async_send_goal(free);wait(rejected);EXPECT_FALSE(rejected.get());
  auto guarded=free;guarded.request_id="guarded_lin";guarded.guarded_position_id="position_guard";guarded.speed=1;guarded.acceleration=10;guarded.translation_tolerance=.1;guarded.rotation_tolerance=.001;
  auto sent=client->async_send_goal(guarded);wait(sent);ASSERT_TRUE(sent.get());
  auto result=client->async_get_result(sent.get());wait(result);EXPECT_TRUE(result.get().result->success);
  EXPECT_EQ(owner,ControlOwner::kGuardedPosition);EXPECT_FALSE(force_enabled);EXPECT_EQ(calls,1);EXPECT_EQ(force_mode_writes,0);
  auto replay=client->async_send_goal(guarded);wait(replay);EXPECT_FALSE(replay.get());
}

TEST_F(GuardedPositionServerTest, NativeForceAndPositionReadersShareOneCanonicalSequence){
 auto before=force_request(Force::Request::STATE);ASSERT_TRUE(before);
 Guard::Request state;state.command=state.STATE;auto during=send_guard(state);ASSERT_TRUE(during);
 auto after=force_request(Force::Request::STATE);ASSERT_TRUE(after);
 EXPECT_EQ(before->read_batch.reader_instance_id,during->read_batch.reader_instance_id);
 EXPECT_EQ(after->read_batch.reader_instance_id,during->read_batch.reader_instance_id);
 EXPECT_LT(before->read_batch.batch_id,during->read_batch.batch_id);
 // Native force idle may deliberately reuse an existing <=50ms batch; it must
 // never mint a separate colliding counter. Wait until the cache expires.
 std::this_thread::sleep_for(60ms);
 after=force_request(Force::Request::STATE);ASSERT_TRUE(after);
 EXPECT_GT(after->read_batch.batch_id,during->read_batch.batch_id);
}

TEST_F(GuardedPositionServerTest, SensorZeroEpochInvalidatesCachedIdleAndBothCanonicalReaders){
 auto before=force_request(Force::Request::STATE);ASSERT_TRUE(before);
 const auto old_source=before->read_batch.reader_instance_id;
 read_identity->invalidate_sensor_calibration();
 // No cache-expiry sleep: a baseline change must invalidate even a fresh cache.
 auto after=force_request(Force::Request::STATE);ASSERT_TRUE(after);
 EXPECT_NE(after->read_batch.reader_instance_id,old_source);
 EXPECT_EQ(after->read_batch.reader_instance_id,read_identity->measurement_instance_id());
 EXPECT_GT(after->read_batch.batch_id,before->read_batch.batch_id);
 Guard::Request state;state.command=state.STATE;auto guarded=send_guard(state);ASSERT_TRUE(guarded);
 EXPECT_EQ(guarded->read_batch.reader_instance_id,after->read_batch.reader_instance_id);
 EXPECT_GT(guarded->read_batch.batch_id,after->read_batch.batch_id);
}

TEST_F(GuardedPositionServerTest, CompensatedGuardedLinAtHalfRapidRateUsesEffectiveBounds){
  auto request=guarded_start();const auto started=send_guard(request);ASSERT_TRUE(started&&started->success);
  rapid_rate_value=.5;
  auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(1s));
  auto guarded=goal();guarded.motion_type=guarded.LINEAR;guarded.has_midpoint=false;
  guarded.target_pose={0,0,3,0,0,0};guarded.request_id="half_rapid_guarded_lin";
  guarded.guarded_position_id="position_guard";guarded.speed=2;guarded.acceleration=20;
  guarded.translation_tolerance=.1;guarded.rotation_tolerance=.001;
  auto sent=client->async_send_goal(guarded);wait(sent);ASSERT_TRUE(sent.get());
  auto result=client->async_get_result(sent.get());wait(result);
  EXPECT_TRUE(result.get().result->success);EXPECT_EQ(calls,1);
  EXPECT_EQ(owner,ControlOwner::kGuardedPosition);EXPECT_EQ(force_mode_writes,0);
}

TEST_F(NativeCircleTest, CatalogueSpeedAboveLegacy500IsAdmitted) {
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");
 ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.request_id="catalogue_speed";g.speed=1000;
 auto accepted=(check_graph(),client)->async_send_goal(g);wait(accepted);ASSERT_TRUE(accepted.get());
 auto done=client->async_get_result(accepted.get());wait(done);
 ASSERT_TRUE(done.get().result->success)<<done.get().result->message;
 EXPECT_DOUBLE_EQ(programmed_speed,1000);EXPECT_EQ(calls,1);
}
TEST_F(NativeCircleTest, StationaryFullCircleCannotBeReportedCompleted) {
 stationary_circle=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.circle_count=1;
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 ASSERT_TRUE(result.get().result);EXPECT_FALSE(result.get().result->success);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
 EXPECT_NE(result.get().result->message.find("CIRCLE_PROGRESS_INCOMPLETE"),std::string::npos);
}
TEST_F(NativeCircleTest, PartialCircleReturningToStartCannotBeReportedCompleted) {
 partial_circle=true;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.circle_count=1;
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 ASSERT_TRUE(result.get().result);EXPECT_FALSE(result.get().result->success);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
 EXPECT_NE(result.get().result->message.find("CIRCLE_PROGRESS_WRONG_DIRECTION"),std::string::npos);
}
TEST_F(NativeCircleTest, FullCircleAllowsSmallNegativeFinalReadResidual) {
 circle_final_residual=-.0001;
 auto client=rclcpp_action::create_client<A>(node,"/test_circle");ASSERT_TRUE(client->wait_for_action_server(2s));
 auto g=goal();g.circle_count=1;
 auto sent=(check_graph(),client)->async_send_goal(g);wait(sent);ASSERT_TRUE(sent.get());
 auto result=client->async_get_result(sent.get());wait(result);
 ASSERT_TRUE(result.get().result);EXPECT_TRUE(result.get().result->success)<<result.get().result->message;
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::SUCCEEDED);
}

// Driver action integration uses only this translation unit's SDK double.
// The dedicated mode keeps old native-motion tests' unexpected-servo tripwire.
class ForceDescentServerTest:public NativeCircleTest {
protected:
 using D=massage_msgs::action::DescendToForce;
 std::shared_ptr<ForceDescentServer> descent;
 void SetUp()override{
   NativeCircleTest::SetUp();descent_test_mode=true;
   descent=std::make_shared<ForceDescentServer>(ForceDescentResources{node,*robot,logged,owner,mutex,force_server});
 }
 void TearDown()override{
   descent_servo_off_error=0;descent_abort_throws=descent_mode_throws=false;
   descent.reset();NativeCircleTest::TearDown();descent_test_mode=false;
 }
 D::Result::ConstSharedPtr run_descent(double target=5){
   auto client=rclcpp_action::create_client<D>(node,"/jaka_driver/descend_to_force");
   if(!client->wait_for_action_server(2s)){ADD_FAILURE();return {};}
   D::Goal goal;goal.target_force_n=target;
   auto accepted=client->async_send_goal(goal);
   if(executor.spin_until_future_complete(accepted,2s)!=rclcpp::FutureReturnCode::SUCCESS || !accepted.get()){
     ADD_FAILURE()<<"descent goal rejected";return {};
   }
   auto result=client->async_get_result(accepted.get());
   if(executor.spin_until_future_complete(result,5s)!=rclcpp::FutureReturnCode::SUCCESS){ADD_FAILURE();return {};}
   return result.get().result;
 }
 void recover_descent(){
   // Result publication can precede the worker's final active_=false store.
   // request_stop() deliberately only queues cancellation while it is active.
   const auto deadline=std::chrono::steady_clock::now()+1s;
   while(owner.load()==ControlOwner::kForceDescent && std::chrono::steady_clock::now()<deadline){
     EXPECT_EQ(descent->request_stop(),0);std::this_thread::sleep_for(1ms);
   }
   expect_idle();
 }
 void expect_references_within(double maximum_step){
   CartesianPose previous{};
   for(const auto &reference:descent_references){
     EXPECT_LE(std::abs(reference.tran.z-previous.tran.z),maximum_step+1e-10);
     EXPECT_DOUBLE_EQ(reference.tran.x,0);EXPECT_DOUBLE_EQ(reference.tran.y,0);
     EXPECT_DOUBLE_EQ(reference.rpy.rx,0);EXPECT_DOUBLE_EQ(reference.rpy.ry,0);EXPECT_DOUBLE_EQ(reference.rpy.rz,0);
     previous=reference;
   }
 }
};
TEST_F(ForceDescentServerTest, InitialContactCapsFirstStepAndReturnsMeasuredStoppedPose){
 sensor_force_z=3.1;descent_force_after_servo={5};descent_abort_pose_z=.001;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_references.size(),1u);EXPECT_LT(descent_references.front().tran.z,0);
 expect_references_within(.04);EXPECT_TRUE(result->stop_confirmed);EXPECT_TRUE(result->actual_pose_valid);
 EXPECT_NEAR(result->actual_pose.pose.position.z,pose.tran.z*.001,1e-12);
 EXPECT_NE(result->actual_pose.pose.position.z,descent_references.back().tran.z*.001);
 EXPECT_GT(descent_servo_off_calls,0);expect_idle();
}
TEST_F(ForceDescentServerTest, MeasuredReceiptIncludesCanonicalOriginAndStoppedBatches){
 pose.tran.x=12;pose.tran.y=-23;pose.tran.z=100;
 sensor_force_z=3.1;descent_force_after_servo={5};descent_abort_pose_z=.001;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_TRUE(result->initial_pose_valid);ASSERT_TRUE(result->actual_pose_valid);
 EXPECT_EQ(result->initial_pose.header.frame_id,"world");EXPECT_EQ(result->actual_pose.header.frame_id,"world");
 EXPECT_DOUBLE_EQ(result->initial_pose.pose.position.x,.012);
 EXPECT_DOUBLE_EQ(result->initial_pose.pose.position.y,-.023);
 EXPECT_DOUBLE_EQ(result->initial_pose.pose.position.z,.1);
 EXPECT_DOUBLE_EQ(result->initial_pose.pose.orientation.w,1);
 EXPECT_NEAR(result->actual_pose.pose.position.z,pose.tran.z*.001,1e-12);
 EXPECT_NE(result->initial_pose.pose.position.z,result->actual_pose.pose.position.z);
 EXPECT_EQ(result->observation_source,massage_msgs::host_clock::host_id()+"/"+
   massage_msgs::host_clock::boot_id()+"/"+read_identity->instance_id);
 EXPECT_GT(result->initial_batch_id,0u);EXPECT_GT(result->actual_batch_id,result->initial_batch_id);
 EXPECT_EQ(result->actual_batch_id,read_identity->next_batch.load());
 EXPECT_EQ(result->tool_id,1);EXPECT_EQ(result->user_frame_id,0);
 EXPECT_EQ(result->tool_tcp_mm_rad,(std::array<double,6>{0,0,50,0,0,0}));
 EXPECT_EQ(result->force_frame,force_frame);EXPECT_EQ(result->torque_reference,1);
 EXPECT_GT(rclcpp::Time(result->initial_pose.header.stamp).nanoseconds(),0);
 EXPECT_GE(rclcpp::Time(result->actual_pose.header.stamp).nanoseconds(),
   rclcpp::Time(result->initial_pose.header.stamp).nanoseconds());expect_idle();
}
TEST_F(ForceDescentServerTest, InitiallyBusyDoesNotExposeMeasuredOrigin){
 calls=1;stay_busy=true;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_EQ(result->error_code,"ROBOT_NOT_IDLE");EXPECT_FALSE(result->initial_pose_valid);
 EXPECT_FALSE(result->actual_pose_valid);EXPECT_EQ(result->initial_batch_id,0u);EXPECT_EQ(result->actual_batch_id,0u);
 EXPECT_TRUE(result->observation_source.empty());EXPECT_EQ(result->tool_id,-1);EXPECT_EQ(result->user_frame_id,-1);
 EXPECT_TRUE(descent_references.empty());EXPECT_EQ(descent_servo_on_calls,0);expect_idle();
}
TEST_F(ForceDescentServerTest, FifteenMillimetersPerSecondRequestRespectsDeviceAcceleration){
 sensor_force_z=0;descent_force_after_servo={5};
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_references.size(),1u);EXPECT_NEAR(descent_references.front().tran.z,-.12,1e-10);
 expect_references_within(.12);expect_idle();
}
TEST_F(ForceDescentServerTest, AlreadyAtTargetSendsNoServoCommands){
 sensor_force_z=5;const auto result=run_descent();ASSERT_TRUE(result);EXPECT_TRUE(result->success)<<result->message;
 EXPECT_TRUE(result->actual_pose_valid);EXPECT_TRUE(descent_references.empty());
 EXPECT_TRUE(result->initial_pose_valid);EXPECT_EQ(result->initial_pose,result->actual_pose);
 EXPECT_GT(result->initial_batch_id,0u);EXPECT_EQ(result->initial_batch_id,result->actual_batch_id);
 EXPECT_EQ(descent_servo_on_calls,0);EXPECT_EQ(descent_servo_off_calls,0);expect_idle();
}
class ForceDescentUnknownHealthTest:public ForceDescentServerTest {
 std::vector<int64_t> healthy_codes()const override{return {};}
};
TEST_F(ForceDescentUnknownHealthTest, UnknownSensorHealthRejectsBeforeAnyMotion){
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_NE(result->message.find("SENSOR_HEALTH_UNKNOWN"),std::string::npos);
 EXPECT_FALSE(result->initial_pose_valid);EXPECT_FALSE(result->actual_pose_valid);
 EXPECT_EQ(result->initial_batch_id,0u);EXPECT_EQ(result->actual_batch_id,0u);EXPECT_TRUE(result->observation_source.empty());
 EXPECT_TRUE(descent_references.empty());EXPECT_EQ(descent_servo_on_calls,0);EXPECT_EQ(calls,0);expect_idle();
}
TEST_F(ForceDescentServerTest, OverforceRetreatsTenMillimetersThenReapproaches){
 sensor_force_z=6.1;descent_force_by_direction=true;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_TRUE(result->success)<<result->message;
 ASSERT_GT(descent_references.size(),250u);
 double highest=0;for(const auto &p:descent_references){EXPECT_LE(p.tran.z,10.);highest=std::max(highest,p.tran.z);}
 EXPECT_DOUBLE_EQ(highest,10.);EXPECT_NEAR(descent_references.front().tran.z,.04,1e-10);
 EXPECT_LT(descent_references.back().tran.z,10.);expect_idle();
}
TEST_F(ForceDescentServerTest, FailedStopRetainsOwnerUntilExplicitRetryConfirmsRest){
 sensor_force_z=0;descent_force_after_servo={5};descent_servo_off_error=-77;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);EXPECT_TRUE(result->recovery_required);
 EXPECT_FALSE(result->stop_confirmed);EXPECT_FALSE(result->actual_pose_valid);
 EXPECT_EQ(owner.load(),ControlOwner::kForceDescent);
 descent_servo_off_error=0;recover_descent();EXPECT_FALSE(descent_servo_on);
}
TEST_F(ForceDescentServerTest, AbortExceptionStillAttemptsServoOffAndRequiresRecovery){
 sensor_force_z=0;descent_force_after_servo={5};descent_abort_throws=true;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);EXPECT_TRUE(result->recovery_required);
 EXPECT_GT(descent_servo_off_calls,0);EXPECT_FALSE(descent_servo_on);
 EXPECT_EQ(owner.load(),ControlOwner::kForceDescent);
 descent_abort_throws=false;recover_descent();
}
TEST_F(ForceDescentServerTest, ResidualServoModeCannotReportAlreadyAtTargetSuccess){
 sensor_force_z=5;descent_servo_on=true;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);EXPECT_FALSE(result->target_reached);
 EXPECT_TRUE(result->recovery_required);EXPECT_TRUE(descent_references.empty());
 EXPECT_EQ(owner.load(),ControlOwner::kForceDescent);recover_descent();
}
TEST_F(ForceDescentServerTest, XYCorrectionCannotBypassFullCartesianSpeedBound){
 sensor_force_z=0;descent_force_after_servo={1,5};descent_drift_x=.2;approach_speed=20;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_NE(result->message.find("CARTESIAN_REFERENCE_SPEED_EXCEEDED"),std::string::npos);
 EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, AttitudeCorrectionCannotBypassAngularSpeedBound){
 sensor_force_z=0;descent_force_after_servo={1,5};descent_drift_rx=.001;approach_angular=.01;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_NE(result->message.find("CARTESIAN_REFERENCE_ANGULAR_SPEED_EXCEEDED"),std::string::npos);
 EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, ReachedTargetWithLateralDriftCannotSucceed){
 sensor_force_z=0;descent_force_after_servo={5};descent_drift_x=.6;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_FALSE(result->target_reached);EXPECT_FALSE(result->actual_pose_valid);
 EXPECT_NE(result->message.find("LATERAL_DRIFT_EXCEEDED"),std::string::npos);
 EXPECT_TRUE(result->stop_confirmed);EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, ReachedTargetWithAttitudeDriftCannotSucceed){
 sensor_force_z=0;descent_force_after_servo={5};descent_drift_rx=.011;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_FALSE(result->target_reached);EXPECT_FALSE(result->actual_pose_valid);
 EXPECT_NE(result->message.find("ORIENTATION_CHANGED"),std::string::npos);
 EXPECT_TRUE(result->stop_confirmed);EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, StoppedTargetWithLateralDriftCannotSucceed){
 sensor_force_z=0;descent_force_after_servo={5};descent_abort_pose_x=.6;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_FALSE(result->target_reached);EXPECT_FALSE(result->actual_pose_valid);
 EXPECT_TRUE(result->initial_pose_valid);EXPECT_GT(result->initial_batch_id,0u);
 EXPECT_EQ(result->actual_batch_id,0u);EXPECT_TRUE(result->actual_pose.header.frame_id.empty());
 EXPECT_NE(result->message.find("LATERAL_DRIFT_EXCEEDED"),std::string::npos);
 EXPECT_TRUE(result->stop_confirmed);EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, StoppedTargetWithAttitudeDriftCannotSucceed){
 sensor_force_z=0;descent_force_after_servo={5};descent_abort_pose_rx=.011;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_FALSE(result->target_reached);EXPECT_FALSE(result->actual_pose_valid);
 EXPECT_NE(result->message.find("ORIENTATION_CHANGED"),std::string::npos);
 EXPECT_TRUE(result->stop_confirmed);EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, DecelerationCannotReverseSubmittedDescentReference){
 sensor_force_z=0;descent_force_after_servo={3.1,5};descent_lagged_tcp=true;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_references.size(),2u);
 EXPECT_NEAR(descent_references[0].tran.z,-.12,1e-10);
 EXPECT_NEAR(descent_references[1].tran.z,-.16,1e-10);
 EXPECT_LT(descent_references[1].tran.z,descent_references[0].tran.z);
 expect_idle();
}
TEST_F(ForceDescentServerTest, FifteenSpeedWithLaggedTcpKeepsReferenceAccelerationWithinDeviceBound){
 sensor_force_z=0;descent_force_after_servo={0,0,5};descent_lagged_tcp=true;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_references.size(),3u);
 EXPECT_NEAR(descent_references[0].tran.z,-.12,1e-10);
 EXPECT_NEAR(descent_references[1].tran.z,-.24,1e-10);
 EXPECT_NEAR(descent_references[2].tran.z,-.36,1e-10);
 double last_z=0,last_velocity=0;
 for(const auto &p:descent_references){
   const double velocity=(p.tran.z-last_z)/.008;
   EXPECT_LE(std::abs(velocity-last_velocity)/.008,2000.+1e-9);
   last_z=p.tran.z;last_velocity=velocity;
 }
 expect_idle();
}
TEST_F(ForceDescentServerTest, LaggedTcpStillHonorsLowerConfiguredAcceleration){
 node->set_parameter(rclcpp::Parameter("device_cartesian_max_acceleration_mm_s2",100.));
 sensor_force_z=0;descent_force_after_servo={0,0,5};descent_lagged_tcp=true;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_references.size(),3u);
 double last_z=0,last_velocity=0;
 for(const auto &p:descent_references){
   const double velocity=(p.tran.z-last_z)/.008;
   EXPECT_LE(std::abs(velocity-last_velocity)/.008,100.+1e-9);
   last_z=p.tran.z;last_velocity=velocity;
 }
 EXPECT_NEAR(descent_references.back().tran.z,-.0384,1e-10);expect_idle();
}
TEST_F(ForceDescentServerTest, LagBeyondMeasuredReferenceSpeedBoundStillStops){
 approach_speed=20.;sensor_force_z=0;descent_force_after_servo={0,0,5};descent_tracking_fraction=-10.;
 const auto result=run_descent();ASSERT_TRUE(result);EXPECT_FALSE(result->success);
 EXPECT_NE(result->message.find("CARTESIAN_REFERENCE_SPEED_EXCEEDED"),std::string::npos);
 EXPECT_TRUE(result->stop_confirmed);EXPECT_EQ(descent_references.size(),1u);expect_idle();
}
TEST_F(ForceDescentServerTest, SustainedTrackingLagSlowsReferencesWithinExistingBounds)
{
  for (const double acceleration : {2000.0, 100.0})
  {
    SCOPED_TRACE(acceleration);
    node->set_parameter(rclcpp::Parameter("device_cartesian_max_acceleration_mm_s2", acceleration));
    sensor_force_z = 0;
    pose = {};
    descent_references.clear();
    descent_measured_poses.clear();
    descent_tracking_fraction = .05;
    descent_force_after_servo = std::deque<double>(60, 0.0);
    descent_force_after_servo.push_back(5.0);
    const auto result = run_descent();
    ASSERT_TRUE(result);
    ASSERT_TRUE(result->success) << result->message;
    ASSERT_EQ(descent_references.size(), 61u);
    ASSERT_EQ(descent_measured_poses.size(), descent_references.size());
    double previous_z = 0.0;
    double previous_velocity = 0.0;
    bool slowed = false;
    for (std::size_t i = 0U; i < descent_references.size(); ++i)
    {
      const auto &reference = descent_references[i];
      const double velocity = (reference.tran.z - previous_z) / .008;
      EXPECT_LE(reference.tran.z, previous_z);
      EXPECT_LE(std::abs(velocity), 15.0 + 1e-9);
      EXPECT_LE(std::abs(velocity - previous_velocity) / .008, acceleration + 1e-9);
      EXPECT_LE(std::abs(reference.tran.z - descent_measured_poses[i].tran.z) / .008,
                approach_speed + 1e-9);
      slowed |= i > 20U && std::abs(velocity) < 14.0;
      previous_z = reference.tran.z;
      previous_velocity = velocity;
    }
    EXPECT_TRUE(slowed);
    EXPECT_TRUE(result->stop_confirmed);
    EXPECT_FALSE(result->recovery_required);
    expect_idle();
  }
}
TEST_F(ForceDescentServerTest, NextForceBatchStartsAfterSubmittedReferencePeriod){
 sensor_force_z=0;descent_force_after_servo={1,5};
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_sent_times.size(),2u);ASSERT_EQ(descent_force_sample_times.size(),2u);
 EXPECT_GE(descent_force_sample_times[1]-descent_sent_times[0],8ms);
 expect_idle();
}
TEST_F(ForceDescentServerTest, BlockingServoDoesNotAddAnotherFullPeriodBeforeSampling){
 sensor_force_z=0;descent_force_after_servo={1,5};descent_servo_delay_ms=25;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_return_times.size(),2u);ASSERT_EQ(descent_force_sample_times.size(),2u);
 EXPECT_GE(descent_force_sample_times[1],descent_return_times[0]);
 EXPECT_LT(descent_force_sample_times[1]-descent_return_times[0],8ms);
 expect_idle();
}
TEST_F(ForceDescentServerTest, SlowCapabilityReadDoesNotEnlargeSdkReferenceStep){
 sensor_force_z=0;descent_force_after_servo={3.1,5};rapid_delay_ms=25;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->success)<<result->message;
 ASSERT_EQ(descent_references.size(),2u);
 EXPECT_NEAR(descent_references[0].tran.z,-.12,1e-10);
 EXPECT_NEAR(descent_references[1].tran.z,-.16,1e-10);expect_idle();
}

TEST_F(ForceDescentServerTest, InitialServoModeReadExceptionRetainsOwnerForRecovery){
 sensor_force_z=5;descent_mode_throws=true;
 const auto result=run_descent();ASSERT_TRUE(result);
 EXPECT_FALSE(result->success);EXPECT_FALSE(result->target_reached);
 EXPECT_FALSE(result->actual_pose_valid);EXPECT_TRUE(result->recovery_required);
 EXPECT_EQ(result->error_code,"EXCEPTION");
 EXPECT_TRUE(descent_references.empty());EXPECT_EQ(descent_servo_on_calls,0);
 EXPECT_EQ(owner.load(),ControlOwner::kForceDescent);
 descent_mode_throws=false;recover_descent();
}
TEST_F(ForceDescentServerTest, ConcurrentRecoveryNeverStopsSubsequentControlOwner){
 sensor_force_z=5;descent_servo_on=true;
 const auto result=run_descent();ASSERT_TRUE(result);ASSERT_TRUE(result->recovery_required);
 ASSERT_EQ(owner.load(),ControlOwner::kForceDescent);
 std::atomic<bool> start{false},new_owner_acquired{false};
 std::vector<std::thread> recoverers;
 const auto deadline=std::chrono::steady_clock::now()+2s;
 for(int i=0;i<8;++i)recoverers.emplace_back([&]{
   while(!start.load())std::this_thread::yield();
   while(!new_owner_acquired.load() && std::chrono::steady_clock::now()<deadline){
     descent->request_stop();std::this_thread::yield();
   }
   // Queued/repeated recovery calls must observe the new owner's authority.
   for(int attempt=0;attempt<16;++attempt)descent->request_stop();
 });
 start=true;
 int aborts_after_acquire=-1,offs_after_acquire=-1;
 while(std::chrono::steady_clock::now()<deadline){
   {
     std::lock_guard<std::mutex> lock(mutex);
     if(try_acquire_control(owner,ControlOwner::kNativeMotion)){
       aborts_after_acquire=aborts;offs_after_acquire=descent_servo_off_calls;
       new_owner_acquired=true;break;
     }
   }
   std::this_thread::yield();
 }
 for(auto &thread:recoverers)thread.join();
 ASSERT_TRUE(new_owner_acquired.load());
 EXPECT_GT(aborts_after_acquire,0);EXPECT_GT(offs_after_acquire,0);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);
 EXPECT_EQ(aborts,aborts_after_acquire);EXPECT_EQ(descent_servo_off_calls,offs_after_acquire);
 EXPECT_EQ(descent->request_stop(),-1);
 EXPECT_EQ(aborts,aborts_after_acquire);EXPECT_EQ(descent_servo_off_calls,offs_after_acquire);
 release_control(owner,ControlOwner::kNativeMotion);expect_idle();
}
TEST_F(ForceDescentServerTest, PriorForceSessionFaultRejectsDescentBeforeServoDispatch){
 {
   std::lock_guard<std::mutex> lock(mutex);
   force_server->session()->invalidate("prior force fault");
 }
 const auto result=run_descent();ASSERT_TRUE(result);
 EXPECT_FALSE(result->success);EXPECT_FALSE(result->target_reached);
 EXPECT_NE(result->message.find("POSITION_FORCE_STATE_INVALID"),std::string::npos);
 EXPECT_TRUE(descent_references.empty());EXPECT_EQ(descent_servo_on_calls,0);
 EXPECT_EQ(descent_servo_off_calls,0);EXPECT_EQ(calls,0);expect_idle();
}
