// Production Action server + SDK symbols supplied here; no real SDK linked.
#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include "jaka_driver/native_joint_move_server.hpp"
#include <atomic>
#include <future>
using namespace jaka_driver;
using namespace std::chrono_literals;
namespace {
std::atomic<int> movements{0}, aborts{0}, abort_code{0};
std::atomic<bool> moving{false}, ignore_abort{false}, throw_move{false}, abort_reports_stopped{false};
}
JAKAZuRobot::JAKAZuRobot() {}
JAKAZuRobot::~JAKAZuRobot() {}
errno_t JAKAZuRobot::get_robot_status_simple(RobotStatus_simple *s){*s={};s->powered_on=s->enabled=TRUE;return 0;}
errno_t JAKAZuRobot::get_motion_status(MotionStatus *s){*s={};s->inpos=!moving.load();s->active_queue=moving.load();return 0;}
errno_t JAKAZuRobot::get_program_state(ProgramState *s){*s=PROGRAM_IDLE;return 0;}
errno_t JAKAZuRobot::is_in_drag_mode(BOOL *s){*s=FALSE;return 0;}
errno_t JAKAZuRobot::get_rapidrate(double *s){*s=1;return 0;}
errno_t JAKAZuRobot::get_joint_position(JointValue *s){*s={};return 0;}
errno_t JAKAZuRobot::get_approach_speed_limit(double *v,double *w){*v=100;*w=1;return 0;}
errno_t JAKAZuRobot::joint_move(const JointValue *,MoveMode,BOOL,double,double,double,const OptionalCond*){
 ++movements;if(throw_move)throw std::runtime_error("injected move exception");moving=true;return 0;
}
errno_t JAKAZuRobot::motion_abort(){++aborts;if(abort_reports_stopped || (!ignore_abort && !abort_code))moving=false;return abort_code;}
// Other helper branches are linked but never used by the PTP server.
errno_t JAKAZuRobot::servo_move_enable(BOOL){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::drag_mode_enable(BOOL){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::enable_tool_drive(int){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_force_control(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::disable_robot(){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::is_in_servomove(BOOL *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::get_tool_drive_state(int *,int *){ADD_FAILURE();return -1;}
errno_t JAKAZuRobot::get_ft_ctrl_mode(BOOL *){ADD_FAILURE();return -1;}
class JointRecoveryTest:public testing::Test {
protected:
 using A=massage_msgs::action::ExecuteJointMove;
 using R=massage_msgs::srv::RecoverJointMove;
 JAKAZuRobot robot;std::mutex mutex;std::atomic<bool> logged{true};
 std::atomic<ControlOwner> owner{ControlOwner::kIdle};
 std::atomic<uint64_t> sdk_epoch{1};
 rclcpp::Node::SharedPtr node;
 std::unique_ptr<NativeJointMoveServer> server;
 rclcpp_action::Client<A>::SharedPtr client;
 rclcpp::Client<R>::SharedPtr recovery;
 rclcpp::executors::SingleThreadedExecutor executor;
 void SetUp() override {
  movements=aborts=abort_code=0;moving=ignore_abort=throw_move=abort_reports_stopped=false;
  node=std::make_shared<rclcpp::Node>("joint_recovery_test");
  server=std::make_unique<NativeJointMoveServer>(node,robot,logged,owner,mutex,"/test_joint",[this]{return sdk_epoch.load();});
  client=rclcpp_action::create_client<A>(node,"/test_joint");
  recovery=node->create_client<R>("/test_joint/recover_stop");executor.add_node(node);
  ASSERT_TRUE(client->wait_for_action_server(1s));ASSERT_TRUE(recovery->wait_for_service(1s));
  jaka::test::require_graph(node,{"joint_recovery_test"},{{"/test_joint/_action/send_goal","joint_recovery_test"},{"/test_joint/recover_stop","joint_recovery_test"}});
 }
 void TearDown() override {ignore_abort=false;abort_code=0;executor.remove_node(node);server.reset();node.reset();}
 A::Goal goal(){A::Goal g;g.request_id="recovery";g.target_positions.assign(6,0);g.speed=.1;g.acceleration=.1;g.endpoint_tolerance=.001;g.timeout=5;return g;}
 template<class F> bool ready(F &f,double seconds=4){return executor.spin_until_future_complete(f,std::chrono::duration<double>(seconds))==rclcpp::FutureReturnCode::SUCCESS;}
 rclcpp_action::ClientGoalHandle<A>::SharedPtr send(){auto f=client->async_send_goal(goal());if(!ready(f))return {};return f.get();}
 R::Response::SharedPtr query(const std::string &uuid,bool read=true,const std::string &epoch="") {
  auto r=std::make_shared<R::Request>();r->query_only=read;r->goal_uuid=uuid;r->server_epoch=epoch;
  auto f=recovery->async_send_request(r);if(!ready(f))return {};return f.get();
 }
};
TEST_F(JointRecoveryTest,F12_F13_F14_CancelAcceptedIsNotStopAndOriginalGoalRecovers) {
 ignore_abort=true;auto h=send();ASSERT_TRUE(h);auto result=client->async_get_result(h);
 // Wait on actual SDK submission; cancellation receipt alone is insufficient.
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(!movements && std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(1ms);
 ASSERT_EQ(movements,1);auto cancel=client->async_cancel_goal(h);ASSERT_TRUE(ready(cancel));
 EXPECT_EQ(cancel.get()->return_code,0);EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);
 EXPECT_EQ(result.wait_for(0ms),std::future_status::timeout);
 ASSERT_TRUE(ready(result));EXPECT_FALSE(result.get().result->stop_confirmed);
 EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);EXPECT_FALSE(send());
 const auto uuid=rclcpp_action::to_string(h->get_goal_id());auto state=query(uuid);ASSERT_TRUE(state);ASSERT_TRUE(state->success);
 // The worker exit may follow result publication by a few instructions.
 const auto exit_deadline=std::chrono::steady_clock::now()+1s;
 while(state->worker_active && std::chrono::steady_clock::now()<exit_deadline)state=query(uuid);
 ASSERT_FALSE(state->worker_active);ignore_abort=false;
 auto restored=query(uuid,false,state->server_epoch);ASSERT_TRUE(restored);EXPECT_TRUE(restored->success)<<restored->message;
 EXPECT_TRUE(restored->owner_released);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
 const int old_aborts=aborts.load();auto repeat=query(uuid,false,state->server_epoch);ASSERT_TRUE(repeat);EXPECT_TRUE(repeat->success);
 EXPECT_EQ(aborts,old_aborts);EXPECT_EQ(movements,1);
}
TEST_F(JointRecoveryTest,F09_F10_F15_IdentityAndLateRecoveryCannotReleaseNewGoal) {
 throw_move=true;auto first=send();ASSERT_TRUE(first);auto done=client->async_get_result(first);ASSERT_TRUE(ready(done));
 const auto old_uuid=rclcpp_action::to_string(first->get_goal_id());auto state=query(old_uuid);ASSERT_TRUE(state);
 auto wrong=query(old_uuid,false,"different-session");ASSERT_TRUE(wrong);EXPECT_FALSE(wrong->success);EXPECT_EQ(aborts,0);
 auto other=query("different-goal",false,state->server_epoch);ASSERT_TRUE(other);EXPECT_FALSE(other->success);EXPECT_EQ(aborts,0);
 auto ok=query(old_uuid,false,state->server_epoch);ASSERT_TRUE(ok);ASSERT_TRUE(ok->success)<<ok->message;
 throw_move=false;auto second=send();ASSERT_TRUE(second);const int before=aborts;
 auto late=query(old_uuid,false,state->server_epoch);ASSERT_TRUE(late);EXPECT_TRUE(late->success);
 EXPECT_EQ(late->goal_uuid,old_uuid);EXPECT_FALSE(late->worker_active);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);EXPECT_EQ(aborts,before);
 auto done2=client->async_get_result(second);auto cancel=client->async_cancel_goal(second);ASSERT_TRUE(ready(cancel));ASSERT_TRUE(ready(done2));
 EXPECT_TRUE(done2.get().result->stop_confirmed);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
TEST_F(JointRecoveryTest,F02_AbortErrorCannotBeHiddenByStoppedFields) {
 auto h=send();ASSERT_TRUE(h);auto result=client->async_get_result(h);
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(!movements && std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(1ms);
 abort_code=-3;abort_reports_stopped=true;
 auto cancel=client->async_cancel_goal(h);ASSERT_TRUE(ready(cancel));ASSERT_TRUE(ready(result));
 EXPECT_FALSE(result.get().result->stop_confirmed);EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);
 abort_code=0;auto state=query(rclcpp_action::to_string(h->get_goal_id()));ASSERT_TRUE(state);
 auto ok=query(state->goal_uuid,false,state->server_epoch);ASSERT_TRUE(ok);EXPECT_TRUE(ok->success);
}
TEST_F(JointRecoveryTest,F10_ActualSdkEpochChangeRefusesOldGoalRecovery) {
 throw_move=true;auto h=send();ASSERT_TRUE(h);auto done=client->async_get_result(h);ASSERT_TRUE(ready(done));
 const auto uuid=rclcpp_action::to_string(h->get_goal_id());auto old=query(uuid);ASSERT_TRUE(old);ASSERT_TRUE(old->success);
 ++sdk_epoch;const int before=aborts;
 auto stale=query(uuid,false,old->server_epoch);ASSERT_TRUE(stale);EXPECT_FALSE(stale->success);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);EXPECT_EQ(aborts,before);EXPECT_FALSE(send());
}
TEST_F(JointRecoveryTest,F15_RecoveryRacesWorkerLifecycleWithoutLosingNewResponsibility) {
 auto first=send();ASSERT_TRUE(first);auto result=client->async_get_result(first);
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(!movements && std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(1ms);
 ASSERT_EQ(movements,1);
 const auto uuid=rclcpp_action::to_string(first->get_goal_id());auto active=query(uuid);ASSERT_TRUE(active);
 EXPECT_TRUE(active->worker_active);
 const int before=aborts;
 auto premature=query(uuid,false,active->server_epoch);ASSERT_TRUE(premature);
 EXPECT_FALSE(premature->success);EXPECT_EQ(aborts,before);EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);
 moving=false;ASSERT_TRUE(ready(result));EXPECT_TRUE(result.get().result->stop_confirmed);
 // The Action result can precede worker exit. The next accepted callback must
 // join that worker, while late requests remain bound to the first Goal.
 auto next=send();ASSERT_TRUE(next);auto next_result=client->async_get_result(next);
 auto old=query(uuid,false,active->server_epoch);ASSERT_TRUE(old);EXPECT_FALSE(old->success);
 EXPECT_EQ(owner.load(),ControlOwner::kNativeMotion);EXPECT_EQ(aborts,before);
 auto canceled=client->async_cancel_goal(next);ASSERT_TRUE(ready(canceled));ASSERT_TRUE(ready(next_result));
 EXPECT_TRUE(next_result.get().result->stop_confirmed);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
TEST_F(JointRecoveryTest,F16_NormalCompletionReleasesOwner) {
 auto h=send();ASSERT_TRUE(h);auto result=client->async_get_result(h);
 const auto deadline=std::chrono::steady_clock::now()+1s;
 while(!movements && std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(1ms);
 moving=false;ASSERT_TRUE(ready(result));EXPECT_TRUE(result.get().result->success);
 EXPECT_TRUE(result.get().result->stop_confirmed);EXPECT_EQ(owner.load(),ControlOwner::kIdle);
}
int main(int argc,char **argv){jaka::test::isolated_domain();testing::InitGoogleTest(&argc,argv);rclcpp::init(argc,argv);const int result=RUN_ALL_TESTS();rclcpp::shutdown();return result;}
