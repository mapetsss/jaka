// Real action transport/server/runner; all observations and motion are synthetic.
#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "../../../scripts/tests/isolated_ros_graph.hpp"
#include "force_approach_ros_test_support.hpp"
#include "massage_task/force_approach_ros.hpp"
#include <condition_variable>
#include <future>
#include <mutex>

namespace {
using namespace std::chrono_literals;
using massage_task::ForceApproachActionServer;
using Action = ForceApproachActionServer::Action;
using Recovery = ForceApproachActionServer::Recovery;

class ForceApproachRosTest : public ::testing::Test {
protected:
 static void SetUpTestSuite() {
  rclcpp::InitOptions options; options.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,options);
 }
 static void TearDownTestSuite() {rclcpp::shutdown();}
 void SetUp() override {
  node=std::make_shared<rclcpp::Node>("force_approach_action_fixture");
  rig.contact_offset_mm=2;
  runner=std::make_shared<massage_task::ForceApproachRunner>(rig.config,rig.flow,rig.base.planner,
    rig.contact,[this]{return rig.observe();});
  server=std::make_unique<ForceApproachActionServer>(node,runner);
  approach=rclcpp_action::create_client<Action>(node,"/massage_task/approach_until_force");
  recovery=rclcpp_action::create_client<Recovery>(node,"/massage_task/recover_force_approach");
  executor.add_node(node); worker=std::thread([this]{executor.spin();});
  ASSERT_TRUE(approach->wait_for_action_server(2s));
  ASSERT_TRUE(recovery->wait_for_action_server(2s));
  jaka::test::require_graph(node,{"force_approach_action_fixture"},
   {{"/massage_task/approach_until_force/_action/send_goal","force_approach_action_fixture"},
    {"/massage_task/recover_force_approach/_action/send_goal","force_approach_action_fixture"}});
 }
 void TearDown() override {
  rig.wait_for_cancel=false; runner->cancel(); server.reset();
  executor.cancel(); if(worker.joinable())worker.join();
  executor.remove_node(node); approach.reset(); recovery.reset(); runner.reset();node.reset();
 }
 Action::Goal goal(uint64_t revision=1) {
  const auto&r=rig.request;Action::Goal g;
  g.task_id=r.task_id;g.revision=revision;g.motion_frame=r.motion_frame;
  g.z_direction=r.z_direction;g.target_force_n=r.target_force_n;g.speed_mm_s=r.speed_mm_s;
  g.maximum_distance_mm=r.maximum_distance_mm;g.timeout_s=r.timeout_s;
  g.force_sign=r.force_sign;g.tolerance_n=r.tolerance_n;g.stable_duration_s=r.stable_duration_s;
  return g;
 }
 template<class Future> auto get(Future future) {
  if(future.wait_for(3s)!=std::future_status::ready)throw std::runtime_error("action future timeout");
  return future.get();
 }
 auto send(uint64_t revision=1) {
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.feedback_callback=[this](auto,const auto feedback){
   std::lock_guard<std::mutex> guard(mutex);feedbacks.push_back(*feedback);};
  return get(approach->async_send_goal(goal(revision),options));
 }
 auto recover(std::string task,uint64_t revision,std::string id) {
  Recovery::Goal g;g.task_id=std::move(task);g.revision=revision;g.recovery_id=std::move(id);
  rclcpp_action::Client<Recovery>::SendGoalOptions options;
  options.feedback_callback=[this](auto,const auto feedback){
   std::lock_guard<std::mutex> guard(mutex);recovery_feedbacks.push_back(*feedback);};
  return get(recovery->async_send_goal(g,options));
 }
 void wait_entered() {
  const auto until=std::chrono::steady_clock::now()+2s;
  while(!rig.entered&&std::chrono::steady_clock::now()<until)std::this_thread::sleep_for(1ms);
  ASSERT_TRUE(rig.entered);
 }
 void expect_recovered(const rclcpp_action::ClientGoalHandle<Recovery>::SharedPtr& handle) {
  ASSERT_TRUE(handle);const auto value=get(recovery->async_get_result(handle));
  EXPECT_EQ(value.code,rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(value.result);EXPECT_TRUE(value.result->success)<<value.result->message;
  EXPECT_TRUE(value.result->stop_confirmed);EXPECT_TRUE(value.result->unloaded);
  EXPECT_TRUE(value.result->separated);EXPECT_FALSE(value.result->blocked);
  EXPECT_TRUE(value.result->actual_pose_valid);
  EXPECT_NEAR(value.result->actual_pose.pose.position.z,0,1e-9);
  EXPECT_FALSE(runner->pending_contact());EXPECT_FALSE(rig.flow->blocked());
  std::lock_guard<std::mutex> guard(mutex);ASSERT_FALSE(recovery_feedbacks.empty());
  EXPECT_FALSE(recovery_feedbacks.back().stage.empty());
 }
 approach_ros_test::Rig rig;
 rclcpp::Node::SharedPtr node;
 std::shared_ptr<massage_task::ForceApproachRunner> runner;
 std::unique_ptr<ForceApproachActionServer> server;
 rclcpp_action::Client<Action>::SharedPtr approach;
 rclcpp_action::Client<Recovery>::SharedPtr recovery;
 rclcpp::executors::SingleThreadedExecutor executor;std::thread worker;
 std::mutex mutex;std::vector<Action::Feedback> feedbacks;
 std::vector<Recovery::Feedback> recovery_feedbacks;
};

TEST_F(ForceApproachRosTest, PublicActionsReportMeasuredContactAndRequireOriginalRecoveryIdentity) {
 auto handle=send();ASSERT_TRUE(handle);
 const auto value=get(approach->async_get_result(handle));
 EXPECT_EQ(value.code,rclcpp_action::ResultCode::SUCCEEDED);ASSERT_TRUE(value.result);
 EXPECT_TRUE(value.result->success)<<value.result->message;
 EXPECT_TRUE(value.result->stop_confirmed);EXPECT_TRUE(value.result->target_reached);
 EXPECT_TRUE(value.result->contact_possible);EXPECT_TRUE(value.result->recovery_required);
 EXPECT_TRUE(value.result->actual_pose_valid);EXPECT_NEAR(value.result->actual_pose.pose.position.z,-.002,1e-9);
 {std::lock_guard<std::mutex> guard(mutex);ASSERT_FALSE(feedbacks.empty());
  EXPECT_EQ(feedbacks.back().stage,"force_reached_stopping");
  EXPECT_NEAR(feedbacks.back().projected_force_n,1.1,1e-9);EXPECT_NEAR(feedbacks.back().travel_mm,2,1e-9);}
 ASSERT_TRUE(runner->pending_contact());EXPECT_TRUE(rig.flow->blocked());
 EXPECT_FALSE(recover("other",1,"wrong-task"));
 EXPECT_FALSE(recover(rig.request.task_id,2,"wrong-revision"));
 auto blocked=send(2);ASSERT_TRUE(blocked);
 auto blocked_result=get(approach->async_get_result(blocked));
 EXPECT_EQ(blocked_result.code,rclcpp_action::ResultCode::ABORTED);EXPECT_FALSE(blocked_result.result->success);
 ASSERT_TRUE(runner->pending_contact());EXPECT_EQ(runner->pending_contact()->revision,1U);
 EXPECT_EQ(rig.executions,1);
 rig.release_mode=true;expect_recovered(recover(rig.request.task_id,1,"original-contact-release"));
 EXPECT_EQ(rig.executions,2);
 EXPECT_FALSE(send(2)); // Revision replay remains rejected after recovery.
}

TEST_F(ForceApproachRosTest, CancelApproachReportsCanceledAndRetainsOriginalResponsibility) {
 rig.wait_for_cancel=true;auto handle=send();ASSERT_TRUE(handle);wait_entered();
 const auto canceled=get(approach->async_cancel_goal(handle));
 ASSERT_EQ(canceled->goals_canceling.size(),1U);
 const auto value=get(approach->async_get_result(handle));
 EXPECT_EQ(value.code,rclcpp_action::ResultCode::CANCELED);ASSERT_TRUE(value.result);
 EXPECT_FALSE(value.result->success);EXPECT_FALSE(value.result->target_reached);
 EXPECT_TRUE(value.result->stop_confirmed);EXPECT_TRUE(value.result->contact_possible);
 EXPECT_TRUE(value.result->recovery_required);ASSERT_TRUE(runner->pending_contact());
 EXPECT_EQ(runner->pending_contact()->task_id,rig.request.task_id);
 EXPECT_EQ(runner->pending_contact()->revision,1U);EXPECT_TRUE(rig.flow->blocked());
 EXPECT_FALSE(recover(rig.request.task_id,2,"wrong-cancel-identity"));
 rig.wait_for_cancel=false;rig.release_mode=true;
 expect_recovered(recover(rig.request.task_id,1,"release-canceled-approach"));
 EXPECT_EQ(rig.executions,2);
}

TEST_F(ForceApproachRosTest, CancelRecoveryKeepsDebtUntilFreshExplicitRecoveryCommand) {
 auto handle=send();ASSERT_TRUE(handle);
 ASSERT_TRUE(get(approach->async_get_result(handle)).result->success);
 rig.release_mode=true;rig.wait_for_cancel=true;rig.entered=false;
 auto release=recover(rig.request.task_id,1,"cancel-release");ASSERT_TRUE(release);wait_entered();
 ASSERT_EQ(get(recovery->async_cancel_goal(release))->goals_canceling.size(),1U);
 const auto value=get(recovery->async_get_result(release));
 EXPECT_EQ(value.code,rclcpp_action::ResultCode::CANCELED);ASSERT_TRUE(value.result);
 EXPECT_FALSE(value.result->success);EXPECT_TRUE(value.result->blocked);
 ASSERT_TRUE(runner->pending_contact());EXPECT_EQ(runner->pending_contact()->revision,1U);
 EXPECT_TRUE(rig.flow->blocked());
 rig.wait_for_cancel=false;rig.force=0;
 expect_recovered(recover(rig.request.task_id,1,"fresh-release-confirmation"));
 EXPECT_EQ(rig.executions,2); // Prior real reverse-stop receipt is reused, motion is not replayed.
}
} // namespace
