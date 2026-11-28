#include <gtest/gtest.h>
#include "../../../scripts/tests/isolated_ros_domain.hpp"
#include "massage_jaka/force_control_session.hpp"
#include "massage_jaka/force_preparation_service.hpp"
#include "massage_msgs/action/execute_joint_move.hpp"
#include "massage_msgs/action/execute_cartesian_move.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <jsoncpp/json/json.h>
#include <future>
#include <optional>
#include <stdexcept>
using namespace std::chrono_literals;
using namespace massage_jaka;
using namespace massage_motion;
namespace {
// This existing fixture has a local Configure hook, not a native CONFIGURE
// transaction. Its successful local result is not ReplyReceived/SDK readback.
ComplianceOperationResult test_local_configuration(const ComplianceRequest & request) {
  ComplianceOperationResult receipt;
  receipt.result.success = true;
  receipt.result.message = "test-local configure hook: " + request.request_id;
  receipt.evidence.operation = "CONFIGURE";
  receipt.evidence.delivery = CommandDelivery::kNotSent;
  receipt.evidence.outcome = CommandOutcome::kNotAttempted;
  receipt.evidence.reason = "test-local hook; no command or backend observation: " + request.request_id;
  receipt.snapshot.feedback_source = "test-local-unobserved: " + request.request_id;
  receipt.snapshot.mode_valid = false;
  receipt.snapshot.stale = true;
  return receipt;
}
void expect_test_local_configuration(const ComplianceOperationResult & receipt,
  const std::string & request_id)
{
  EXPECT_TRUE(receipt.result.success);
  EXPECT_EQ("test-local configure hook: " + request_id, receipt.result.message);
  EXPECT_EQ("CONFIGURE", receipt.evidence.operation);
  EXPECT_EQ(CommandDelivery::kNotSent, receipt.evidence.delivery);
  EXPECT_EQ(CommandOutcome::kNotAttempted, receipt.evidence.outcome);
  EXPECT_EQ("test-local hook; no command or backend observation: " + request_id,
    receipt.evidence.reason);
  EXPECT_EQ("test-local-unobserved: " + request_id, receipt.snapshot.feedback_source);
  EXPECT_FALSE(receipt.snapshot.mode_valid);
  EXPECT_TRUE(receipt.snapshot.stale);
  EXPECT_TRUE(receipt.snapshot.session_id.empty()); // unavailable owner, not confirmed off
}
struct Fixture {
  enum class ConfigurationReply {Success, Unknown, FailedWithUnknownText};
  ConfigurationReply configuration_reply{ConfigurationReply::Success};
  rclcpp::Node::SharedPtr driver=std::make_shared<rclcpp::Node>("jaka_driver");
  rclcpp::Node::SharedPtr node=std::make_shared<rclcpp::Node>("session_test");
  rclcpp::Node::SharedPtr legal=std::make_shared<rclcpp::Node>("move_group");
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread worker;
  std::atomic_bool publishing{true},no_power_reply{false};
  uint64_t robot_sequence{0};
  std::atomic_int source_age_ms{180};
  std::atomic_int power{0},enable{0},power_calls{0},enable_calls{0},configs{0};
  std::vector<rclcpp::ServiceBase::SharedPtr> services;
  rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr robot;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr tcp;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench,world;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diag;
  rclcpp::TimerBase::SharedPtr timer;
  std::shared_ptr<FeedbackSourceRegistry> sources;
  std::shared_ptr<ForceControlSession> session;
  Fixture() {
    node->declare_parameter<double>("jaka_service_timeout",0.2);
    using S=std_srvs::srv::Trigger;
    for(auto name:{"login","stop_move"})services.push_back(driver->create_service<S>(std::string("/jaka_driver/")+name,
      [](std::shared_ptr<S::Request>,std::shared_ptr<S::Response> r){r->success=true;}));
    services.push_back(driver->create_service<S>("/jaka_driver/power_on",
      [this](rclcpp::Service<S>::SharedPtr service,std::shared_ptr<rmw_request_id_t> h,std::shared_ptr<S::Request>) {
        ++power_calls;if(no_power_reply)return;power=1;S::Response r;r.success=true;service->send_response(*h,r);
      }));
    services.push_back(driver->create_service<S>("/jaka_driver/enable_robot",
      [this](std::shared_ptr<S::Request>,std::shared_ptr<S::Response> r){++enable_calls;enable=1;r->success=true;}));
    using Force=massage_msgs::srv::NativeForceControl;
    services.push_back(driver->create_service<Force>("/jaka_driver/native_force_control",
      [](std::shared_ptr<Force::Request>,std::shared_ptr<Force::Response> r){r->success=true;}));
    using J=massage_msgs::action::ExecuteJointMove::Impl::SendGoalService;
    using C=massage_msgs::action::ExecuteCartesianMove::Impl::SendGoalService;
    services.push_back(driver->create_service<J>("/jaka_driver/execute_joint_move/_action/send_goal",[](std::shared_ptr<J::Request>,std::shared_ptr<J::Response>){}));
    services.push_back(driver->create_service<C>("/jaka_driver/execute_cartesian_move/_action/send_goal",[](std::shared_ptr<C::Request>,std::shared_ptr<C::Response>){}));
    robot=driver->create_publisher<massage_msgs::msg::RobotMsg>(FeedbackSourceRegistry::topics[0],10);
    tcp=driver->create_publisher<geometry_msgs::msg::TwistStamped>(FeedbackSourceRegistry::topics[1],10);
    joints=driver->create_publisher<sensor_msgs::msg::JointState>(FeedbackSourceRegistry::topics[2],10);
    wrench=driver->create_publisher<geometry_msgs::msg::WrenchStamped>(FeedbackSourceRegistry::topics[3],10);
    world=driver->create_publisher<geometry_msgs::msg::WrenchStamped>(FeedbackSourceRegistry::topics[4],rclcpp::SensorDataQoS());
    diag=driver->create_publisher<std_msgs::msg::String>(FeedbackSourceRegistry::topics[5],10);
    timer=driver->create_wall_timer(10ms,[this] {
      if(!publishing)return;
      massage_msgs::msg::RobotMsg r;r.power_state=power;r.servo_state=enable;r.motion_state=0;r.collision_state=0;
      r.host_id=massage_msgs::host_clock::host_id();r.boot_id=massage_msgs::host_clock::boot_id();
      r.reader_instance_id="fixture-reader";r.session_epoch=1;r.feedback_sequence=++robot_sequence;
      r.read_start_monotonic_ns=r.read_end_monotonic_ns=massage_msgs::host_clock::monotonic_ns()-source_age_ms.load()*1000000LL;
      r.safety_valid=true;robot->publish(r);
      geometry_msgs::msg::TwistStamped t;t.header.stamp=driver->now();t.header.frame_id="jaka_user_frame_0";tcp->publish(t);
      sensor_msgs::msg::JointState j;j.header.stamp=driver->now();j.name={"1","2","3","4","5","6"};j.position.resize(6);joints->publish(j);
      geometry_msgs::msg::WrenchStamped w;w.header.stamp=driver->now();w.header.frame_id="Link_06";wrench->publish(w);
      w.header.frame_id="massage_tool_tip_world_aligned";world->publish(w);
      Json::Value d;d["host_id"]=massage_msgs::host_clock::host_id();d["boot_id"]=massage_msgs::host_clock::boot_id();
      d["reader_instance_id"]="fixture-reader";d["session_epoch"]=1;d["valid"]=true;d["controller_code"]=0;d["sdk_read_error"]=0;
      // Ordinary diagnostics can be 180ms old: lifecycle/ForceReady rely on this
      // delivery's independent, fresh serialized RobotMsg safety evidence.
      d["read_monotonic_ns"]=Json::Int64(massage_msgs::host_clock::monotonic_ns()-180000000LL);
      d["motion_state"]=0;d["power_state"]=power.load();d["servo_state"]=enable.load();d["collision_state"]=0;
      std_msgs::msg::String s;s.data=Json::writeString(Json::StreamWriterBuilder{},d);diag->publish(s);
    });
    executor.add_node(driver);executor.add_node(legal);worker=std::thread([this]{executor.spin();});
    sources=std::make_shared<FeedbackSourceRegistry>(node);
    session=std::make_shared<ForceControlSession>(node,sources,[this](const ComplianceRequest & request){
      ++configs;
      auto receipt=test_local_configuration(request);
      if(configuration_reply==ConfigurationReply::Unknown) {
        receipt.result.success=false;
        receipt.result.message="configuration receipt unavailable";
        receipt.evidence.delivery=CommandDelivery::kUnknown;
        receipt.evidence.outcome=CommandOutcome::kUnknown;
        receipt.evidence.recovery_required=true;
      } else if(configuration_reply==ConfigurationReply::FailedWithUnknownText) {
        receipt.result.success=false;
        receipt.result.message="unknown profile field rejected by test-local configuration";
        receipt.evidence.delivery=CommandDelivery::kNotSent;
        receipt.evidence.outcome=CommandOutcome::kRejected;
      }
      return receipt;
    });
  }
  ~Fixture(){session.reset();sources.reset();executor.cancel();worker.join();executor.remove_node(driver);executor.remove_node(legal);}
  ComplianceResult prepare(){ComplianceRequest r;r.request_id="fixture";return session->prepare(r,std::make_shared<ExecutionCancellation>());}
  bool prepare_via_official_service() {
    ForcePreparationService service(node,session,[]{ComplianceRequest r;r.request_id="official-service-fixture";return r;});
    auto caller=std::make_shared<rclcpp::Node>("preparation_client_test");
    auto client=caller->create_client<std_srvs::srv::Trigger>("/massage_task/prepare_force_control");
    if(!client->wait_for_service(1s))return false;
    auto future=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    rclcpp::executors::SingleThreadedExecutor callbacks;callbacks.add_node(caller);
    if(callbacks.spin_until_future_complete(future,7s)!=rclcpp::FutureReturnCode::SUCCESS)return false;
    const auto reply=future.get();
    EXPECT_NE(reply->message.find("ForceReady"),std::string::npos);
    return reply->success;
  }
};
}
TEST(ForceControlSession, StateDrivenPreparationCancelStaleAndUnknownAreNotReplayed) {
  rclcpp::InitOptions init;init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,init);
  {
    Fixture f;
    ASSERT_TRUE(f.prepare_via_official_service());EXPECT_EQ("ForceReady",f.session->state());
    EXPECT_EQ(1,f.power_calls);EXPECT_EQ(1,f.enable_calls);EXPECT_EQ(1,f.configs);
    f.source_age_ms=0;
    auto canceled=std::make_shared<ExecutionCancellation>();canceled->cancel();
    ComplianceRequest r;r.request_id="canceled";
    EXPECT_FALSE(f.session->prepare(r,canceled).success);EXPECT_EQ("Canceled",f.session->state());EXPECT_EQ(1,f.configs);
    f.publishing=false;std::this_thread::sleep_for(225ms);
    EXPECT_FALSE(f.prepare().success);EXPECT_EQ(1,f.configs);EXPECT_EQ(1,f.power_calls);
    f.publishing=true;f.power=0;f.enable=0;f.no_power_reply=true;std::this_thread::sleep_for(100ms);
    EXPECT_FALSE(f.prepare().success);EXPECT_EQ("RecoveryRequired",f.session->state());EXPECT_EQ(2,f.power_calls);
    EXPECT_FALSE(f.prepare().success);EXPECT_EQ(2,f.power_calls);EXPECT_EQ(1,f.configs);
    // A real same-topic second writer is a conflict, unlike the legal MoveGroup node.
    auto duplicate=f.legal->create_publisher<geometry_msgs::msg::WrenchStamped>(FeedbackSourceRegistry::topics[3],10);
    const auto end=std::chrono::steady_clock::now()+2s;
    while(!f.sources->status().fault && std::chrono::steady_clock::now()<end)std::this_thread::sleep_for(20ms);
    EXPECT_TRUE(f.sources->status().fault);
    EXPECT_NE(std::string::npos,f.sources->status().reason.find("DUPLICATE_PUBLISHER"));
  }
  rclcpp::shutdown();
}

// Mutant caught: observing only after ConfigurationFeedback completes, or
// replacing the returned CONFIGURE receipt with the later canceled summary.
TEST(ForceControlSession, ConfigurationReceiptSurvivesPostConfigurationCancellation) {
  rclcpp::InitOptions init;init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,init);
  {
    Fixture f;
    f.source_age_ms = 0;
    auto canceled = std::make_shared<ExecutionCancellation>();
    ComplianceRequest request;request.request_id = "configuration-then-cancel";
    std::optional<ComplianceOperationResult> captured;
    int observer_calls = 0;
    const auto prepared = f.session->prepare(request, canceled,
      [&](const ComplianceOperationResult & receipt) {
        ++observer_calls;
        captured = receipt; // caller-owned values, never a pointer/reference alias
        // Test-only deterministic signal: no controller query/reentry, sleep,
        // extra transport or new deadline. The original post-config wait must
        // see cancellation before it can return ForceReady.
        canceled->cancel();
      });
    EXPECT_FALSE(prepared.success);
    EXPECT_EQ("Canceled", f.session->state());
    EXPECT_EQ(1, f.power_calls);
    EXPECT_EQ(1, f.enable_calls);
    EXPECT_EQ(1, f.configs);
    EXPECT_EQ(1, observer_calls);
    EXPECT_TRUE(captured.has_value());
    if (captured) {
      expect_test_local_configuration(*captured, "configuration-then-cancel");
      EXPECT_NE(prepared.message, captured->result.message);
    }
  }
  rclcpp::shutdown();
}

// Mutant caught: calling the observer with a fabricated/default CONFIGURE
// receipt even though early cancellation prevented configuration altogether.
TEST(ForceControlSession, EarlyCancellationDoesNotObserveConfiguration) {
  rclcpp::InitOptions init;init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,init);
  {
    Fixture f;
    auto canceled = std::make_shared<ExecutionCancellation>();
    canceled->cancel();
    ComplianceRequest request;request.request_id = "early-cancel-no-configuration";
    std::optional<ComplianceOperationResult> captured;
    int observer_calls = 0;
    const auto prepared = f.session->prepare(request, canceled,
      [&](const ComplianceOperationResult & receipt) {
        ++observer_calls;
        captured = receipt;
      });
    EXPECT_FALSE(prepared.success);
    EXPECT_EQ("Canceled", f.session->state());
    EXPECT_EQ(0, f.power_calls);
    EXPECT_EQ(0, f.enable_calls);
    EXPECT_EQ(0, f.configs);
    EXPECT_EQ(0, observer_calls);
    EXPECT_FALSE(captured.has_value()); // unavailable, not an invented NotSent receipt
  }
  rclcpp::shutdown();
}

// Mutants caught: storing/replaying a previous observer, notifying twice, or
// forwarding a stale receipt instead of the current call's returned value.
TEST(ForceControlSession, ConfigurationObserverIsPerCallAndReceiptsRemainValues) {
  rclcpp::InitOptions init;init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,init);
  {
    Fixture f;
    f.source_age_ms = 0;
    std::optional<ComplianceOperationResult> first_receipt, third_receipt;
    int first_calls = 0, third_calls = 0;
    ComplianceRequest first;first.request_id = "first-observed-configuration";
    EXPECT_TRUE(f.session->prepare(first, std::make_shared<ExecutionCancellation>(),
      [&](const ComplianceOperationResult & receipt) {
        ++first_calls;
        first_receipt = receipt;
      }).success);
    EXPECT_EQ(1, first_calls);
    EXPECT_EQ(1, f.configs);
    EXPECT_TRUE(first_receipt.has_value());

    ComplianceRequest second;second.request_id = "second-default-empty-observer";
    // The original two-argument calling form must stay valid and must not invoke
    // the first call's callback. Real fixture deliveries satisfy the same wait.
    EXPECT_TRUE(f.session->prepare(second, std::make_shared<ExecutionCancellation>()).success);
    EXPECT_EQ(1, first_calls);
    EXPECT_EQ(2, f.configs);

    ComplianceRequest third;third.request_id = "third-observed-configuration";
    EXPECT_TRUE(f.session->prepare(third, std::make_shared<ExecutionCancellation>(),
      [&](const ComplianceOperationResult & receipt) {
        ++third_calls;
        third_receipt = receipt;
      }).success);
    EXPECT_EQ("ForceReady", f.session->state());
    EXPECT_EQ(1, first_calls);
    EXPECT_EQ(1, third_calls);
    EXPECT_EQ(3, f.configs);
    EXPECT_EQ(1, f.power_calls);
    EXPECT_EQ(1, f.enable_calls);
    EXPECT_TRUE(third_receipt.has_value());
    if (first_receipt) {
      expect_test_local_configuration(*first_receipt, "first-observed-configuration");
    }
    if (third_receipt) {
      expect_test_local_configuration(*third_receipt, "third-observed-configuration");
    }
    if (first_receipt && third_receipt) {
      EXPECT_NE(first_receipt->result.message, third_receipt->result.message);
      EXPECT_NE(first_receipt->evidence.reason, third_receipt->evidence.reason);
      EXPECT_NE(first_receipt->snapshot.feedback_source, third_receipt->snapshot.feedback_source);
    }
  }
  rclcpp::shutdown();
}

TEST(ForceControlSession, UnknownConfigurationUsesTypedEvidenceAndIsNotReplayed) {
  rclcpp::InitOptions init;init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,init);
  {
    Fixture f;
    f.source_age_ms=0;
    f.configuration_reply=Fixture::ConfigurationReply::Unknown;
    std::optional<ComplianceOperationResult> captured;
    ComplianceRequest request;request.request_id="typed-configuration-uncertainty";
    const auto result=f.session->prepare(request,std::make_shared<ExecutionCancellation>(),
      [&](const ComplianceOperationResult &receipt){captured=receipt;});
    EXPECT_FALSE(result.success);
    EXPECT_EQ("RecoveryRequired",f.session->state());
    EXPECT_TRUE(captured.has_value());
    if(captured) {
      EXPECT_EQ(CommandDelivery::kUnknown,captured->evidence.delivery);
      EXPECT_EQ("configuration receipt unavailable",captured->result.message);
    }
    EXPECT_EQ(1,f.configs);
    f.configuration_reply=Fixture::ConfigurationReply::Success;
    EXPECT_FALSE(f.prepare().success);
    EXPECT_EQ(1,f.configs);
    EXPECT_EQ(1,f.power_calls);
    EXPECT_EQ(1,f.enable_calls);
  }
  rclcpp::shutdown();
}

TEST(ForceControlSession, RejectedConfigurationTextDoesNotInventUnknownOutcome) {
  rclcpp::InitOptions init;init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0,nullptr,init);
  {
    Fixture f;
    f.source_age_ms=0;
    f.configuration_reply=Fixture::ConfigurationReply::FailedWithUnknownText;
    EXPECT_FALSE(f.prepare().success);
    EXPECT_EQ("Fault",f.session->state());
    EXPECT_EQ(1,f.configs);
    f.configuration_reply=Fixture::ConfigurationReply::Success;
    EXPECT_TRUE(f.prepare().success);
    EXPECT_EQ("ForceReady",f.session->state());
    EXPECT_EQ(2,f.configs);
    EXPECT_EQ(1,f.power_calls);
    EXPECT_EQ(1,f.enable_calls);
  }
  rclcpp::shutdown();
}

TEST(ForceControlSession, ThrowingObserverDoesNotMakeUnknownConfigurationReplayable) {
  rclcpp::InitOptions init;
  init.set_domain_id(jaka::test::isolated_domain());
  rclcpp::init(0, nullptr, init);
  {
    Fixture f;
    f.source_age_ms = 0;
    f.configuration_reply = Fixture::ConfigurationReply::Unknown;
    ComplianceRequest request;
    request.request_id = "unknown-configuration-before-observer-exception";
    int observer_calls = 0;
    const ForceControlSession::ConfigurationObserver observer =
      [&](const ComplianceOperationResult & receipt) {
        ++observer_calls;
        EXPECT_EQ(CommandDelivery::kUnknown, receipt.evidence.delivery);
        EXPECT_EQ(CommandOutcome::kUnknown, receipt.evidence.outcome);
        throw std::runtime_error("test observer failed while recording receipt");
      };
    EXPECT_THROW(
      f.session->prepare(request, std::make_shared<ExecutionCancellation>(), observer),
      std::runtime_error);
    EXPECT_EQ(1, observer_calls);
    EXPECT_EQ(1, f.configs);
    // Recording failure must not erase the command's already known uncertainty.
    f.configuration_reply = Fixture::ConfigurationReply::Success;
    const auto next = f.prepare();
    EXPECT_FALSE(next.success);
    EXPECT_EQ("RecoveryRequired", f.session->state());
    EXPECT_EQ(1, f.configs);
    EXPECT_EQ(1, f.power_calls);
    EXPECT_EQ(1, f.enable_calls);
    EXPECT_EQ(1, observer_calls);
  }
  rclcpp::shutdown();
}
