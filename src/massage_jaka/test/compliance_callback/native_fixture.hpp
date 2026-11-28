#pragma once
#include "production_hooks.hpp"
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "scripts/tests/isolated_ros_graph.hpp"
#include <jsoncpp/json/json.h>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <optional>
#include <stdexcept>
#include <chrono>
#include <type_traits>
#include <utility>

extern "C" int a2_owned_dso_allocate_and_lock(unsigned) noexcept;
namespace a2_callback {
using namespace std::chrono_literals;
using Native=massage_jaka::JakaNativeForceController;
using Service=Native::Service;
using Clock=std::chrono::steady_clock;
inline void require(bool value,const char*message){if(!value)throw std::runtime_error(message);}
// The same source fixture is compiled against frozen old and atomic APIs.
// Only the old branch may read its explicitly non-atomic evidence sidechannel.
template<class T,class=void> struct NativeAtomicReceipt : std::false_type {};
template<class T> struct NativeAtomicReceipt<T,std::void_t<decltype(std::declval<T>().result),
  decltype(std::declval<T>().evidence),decltype(std::declval<T>().snapshot)>> : std::true_type {};
template<class T> const auto & native_result(const T & value) {
  if constexpr(NativeAtomicReceipt<T>::value)return value.result;
  else return value;
}
template<class Controller,class T> auto native_evidence(Controller & client,const T & value) {
  if constexpr(NativeAtomicReceipt<T>::value)return value.evidence;
  else return client.last_operation_evidence(); // frozen baseline only
}
template<class Controller,class T> void baseline_evidence_probe(Controller & client,const T &) {
  if constexpr(!NativeAtomicReceipt<T>::value)(void)client.last_operation_evidence();
}
struct TransportRecord {
  rmw_request_id_t identity{};
  Service::Request request;
  bool reply_sent{},transport_torn_down{};
};
// Fake transport, not an alternate controller. No copied production decision algorithm.
class NativeFixture {
  Context context_;
  rclcpp::Node::SharedPtr backend_,adapter_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(),3};
  std::thread spin_;
  rclcpp::Service<Service>::SharedPtr service_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr tcp_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::array<TransportRecord,2048> transport_{};
  std::size_t received_{};
  bool overflow_{},enabled_{},release_{},hold_old_{},hold_after_{},hold_start_{};
  bool client_destroyed_{},fake_joined_{},service_destroyed_{},nodes_destroyed_{};
  bool teardown_done_{},stop_cleanup_threw_{};
  std::string owner_;
  std::uint64_t batch_{};
  bool poison_{};
  std::atomic<std::uint64_t> fake_probes_{0},fake_probe_errors_{0};
  struct Held {std::size_t index;Service::Response response;Clock::time_point at;};
  std::optional<Held> old_,after_,start_;
  void fake_probe(){
    if(poison_){const auto result=a2_owned_dso_allocate_and_lock(5);
      fake_probes_.fetch_add(1,std::memory_order_relaxed);
      if(result)fake_probe_errors_.fetch_add(1,std::memory_order_relaxed);}
  }
  Service::Response response(){
    Service::Response r;r.success=r.mode_valid=true;r.force_control_enabled=enabled_;
    r.session_id=owner_;r.release_active=release_;r.stop_confirmed=!enabled_;
    r.configuration_restored=r.unloaded=r.separated=!enabled_;
    r.sampled_at_unix_ns=massage_msgs::host_clock::unix_ns();
    r.response_send_unix_ns=r.sampled_at_unix_ns;
    r.response_send_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
    auto &b=r.read_batch;b.host_id=massage_msgs::host_clock::host_id();
    b.boot_id=massage_msgs::host_clock::boot_id();b.reader_instance_id="service-fixture";
    b.feedback_source="state_sdk";b.session_id=owner_;b.batch_id=++batch_;
    b.valid=b.mode_valid=b.joints_valid=true;b.force_enabled=enabled_;
    b.start_monotonic_ns=massage_msgs::host_clock::monotonic_ns();b.end_monotonic_ns=b.start_monotonic_ns;
    b.start_unix_ns=r.sampled_at_unix_ns;b.end_unix_ns=b.start_unix_ns;
    b.joint_position_rad.fill(0);b.tcp_raw_mm_rad={0,0,10,0,0,0};
    r.world_wrench={0,0,1,0,0,0};r.tcp_position_mm={0,0,10};return r;
  }
  void reply(Held &held){
    auto &row=transport_[held.index];
    service_->send_response(row.identity,held.response);row.reply_sent=true;
  }
public:
  std::shared_ptr<Native> client;
  NativeFixture(Context context,bool poison=false,bool unknown_start=false)
  :context_(context),hold_start_(unknown_start),poison_(poison){
    backend_=std::make_shared<rclcpp::Node>("a2_callback_backend");
    adapter_=std::make_shared<rclcpp::Node>("a2_callback_adapter");
    service_=backend_->create_service<Service>("/test_force",
      [this](rclcpp::Service<Service>::SharedPtr,std::shared_ptr<rmw_request_id_t> id,Service::Request::SharedPtr q){
        fake_probe();std::lock_guard<std::mutex> lock(mutex_);
        if(received_==transport_.size()){overflow_=true;return;}
        const auto index=received_++;auto &row=transport_[index];row.identity=*id;row.request=*q;
        if(q->command==Service::Request::START||q->command==Service::Request::COMMISSION){enabled_=true;owner_=q->session_id;}
        if(q->command==Service::Request::STOP){enabled_=false;owner_.clear();release_=false;}
        if(q->command==Service::Request::BEGIN_RELEASE){enabled_=false;release_=true;}
        if(q->command==Service::Request::COMPLETE_RELEASE){enabled_=release_=false;owner_.clear();}
        Held value{index,response(),Clock::now()};
        if(q->command==Service::Request::START&&hold_start_){start_=value;changed_.notify_all();return;}
        if(q->command==Service::Request::STATE&&hold_old_){hold_old_=false;old_=value;changed_.notify_all();return;}
        if(q->command==Service::Request::STATE&&hold_after_){hold_after_=false;after_=value;changed_.notify_all();return;}
        reply(value);changed_.notify_all();
      });
    wrench_=backend_->create_publisher<geometry_msgs::msg::WrenchStamped>("/test_wrench",10);
    joints_=backend_->create_publisher<sensor_msgs::msg::JointState>("/test_joints",10);
    tcp_=backend_->create_publisher<geometry_msgs::msg::TwistStamped>("/jaka_driver/tool_position",1);
    timer_=backend_->create_wall_timer(10ms,[this]{
      fake_probe();const auto stamp=backend_->now();
      geometry_msgs::msg::WrenchStamped w;w.header.stamp=stamp;w.header.frame_id="world";w.wrench.force.z=1;
      sensor_msgs::msg::JointState j;j.header.stamp=stamp;j.name={"joint_1"};j.position={0};
      geometry_msgs::msg::TwistStamped t;t.header.stamp=stamp;t.header.frame_id="jaka_user_frame_0";t.twist.linear.z=10;
      wrench_->publish(w);joints_->publish(j);tcp_->publish(t);changed_.notify_all();
    });
    jaka::test::require_graph(backend_,{"a2_callback_backend","a2_callback_adapter"},
      {{"/test_force","a2_callback_backend"}},{{"/test_wrench","a2_callback_backend"},
      {"/test_joints","a2_callback_backend"},{"/jaka_driver/tool_position","a2_callback_backend"}});
    massage_jaka::JakaNativeForceConfig config;
    config.service="/test_force";config.wrench_topic="/test_wrench";config.wrench_frame="world";
    config.joint_topic="/test_joints";config.damping[2]=10;config.compliance_speed_mm_s=1;
    config.approach_speed_mm_s=2;config.angular_speed_rad_s=.1;
    config.service_timeout=.15;config.feedback_timeout=.1; // original software fixture; state wait default200ms
    try{ConstructionScope construction(context_);client=std::make_shared<Native>(adapter_,config);}
    catch(...){forget_failed_construction(context_);throw;}
    executor_.add_node(backend_);executor_.add_node(adapter_);spin_=std::thread([this]{executor_.spin();});
  }
  ~NativeFixture(){teardown();}
  static massage_motion::ComplianceRequest request(){
    massage_motion::ComplianceRequest r;r.request_id="force_client";r.enabled_axes[2]=true;r.target_wrench[2]=-1;
    r.max_absolute_wrench={5,5,5,1,1,1};r.max_joint_displacement=.2;r.max_linear_displacement=.01;r.timeout=3;return r;
  }
  bool ready(){
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock,2s,[this]{return !client->feedback().stale;});
  }
  bool wait_unknown_state_entry(Json::Value &facts){
    const auto &entries=context_.recorder->entries[static_cast<std::size_t>(Site::StateResponse)];
    const auto &timers=context_.recorder->entries[static_cast<std::size_t>(Site::Timer)];
    std::unique_lock<std::mutex> lock(mutex_);
    facts["STATE_response_entries_before"]=Json::UInt64(entries.load(std::memory_order_acquire));
    facts["timer_entries_before"]=Json::UInt64(timers.load(std::memory_order_acquire));
    const bool observed=changed_.wait_for(lock,1s,[&]{return entries.load(std::memory_order_acquire)>0;});
    facts["STATE_response_entries_after"]=Json::UInt64(entries.load(std::memory_order_acquire));
    facts["timer_entries_after"]=Json::UInt64(timers.load(std::memory_order_acquire));
    facts["entry_observed"]=observed;
    facts["evidence_boundary"]="natural callback entry coverage; completion remains joined-teardown evidence";
    std::uint64_t states=0,replied=0,commands=0;
    facts["STATE_requests"]=Json::Value(Json::arrayValue);
    for(std::size_t i=0;i<received_;++i){const auto &row=transport_[i];
      if(row.request.command==Service::Request::STATE){
        ++states;if(row.reply_sent)++replied;
        Json::Value identity;identity["sequence"]=Json::Int64(row.identity.sequence_number);
        for(const auto byte:row.identity.writer_guid)identity["writer_guid"].append(int(byte));
        identity["reply_send_response_called"]=row.reply_sent;
        facts["STATE_requests"].append(identity);
      }else ++commands;
    }
    facts["STATE_requests_received"]=Json::UInt64(states);
    facts["STATE_replies_sent"]=Json::UInt64(replied);
    facts["command_requests_received"]=Json::UInt64(commands);
    return observed;
  }
  bool wait_pause_completion(Site site,std::uint64_t &receipt){
    require(site==Site::Timer||site==Site::Tcp,"Pause completion requires Timer or TCP");
    const auto &completed=site==Site::Timer?context_.recorder->pause_timer_completed_record:
      context_.recorder->pause_tcp_completed_record;
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock,1s,[&]{receipt=completed.load(std::memory_order_acquire);return receipt!=0;});
  }
  void exercise(Json::Value &facts,bool unknown){
    require(ready(),"original native2s feedback precondition");
    if(unknown){
      const bool state_entry=wait_unknown_state_entry(facts["natural_STATE_entry_precondition"]);
      require(state_entry,"Unknown natural STATE callback entry precondition");
    }
    const auto configured=client->configure(request());facts["configure_success"]=native_result(configured).success;
    require(native_result(configured).success,"configure positive control");
    // Existing configure ends Stopped; start requires Idle. Use the real API,
    // not a private flag or a different production state transition.
    require(native_result(client->reset_with_result()).success,"reset after configure positive control");
    const auto started=client->start(request());facts["start_success"]=native_result(started).success;
    if(unknown){
      require(!native_result(started).success,"withheld START reply reported success");
      const auto evidence=native_evidence(*client,started);
      facts["original_delivery"]=static_cast<int>(evidence.delivery);
      facts["original_outcome"]=static_cast<int>(evidence.outcome);
      facts["teardown_semantics"]="transport teardown never asserts original UNKNOWN delivery/outcome succeeded";
      require(evidence.delivery==massage_motion::CommandDelivery::kUnknown&&
        evidence.outcome==massage_motion::CommandOutcome::kUnknown,"unknown START delivery/outcome evidence overwritten");
      return; // original pending identity is explicitly closed only by later transport teardown
    }
    require(native_result(started).success,"START positive control");
    {std::lock_guard<std::mutex> lock(mutex_);hold_old_=true;}
    {std::unique_lock<std::mutex> lock(mutex_);require(changed_.wait_for(lock,1s,[this]{return bool(old_);}),"old STATE original1s capture");}
    require(native_result(client->begin_release()).success,"BEGIN_RELEASE positive control");
    {std::lock_guard<std::mutex> lock(mutex_);
      require(Clock::now()-old_->at<=80ms,"old STATE original80ms release budget");hold_after_=true;reply(*old_);}
    {std::unique_lock<std::mutex> lock(mutex_);require(changed_.wait_for(lock,1s,[this]{return bool(after_);}),"post-old actual service progress");}
    for(unsigned i=0;i<65;++i){
      const auto f=client->feedback();require(!f.force_enabled&&f.release_active&&f.session_id=="force_client","old-generation mode rollback");
      std::this_thread::sleep_for(1ms); // unchanged original fixed65 observations, not a performance sample
    }
    {std::lock_guard<std::mutex> lock(mutex_);reply(*after_);}
    require(native_result(client->complete_release()).success,"COMPLETE_RELEASE positive control");
    (void)client->stop();(void)client->reset();(void)client->reset_with_result();
    (void)client->status();(void)client->session_id();baseline_evidence_probe(*client,started);
    client->wait_for_feedback(0,.1); // existing maximum-wait override; mismatching read immediately satisfies original predicate
    const auto invalid_commission=client->commission(request());
    facts["non_strict_commission_rejected"]=!native_result(invalid_commission).success;
    facts["old_generation_observations"]=65;
  }
  void teardown() noexcept {
    if(teardown_done_)return;
    if(client){try{(void)client->stop();}catch(...){stop_cleanup_threw_=true;}
      const void *address=client.get();client.reset();client_destroyed_=true;forget_object(address);}
    // Native's actual destructor canceled its20ms timer and joined BOTH original workers first.
    if(timer_)timer_->cancel();executor_.cancel();if(spin_.joinable())spin_.join();fake_joined_=true;
    service_.reset();service_destroyed_=!service_;
    timer_.reset();wrench_.reset();joints_.reset();tcp_.reset();
    try{if(backend_)executor_.remove_node(backend_);if(adapter_)executor_.remove_node(adapter_);}
    catch(...){stop_cleanup_threw_=true;}
    backend_.reset();adapter_.reset();nodes_destroyed_=!backend_&&!adapter_;
    // Teardown is a transport terminal, NOT a claim that late replies were consumed or UNKNOWN succeeded.
    for(std::size_t i=0;i<received_;++i)transport_[i].transport_torn_down=true;
    teardown_done_=true;
  }
  bool external_closed() const noexcept {
    if(!teardown_done_||!client_destroyed_||!fake_joined_||!service_destroyed_||!nodes_destroyed_||overflow_)return false;
    if(context_.recorder->workers_entered.load(std::memory_order_acquire)!=2||context_.recorder->workers_exited.load(std::memory_order_acquire)!=2)return false;
    for(std::size_t i=0;i<received_;++i)if(!transport_[i].transport_torn_down)return false;
    return received_!=0;
  }
  Json::Value transport_json() const {
    require(teardown_done_,"transport JSON before joined teardown");Json::Value out;
    out["closure_basis"]="actual controller destructor/two worker exits, fake executor join, service/node teardown; not reply consumption";
    out["client_destroyed"]=client_destroyed_;out["fake_executor_joined"]=fake_joined_;
    out["service_destroyed"]=service_destroyed_;out["nodes_destroyed"]=nodes_destroyed_;
    out["stop_cleanup_threw"]=stop_cleanup_threw_;out["overflow"]=overflow_;
    out["fake_enabled_at_transport_teardown"]=enabled_;out["fake_owner_at_transport_teardown"]=owner_;
    out["fake_unowned_dso_N_per_call"]=5;out["fake_unowned_probe_calls"]=Json::UInt64(fake_probes_.load());
    out["fake_unowned_probe_errors"]=Json::UInt64(fake_probe_errors_.load());
    std::uint64_t states=0,writes=0;
    for(std::size_t i=0;i<received_;++i){const auto&r=transport_[i];Json::Value row;
      row["sequence"]=Json::Int64(r.identity.sequence_number);
      for(const auto b:r.identity.writer_guid)row["writer_guid"].append(int(b));
      row["command"]=r.request.command;row["session_id"]=r.request.session_id;
      row["reply_send_response_called"]=r.reply_sent;row["client_consumption_confirmed"]=false;
      row["transport_torn_down"]=r.transport_torn_down;
      row["terminal_kind"]=r.reply_sent?"reply_sent_then_transport_destroyed_consumption_unconfirmed":"unreplied_identity_transport_destroyed_outcome_unknown";
      out["requests"].append(row);if(r.request.command==Service::Request::STATE)++states;else ++writes;
    }
    out["actual_STATE_requests_received"]=Json::UInt64(states);out["actual_command_requests_received"]=Json::UInt64(writes);
    out["leaf_sdk_calls"]=Json::Value();out["leaf_sdk_reason"]="fake service transport, no vendor leaf SDK linked or invoked";return out;
  }
};
} // namespace a2_callback
