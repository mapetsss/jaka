#pragma once
#include "production_hooks.hpp"
#include "massage_jaka/jaka_compliance_controller.hpp"
#include "massage_jaka/jaka_tool_drive_client.hpp"
#include "scripts/tests/isolated_ros_graph.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "rclcpp/serialization.hpp"
#include <jsoncpp/json/json.h>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>
#include <sys/syscall.h>
#include <unistd.h>

extern "C" int a2_owned_dso_allocate_and_lock(unsigned) noexcept;
namespace a2_callback {
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
inline void require(bool ok,const char*why){if(!ok)throw std::runtime_error(why);}
inline void need(bool ok,const std::string&why){if(!ok)throw std::runtime_error(why);}
inline std::uint64_t ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
// Explicit compatibility with the frozen old backend, without extra queries.
template<class T,class=void> struct SupportAtomicReceipt : std::false_type {};
template<class T> struct SupportAtomicReceipt<T,std::void_t<decltype(std::declval<T>().result),
  decltype(std::declval<T>().evidence),decltype(std::declval<T>().snapshot)>> : std::true_type {};
template<class T> const auto & support_result(const T & value) {
  if constexpr(SupportAtomicReceipt<T>::value)return value.result;
  else return value;
}
template<class T,class=void> struct SupportToolAtomicAPI : std::false_type {};
template<class T> struct SupportToolAtomicAPI<T,std::void_t<decltype(std::declval<T&>().configure())>> : std::true_type {};
template<class T> auto support_tool_configure(T & client,std::string & message) {
  if constexpr(SupportToolAtomicAPI<T>::value)return client.configure();
  else return client.configure(message);
}
template<class T> auto support_tool_start(T & client,std::string & message) {
  if constexpr(SupportToolAtomicAPI<T>::value)return client.start();
  else return client.start(message);
}
template<class T> auto support_tool_stop(T & client,std::string & message) {
  if constexpr(SupportToolAtomicAPI<T>::value)return client.stop();
  else return client.stop(message);
}
template<class T> bool support_tool_success(const T & value) {
  if constexpr(SupportAtomicReceipt<T>::value)return value.result.success;
  else return value;
}
template<class Sequence> Json::Value array(const Sequence & values) {
  Json::Value result(Json::arrayValue); for (const auto & value : values) result.append(value); return result;
}
template<class Message> Json::Value wire(const Message & value) {
  // Complete actual ROS request/response bytes, not a hand-reimplemented mapping.
  // This is fixture/cold evidence work, outside caller measurement Regions.
  rclcpp::Serialization<Message> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&value, &serialized);
  const auto & buffer = serialized.get_rcl_serialized_message();
  std::ostringstream hex;
  for (std::size_t i = 0; i < buffer.buffer_length; ++i)
    hex << std::hex << std::setw(2) << std::setfill('0') << unsigned(buffer.buffer[i]);
  Json::Value out; out["cdr_hex"] = hex.str(); out["bytes"] = Json::UInt64(buffer.buffer_length);
  return out;
}
Json::Value identity(const rmw_request_id_t & header) {
  Json::Value out; out["sequence_number"] = Json::Int64(header.sequence_number);
  out["writer_guid"] = array(header.writer_guid); return out;
}
class Trace {
  mutable std::mutex mutex_;
  Json::Value rows_{Json::arrayValue};
  bool overflow_{false},closed_{false};
  std::atomic<std::uint64_t> probes_{0},probe_errors_{0};
public:
  template<class Message> void record(const char * service, const char * phase,
      const rmw_request_id_t & header, const Message & message, bool read_request) {
    // Real fake-server work remains unowned. Its actual DSO work must not
    // contribute to any selected controller slot's exact known-N total.
    if(a2_owned_dso_allocate_and_lock(5))probe_errors_.fetch_add(1);
    probes_.fetch_add(1);
    const auto at = ns(); const auto tid = ::syscall(SYS_gettid);
    auto bytes = wire(message);
    std::lock_guard<std::mutex> lock(mutex_);
    if (rows_.size() == 2048) {overflow_ = true; return;}
    Json::Value row; row["service"] = service; row["phase"] = phase;
    row["request_identity"] = identity(header); row["wire"] = std::move(bytes);
    row["service_read"] = read_request; row["host_monotonic_ns"] = Json::UInt64(at);
    row["callback_tid"] = Json::Int64(tid); row["ownership"] = "unowned fake transport";
    rows_.append(row);
  }
  void transport_closed(){std::lock_guard<std::mutex> lock(mutex_);closed_=true;}
  Json::Value snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    Json::Value out; out["events"] = rows_; out["overflow"] = overflow_;
    unsigned received = 0, reads = 0, replies = 0, native = 0, native_reads = 0;
    for (const auto & row : rows_) {
      if (row["phase"] == "received") {
        ++received; reads += row["service_read"].asBool();
        if (row["service"] == "NativeForceControl") {
          ++native; native_reads += row["service_read"].asBool();
        }
      }
      if (row["phase"] == "replied") ++replies;
    }
    out["transport_closed_after_all_nodes_services_and_executor"] = closed_;
    out["unowned_real_DSO_calls"] = Json::UInt64(probes_.load());
    out["unowned_real_DSO_errors"] = Json::UInt64(probe_errors_.load());
    for(const auto &event:rows_)if(event["phase"]=="received"){
      Json::Value terminal;terminal["service"]=event["service"];terminal["request_identity"]=event["request_identity"];
      bool replied=false;
      for(const auto &reply:rows_)if(reply["phase"]=="replied"&&reply["service"]==event["service"]&&
          reply["request_identity"]==event["request_identity"])replied=true;
      terminal["received"]=true;terminal["reply_send_response_called"]=replied;
      terminal["client_future_get_observed_per_identity"]=Json::Value();
      terminal["transport_teardown_terminal"]=closed_;
      terminal["logical_debt_cleared_by_teardown"]=false;
      out["request_terminals"].append(terminal);
    }
    out["service_requests_received"] = received; out["service_reads_received"] = reads;
    out["service_replies_send_response_calls"] = replies;
    out["native_control_requests_received"] = native;
    out["native_control_STATE_reads_received"] = native_reads;
    out["scope"] = "actual fixture receive and send_response calls; not client-send/leaf-SDK multipliers";
    return out;
  }
};
template<class Service> void answer(Trace & trace, const char * name,
    const std::shared_ptr<rclcpp::Service<Service>> & service,
    const std::shared_ptr<rmw_request_id_t> & id,
    const typename Service::Response & response, bool read_request) {
  auto copy = response;
  service->send_response(*id, copy);
  trace.record(name, "replied", *id, copy, read_request);
}
massage_motion::ComplianceRequest legacy_request() {
  massage_motion::ComplianceRequest request; request.request_id = "fake_jaka_compliance"; request.enabled_axes[2] = true;
  request.target_wrench[2] = .4; request.max_absolute_wrench = {5,5,5,1,1,1};
  request.max_joint_displacement = .1; request.max_linear_displacement = .1; request.timeout = 1;
  return request;
}
class LegacyOwnedFixture {
  using Enable = std_srvs::srv::SetBool;
  Trace & trace_; Json::Value & cleanup_; Context context_; bool deferred_{};
  bool teardown_done_{},stop_attempted_{},stop_threw_{},timer_closed_{},executor_joined_{},controller_destroyed_{},services_closed_{},nodes_closed_{};
  std::string spin_error_;
  rclcpp::Node::SharedPtr backend_, adapter_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 4};
  std::thread spin_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Service<Enable>::SharedPtr enable_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr robot_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_; std::condition_variable changed_;
  massage_jaka::JakaComplianceConfig config_;
  std::array<double,6> limits_{};
  std::array<massage_msgs::srv::SetAdmittanceConfig::Request,6> axes_{};
  std::int32_t frame_{0}; bool enabled_{false};
  std::vector<std::shared_ptr<rmw_request_id_t>> held_;
public:
  std::shared_ptr<massage_jaka::JakaComplianceController> client;
  LegacyOwnedFixture(Trace & trace, Json::Value & cleanup,Context context,bool deferred)
  :trace_(trace),cleanup_(cleanup),context_(context),deferred_(deferred) {
    backend_ = std::make_shared<rclcpp::Node>("a2_legacy_backend");
    adapter_ = std::make_shared<rclcpp::Node>("a2_legacy_adapter");
    config_.wrench_topic = "/test_jaka/wrench"; config_.soft_limit_service = "/test_jaka/set_ft_soft_limit";
    config_.config_service = "/test_jaka/set_admittance_config"; config_.enable_service = "/test_jaka/enable_admittance";
    config_.force_control_frame_service = "/test_jaka/set_force_control_frame";
    config_.admittance_state_service = "/test_jaka/get_admittance_state";
    config_.joint_state_topic = "/test_jaka/joint_states"; config_.robot_state_topic = "/test_jaka/robot_states";
    config_.wrench_frame = "test_ft"; config_.base_frame = "test_world"; config_.tool_frame = "test_tool";
    config_.service_timeout = .5; config_.feedback_timeout = .2; config_.state_timeout = .2;
    config_.monitor_period = .005; config_.maximum_speed_wrench[2] = 3; config_.rebound_wrench[2] = .2;
    using Limit = massage_msgs::srv::SetTorqueSensorSoftLimit;
    services_.push_back(backend_->create_service<Limit>(config_.soft_limit_service,
      [this](rclcpp::Service<Limit>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Limit::Request::SharedPtr r) {
        trace_.record("SetTorqueSensorSoftLimit", "received", *id, *r, false);
        {std::lock_guard<std::mutex> lock(mutex_); limits_ = r->limits;}
        Limit::Response response; response.success = true;
        answer<Limit>(trace_, "SetTorqueSensorSoftLimit", service, id, response, false);
      }));
    using Axis = massage_msgs::srv::SetAdmittanceConfig;
    services_.push_back(backend_->create_service<Axis>(config_.config_service,
      [this](rclcpp::Service<Axis>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Axis::Request::SharedPtr r) {
        trace_.record("SetAdmittanceConfig", "received", *id, *r, false);
        {std::lock_guard<std::mutex> lock(mutex_); axes_.at(static_cast<std::size_t>(r->axis)) = *r;}
        Axis::Response response; response.success = true;
        answer<Axis>(trace_, "SetAdmittanceConfig", service, id, response, false);
      }));
    using Frame = massage_msgs::srv::SetForceControlFrame;
    services_.push_back(backend_->create_service<Frame>(config_.force_control_frame_service,
      [this](rclcpp::Service<Frame>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Frame::Request::SharedPtr r) {
        trace_.record("SetForceControlFrame", "received", *id, *r, false);
        {std::lock_guard<std::mutex> lock(mutex_); frame_ = r->frame;}
        Frame::Response response; response.success = true;
        answer<Frame>(trace_, "SetForceControlFrame", service, id, response, false);
      }));
    enable_ = backend_->create_service<Enable>(config_.enable_service,
      [this](rclcpp::Service<Enable>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Enable::Request::SharedPtr r) {
        trace_.record("EnableAdmittance", "received", *id, *r, false);
        std::lock_guard<std::mutex> lock(mutex_);
        if (r->data && deferred_) {held_.push_back(id); changed_.notify_all(); return;}
        enabled_ = r->data;
        Enable::Response response; response.success = true;
        response.message = r->data ? "fake immediate original true reply" : "fake disable replied; earlier enable still unresolved";
        answer<Enable>(trace_, "EnableAdmittance", service, id, response, false);
      });
    using State = massage_msgs::srv::GetAdmittanceState;
    services_.push_back(backend_->create_service<State>(config_.admittance_state_service,
      [this](rclcpp::Service<State>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, State::Request::SharedPtr r) {
        trace_.record("GetAdmittanceState", "received", *id, *r, true);
        State::Response response;
        {std::lock_guard<std::mutex> lock(mutex_);
          response.success = true; response.soft_limits = limits_; response.force_control_enabled = false;
          response.manual_admittance_commanded = enabled_; response.control_idle = !enabled_;
          response.control_owner = enabled_ ? "compliance" : "idle"; response.force_control_frame = frame_;
          for (std::size_t i = 0; i < axes_.size(); ++i) {
            response.axis_options[i] = axes_[i].option;
            response.maximum_speed_wrench[i] = axes_[i].maximum_speed_wrench;
            response.constant_wrench[i] = axes_[i].constant_wrench;
            response.normal_track[i] = axes_[i].normal_track; response.rebound_wrench[i] = axes_[i].rebound_wrench;
          }
        }
        answer<State>(trace_, "GetAdmittanceState", service, id, response, true);
      }));
    wrench_ = backend_->create_publisher<geometry_msgs::msg::WrenchStamped>(config_.wrench_topic, rclcpp::SensorDataQoS());
    joints_ = backend_->create_publisher<sensor_msgs::msg::JointState>(config_.joint_state_topic, rclcpp::SensorDataQoS());
    robot_ = backend_->create_publisher<massage_msgs::msg::RobotMsg>(config_.robot_state_topic, rclcpp::SensorDataQoS());
    jaka::test::require_graph(backend_, {"a2_legacy_backend","a2_legacy_adapter"},
      {{config_.enable_service,"a2_legacy_backend"},{config_.admittance_state_service,"a2_legacy_backend"}});
    try{ConstructionScope owner(context_);
      client = std::make_shared<massage_jaka::JakaComplianceController>(adapter_, config_);
    }catch(...){forget_failed_construction(context_);throw;}
    broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(backend_);
    geometry_msgs::msg::TransformStamped tf; tf.header.stamp = backend_->now();
    tf.header.frame_id = config_.base_frame; tf.child_frame_id = config_.tool_frame;
    tf.transform.rotation.w = 1; broadcaster_->sendTransform(tf);
    timer_ = backend_->create_wall_timer(10ms, [this] {
      sensor_msgs::msg::JointState j; j.header.stamp = backend_->now();
      j.name.assign(config_.joint_names.begin(), config_.joint_names.end());
      j.position.assign(config_.joint_names.size(), 0);
      geometry_msgs::msg::WrenchStamped w; w.header.stamp = j.header.stamp;
      w.header.frame_id = config_.wrench_frame; w.wrench.force.z = .2;
      massage_msgs::msg::RobotMsg r; r.power_state = r.servo_state = 1; r.motion_state = r.collision_state = 0;
      joints_->publish(j); wrench_->publish(w); robot_->publish(r); changed_.notify_all();
    });
    executor_.add_node(backend_); executor_.add_node(adapter_); spin_ = std::thread([this] {try{executor_.spin();}
      catch(const std::exception&e){std::lock_guard<std::mutex> lock(mutex_);spin_error_=e.what();changed_.notify_all();}});
  }
  ~LegacyOwnedFixture(){teardown();}
  void teardown() noexcept {
    if(teardown_done_)return;teardown_done_=true;
    if(client){stop_attempted_=true;
      try{auto stopped=client->stop();cleanup_["teardown_public_stop_success"]=support_result(stopped).success;}
      catch(...){stop_threw_=true;}
    }
    cleanup_["stop_cleanup_threw"]=stop_threw_;
    // Public stop joins original monitor while all fake services still work.
    if(timer_)timer_->cancel();timer_closed_=true;
    executor_.cancel();if(spin_.joinable())spin_.join();executor_joined_=true;
    const auto pointer=client.get();client.reset();controller_destroyed_=true;
    forget_object(pointer); // no raw-this callback or monitor can remain now
    timer_.reset();broadcaster_.reset();wrench_.reset();joints_.reset();robot_.reset();
    services_.clear();enable_.reset();services_closed_=true;
    if(backend_)executor_.remove_node(backend_);if(adapter_)executor_.remove_node(adapter_);
    adapter_.reset();backend_.reset();nodes_closed_=true;
    trace_.transport_closed();
    cleanup_["fixture_executor_joined_before_controller_destruction"]=executor_joined_;
    cleanup_["monitor_join_precedes_executor_cancel"]=stop_attempted_&&!stop_threw_;
    cleanup_["exceptional_destructor_fallback"]="original bounded .5s waits may occur after executor quiescence; no reply consumption claim";
  }
  bool external_closed() const noexcept {
    return teardown_done_&&stop_attempted_&&timer_closed_&&executor_joined_&&controller_destroyed_&&services_closed_&&nodes_closed_&&
      context_.recorder->workers_entered.load(std::memory_order_acquire)==context_.recorder->workers_exited.load(std::memory_order_acquire);
  }
  Json::Value closure() {
    Json::Value j;j["timer_cancelled"]=timer_closed_;j["executor_joined"]=executor_joined_;
    j["controller_destroyed_after_callbacks_quiesced"]=controller_destroyed_;
    j["services_destroyed"]=services_closed_;j["nodes_destroyed"]=nodes_closed_;
    j["public_stop_attempted_while_executor_alive"]=stop_attempted_;j["stop_threw"]=stop_threw_;
    j["spin_error"]=spin_error_;j["external_closed"]=external_closed();
    j["fake_truth_at_teardown"]=truth();j["logical_unknown_cleared_by_teardown"]=false;return j;
  }
  bool wait_monitor_guard(Json::Value &facts) {
    const auto &entry=context_.recorder->entries[static_cast<std::size_t>(Site::LegacyMonitorGuardPassed)];
    std::unique_lock<std::mutex> lock(mutex_);
    facts["guard_passed_entries_before"]=Json::UInt64(entry.load(std::memory_order_acquire));
    const bool seen=changed_.wait_for(lock,1s,[&]{return entry.load(std::memory_order_acquire)>0;});
    facts["guard_passed_entries_after"]=Json::UInt64(entry.load(std::memory_order_acquire));
    facts["actual_feedback_robot_TF_guard_path_entered"]=seen;
    facts["completion_boundary"]="entry is atomic progress only; full records and original iteration exit verified after public stop/join";
    return seen;
  }
  bool ready() {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, 1s, [this] {return !client->feedback().stale &&
      context_.recorder->entries[static_cast<std::size_t>(Site::LegacyJoint)].load(std::memory_order_acquire)>0 &&
      context_.recorder->entries[static_cast<std::size_t>(Site::LegacyRobot)].load(std::memory_order_acquire)>0 &&
      context_.recorder->entries[static_cast<std::size_t>(Site::LegacyWrench)].load(std::memory_order_acquire)>0;});
  }
  Json::Value truth() {
    std::lock_guard<std::mutex> lock(mutex_);
    Json::Value out; out["fake_backend_enabled"] = enabled_; out["unresolved_enable_headers"] = Json::UInt64(held_.size());
    out["source"] = "fixture truth only, not controller receipt or cabinet observation";
    for(const auto&id:held_)out["unresolved_enable_identities"].append(identity(*id));return out;
  }
  void late_first_enable() {
    std::lock_guard<std::mutex> lock(mutex_); need(!held_.empty(), "no original enable request");
    const auto id = held_.front(); enabled_ = true;
    Enable::Response response; response.success = true;
    response.message = "fake original enable completed after disable reply";
    trace_.record("EnableAdmittance", "applied_late_true", *id, response, false);
    answer<Enable>(trace_, "EnableAdmittance", enable_, id, response, false); held_.erase(held_.begin());
  }
};
Json::Value tool_state_json(const massage_jaka::JakaToolDriveState & state) {
  Json::Value out; out["success"] = state.success; out["enabled"] = state.enabled;
  out["warning_state"] = state.warning_state; out["frame"] = state.frame;
  out["sensitivity_level"] = state.sensitivity_level; out["warning_range"] = state.warning_range;
  out["control_owner"] = state.control_owner; out["axis_options"] = array(state.axis_options);
  out["rebound"] = array(state.rebound); out["rigidity"] = array(state.rigidity); out["message"] = state.message;
  return out;
}
class ToolOwnedFixture {
  using Enable = std_srvs::srv::SetBool;
  Trace & trace_;Context context_;
  bool teardown_done_{},settled_{},executor_joined_{},client_destroyed_{},services_closed_{},nodes_closed_{},cleanup_threw_{};
  std::string spin_error_;
  rclcpp::Node::SharedPtr backend_, adapter_;
  rclcpp::executors::MultiThreadedExecutor executor_; // original tool test default, not a new production worker
  std::thread spin_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Service<Enable>::SharedPtr enable_;
  std::mutex mutex_;
  massage_jaka::JakaToolDriveState state_;
  std::vector<std::shared_ptr<rmw_request_id_t>> held_;
public:
  std::shared_ptr<massage_jaka::JakaToolDriveClient> client;
  explicit ToolOwnedFixture(Trace & trace,Context context):trace_(trace),context_(context) {
    backend_ = std::make_shared<rclcpp::Node>("a2_tool_backend");
    adapter_ = std::make_shared<rclcpp::Node>("a2_tool_adapter");
    state_.success = true; state_.sensitivity_level = 1; state_.warning_range = 2;
    state_.control_owner = "idle";
    using Config = massage_msgs::srv::SetToolDriveConfig;
    services_.push_back(backend_->create_service<Config>("/test_tool_drive/config",
      [this](rclcpp::Service<Config>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Config::Request::SharedPtr r) {
        trace_.record("SetToolDriveConfig", "received", *id, *r, false);
        {std::lock_guard<std::mutex> lock(mutex_); const auto i = static_cast<std::size_t>(r->axis);
          state_.axis_options.at(i) = r->option; state_.rebound.at(i) = r->rebound; state_.rigidity.at(i) = r->rigidity;}
        Config::Response response; response.success = true;
        answer<Config>(trace_, "SetToolDriveConfig", service, id, response, false);
      }));
    using Frame = massage_msgs::srv::SetToolDriveFrame;
    services_.push_back(backend_->create_service<Frame>("/test_tool_drive/frame",
      [this](rclcpp::Service<Frame>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Frame::Request::SharedPtr r) {
        trace_.record("SetToolDriveFrame", "received", *id, *r, false);
        {std::lock_guard<std::mutex> lock(mutex_); state_.frame = r->frame;}
        Frame::Response response; response.success = true;
        answer<Frame>(trace_, "SetToolDriveFrame", service, id, response, false);
      }));
    using Tuning = massage_msgs::srv::SetToolDriveTuning;
    services_.push_back(backend_->create_service<Tuning>("/test_tool_drive/tuning",
      [this](rclcpp::Service<Tuning>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Tuning::Request::SharedPtr r) {
        trace_.record("SetToolDriveTuning", "received", *id, *r, false);
        {std::lock_guard<std::mutex> lock(mutex_); state_.sensitivity_level = r->sensitivity_level;
          state_.warning_range = r->warning_range;}
        Tuning::Response response; response.success = true;
        answer<Tuning>(trace_, "SetToolDriveTuning", service, id, response, false);
      }));
    using State = massage_msgs::srv::GetToolDriveState;
    services_.push_back(backend_->create_service<State>("/test_tool_drive/state",
      [this](rclcpp::Service<State>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, State::Request::SharedPtr r) {
        trace_.record("GetToolDriveState", "received", *id, *r, true);
        State::Response response;
        {std::lock_guard<std::mutex> lock(mutex_);
          response.success = state_.success; response.enabled = state_.enabled;
          response.warning_state = state_.warning_state; response.frame = state_.frame;
          response.sensitivity_level = state_.sensitivity_level; response.warning_range = state_.warning_range;
          response.control_owner = state_.control_owner; response.axis_options = state_.axis_options;
          response.rebound = state_.rebound; response.rigidity = state_.rigidity; response.message = state_.message;}
        answer<State>(trace_, "GetToolDriveState", service, id, response, true);
      }));
    enable_ = backend_->create_service<Enable>("/test_tool_drive/enable",
      [this](rclcpp::Service<Enable>::SharedPtr service, std::shared_ptr<rmw_request_id_t> id, Enable::Request::SharedPtr r) {
        trace_.record("EnableToolDrive", "received", *id, *r, false);
        std::lock_guard<std::mutex> lock(mutex_);
        state_.enabled = r->data; state_.control_owner = r->data ? "tool_drive" : "idle";
        if (r->data) {held_.push_back(id); return;} // actual effect precedes withheld original reply
        Enable::Response response; response.success = true;
        answer<Enable>(trace_, "EnableToolDrive", service, id, response, false);
      });
    jaka::test::require_graph(backend_, {"a2_tool_backend","a2_tool_adapter"},
      {{"/test_tool_drive/enable","a2_tool_backend"},{"/test_tool_drive/state","a2_tool_backend"}});
    massage_jaka::JakaToolDriveConfig config;
    config.config_service = "/test_tool_drive/config"; config.frame_service = "/test_tool_drive/frame";
    config.tuning_service = "/test_tool_drive/tuning"; config.state_service = "/test_tool_drive/state";
    config.enable_service = "/test_tool_drive/enable"; config.axis = 2; config.frame = 0;
    config.rebound = .2; config.rigidity = .3; config.preserve_existing_axis_parameters = false;
    config.preserve_existing_sensitivity = false; config.sensitivity_level = 1;
    config.preserve_existing_warning_range = true; config.warning_range = 5;
    config.service_timeout = .05; // original uncertain_client override, never unified to 200ms
    try{ConstructionScope owner(context_);
      client = std::make_shared<massage_jaka::JakaToolDriveClient>(adapter_, config);
    }catch(...){forget_failed_construction(context_);throw;}
    executor_.add_node(backend_); executor_.add_node(adapter_); spin_ = std::thread([this] {try{executor_.spin();}
      catch(const std::exception&e){std::lock_guard<std::mutex> lock(mutex_);spin_error_=e.what();}});
  }
  ~ToolOwnedFixture(){teardown();}
  void mark_explicit_settlement(bool value) noexcept {settled_=value;}
  void teardown() noexcept {
    if(teardown_done_)return;teardown_done_=true;
    // Error-path cleanup retains exact original pending identity: send held
    // replies first, then original public stop while executor remains alive.
    if(client&&!settled_){
      try{
        {std::lock_guard<std::mutex> lock(mutex_);
          for(const auto&id:held_){Enable::Response response;response.success=true;
            answer<Enable>(trace_,"EnableToolDrive",enable_,id,response,false);}
          held_.clear();
        }
        std::string message;settled_=support_tool_success(support_tool_stop(*client,message))&&!client->recovery_required();
      }catch(...){cleanup_threw_=true;}
    }
    executor_.cancel();if(spin_.joinable())spin_.join();executor_joined_=true;
    const auto pointer=client.get();client.reset();client_destroyed_=true;forget_object(pointer);
    services_.clear();enable_.reset();services_closed_=true;
    if(backend_)executor_.remove_node(backend_);if(adapter_)executor_.remove_node(adapter_);
    adapter_.reset();backend_.reset();nodes_closed_=true;trace_.transport_closed();
  }
  bool external_closed() const noexcept {return teardown_done_&&executor_joined_&&client_destroyed_&&services_closed_&&nodes_closed_;}
  Json::Value closure(){Json::Value j;j["executor_joined"]=executor_joined_;j["client_destroyed"]=client_destroyed_;
    j["services_destroyed"]=services_closed_;j["nodes_destroyed"]=nodes_closed_;
    j["original_pending_ready_and_explicit_stop_settled"]=settled_;j["cleanup_threw"]=cleanup_threw_;
    j["spin_error"]=spin_error_;j["external_closed"]=external_closed();j["fake_truth_at_teardown"]=truth();
    j["original_true_future_get_called"]=false;
    j["pending_semantics"]="original Tool stop waits original true readiness; get consumes the new false response only";return j;}
  void late_first_reply() {
    std::lock_guard<std::mutex> lock(mutex_); need(!held_.empty(), "tool original true reply absent");
    Enable::Response response; response.success = true;
    answer<Enable>(trace_, "EnableToolDrive", enable_, held_.front(), response, false);
    held_.erase(held_.begin());
  }
  Json::Value truth() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto out = tool_state_json(state_); out["unresolved_enable_headers"] = Json::UInt64(held_.size());
    out["source"] = "fixture truth, not an extra GetToolDriveState query";
    for(const auto&id:held_)out["unresolved_enable_identities"].append(identity(*id));return out;
  }
};

} // namespace a2_callback
