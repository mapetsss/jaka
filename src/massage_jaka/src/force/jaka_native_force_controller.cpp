#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_motion/compliance_validation.hpp"
#include "native_force_request.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>

namespace massage_jaka
{
using namespace massage_motion;
JakaNativeForceController::JakaNativeForceController(
  rclcpp::Node::SharedPtr node, JakaNativeForceConfig config) : config_(std::move(config))
{
  (void)massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.feedback_timeout);
  (void)massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.state_response_timeout);
  RCLCPP_INFO(node->get_logger(),"FEEDBACK_POLICY version=%s consumer=native_force control_ns=%lld state_wait_ns=%lld",
    massage_msgs::FeedbackTimingPolicy::version,
    static_cast<long long>(massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.feedback_timeout)),
    static_cast<long long>(massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.state_response_timeout)));
  ros_clock_=node->get_clock();
  service_callbacks_=std::make_unique<ExecutionCallbackExecutor>(node);
  feedback_callbacks_=std::make_unique<ExecutionCallbackExecutor>(node);
  service_group_=service_callbacks_->group();
  rclcpp::SubscriptionOptions intake;intake.callback_group=feedback_callbacks_->group();
  client_ = node->create_client<Service>(config_.service,rmw_qos_profile_services_default,service_group_);
  state_client_=node->create_client<Service>(config_.service,rmw_qos_profile_services_default,service_group_);
  tcp_=node->create_subscription<geometry_msgs::msg::TwistStamped>("/jaka_driver/tool_position",rclcpp::QoS(1),
    [this](geometry_msgs::msg::TwistStamped::SharedPtr m,const rclcpp::MessageInfo &info) {
      if(config_.sources && !config_.sources->accepts("/jaka_driver/tool_position",info)) {std::lock_guard<std::mutex> lock(mutex_);tcp_time_={};return;}
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now_ns=ros_clock_->now().nanoseconds();
      const auto stamp=static_cast<int64_t>(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
      const double age=(now_ns-stamp)*1e-9;
      if (m->header.frame_id!="jaka_user_frame_0" || age<0 || age>config_.feedback_timeout) {
        tcp_time_={}; return;
      }
      tcp_position_={m->twist.linear.x*0.001,m->twist.linear.y*0.001,m->twist.linear.z*0.001};
      for (double x:tcp_position_) if (!std::isfinite(x)) {tcp_time_={};return;}
      tcp_time_=std::chrono::steady_clock::now()-std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(age));
    },intake);
  mode_timer_=node->create_wall_timer(std::chrono::milliseconds(20),[this]{refresh_mode();},service_group_);
  WrenchSubscriberConfig wrench_config;
  wrench_config.topic_name = config_.wrench_topic;
  wrench_config.expected_frame_id = config_.wrench_frame;
  wrench_config.stale_timeout = config_.feedback_timeout;
  wrench_config.require_increasing_source_stamp=true;wrench_config.check_source_age=true;
  wrench_config.callback_group=feedback_callbacks_->group();
  if(config_.sources)wrench_config.source_allowed=[this](const rclcpp::MessageInfo &info){return config_.sources->accepts(config_.wrench_topic,info);};
  wrench_ = std::make_shared<WrenchSubscriber>(node,wrench_config,rclcpp::SensorDataQoS().keep_last(1));
  joints_ = node->create_subscription<sensor_msgs::msg::JointState>(config_.joint_topic,
    rclcpp::SensorDataQoS().keep_last(1), [this](sensor_msgs::msg::JointState::ConstSharedPtr message,const rclcpp::MessageInfo &info) {
      if(config_.sources && !config_.sources->accepts(config_.joint_topic,info)) {std::lock_guard<std::mutex> lock(mutex_);joints_time_={};return;}
      std::lock_guard<std::mutex> lock(mutex_);
      latest_joints_ = *message;
      const auto now_ns=ros_clock_->now().nanoseconds();
      const auto stamp=static_cast<int64_t>(message->header.stamp.sec)*1000000000LL+message->header.stamp.nanosec;
      const double age=(now_ns-stamp)*1e-9;
      if (stamp<=0 || age<0 || age>config_.feedback_timeout) {joints_time_={};return;}
      joints_time_=std::chrono::steady_clock::now()-std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(age));
    },intake);
}

ComplianceOperationEvidence JakaNativeForceController::ServiceCallResult::evidence(
    const char *operation, bool success, bool recovery_required) const
{
  auto outcome = CommandOutcome::kUnknown;
  if (success)
    outcome = CommandOutcome::kSucceeded;
  else if (delivery == CommandDelivery::kNotSent)
    outcome = CommandOutcome::kNotAttempted;
  else if (delivery == CommandDelivery::kReplyReceived && response && !response->success)
    outcome = CommandOutcome::kFailed;
  return {operation, delivery, outcome, response ? response->message : reason, recovery_required, {}};
}
ComplianceOperationResult JakaNativeForceController::freeze_operation_locked(
    ComplianceResult result, ComplianceOperationEvidence evidence,
    const CommandIdentity & identity)
{
  result.status = status_;
  if (evidence.reason.empty()) evidence.reason = result.message;
  evidence.command_identity = identity;
  return {std::move(result), std::move(evidence), snapshot_from_cached_mode_locked()};
}

ComplianceFeedback JakaNativeForceController::snapshot_from_cached_mode_locked() const
{
  auto snapshot = unavailable_compliance_feedback();
  snapshot.status = status_;
  const auto & mode = mode_response_;
  if (!mode) return snapshot;

  // This is an already adopted reply/cache, not a new feedback or source read.
  // Preserve the backend's mode-valid bit; stale/infinite ages/used=0 explicitly
  // withhold current freshness. Consumers must not use mode_valid alone.
  snapshot.feedback_source = "native_mode_cache";
  snapshot.read_batch = mode->read_batch;
  snapshot.receive_monotonic_ns = mode_receive_monotonic_ns_;
  snapshot.response_send_monotonic_ns = mode->response_send_monotonic_ns;
  snapshot.response_send_unix_ns = mode->response_send_unix_ns;
  snapshot.mode_valid = mode->mode_valid;
  snapshot.force_enabled = mode->force_control_enabled;
  snapshot.release_active = mode->release_active;
  snapshot.stop_confirmed = mode->stop_confirmed;
  snapshot.configuration_restored = mode->configuration_restored;
  snapshot.unloaded = mode->unloaded;
  snapshot.separated = mode->separated;
  snapshot.session_id = mode->session_id;
  snapshot.wrench = mode->world_wrench;
  snapshot.wrench_stamp_nanoseconds = mode->read_batch.start_unix_ns;
  for (std::size_t axis = 0; axis < 3; ++axis)
    snapshot.tcp_position[axis] = mode->tcp_position_mm[axis] * 0.001;
  if (mode->read_batch.batch_id > 0) {
    for (std::size_t joint = 0; joint < 6; ++joint) {
      snapshot.joint_names.push_back("joint_" + std::to_string(joint + 1));
      snapshot.joint_positions.push_back(mode->read_batch.joint_position_rad[joint]);
    }
  }
  return snapshot;
}

namespace
{
// Reconciliation reads must be complete canonical SDK batches. Topic/cache age
// cannot repair a missing signal, sensor result, or source identity.
bool complete_read_is_valid(const JakaNativeForceController::Service::Response &response,
  double maximum_age_s)
{
  const auto &batch = response.read_batch;
  if (!response.success || response.error_code || !response.mode_valid)
    return false;
  if (!batch.valid || !batch.mode_valid || !batch.joints_valid || !batch.tool_valid ||
    !batch.robot_state_valid || !batch.robot_idle)
    return false;
  if (!batch.sensor_health_available || !batch.sensor_healthy || batch.sensor_error_code)
    return false;
  if (batch.feedback_source != "state_sdk" || batch.reader_instance_id.empty() || !batch.batch_id)
    return false;
  if (batch.host_id != massage_msgs::host_clock::host_id() ||
    batch.boot_id != massage_msgs::host_clock::boot_id())
    return false;
  const auto now = massage_msgs::host_clock::monotonic_ns();
  if (batch.start_monotonic_ns <= 0 || batch.end_monotonic_ns < batch.start_monotonic_ns ||
    batch.end_monotonic_ns > now)
    return false;
  if (!massage_msgs::FeedbackTimingPolicy::accepts(now - batch.start_monotonic_ns,
      massage_msgs::FeedbackTimingPolicy::nanoseconds(maximum_age_s)))
    return false;
  const auto size = batch.signal_names.size();
  if (!size || batch.signal_error_codes.size() != size ||
    batch.signal_start_monotonic_ns.size() != size || batch.signal_end_monotonic_ns.size() != size)
    return false;
  for (const auto *required : {"mode", "get_robot_status_simple", "get_motion_status",
    "get_tcp_position", "get_joint_position", "get_ft_ctrl_frame", "get_torque_ref_point",
    "get_torque_sensor_data", "get_program_state", "is_in_drag_mode", "get_tool_id",
    "get_user_frame_id", "get_tool_data"}) {
    if (std::find(batch.signal_names.begin(), batch.signal_names.end(), required) == batch.signal_names.end())
      return false;
  }
  for (std::size_t index = 0; index < size; ++index) {
    if (batch.signal_error_codes[index] ||
      batch.signal_start_monotonic_ns[index] < batch.start_monotonic_ns ||
      batch.signal_end_monotonic_ns[index] < batch.signal_start_monotonic_ns[index] ||
      batch.signal_end_monotonic_ns[index] > batch.end_monotonic_ns)
      return false;
  }
  const auto finite = [](const auto &values) {
    return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
  };
  return finite(response.world_wrench) && finite(response.tcp_position_mm) &&
    finite(batch.compensated_wrench_raw) && finite(batch.tcp_raw_mm_rad) &&
    finite(batch.joint_position_rad) && finite(batch.tool_tcp_mm_rad);
}

bool same_complete_read_source(const massage_msgs::msg::FeedbackReadBatch &before,
  const massage_msgs::msg::FeedbackReadBatch &after)
{
  return before.host_id == after.host_id && before.boot_id == after.boot_id &&
    before.reader_instance_id == after.reader_instance_id &&
    before.feedback_source == after.feedback_source && before.tool_id == after.tool_id &&
    before.user_frame_id == after.user_frame_id && before.force_frame == after.force_frame &&
    before.torque_reference == after.torque_reference &&
    before.tool_tcp_mm_rad == after.tool_tcp_mm_rad;
}

CommandIdentity command_identity(const std::string & logical, const std::string & target = {})
{
  CommandIdentity identity;
  if (!logical.empty()) identity.logical_request_id = logical;
  if (!target.empty()) identity.target_session_id = target;
  return identity;
}
}

JakaNativeForceController::ServiceCallResult
JakaNativeForceController::call(const Service::Request &request,const std::shared_ptr<ExecutionCancellation> &cancellation) const
{
  if(config_.sources && (request.command==Service::Request::START || request.command==Service::Request::CONFIGURE || request.command==Service::Request::COMMISSION) && !config_.sources->status().confirmed)
    return {{},CommandDelivery::kNotSent,"source registry not confirmed; command not sent"};
  const auto timeout = std::chrono::duration<double>(config_.service_timeout);
  try
  {
    if (!client_->wait_for_service(timeout))
      return {{}, CommandDelivery::kNotSent, "service unavailable; command not sent"};
  }
  catch (const std::exception &error)
  {
    return {{}, CommandDelivery::kNotSent, error.what()};
  }
  catch (...)
  {
    return {{}, CommandDelivery::kNotSent, "service discovery threw a non-standard exception"};
  }
  int64_t submitted_at = 0;
  try
  {
    std::optional<rclcpp::Client<Service>::FutureAndRequestId> submitted;
    const auto send=[&] {
      submitted_at = massage_msgs::host_clock::monotonic_ns();
      submitted.emplace(client_->async_send_request(std::make_shared<Service::Request>(request)));
    };
    if(cancellation) {if(!cancellation->submit(send))return {{},CommandDelivery::kNotSent,"canceled before command submission; not sent"};}
    else send();
    auto &future=*submitted;
    if (future.wait_for(timeout) != std::future_status::ready)
    {
      client_->remove_pending_request(future);
      return {{}, CommandDelivery::kUnknown, "response timed out after submission; outcome unknown", submitted_at};
    }
    return {future.get(), CommandDelivery::kReplyReceived, {}, submitted_at};
  }
  catch (const std::exception &error)
  {
    return {{}, CommandDelivery::kUnknown, error.what(), submitted_at};
  }
  catch (...)
  {
    return {{}, CommandDelivery::kUnknown, "command submission/wait threw a non-standard exception", submitted_at};
  }
}

JakaNativeForceController::ServiceCallResult
JakaNativeForceController::call_mode(const Service::Request &request,const std::shared_ptr<ExecutionCancellation> &cancellation)
{
  std::lock_guard<std::mutex> command_lock(mode_command_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A new mode write starts a new generation; old COMPLETE proof cannot cross it.
    pending_completion_.reset();
    ++generation_;
    mode_command_pending_ = true;
    mode_response_.reset();
  }
  ServiceCallResult response;
  try { response = call(request,cancellation); }
  catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_command_pending_ = false;
    throw;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    adopt_mode_locked(response.response);
    mode_command_pending_ = false;
  }
  return response;
}

ComplianceOperationResult JakaNativeForceController::configure(
  const ComplianceRequest & request)
{
  const auto logical_identity = command_identity(request.request_id);
  const auto validation = validate_compliance_request(request);
  if (!validation.valid) {
    std::lock_guard<std::mutex> lock(mutex_);
    return freeze_operation_locked({false, validation.error, 0, validation.message, status_},
      {"CONFIGURE", CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, !session_id_.empty(), {}},
      logical_identity);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_ == ComplianceStatus::kActive || !session_id_.empty())
      return freeze_operation_locked({false, ComplianceError::kAlreadyActive, 0,
        "native force controller not idle", status_},
        {"CONFIGURE", CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, !session_id_.empty(), {}},
        logical_identity);
  }
  const auto sample = feedback();
  if (sample.stale || sample.joint_names.empty()) {
    std::lock_guard<std::mutex> lock(mutex_);
    return freeze_operation_locked({false, ComplianceError::kFeedbackUnavailable, 0,
      "fresh force/joint feedback required", status_},
      {"CONFIGURE", CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, false, {}}, logical_identity);
  }

  const auto command = detail::make_native_force_request(request, config_, Service::Request::CONFIGURE);
  const auto identity = command_identity(request.request_id, command.session_id);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;session_id_ = command.session_id;
    status_ = ComplianceStatus::kFault;
  }
  const auto response = call_mode(command,request.cancellation);
  const bool success = response && response->success && response->mode_valid &&
    !response->force_control_enabled && response->session_id.empty();
  if (success) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;session_id_.clear();
    status_ = ComplianceStatus::kStopped;
    return freeze_operation_locked({true, ComplianceError::kNone, 0, response->message, status_},
      response.evidence("CONFIGURE", true, false), identity);
  }

  const auto cleanup = stop();
  std::lock_guard<std::mutex> lock(mutex_);
  return freeze_operation_locked({false, ComplianceError::kControlFailed,
    response ? response->error_code : -1,
    (response ? response->message : response.reason) + "; cleanup: " + cleanup.result.message, status_},
    response.evidence("CONFIGURE", false, !session_id_.empty()), identity);
}

ComplianceOperationResult JakaNativeForceController::start(const ComplianceRequest & request)
{
  return start_operation(request, Service::Request::START);
}

ComplianceOperationResult JakaNativeForceController::commission(const ComplianceRequest & request)
{
  return start_operation(request, Service::Request::COMMISSION);
}

ComplianceOperationResult JakaNativeForceController::start_operation(const ComplianceRequest & request,
    uint8_t command_id)
{
  const bool commissioning=command_id==Service::Request::COMMISSION;
  const char *operation=commissioning?"COMMISSION":"START";
  const auto logical_identity = command_identity(request.request_id);
  const auto validation = commissioning ? validate_force_commissioning_request(request) :
    validate_compliance_request(request);
  if (!validation.valid) {
    std::lock_guard<std::mutex> lock(mutex_);
    return freeze_operation_locked({false, validation.error, 0, validation.message, status_},
      {operation, CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, !session_id_.empty(), {}},
      logical_identity);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_ != ComplianceStatus::kIdle || !session_id_.empty())
      return freeze_operation_locked({false, ComplianceError::kAlreadyActive, 0,
        "native force controller not idle", status_},
        {operation, CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, !session_id_.empty(), {}},
        logical_identity);
  }
  const auto sample = feedback();
  if (sample.stale || sample.joint_names.empty()) {
    std::lock_guard<std::mutex> lock(mutex_);
    return freeze_operation_locked({false, ComplianceError::kFeedbackUnavailable, 0,
      "fresh force/joint feedback required", status_},
      {operation, CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, false, {}}, logical_identity);
  }
  const auto command = detail::make_native_force_request(request, config_, command_id);
  const auto identity = command_identity(request.request_id, command.session_id);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Keep the id even if the response times out: the request may have enabled
    // force. Task recovery must explicitly query/stop this session.
    ++generation_;session_id_ = command.session_id;
    initial_joints_.name = sample.joint_names;
    initial_joints_.position = sample.joint_positions;
    request_ = request;
    status_ = ComplianceStatus::kFault;
  }
  const auto response = call_mode(command,request.cancellation);
  const bool success = response && response->success && response->mode_valid &&
    response->force_control_enabled && response->session_id == command.session_id;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = success ? ComplianceStatus::kActive : ComplianceStatus::kFault;
    if (success)
      return freeze_operation_locked({true, ComplianceError::kNone, 0, response->message, status_},
        response.evidence(operation, true, true), identity);
  }
  // Cleanup is a distinct attempt. Its result cannot replace the outer command's delivery/outcome.
  const auto cleanup = stop();
  std::lock_guard<std::mutex> lock(mutex_);
  return freeze_operation_locked({false, ComplianceError::kControlFailed,
    response ? response->error_code : -1,
    (response ? response->message : response.reason) + "; cleanup: " + cleanup.result.message, status_},
    response.evidence(operation, false, !session_id_.empty()), identity);
}

ComplianceOperationResult JakaNativeForceController::stop()
{
  std::string id;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    id = session_id_;
    if (id.empty())
      return freeze_operation_locked({true, ComplianceError::kNone, 0, "no force session", status_},
        {"STOP", CommandDelivery::kNotSent, CommandOutcome::kNotAttempted, "no force session", false, {}}, {});
  }
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(config_.service_timeout);
  std::string message = "force cleanup not confirmed";
  int code = -1;
  ServiceCallResult last_call;
  CommandIdentity identity;
  do {
    Service::Request request; request.command = Service::Request::STOP; request.session_id = id;
    identity = command_identity({}, request.session_id);
    const auto response = call_mode(request);
    last_call = response;
    if (!response) message = response.reason;
    if (response) {
      message = response->message; code = response->error_code;
      // A driver watchdog may already have stopped this lease. Only an empty
      // lease plus measured disabled mode can confirm that cleanup is complete.
      bool strict=false;
      {std::lock_guard<std::mutex> lock(mutex_); strict=request_.require_release_confirmation;}
      if (response->mode_valid && !response->force_control_enabled &&
        (response->session_id.empty() || (strict && response->session_id==id && response->stop_confirmed))) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (response->session_id.empty()) {++generation_;session_id_.clear();}
        status_ = ComplianceStatus::kStopped;
        return freeze_operation_locked({true, ComplianceError::kNone, 0, message, status_},
          response.evidence("STOP", true, !session_id_.empty()), identity);
      }
      if (!response->session_id.empty() && response->session_id != id) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  } while (std::chrono::steady_clock::now() < deadline);
  std::lock_guard<std::mutex> lock(mutex_);
  status_ = ComplianceStatus::kFault;
  return freeze_operation_locked({false, ComplianceError::kControlFailed, code, message, status_},
    last_call.evidence("STOP", false, !session_id_.empty()), identity);
}

ComplianceFeedback JakaNativeForceController::feedback() const
{
  if(config_.sources && !config_.sources->status().confirmed) {ComplianceFeedback f;f.stale=true;f.status=ComplianceStatus::kFault;return f;}
  const auto topic=wrench_->latest();
  std::lock_guard<std::mutex> lock(mutex_);
  const auto mode=mode_response_;
  const auto now=std::chrono::steady_clock::now();
  const bool strict=request_.require_release_confirmation && !session_id_.empty();
  ComplianceFeedback result;
  result.status=status_;
  result.used_monotonic_ns=massage_msgs::host_clock::monotonic_ns();
  result.receive_monotonic_ns=mode_receive_monotonic_ns_;
  result.ros_clock_type=static_cast<int32_t>(ros_clock_->get_clock_type());
  if (mode) {
    result.response_send_monotonic_ns=mode->response_send_monotonic_ns;
    result.response_send_unix_ns=mode->response_send_unix_ns;
    result.release_active=mode->release_active;
    result.stop_confirmed=mode->stop_confirmed;
    result.configuration_restored=mode->configuration_restored;
    result.unloaded=mode->unloaded;
    result.separated=mode->separated;
    result.session_id=mode->session_id;
  }
  const bool aligned_state=strict || (mode && mode->read_batch.batch_id>0 &&
    mode->read_batch.feedback_source=="state_sdk");
  if (aligned_state) {
    // Only the aligned SDK batch may support a strict contact decision. An
    // invalid batch stays stale; external topics cannot repair its evidence.
    result.feedback_source="state_sdk";
    if (!mode) return result;
    result.read_batch=mode->read_batch;
    const auto &batch=result.read_batch;
    const bool same_clock=!batch.host_id.empty() &&
      batch.host_id==massage_msgs::host_clock::host_id() && !batch.boot_id.empty() &&
      batch.boot_id==massage_msgs::host_clock::boot_id();
    result.age=result.tcp_age=result.mode_age=same_clock && batch.start_monotonic_ns>0 ?
      (result.used_monotonic_ns-batch.start_monotonic_ns)*1e-9 :
      std::numeric_limits<double>::infinity();
    result.mode_valid=batch.valid && batch.mode_valid && mode->mode_valid && batch.batch_id>0 &&
      !batch.reader_instance_id.empty() && batch.feedback_source=="state_sdk" &&
      batch.session_id==session_id_ && mode->session_id==session_id_ &&
      batch.end_monotonic_ns>=batch.start_monotonic_ns &&
      batch.end_monotonic_ns<=result.used_monotonic_ns &&
      massage_msgs::FeedbackTimingPolicy::accepts(result.used_monotonic_ns-batch.start_monotonic_ns,
        massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.feedback_timeout));
    result.force_enabled=batch.force_enabled;
    result.wrench=mode->world_wrench;
    result.wrench_stamp_nanoseconds=batch.start_unix_ns;
    for (std::size_t i=0;i<3;++i) result.tcp_position[i]=mode->tcp_position_mm[i]*0.001;
    for (std::size_t i=0;i<6;++i) {
      result.joint_names.push_back("joint_"+std::to_string(i+1));
      result.joint_positions.push_back(batch.joint_position_rad[i]);
    }
    result.stale=!result.mode_valid || !batch.joints_valid;
  } else {
    result.wrench=topic.sample.values;
    result.wrench_stamp_nanoseconds=topic.sample.stamp_nanoseconds;
    // A topic header is a ROS host-read proxy. It is not sensor source time.
    result.age=topic.source_age;
    result.tcp_position=tcp_position_;
    result.tcp_age=tcp_time_==std::chrono::steady_clock::time_point{} ?
      std::numeric_limits<double>::infinity() : std::chrono::duration<double>(now-tcp_time_).count();
    result.joint_names=latest_joints_.name;
    result.joint_positions=latest_joints_.position;
    result.stale=topic.stale || !topic.received || result.wrench_stamp_nanoseconds<=0 ||
      result.age<0 || result.age>config_.feedback_timeout ||
      joints_time_==std::chrono::steady_clock::time_point{} ||
      std::chrono::duration<double>(now-joints_time_).count()>config_.feedback_timeout;
    if (mode) {
      result.mode_age=(massage_msgs::host_clock::unix_ns()-mode->sampled_at_unix_ns)*1e-9;
      result.mode_valid=mode->mode_valid && mode->sampled_at_unix_ns>0 &&
        result.mode_age>=0 && result.mode_age<=config_.feedback_timeout &&
        mode->session_id==session_id_;
      result.force_enabled=mode->force_control_enabled;
    }
  }
  result.stale |= result.joint_names.empty() ||
    result.joint_names.size()!=result.joint_positions.size();
  for (double value:result.wrench) result.stale |= !std::isfinite(value);
  for (double value:result.joint_positions) result.stale |= !std::isfinite(value);
  if (aligned_state) for (double value:result.tcp_position) result.stale |= !std::isfinite(value);
  bool fault=mode && (!mode->success || mode->faulted || mode->stopping) &&
    (status_==ComplianceStatus::kActive || mode->release_active);
  // Driver recovery_required also records a normal strict lease's future release
  // obligation. It is expected only for this exact active/releasing owner.
  const bool owns_strict_release_obligation = strict && mode &&
    mode->session_id == session_id_ &&
    (status_ == ComplianceStatus::kActive || mode->release_active);
  const bool unexpected_recovery = mode && mode->recovery_required &&
    !owns_strict_release_obligation;
  fault |= mode && (mode->faulted || mode->stopping || unexpected_recovery);
  if (status_==ComplianceStatus::kActive || strict) {
    for (std::size_t i=0;i<initial_joints_.name.size();++i) {
      const auto found=std::find(result.joint_names.begin(),result.joint_names.end(),initial_joints_.name[i]);
      const auto index=static_cast<std::size_t>(found-result.joint_names.begin());
      if (found==result.joint_names.end() || index>=result.joint_positions.size() ||
        i>=initial_joints_.position.size() ||
        std::abs(result.joint_positions[index]-initial_joints_.position[i])>request_.max_joint_displacement)
        fault=true;
    }
    for (std::size_t i=0;i<6;++i)
      if (std::abs(result.wrench[i])>request_.max_absolute_wrench[i]) fault=true;
  }
  if (status_==ComplianceStatus::kActive && (!result.mode_valid || !result.force_enabled)) fault=true;
  if (fault) result.status=ComplianceStatus::kFault;
  return result;
}
void JakaNativeForceController::wait_for_feedback(int64_t after_read_ns,double maximum_wait_s) const {
  std::unique_lock<std::mutex> lock(mutex_);
  feedback_changed_.wait_for(lock,std::chrono::duration<double>(maximum_wait_s),[&]{
    return !mode_response_ || source_fault_ || mode_response_->read_batch.start_monotonic_ns!=after_read_ns;
  });
}
JakaNativeForceController::~JakaNativeForceController()
{
  mode_timer_->cancel();service_callbacks_.reset();feedback_callbacks_.reset();
  if (pending_state_) state_client_->remove_pending_request(pending_state_->future);
}
void JakaNativeForceController::adopt_mode_locked(const Service::Response::SharedPtr & response)
{
  if (!response || source_fault_) return;
  if (mode_response_) {
    const auto &old=mode_response_->read_batch, &next=response->read_batch;
    if(!old.reader_instance_id.empty() && (next.reader_instance_id!=old.reader_instance_id || next.host_id!=old.host_id || next.boot_id!=old.boot_id)) {
      source_fault_=true;mode_response_.reset();status_=ComplianceStatus::kFault;return;
    }
    if (!next.reader_instance_id.empty() && next.reader_instance_id==old.reader_instance_id &&
      (next.batch_id<old.batch_id || next.start_monotonic_ns<old.start_monotonic_ns)) return;
    if (next.reader_instance_id.empty() && old.reader_instance_id.empty() &&
      response->sampled_at_unix_ns<mode_response_->sampled_at_unix_ns) return;
  }
  if (response->session_id==session_id_ ||
    (response->session_id.empty() && !response->force_control_enabled)) {
    mode_response_=response;
    mode_receive_monotonic_ns_=massage_msgs::host_clock::monotonic_ns();
    feedback_changed_.notify_all();
  }
}
void JakaNativeForceController::refresh_mode()
{
  const auto now=std::chrono::steady_clock::now();
  if(config_.sources && !config_.sources->status().confirmed) {
    std::lock_guard<std::mutex> lock(mutex_);mode_response_.reset();return;
  }
  if (pending_state_) {
    const auto waited_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(now-pending_state_->sent_at).count();
    // The response callback validates its actual host receive time. A ready
    // response must not expire merely because this 20 ms timer ran later.
    if (pending_state_->future.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
      pending_state_.reset();
    } else if (!massage_msgs::FeedbackTimingPolicy::accepts(waited_ns,
        massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.state_response_timeout))) {
      const auto generation = pending_state_->generation;
      state_client_->remove_pending_request(pending_state_->future);pending_state_.reset();
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation==generation_) mode_response_.reset();
    } else return;
  }
  if (!state_client_->service_is_ready()) return;
  std::string session;
  std::uint64_t generation;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_command_pending_) return;
    session=session_id_;generation=generation_;
  }
  auto command=std::make_shared<Service::Request>();
  command->command=Service::Request::STATE;command->session_id=session;
  auto future=state_client_->async_send_request(command,
    [this, issued=now, generation, session](
        rclcpp::Client<Service>::SharedFuture response) {
      const auto waited_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now()-issued).count();
      std::lock_guard<std::mutex> lock(mutex_);
      if (mode_command_pending_ || generation!=generation_ || session!=session_id_) return;
      if (massage_msgs::FeedbackTimingPolicy::accepts(waited_ns,
          massage_msgs::FeedbackTimingPolicy::nanoseconds(config_.state_response_timeout))) {
        const auto canonical = response.get();
        reconcile_completion_locked(canonical, generation, session);
        adopt_mode_locked(canonical);
      } else mode_response_.reset();
    });
  pending_state_.emplace(PendingModeRead{std::move(future), now, std::move(session), generation});
}
bool JakaNativeForceController::reconcile_completion_locked(
  const Service::Response::SharedPtr &response, std::uint64_t read_generation,
  const std::string &requested_session)
{
  if (!pending_completion_ || !response || source_fault_ || mode_command_pending_)
    return false;
  const auto &pending = *pending_completion_;
  const auto &target = pending.original_command.target_session_id;
  if (!target || *target != session_id_ || requested_session != *target ||
    pending.generation != generation_ || read_generation != pending.generation)
    return false;
  if (!complete_read_is_valid(*response, config_.feedback_timeout))
    return false;
  const bool release_finished = response->session_id.empty() && response->read_batch.session_id.empty() &&
    response->force_disabled && !response->force_control_enabled && !response->read_batch.force_enabled &&
    response->stop_confirmed && response->configuration_restored && response->unloaded && response->separated;
  if (!release_finished || response->faulted || response->stopping || response->motion_active ||
    response->release_active || response->recovery_required)
    return false;
  const auto &batch = response->read_batch;
  // Do not clear identity before generic adoption would reject this response.
  // A transient foreign reader must fault/retain debt, never be hidden by a later proof.
  if (mode_response_) {
    const auto &adopted = mode_response_->read_batch;
    if (!adopted.reader_instance_id.empty() &&
      (adopted.reader_instance_id != batch.reader_instance_id ||
       adopted.host_id != batch.host_id || adopted.boot_id != batch.boot_id))
      return false;
    if (batch.batch_id <= adopted.batch_id || batch.start_monotonic_ns <= adopted.start_monotonic_ns)
      return false;
  }
  if (!same_complete_read_source(pending.before, batch) || batch.batch_id <= pending.before.batch_id ||
    batch.start_monotonic_ns <= pending.before.start_monotonic_ns ||
    batch.start_monotonic_ns <= pending.submitted_monotonic_ns)
    return false;
  // This is later read evidence, never a rewrite of the frozen UNKNOWN return.
  // Advance the generation only after this callback's proof has been accepted.
  ++generation_;
  session_id_.clear();
  status_ = ComplianceStatus::kStopped;
  pending_completion_.reset();
  return true;
}

ComplianceOperationResult JakaNativeForceController::release_command(uint8_t command)
{
  const bool complete=command==Service::Request::COMPLETE_RELEASE;
  const char *operation=complete ? "COMPLETE_RELEASE" : "BEGIN_RELEASE";
  std::string id;
  std::optional<PendingCompletion> candidate;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    id=session_id_;
    if (id.empty())
      return freeze_operation_locked({false,ComplianceError::kControlFailed,0,
        "no retained contact session",status_},
        {operation, CommandDelivery::kNotSent, CommandOutcome::kRejected,
         "no retained contact session", false, {}}, {});
    if (complete && request_.require_release_confirmation && mode_response_ &&
      !source_fault_ && complete_read_is_valid(*mode_response_, config_.feedback_timeout)) {
      const auto &baseline = *mode_response_;
      const auto &batch = baseline.read_batch;
      const bool original_releasing_owner = baseline.session_id == id && batch.session_id == id &&
        baseline.release_active && !baseline.force_control_enabled && !batch.force_enabled;
      const bool expected_reference = batch.tool_id == request_.expected_tool_id &&
        batch.user_frame_id == 0 && batch.torque_reference == 1 &&
        (batch.force_frame == 0 || batch.force_frame == 1);
      if (original_releasing_owner && expected_reference)
        candidate = PendingCompletion{command_identity({}, id), generation_ + 1, 0, batch};
    }
  }
  Service::Request request;request.command=command;request.session_id=id;
  const auto identity=command_identity({}, request.session_id);
  const auto response=call_mode(request);
  const bool ok=response && response->success && response->mode_valid && !response->force_control_enabled &&
    (complete ? response->session_id.empty() && response->configuration_restored && response->unloaded && response->separated :
    response->session_id==id && response->release_active);
  std::lock_guard<std::mutex> lock(mutex_);
  if (ok) {
    status_=ComplianceStatus::kStopped;
    if (complete) {++generation_;session_id_.clear();pending_completion_.reset();}
  } else if (complete && candidate && response.delivery == CommandDelivery::kUnknown &&
    response.submitted_monotonic_ns > 0 && candidate->generation == generation_ && session_id_ == id) {
    candidate->submitted_monotonic_ns = response.submitted_monotonic_ns;
    pending_completion_ = std::move(candidate);
  }
  return freeze_operation_locked({ok,ok ? ComplianceError::kNone : ComplianceError::kControlFailed,
    response ? response->error_code : -1,response ? response->message : response.reason,status_},
    response.evidence(operation, ok, !session_id_.empty()), identity);
}
ComplianceOperationResult JakaNativeForceController::begin_release()
{return release_command(Service::Request::BEGIN_RELEASE);}
ComplianceOperationResult JakaNativeForceController::complete_release()
{return release_command(Service::Request::COMPLETE_RELEASE);}
bool JakaNativeForceController::reset()
{return reset_with_result().result.success;}
ComplianceOperationResult JakaNativeForceController::reset_with_result()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!session_id_.empty())
    return freeze_operation_locked({false, ComplianceError::kControlFailed, 0,
      "reset blocked: retained force session=" + session_id_ + "; guarded recovery required", status_},
      {"RESET", CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, true, {}}, {});
  if (status_ == ComplianceStatus::kActive)
    return freeze_operation_locked({false, ComplianceError::kAlreadyActive, 0,
      "reset blocked: force control active", status_},
      {"RESET", CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, false, {}}, {});
  status_ = ComplianceStatus::kIdle;
  return freeze_operation_locked({true, ComplianceError::kNone, 0, "native force backend reset", status_},
    {"RESET", CommandDelivery::kNotSent, CommandOutcome::kSucceeded, {}, false, {}}, {});
}
ComplianceOperationResult JakaNativeForceController::update_reference_with_result(
    const ComplianceReference &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return freeze_operation_locked({false, ComplianceError::kUnsupportedOperation, 0,
    "native force backend does not accept nominal joint references", status_},
    {"REFERENCE", CommandDelivery::kNotSent, CommandOutcome::kRejected, {}, !session_id_.empty(), {}}, {});
}
ComplianceStatus JakaNativeForceController::status() const
{std::lock_guard<std::mutex> lock(mutex_); return status_;}
std::string JakaNativeForceController::session_id() const
{std::lock_guard<std::mutex> lock(mutex_); return session_id_;}
}
