#include "massage_jaka/guarded_position_controller.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <algorithm>
#include <cmath>
#include <future>
namespace massage_jaka
{
using namespace massage_motion;
JakaGuardedPositionController::JakaGuardedPositionController(rclcpp::Node::SharedPtr node,
                                                             std::string name,
                                                             std::chrono::milliseconds timeout)
    : timeout_(timeout)
{
  if (!node || name.empty() || timeout.count() <= 0 || timeout.count() > 10000)
    throw std::invalid_argument("invalid guarded position client configuration");
  callbacks_ = std::make_unique<ExecutionCallbackExecutor>(node);
  client_ =
      node->create_client<Service>(name, rmw_qos_profile_services_default, callbacks_->group());
}
JakaGuardedPositionController::Reply JakaGuardedPositionController::call(Service::Request &q) const
{
  q.host_id = massage_msgs::host_clock::host_id();
  q.boot_id = massage_msgs::host_clock::boot_id();
  q.issued_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
  q.deadline_monotonic_ns = q.issued_monotonic_ns +
                            std::chrono::duration_cast<std::chrono::nanoseconds>(timeout_).count();
  q.command_id = massage_msgs::host_clock::instance_id();
  try
  {
    if (!client_->wait_for_service(timeout_))
      return {{}, CommandDelivery::kNotSent, "guard service unavailable"};
  }
  catch (const std::exception &e)
  {
    return {{}, CommandDelivery::kNotSent, e.what()};
  }
  // Discovery cannot extend the already assigned write deadline.
  if (massage_msgs::host_clock::monotonic_ns() >= q.deadline_monotonic_ns)
    return {{}, CommandDelivery::kNotSent, "command expired during discovery"};
  try
  {
    auto future = client_->async_send_request(std::make_shared<Service::Request>(q));
    const auto remaining = std::chrono::nanoseconds(q.deadline_monotonic_ns -
                                                    massage_msgs::host_clock::monotonic_ns());
    if (future.wait_for(remaining) != std::future_status::ready)
    {
      client_->remove_pending_request(future);
      return {{}, CommandDelivery::kUnknown, "guard command outcome unknown; identity retained"};
    }
    auto r = future.get();
    if (!r || r->command_id != q.command_id)
      return {{}, CommandDelivery::kUnknown, "guard command receipt identity mismatch"};
    return {r, CommandDelivery::kReplyReceived, r->message};
  }
  catch (const std::exception &e)
  {
    return {{}, CommandDelivery::kUnknown, e.what()};
  }
}
GuardedPositionState JakaGuardedPositionController::decode(const Reply &reply) const
{
  GuardedPositionState s;
  s.feedback = unavailable_compliance_feedback();
  s.message = reply.reason;
  if (!reply.value)
    return s;
  const auto &r = *reply.value;
  const auto &b = r.read_batch;
  const auto now = massage_msgs::host_clock::monotonic_ns();
  std::lock_guard<std::mutex> lock(mutex_);
  s.active = r.active;
  s.guard_id = r.guard_id;
  s.completed_guard_id = r.completed_guard_id;
  s.motion_stopped = r.motion_stopped;
  s.completion_confirmed = r.completion_confirmed;
  auto &f = s.feedback;
  f.read_batch = b;
  f.feedback_source = b.feedback_source;
  f.session_id = b.session_id;
  f.receive_monotonic_ns = now;
  f.used_monotonic_ns = now;
  f.response_send_monotonic_ns = r.response_send_monotonic_ns;
  f.response_send_unix_ns = r.response_send_unix_ns;
  f.age = f.tcp_age = f.mode_age =
      (b.host_id == massage_msgs::host_clock::host_id() &&
       b.boot_id == massage_msgs::host_clock::boot_id() && b.start_monotonic_ns > 0)
          ? (now - b.start_monotonic_ns) * 1e-9
          : INFINITY;
  const bool source = !b.reader_instance_id.empty() &&
                      (reader_.empty() || (reader_ == b.reader_instance_id && host_ == b.host_id &&
                                           boot_ == b.boot_id));
  const bool physical_reads_complete =
      b.valid && b.mode_valid && b.joints_valid && b.tool_valid && b.robot_state_valid;
  const bool sensor_is_healthy =
      b.sensor_health_available && b.sensor_healthy && !b.sensor_error_code;
  const bool canonical_source_matches =
      source && b.batch_id && b.feedback_source == "state_sdk" && b.session_id.empty();
  const bool read_interval_valid =
      b.end_monotonic_ns >= b.start_monotonic_ns && b.end_monotonic_ns <= now;
  const bool feedback_within_deadline = f.age >= 0 && f.age <= feedback_timeout_s_;
  // These groups only read immutable fields. Preserve the same admission
  // predicate while keeping physical completeness, identity and timing distinct.
  bool valid = physical_reads_complete && sensor_is_healthy && canonical_source_matches &&
               read_interval_valid && feedback_within_deadline;
  const auto size = b.signal_names.size();
  valid &= size && b.signal_error_codes.size() == size &&
           b.signal_start_monotonic_ns.size() == size && b.signal_end_monotonic_ns.size() == size;
  for (const char *required :
       {"mode", "get_tcp_position", "get_joint_position", "get_ft_ctrl_frame",
        "get_torque_ref_point", "get_torque_sensor_data", "get_tool_id", "get_tool_data",
        "get_user_frame_id", "get_robot_status_simple", "get_motion_status", "get_program_state",
        "is_in_drag_mode"})
    valid &=
        std::find(b.signal_names.begin(), b.signal_names.end(), required) != b.signal_names.end();
  if (valid)
    for (size_t i = 0; i < size; ++i)
      valid &= !b.signal_error_codes[i] && b.signal_start_monotonic_ns[i] >= b.start_monotonic_ns &&
               b.signal_end_monotonic_ns[i] >= b.signal_start_monotonic_ns[i] &&
               b.signal_end_monotonic_ns[i] <= b.end_monotonic_ns;
  f.mode_valid = valid && b.mode_valid;
  f.force_enabled = b.force_enabled;
  f.stop_confirmed = r.motion_stopped;
  f.configuration_restored = r.configuration_unchanged;
  f.unloaded = r.unloaded;
  f.separated = r.separated;
  f.wrench = r.world_wrench;
  f.wrench_stamp_nanoseconds = b.start_unix_ns;
  for (size_t i = 0; i < 3; ++i)
    f.tcp_position[i] = b.tcp_raw_mm_rad[i] * .001;
  for (size_t i = 0; i < 6; ++i)
  {
    f.joint_names.push_back("joint_" + std::to_string(i + 1));
    f.joint_positions.push_back(b.joint_position_rad[i]);
    valid &= std::isfinite(f.wrench[i]) && std::isfinite(b.compensated_wrench_raw[i]) &&
             std::isfinite(b.tcp_raw_mm_rad[i]) && std::isfinite(b.joint_position_rad[i]);
  }
  f.stale = !valid;
  f.status = r.faulted  ? ComplianceStatus::kFault
             : r.active ? ComplianceStatus::kActive
                        : ComplianceStatus::kIdle;

  s.upper_registered = r.upper_registered;
  s.lower_registered = r.lower_registered;
  const auto endpoint =
      [&](const massage_msgs::msg::FeedbackReadBatch &batch, const std::array<double, 6> &world)
  {
    auto e = unavailable_compliance_feedback();
    e.read_batch = batch;
    e.feedback_source = batch.feedback_source;
    e.session_id = batch.session_id;
    e.used_monotonic_ns = now;
    e.receive_monotonic_ns = now;
    e.response_send_monotonic_ns = r.response_send_monotonic_ns;
    e.response_send_unix_ns = r.response_send_unix_ns;
    e.age = e.tcp_age = e.mode_age =
        batch.start_monotonic_ns > 0 ? (now - batch.start_monotonic_ns) * 1e-9 : INFINITY;
    e.mode_valid = batch.valid && batch.mode_valid;
    e.force_enabled = batch.force_enabled;
    e.wrench = world;
    e.wrench_stamp_nanoseconds = batch.start_unix_ns;
    e.stale = !batch.valid || e.age < 0 || e.age > feedback_timeout_s_;
    for (size_t i = 0; i < 3; ++i)
      e.tcp_position[i] = batch.tcp_raw_mm_rad[i] * .001;
    for (size_t i = 0; i < 6; ++i)
    {
      e.joint_names.push_back("joint_" + std::to_string(i + 1));
      e.joint_positions.push_back(batch.joint_position_rad[i]);
    }
    return e;
  };
  // Pending watchdog crossings are meaningful before registration; decode their
  // exact historical batch/world values without promoting the registered flags.
  s.upper_feedback = endpoint(r.upper_witness, r.upper_world_wrench);
  s.lower_feedback = endpoint(r.lower_witness, r.lower_world_wrench);
  s.success = r.success && valid && (!r.active || id_.empty() || r.guard_id == id_);
  if (!valid)
    s.message += "; canonical physical observation unavailable or stale";
  if (valid && reader_.empty())
  {
    reader_ = b.reader_instance_id;
    host_ = b.host_id;
    boot_ = b.boot_id;
  }
  // Reconcile only an independent read for the exact original completion identity.
  if (valid && pending_complete_ns_ && b.start_monotonic_ns > pending_complete_ns_ &&
      !id_.empty() && !r.active && r.guard_id.empty() && r.completed_guard_id == id_ &&
      r.completion_confirmed && r.motion_stopped && r.configuration_unchanged && r.unloaded &&
      r.separated && !b.force_enabled && !r.faulted)
  {
    id_.clear();
    pending_complete_ns_ = 0;
  }
  return s;
}
GuardedPositionState JakaGuardedPositionController::state() const
{
  Service::Request q;
  q.command = Service::Request::STATE;
  {
    std::lock_guard<std::mutex> l(mutex_);
    q.guard_id = id_;
  }
  return decode(call(q));
}
GuardedPositionOperation JakaGuardedPositionController::start(const GuardedPositionRequest &r)
{
  {
    std::lock_guard<std::mutex> l(mutex_);
    if (!id_.empty())
    {
      GuardedPositionOperation result;
      result.evidence = {"START",
                         CommandDelivery::kNotSent,
                         CommandOutcome::kRejected,
                         "previous position responsibility retained",
                         true,
                         {}};
      return result;
    }
    id_ = r.guard_id;
    feedback_timeout_s_ = r.protection.feedback_timeout;
    purpose_ = 0;
    pending_complete_ns_ = 0;
  }
  Service::Request q;
  q.command = q.START;
  q.guard_id = r.guard_id;
  q.task_id = r.task_id;
  q.revision = r.revision;
  q.origin = r.origin.read_batch;
  q.contact_threshold_n = r.contact_threshold_n;
  q.target_force_n = r.target_force_n;
  q.compressive_force_sign = r.protection.compressive_force_sign;
  const auto &p = r.protection;
  q.mode_switch_confirmed = p.mode_switch_confirmed;
  q.sensor_frame_confirmed = p.sensor_frame_confirmed;
  q.expected_tool_id = p.expected_tool_id;
  q.surface_position_m = p.surface_position;
  q.surface_uncertainty_m = p.surface_uncertainty;
  q.minimum_release_clearance_m = p.minimum_release_clearance;
  q.maximum_press_depth_m = p.maximum_press_depth;
  q.maximum_lateral_displacement_m = p.maximum_lateral_displacement;
  q.maximum_linear_displacement_m = p.max_linear_displacement;
  q.maximum_joint_displacement_rad = p.max_joint_displacement;
  q.maximum_sensor_wrench = p.maximum_sensor_wrench;
  q.maximum_world_wrench = p.max_absolute_wrench;
  q.timeout_s = p.timeout;
  q.feedback_timeout_s = p.feedback_timeout;
  q.maximum_feedback_gap_s = r.maximum_feedback_gap_s;
  q.maximum_down_distance_m = r.maximum_down_distance_m;
  q.down_speed_m_s = r.down_speed_m_s;
  q.down_acceleration_m_s2 = r.down_acceleration_m_s2;
  q.return_speed_m_s = r.return_speed_m_s;
  q.return_acceleration_m_s2 = r.return_acceleration_m_s2;
  q.position_tolerance_m = r.position_tolerance_m;
  q.rotation_tolerance_rad = r.rotation_tolerance_rad;
  q.release_force_threshold = p.release_force_threshold;
  q.release_torque_threshold = p.release_torque_threshold;
  q.release_confirmation_duration_s = p.release_confirmation_duration;
  q.release_timeout_s = p.release_timeout;
  const auto reply = call(q);
  auto s = decode(reply);
  const bool ok = s.success && s.active && s.guard_id == r.guard_id && !s.feedback.force_enabled;
  // Only explicit rejection/no-write can clear a candidate START. Unknown keeps it.
  if (!ok && (reply.delivery == CommandDelivery::kNotSent ||
              (reply.value && !reply.value->active && reply.value->guard_id.empty())))
  {
    std::lock_guard<std::mutex> l(mutex_);
    if (id_ == r.guard_id)
      id_.clear();
  }
  const bool debt = !guard_id().empty();
  const auto outcome = ok                                            ? CommandOutcome::kSucceeded
                       : reply.delivery == CommandDelivery::kUnknown ? CommandOutcome::kUnknown
                       : reply.delivery == CommandDelivery::kNotSent ? CommandOutcome::kNotAttempted
                       : !debt && reply.value && !reply.value->success ? CommandOutcome::kRejected
                                                                       : CommandOutcome::kFailed;
  ComplianceOperationEvidence e{"START",   reply.delivery, outcome,
                                s.message, debt,           {q.command_id, r.guard_id}};
  return {ok, e, s};
}
GuardedPositionOperation JakaGuardedPositionController::command(uint8_t command,
                                                                const ComplianceFeedback *witness)
{
  Service::Request q;
  q.command = command;
  if (witness)
    q.witness = witness->read_batch;
  {
    std::lock_guard<std::mutex> l(mutex_);
    q.guard_id = id_;
    if (command == q.COMPLETE)
      pending_complete_ns_ = massage_msgs::host_clock::monotonic_ns();
  }
  const auto reply = call(q);
  auto s = decode(reply);
  const bool complete = command == q.COMPLETE;
  const bool teaching = command == q.REGISTER_UPPER || command == q.REGISTER_LOWER;
  const bool ok =
      s.success &&
      (complete ? s.completion_confirmed && !s.active && s.completed_guard_id == q.guard_id
                : s.active && s.guard_id == q.guard_id &&
                      (teaching ? (reply.value &&
                                   (command == q.REGISTER_UPPER ? reply.value->upper_registered
                                                                : reply.value->lower_registered))
                                : s.motion_stopped));
  if (ok && complete)
  {
    std::lock_guard<std::mutex> l(mutex_);
    if (id_ == q.guard_id)
      id_.clear();
    pending_complete_ns_ = 0;
  }
  ComplianceOperationEvidence e{complete                      ? "COMPLETE"
                                : command == q.REGISTER_UPPER ? "REGISTER_UPPER"
                                : command == q.REGISTER_LOWER ? "REGISTER_LOWER"
                                                              : "STOP",
                                reply.delivery,
                                ok ? CommandOutcome::kSucceeded
                                : reply.delivery == CommandDelivery::kUnknown
                                    ? CommandOutcome::kUnknown
                                    : CommandOutcome::kFailed,
                                s.message,
                                !guard_id().empty(),
                                {q.command_id, q.guard_id}};
  return {ok, e, s};
}
GuardedPositionOperation JakaGuardedPositionController::register_upper(const ComplianceFeedback &f)
{
  return command(Service::Request::REGISTER_UPPER, &f);
}
GuardedPositionOperation JakaGuardedPositionController::register_lower(const ComplianceFeedback &f)
{
  return command(Service::Request::REGISTER_LOWER, &f);
}
GuardedPositionOperation JakaGuardedPositionController::stop()
{
  return command(Service::Request::STOP);
}
GuardedPositionOperation JakaGuardedPositionController::complete()
{
  return command(Service::Request::COMPLETE);
}
std::string JakaGuardedPositionController::guard_id() const
{
  std::lock_guard<std::mutex> l(mutex_);
  return id_;
}
void JakaGuardedPositionController::set_motion_purpose(GuardedPositionPurpose p)
{
  std::lock_guard<std::mutex> l(mutex_);
  purpose_ = static_cast<uint8_t>(p);
}
std::pair<std::string, uint8_t> JakaGuardedPositionController::motion_identity() const
{
  std::lock_guard<std::mutex> l(mutex_);
  return {id_, purpose_};
}
} // namespace massage_jaka
