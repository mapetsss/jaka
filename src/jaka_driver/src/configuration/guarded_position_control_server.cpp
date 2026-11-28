#include "jaka_driver/guarded_position_control_server.hpp"
#include "jaka_driver/native_force_geometry.hpp"
#include "jaka_driver/sensor_health.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace jaka_driver
{
GuardedPositionControlServer::GuardedPositionControlServer(
    const rclcpp::Node::SharedPtr &node, JAKAZuRobot &robot, std::atomic<bool> &logged,
    std::atomic<ControlOwner> &owner, std::mutex &mutex,
    std::shared_ptr<DriverReadIdentity> read_identity)
    : robot_(robot), logged_(logged), mutex_(mutex),
      session_(
          owner, [this] { return logged_.load() ? robot_.motion_abort() : -1; },
          [] { return massage_msgs::host_clock::monotonic_ns(); }),
      node_(node)
{
  enabled_ = node->declare_parameter<bool>("guarded_position_enabled", false);
  healthy_status_codes_ = node->has_parameter("ft_healthy_status_codes")
                              ? node->get_parameter("ft_healthy_status_codes").as_integer_array()
                              : node->declare_parameter<std::vector<int64_t>>(
                                    "ft_healthy_status_codes", std::vector<int64_t>{});
  read_identity_ =
      read_identity ? std::move(read_identity) : std::make_shared<DriverReadIdentity>();
  command_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  monitor_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto qos = rmw_qos_profile_services_default;
  qos.depth = 1;
  service_ = node->create_service<Service>(
      "/jaka_driver/guarded_position_control",
      [this](std::shared_ptr<Service::Request> q, std::shared_ptr<Service::Response> r)
      { callback(q, r); }, qos, command_group_);
  timer_ = node->create_wall_timer(
      std::chrono::milliseconds(20),
      [this]
      {
        timer_->cancel();
        monitor();
        timer_->reset();
      },
      monitor_group_);
}
GuardedPositionControlServer::~GuardedPositionControlServer()
{
  timer_->cancel();
  std::lock_guard<std::mutex> lock(mutex_);
  if (session_.active())
  {
    session_.stop(session_.id());
    RCLCPP_ERROR(node_->get_logger(),
                 "Position guard retained on shutdown; external stop/recovery required");
  }
}
int GuardedPositionControlServer::request_stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!session_.active())
    return -1;
  auto r = session_.stop(session_.id());
  if (logged_.load())
  {
    read_observation_locked(0);
    session_.observe(read_batch_, last_world_wrench_);
  }
  return r.success ? 0 : -2;
}
void GuardedPositionControlServer::monitor()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!session_.active())
    return;
  if (!logged_.load())
  {
    session_.invalidate("SDK login lost");
    return;
  }
  read_observation_locked(0);
  session_.observe(read_batch_, last_world_wrench_);
}
GuardedPositionSession::Result GuardedPositionControlServer::begin_motion_locked(
    const std::string &id, uint8_t purpose, const std::string &command,
    const std::array<double, 6> &target, double speed, double accel, double rapid, double tol,
    double rot)
{
  if (!enabled_ || !logged_.load())
    return {false, "position guard disabled or SDK unavailable"};
  read_observation_locked(0);
  auto r = session_.observe(read_batch_, last_world_wrench_);
  if (!r.success)
    return r;
  return session_.begin_motion(id, purpose, command, target, speed, accel, rapid, tol, rot);
}
GuardedPositionSession::Result
GuardedPositionControlServer::check_motion_locked(const std::string &id, uint8_t purpose)
{
  if (!logged_.load())
    return session_.invalidate("SDK login lost");
  read_observation_locked(0);
  auto r = session_.observe(read_batch_, last_world_wrench_);
  return r.success ? session_.check_motion(id, purpose) : r;
}
GuardedPositionSession::Result
GuardedPositionControlServer::end_motion_locked(const std::string &id)
{
  if (!logged_.load())
    return session_.invalidate("SDK login lost");
  read_observation_locked(0);
  auto r = session_.observe(read_batch_, last_world_wrench_);
  return r.success ? session_.end_motion(id) : r;
}
void GuardedPositionControlServer::callback(std::shared_ptr<Service::Request> q,
                                            std::shared_ptr<Service::Response> r)
{
  const auto entered = massage_msgs::host_clock::monotonic_ns();
  std::lock_guard<std::mutex> lock(mutex_);
  const auto fresh = [&]
  {
    const auto n = massage_msgs::host_clock::monotonic_ns();
    return q->host_id == massage_msgs::host_clock::host_id() &&
           q->boot_id == massage_msgs::host_clock::boot_id() && !q->command_id.empty() &&
           q->issued_monotonic_ns > 0 && q->issued_monotonic_ns <= n &&
           q->deadline_monotonic_ns > n &&
           q->deadline_monotonic_ns - q->issued_monotonic_ns <= 10000000000LL;
  };
  if (q->command != Service::Request::STATE)
  {
    auto found = receipts_.find(q->command_id);
    if (found != receipts_.end())
    {
      *r = found->second;
      return;
    }
  }
  GuardedPositionSession::Result result;
  if (q->command != Service::Request::STATE && !fresh())
    result = {false, "missing/foreign/expired same-host command deadline; no write performed"};
  else if (!logged_.load())
    result = {false, "SDK not logged in"};
  else if (q->command != Service::Request::STATE && receipts_.size() >= 4096)
    result = {false, "command receipt capacity reached; no replay eviction permitted"};
  else
  {
    read_observation_locked(massage_msgs::host_clock::monotonic_ns() - entered);
    if (q->command == Service::Request::START)
    {
      if (!enabled_)
        result = {false, "guarded_position_enabled is false"};
      else if (!fresh())
        result = {false, "START expired during physical read; no owner acquired"};
      else
        result = session_.start(*q, read_batch_, last_world_wrench_);
    }
    else if (q->command == Service::Request::STOP)
    {
      session_.observe(read_batch_, last_world_wrench_);
      result = session_.stop(q->guard_id);
      read_observation_locked(0);
      auto observed = session_.observe(read_batch_, last_world_wrench_);
      if (!observed.success)
        result = observed;
    }
    else if (q->command == Service::Request::REGISTER_UPPER ||
             q->command == Service::Request::REGISTER_LOWER)
    {
      const auto observed = session_.observe(read_batch_, last_world_wrench_);
      result =
          observed.success && fresh()
              ? session_.register_endpoint(
                    q->guard_id, q->command == Service::Request::REGISTER_UPPER, q->witness)
              : GuardedPositionSession::Result{false, "fresh physical endpoint guard rejected"};
    }
    else if (q->command == Service::Request::COMPLETE)
    {
      if (!fresh())
        result = {false, "COMPLETE expired during physical read"};
      else
        result = session_.complete(q->guard_id, read_batch_, last_world_wrench_);
    }
    else if (q->command == Service::Request::STATE)
    {
      result = session_.observe(read_batch_, last_world_wrench_);
      if (!q->guard_id.empty() && session_.active() && q->guard_id != session_.id())
        result = {false, "STATE requested a foreign guard identity"};
    }
    else
      result = {false, "unknown guarded position command"};
    // START response is independent of its preflight and owns actual new mode evidence.
    if (q->command == Service::Request::START && result.success)
    {
      read_observation_locked(0);
      auto observed = session_.observe(read_batch_, last_world_wrench_);
      if (!observed.success)
        result = observed;
    }
  }
  session_.fill(*r);
  r->success = result.success;
  r->error_code = result.success ? 0 : -2;
  r->message = result.message;
  r->command_id = q->command_id;
  r->response_send_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
  r->response_send_unix_ns = massage_msgs::host_clock::unix_ns();
  if (q->command != Service::Request::STATE && !q->command_id.empty() && receipts_.size() < 4096)
    receipts_.emplace(q->command_id, *r);
}
void GuardedPositionControlServer::read_observation_locked(int64_t lock_wait_ns)
{
  // Before contact and after ownership return, STATE produces a new complete
  // observation. It never re-labels a previous strict batch with a new mode.
  auto &b = read_batch_;
  b = massage_msgs::msg::FeedbackReadBatch{};
  b.host_id = massage_msgs::host_clock::host_id();
  b.boot_id = massage_msgs::host_clock::boot_id();
  b.reader_instance_id = read_identity_->measurement_instance_id();
  b.feedback_source = "state_sdk";
  b.session_id = "";
  b.batch_id = ++read_identity_->next_batch;
  b.start_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
  b.start_unix_ns = massage_msgs::host_clock::unix_ns();
  b.sensor_clock_domain = "unknown";
  b.lock_wait_ns = lock_wait_ns;
  const auto read = [&](const char *name, auto operation)
  {
    b.signal_names.emplace_back(name);
    b.signal_start_monotonic_ns.push_back(massage_msgs::host_clock::monotonic_ns());
    const int ret = operation();
    b.signal_end_monotonic_ns.push_back(massage_msgs::host_clock::monotonic_ns());
    b.signal_error_codes.push_back(ret);
    return ret;
  };
  BOOL enabled = FALSE;
  CartesianPose pose{};
  JointValue joints{};
  TorqSensorData wrench{};
  int tool_before = -1, tool_after = -1, world_after = -1;
  CartesianPose tool_data{}, tool_after_data{};
  FTFrameType before = FTFrame_Tool, after = FTFrame_Tool;
  int reference = -1, reference_after = -1, world = -1;
  int ret = read("mode", [&] { return robot_.get_ft_ctrl_mode(&enabled); });
  b.mode_valid = ret == 0;
  b.force_enabled = enabled != FALSE;
  if (!ret)
    ret = read("get_tool_id", [&] { return robot_.get_tool_id(&tool_before); });
  if (!ret)
    ret = read("get_tool_data", [&] { return robot_.get_tool_data(tool_before, &tool_data); });
  if (!ret)
    ret = read("get_user_frame_id", [&] { return robot_.get_user_frame_id(&world); });
  if (!ret)
    ret = read("get_tcp_position", [&] { return robot_.get_tcp_position(&pose); });
  if (!ret)
  {
    ret = read("get_joint_position", [&] { return robot_.get_joint_position(&joints); });
    b.joints_valid = ret == 0;
  }
  if (!ret)
    ret = read("get_ft_ctrl_frame", [&] { return robot_.get_ft_ctrl_frame(&before); });
  if (!ret)
    ret = read("get_torque_ref_point", [&] { return robot_.get_torque_ref_point(&reference); });
  if (!ret)
  {
    ret = read("get_torque_sensor_data", [&] { return robot_.get_torque_sensor_data(3, &wrench); });
    set_sensor_health(b,
                      sensor_health(ret, wrench.status, wrench.errorCode, healthy_status_codes_));
  }
  if (!ret)
    ret = read("get_ft_ctrl_frame", [&] { return robot_.get_ft_ctrl_frame(&after); });
  if (!ret)
    ret =
        read("get_torque_ref_point", [&] { return robot_.get_torque_ref_point(&reference_after); });
  if (!ret)
    ret = read("get_tool_id_after", [&] { return robot_.get_tool_id(&tool_after); });
  if (!ret)
    ret = read("get_tool_data_after",
               [&] { return robot_.get_tool_data(tool_after, &tool_after_data); });
  if (!ret)
    ret = read("get_user_frame_id_after", [&] { return robot_.get_user_frame_id(&world_after); });
  RobotStatus_simple status{};
  MotionStatus motion{};
  ProgramState program = PROGRAM_IDLE;
  BOOL drag = FALSE;
  int state_ret =
      read("get_robot_status_simple", [&] { return robot_.get_robot_status_simple(&status); });
  if (!state_ret)
    state_ret = read("get_motion_status", [&] { return robot_.get_motion_status(&motion); });
  if (!state_ret)
    state_ret = read("get_program_state", [&] { return robot_.get_program_state(&program); });
  if (!state_ret)
    state_ret = read("is_in_drag_mode", [&] { return robot_.is_in_drag_mode(&drag); });
  b.robot_state_valid = state_ret == 0;
  b.robot_powered = b.robot_state_valid && status.powered_on;
  b.robot_enabled = b.robot_state_valid && status.enabled;
  b.robot_motion_allowed = b.robot_powered && b.robot_enabled && !status.errcode &&
                           program == PROGRAM_IDLE && !drag && !motion.isInCollision &&
                           !motion.isInEstop && !motion.isOnLimit;
  b.robot_idle = b.robot_motion_allowed && motion.inpos && !motion.queue && !motion.active_queue;
  b.end_monotonic_ns = massage_msgs::host_clock::monotonic_ns();
  b.end_unix_ns = massage_msgs::host_clock::unix_ns();
  b.force_frame = static_cast<int>(after);
  b.torque_reference = reference;
  b.tcp_raw_mm_rad = {pose.tran.x, pose.tran.y, pose.tran.z, pose.rpy.rx, pose.rpy.ry, pose.rpy.rz};
  b.tool_id = tool_before;
  b.user_frame_id = world;
  b.tool_tcp_mm_rad = {tool_data.tran.x, tool_data.tran.y, tool_data.tran.z,
                       tool_data.rpy.rx, tool_data.rpy.ry, tool_data.rpy.rz};
  const std::array<double, 6> after_tcp = {tool_after_data.tran.x, tool_after_data.tran.y,
                                           tool_after_data.tran.z, tool_after_data.rpy.rx,
                                           tool_after_data.rpy.ry, tool_after_data.rpy.rz};
  b.tool_valid = !ret && tool_before >= 0 && tool_before == tool_after && world == world_after &&
                 b.tool_tcp_mm_rad == after_tcp &&
                 std::all_of(b.tool_tcp_mm_rad.begin(), b.tool_tcp_mm_rad.end(),
                             [](double value) { return std::isfinite(value); });
  b.compensated_wrench_raw = {wrench.data.fx, wrench.data.fy, wrench.data.fz,
                              wrench.data.tx, wrench.data.ty, wrench.data.tz};
  for (std::size_t i = 0; i < 6; ++i)
    b.joint_position_rad[i] = joints.jVal[i];
  const auto converted =
      configured_wrench_at_tcp(pose, b.compensated_wrench_raw, static_cast<int>(after), reference);
  b.valid = !ret && b.tool_valid && world == 0 && before == after && reference == reference_after &&
            converted.has_value();
  last_tcp_mm_ = {pose.tran.x, pose.tran.y, pose.tran.z};
  if (b.valid)
    last_world_wrench_ = *converted;
  else
    last_world_wrench_.fill(std::numeric_limits<double>::quiet_NaN());
  last_sample_ns_ = b.valid ? b.start_unix_ns : 0;
}

} // namespace jaka_driver
