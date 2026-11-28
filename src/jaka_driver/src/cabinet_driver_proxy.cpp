#include "../cabinet/protocol.hpp"
#include "massage_msgs/action/execute_point_table.hpp"
#include "massage_msgs/action/execute_cartesian_move.hpp"
#include "massage_msgs/action/descend_to_force.hpp"
#include "massage_msgs/srv/native_force_control.hpp"
#include "massage_msgs/srv/get_rapid_rate.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/msg/robot_msg.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include <atomic>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>

namespace jc = jaka_driver::cabinet;
namespace
{
using Table = massage_msgs::action::ExecutePointTable;
using Move = massage_msgs::action::ExecuteCartesianMove;
using Descent = massage_msgs::action::DescendToForce;
using Native = massage_msgs::srv::NativeForceControl;
std::string identity(const rclcpp_action::GoalUUID &uuid)
{
  std::ostringstream text;
  for (const auto byte : uuid)
    text << std::hex << std::setfill('0') << std::setw(2) << unsigned(byte);
  return text.str();
}
geometry_msgs::msg::PoseStamped ros_pose(const Json::Value &raw)
{
  const auto p = jc::six(raw);
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = "world";
  result.pose.position.x = p[0] * .001; result.pose.position.y = p[1] * .001; result.pose.position.z = p[2] * .001;
  tf2::Quaternion q; q.setRPY(p[3], p[4], p[5]);
  result.pose.orientation.x = q.x(); result.pose.orientation.y = q.y();
  result.pose.orientation.z = q.z(); result.pose.orientation.w = q.w();
  return result;
}
class Proxy : public rclcpp::Node
{
public:
  Proxy() : Node("jaka_driver")
  {
    const auto host = declare_parameter<std::string>("cabinet_host", "192.0.2.10");
    const auto port = declare_parameter<int>("cabinet_port", 39001);
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in endpoint{}; endpoint.sin_family = AF_INET; endpoint.sin_port = htons(port);
    if (::inet_pton(AF_INET, host.c_str(), &endpoint.sin_addr) != 1 ||
        ::connect(fd_, reinterpret_cast<sockaddr *>(&endpoint), sizeof(endpoint)))
      throw std::runtime_error("cannot connect cabinet executor; no SDK fallback/login attempted");
    int no_delay = 1;
    setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay));
    timeval timeout{2, 0};
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    state_service_ = create_service<Native>("/jaka_driver/native_force_control",
        [this](const Native::Request::SharedPtr request, Native::Response::SharedPtr response) {
          if (request->command != Native::Request::STATE)
          {
            response->message = "cabinet force mode is owned by the complete task";
            return;
          }
          try { fill_state(rpc(command("state")), *response); }
          catch (const std::exception &e) { response->message = e.what(); }
        }, rmw_qos_profile_services_default, callback_group_);
    stop_service_ = create_service<std_srvs::srv::Trigger>("/jaka_driver/stop_move",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          try
          {
            rpc(command("stop"));
            stop_receipt_ = massage_msgs::host_clock::monotonic_ns();
            response->success = true; response->message = "stop request processed; await physical confirmation";
          }
          catch (const std::exception &e) { response->message = e.what(); }
        }, rmw_qos_profile_services_default, callback_group_);
    rapid_service_ = create_service<massage_msgs::srv::GetRapidRate>("/jaka_driver/get_rapid_rate",
        [this](const massage_msgs::srv::GetRapidRate::Request::SharedPtr,
               massage_msgs::srv::GetRapidRate::Response::SharedPtr response) {
          try
          {
            const auto v = rpc(command("rapid_rate"));
            response->rapid_rate = v["rapid_rate"].asDouble();
            response->approach_linear_speed_limit_mm_s = v["linear"].asDouble();
            response->approach_angular_speed_limit_rad_s = v["angular"].asDouble();
            response->approach_limit_valid = response->success = true;
          }
          catch (const std::exception &e) { response->message = e.what(); }
        }, rmw_qos_profile_services_default, callback_group_);
    robot_ = create_publisher<massage_msgs::msg::RobotMsg>("/jaka_driver/robot_states", 10);
    joints_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS());
    table_ = action<Table>("/jaka_driver/execute_point_table", "start");
    descent_ = action<Descent>("/jaka_driver/descend_to_force", "prepare");
    move_ = action<Move>("/jaka_driver/execute_cartesian_move", "move");
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      try { Native::Response state; fill_state(rpc(command("state")), state); }
      catch (const std::exception &) {}
    });
  }
  ~Proxy() override
  {
    closing_ = true;
    if (worker_.joinable()) worker_.join();
    ::close(fd_);
  }
private:
  Json::Value command(const char *name)
  {
    Json::Value v; v["command"] = name; return v;
  }
  Json::Value rpc(Json::Value request, bool return_rejection = false)
  {
    std::lock_guard<std::mutex> lock(network_mutex_);
    if (disconnected_)
      throw std::runtime_error("cabinet connection lost; automatic reconnect/replay disabled");
    const auto before = massage_msgs::host_clock::monotonic_ns();
    Json::Value response;
    try
    {
      jc::send_json(fd_, request);
      response = jc::receive_json(fd_);
      if (!response["ok"].isBool())
        throw std::runtime_error("cabinet response has no valid acknowledgement");
    }
    catch (...)
    {
      disconnected_ = true;
      ::shutdown(fd_, SHUT_RDWR);
      throw;
    }
    // A negative acknowledgement is an application rejection, not a broken
    // transport. In particular a rejected read must not stop an active job.
    if (!response["ok"].asBool() && !return_rejection)
      throw std::runtime_error(response["error"].asString());
    const auto &raw = response["actual"];
    const auto relative_start = raw["read_start_ns"].asInt64() - response["request_received_ns"].asInt64();
    // Cabinet receive cannot precede host send: conservative host read window.
    response["proxy_read_start_ns"] = Json::Int64(before + relative_start);
    response["proxy_read_end_ns"] = Json::Int64(massage_msgs::host_clock::monotonic_ns());
    return response;
  }

  void fill_state(const Json::Value &v, Native::Response &out)
  {
    const auto &s = v["actual"];
    auto &b = out.read_batch;
    b.host_id = massage_msgs::host_clock::host_id(); b.boot_id = massage_msgs::host_clock::boot_id();
    b.reader_instance_id = s["source"].asString();
    b.feedback_source = "cabinet_sdk_proxy";
    b.batch_id = s["sequence"].asUInt64();
    b.start_monotonic_ns = v["proxy_read_start_ns"].asInt64();
    b.end_monotonic_ns = v["proxy_read_end_ns"].asInt64();
    b.valid = b.joints_valid = b.tool_valid = b.robot_state_valid = s["valid"].asBool();
    b.mode_valid = s["mode_valid"].asBool(); b.force_enabled = s["force_enabled"].asBool();
    b.tool_id = s["tool_id"].asInt(); b.user_frame_id = s["user_frame_id"].asInt();
    b.force_frame = s["force_frame"].asInt(); b.torque_reference = s["torque_reference"].asInt();
    if (b.valid)
    {
      b.tcp_raw_mm_rad = jc::six(s["pose"]); b.joint_position_rad = jc::six(s["joints"]);
      b.tool_tcp_mm_rad = jc::six(s["tool"]); b.compensated_wrench_raw = jc::six(s["raw_wrench"]);
      out.world_wrench = jc::six(s["wrench"]);
      std::copy_n(b.tcp_raw_mm_rad.begin(), 3, out.tcp_position_mm.begin());
    }
    b.robot_powered = s["powered"].asBool(); b.robot_enabled = s["enabled"].asBool();
    b.robot_motion_allowed = s["motion_allowed"].asBool(); b.robot_idle = s["idle"].asBool();
    b.sensor_health_available = b.sensor_healthy = b.valid; b.sensor_status = 1;
    out.success = b.valid; out.mode_valid = b.mode_valid; out.force_control_enabled = b.force_enabled;
    out.motion_active = v["busy"].asBool(); out.recovery_required = v["recovery_required"].asBool();
    out.force_disabled = b.mode_valid && !b.force_enabled;
    out.stop_confirmed = b.valid && b.robot_idle && !s["servo_enabled"].asBool();
    out.control_released = !out.motion_active && !out.recovery_required && out.stop_confirmed && out.force_disabled;
    out.configuration_restored = v.get("configuration_restored", out.control_released).asBool();
    out.stop_move_response_monotonic_ns = stop_receipt_;
    out.message = s["error"].asString();
    massage_msgs::msg::RobotMsg safety;
    safety.host_id = b.host_id; safety.boot_id = b.boot_id; safety.reader_instance_id = b.reader_instance_id;
    safety.session_epoch = 1; safety.feedback_sequence = b.batch_id;
    safety.read_start_monotonic_ns = b.start_monotonic_ns; safety.read_end_monotonic_ns = b.end_monotonic_ns;
    safety.safety_valid = b.valid; safety.motion_state = b.robot_idle ? 0 : 3;
    safety.power_state = b.robot_powered ? 1 : 0; safety.servo_state = b.robot_enabled ? 1 : 0;
    safety.controller_code = s["controller_code"].asInt();
    safety.collision_state = s["collision_state"].asInt();
    robot_->publish(safety);
    if (b.joints_valid)
    {
      sensor_msgs::msg::JointState joints;
      const auto age = std::max<std::int64_t>(0, massage_msgs::host_clock::monotonic_ns() - b.start_monotonic_ns);
      joints.header.stamp = rclcpp::Time(now().nanoseconds() - age);
      for (unsigned i = 0; i < 6; ++i)
      { joints.name.push_back("joint_" + std::to_string(i + 1)); joints.position.push_back(b.joint_position_rad[i]); }
      joints_->publish(joints);
    }
  }
  template<class Action>
  typename rclcpp_action::Server<Action>::SharedPtr action(const std::string &name, const std::string &operation)
  {
    using Handle = rclcpp_action::ServerGoalHandle<Action>;
    return rclcpp_action::create_server<Action>(this, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename Action::Goal>) {
        bool expected = false;
        return !closing_ && active_.compare_exchange_strong(expected, true) ?
            rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
      }, [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this, operation](std::shared_ptr<Handle> handle) {
        if (worker_.joinable()) worker_.join();
        worker_ = std::thread([this, operation, handle] {
          auto result = std::make_shared<typename Action::Result>();
          const auto id = identity(handle->get_goal_id());
          bool start_attempted = false;
          bool loaded = false;
          std::string cabinet_identity = id;
          try
          {
            auto request = command(operation.c_str()); request["task_id"] = id;
            if constexpr (std::is_same_v<Action, Table>)
            {
              const auto &goal = *handle->get_goal();
              request["task_id"] = goal.task_id; request["technique"] = goal.technique;
              cabinet_identity = goal.task_id;
              Json::Value table;
              table["task_id"] = goal.task_id; table["technique"] = goal.technique;
              table["tool_id"] = goal.tool_id; table["tool"] = jc::array(goal.tool_tcp_mm_rad);
              table["translation_tolerance_mm"] = goal.translation_tolerance_mm;
              table["rotation_tolerance_rad"] = goal.rotation_tolerance_rad;
              for (const auto &p : goal.points)
              {
                Json::Value item;
                item["pose"] = jc::array(p.pose_mm_rad); item["stage"] = p.stage;
                item["cycle"] = Json::UInt64(p.cycle); item["stage_end"] = p.stage_end;
                item["cycle_end"] = p.cycle_end; table["points"].append(item);
              }
              auto load = command("load"); load["table"] = table;
              rpc(load);
              loaded = true;
            }
            else if constexpr (std::is_same_v<Action, Descent>)
              request["target_force_n"] = handle->get_goal()->target_force_n;
            else
            {
              const auto &goal = *handle->get_goal();
              if (goal.motion_type != Move::Goal::LINEAR || goal.linear_cycle_count || goal.circle_count ||
                  !goal.force_session_id.empty() || !goal.guarded_position_id.empty())
                throw std::runtime_error("cabinet preparation adapter accepts a single position LIN only");
              request["target"] = jc::array(goal.target_pose); request["speed"] = goal.speed;
              request["acceleration"] = goal.acceleration; request["timeout"] = goal.timeout;
              request["translation_tolerance"] = goal.translation_tolerance;
              request["rotation_tolerance"] = goal.rotation_tolerance;
            }
            if (handle->is_canceling() || closing_)
              throw std::runtime_error("canceled before cabinet task start");
            start_attempted = true;
            const auto admission = rpc(request, /* return_rejection = */ true);
            if (!admission["ok"].asBool())
            {
              start_attempted = false;
              throw std::runtime_error(admission["error"].asString());
            }
            bool cancel_sent = false;
            Json::Value state;
            do
            {
              if ((handle->is_canceling() || closing_) && !cancel_sent)
              {
                auto cancel = command("cancel"); cancel["task_id"] = request["task_id"];
                rpc(cancel); cancel_sent = true;
              }
              std::this_thread::sleep_for(std::chrono::milliseconds(10));
              state = rpc(command("state"));
              if (state["task_id"] != request["task_id"])
                throw std::runtime_error("cabinet task identity changed");
              if constexpr (std::is_same_v<Action, Table>)
              {
                auto feedback = std::make_shared<Table::Feedback>();
                feedback->submitted_points = state["submitted_points"].asUInt64();
                feedback->completed_cycles = state["completed_cycles"].asUInt64();
                feedback->stage = state["stage"].asString();
                feedback->endpoint_confirmed = state["endpoint_confirmed"].asBool(); handle->publish_feedback(feedback);
              }
            } while (state["busy"].asBool());
            result->success = state["success"].asBool(); result->message = state["message"].asString();
            result->stop_confirmed = state["stop_confirmed"].asBool();
            if constexpr (std::is_same_v<Action, Table>)
            {
              result->error_code = state["error_code"].asString(); result->submitted_points = state["submitted_points"].asUInt64();
              result->completed_cycles = state["completed_cycles"].asUInt64();
              result->force_disabled = state["force_disabled"].asBool();
              result->configuration_restored = state["configuration_restored"].asBool();
              result->control_released = state["control_released"].asBool(); result->recovery_required = state["recovery_required"].asBool();
              result->actual_pose_valid = state["actual"]["valid"].asBool();
              if (result->actual_pose_valid) result->actual_pose_mm_rad = jc::six(state["actual"]["pose"]);
              result->peak_force_n = state["peak_force_n"].asDouble();
            }
            else if constexpr (std::is_same_v<Action, Descent>)
            {
              result->error_code = state["error_code"].asString(); result->recovery_required = state["recovery_required"].asBool();
              result->target_reached = state["target_reached"].asBool(); result->actual_pose_valid = state["actual_pose_valid"].asBool();
              result->initial_pose_valid = state["initial_pose_valid"].asBool();
              if (result->initial_pose_valid) result->initial_pose = ros_pose(state["initial_pose"]);
              if (result->actual_pose_valid) result->actual_pose = ros_pose(state["preparation_actual"]["pose"]);
              const auto &s = state["preparation_actual"];
              result->initial_force_n = state["initial_force_n"].asDouble(); result->observed_force_n = state["observed_force_n"].asDouble();
              result->peak_force_n = state["peak_force_n"].asDouble(); result->travel_mm = state["travel_mm"].asDouble();
              result->elapsed_s = state["elapsed_s"].asDouble();
              result->observation_source = massage_msgs::host_clock::host_id() + "/" + massage_msgs::host_clock::boot_id() + "/" + s["source"].asString();
              result->initial_batch_id = state["initial_batch_id"].asUInt64(); result->actual_batch_id = s["sequence"].asUInt64();
              result->tool_id = s["tool_id"].asInt(); result->user_frame_id = s["user_frame_id"].asInt();
              result->tool_tcp_mm_rad = jc::six(s["tool"]); result->force_frame = s["force_frame"].asInt();
              result->torque_reference = s["torque_reference"].asInt();
            }
            else
              result->sdk_error_code = result->success ? 0 : -1;
          }
          catch (const std::exception &e)
          {
            result->success = false; result->message = e.what();
            if constexpr (!std::is_same_v<Action, Move>) result->recovery_required = true;
            if (!start_attempted)
            {
              try
              {
                if (loaded)
                {
                  auto cancel = command("cancel"); cancel["task_id"] = cabinet_identity; rpc(cancel);
                }
                const auto fresh = rpc(command("state"));
                const auto &actual = fresh["actual"];
                result->stop_confirmed = actual["valid"].asBool() && actual["idle"].asBool() &&
                    !actual["servo_enabled"].asBool() && !fresh["busy"].asBool();
                if constexpr (std::is_same_v<Action, Table>)
                {
                  result->force_disabled = actual["mode_valid"].asBool() && !actual["force_enabled"].asBool();
                  result->configuration_restored = fresh.get("configuration_restored", true).asBool();
                  result->control_released = result->stop_confirmed && result->force_disabled &&
                      !fresh["recovery_required"].asBool();
                  result->recovery_required = !result->control_released;
                }
                else if constexpr (std::is_same_v<Action, Descent>)
                  result->recovery_required = !result->stop_confirmed;
              }
              catch (...) {}
            }
          }
          // A following preparation Goal may arrive as soon as the result is
          // received. Release admission first; its worker joins this publisher.
          active_ = false;
          try
          {
            if (handle->is_canceling()) handle->canceled(result);
            else if (result->success) handle->succeed(result);
            else handle->abort(result);
          }
          catch (const std::exception &e)
          {
            RCLCPP_WARN(get_logger(), "cabinet terminal delivery unavailable: %s", e.what());
          }
        });
      });
  }
  int fd_{-1};
  bool disconnected_{false};
  std::mutex network_mutex_;
  std::atomic_bool closing_{false}, active_{false};
  std::atomic<std::int64_t> stop_receipt_{0};
  std::thread worker_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Service<Native>::SharedPtr state_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::Service<massage_msgs::srv::GetRapidRate>::SharedPtr rapid_service_;
  rclcpp::Publisher<massage_msgs::msg::RobotMsg>::SharedPtr robot_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp_action::Server<Table>::SharedPtr table_;
  rclcpp_action::Server<Move>::SharedPtr move_;
  rclcpp_action::Server<Descent>::SharedPtr descent_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<Proxy>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node); executor.spin();
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("cabinet_driver_proxy"), "%s", e.what());
    rclcpp::shutdown(); return 2;
  }
  rclcpp::shutdown();
}
