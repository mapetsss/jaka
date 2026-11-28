// 须显式运行的无图形界面集成测试，不注册为自动 CTest。
// 使用正式状态机、MoveIt 规划器及执行器，以及实际 MuJoCo FJT 接口。
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_motion/competitive_motion_planner.hpp"
#include "massage_motion/pose_ik_competitive_planner.hpp"
#include "massage_motion/moveit_trajectory_executor.hpp"
#include "massage_task/massage_task_state_machine.hpp"
#include "massage_task/moveit_technique_trajectory_planner.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
namespace
{
class Observer final : public massage_motion::ITrajectoryExecutor
{
public:
  Observer(rclcpp::Node::SharedPtr node, const std::string & trace_path)
  : node_(node), executor_(node), trace_(trace_path)
  {
    if (!trace_) throw std::runtime_error("cannot create joint trace");
    trace_ << "wall_s,ros_s,segment,owner,q1,q2,q3,q4,q5,q6,max_velocity\n";
    joint_sub_ = node->create_subscription<sensor_msgs::msg::JointState>("/joint_states",
      rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::SharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = *message; received_ = Clock::now();
        trace_ << std::setprecision(12) << std::chrono::duration<double>(received_-began_).count()
               << ',' << message->header.stamp.sec + message->header.stamp.nanosec*1e-9
               << ',' << segment_ << ',' << owner_;
        for (double q : message->position) trace_ << ',' << q;
        trace_ << ',' << max_velocity_locked() << '\n';
      });
    owner_sub_ = node->create_subscription<std_msgs::msg::String>("/massage_mujoco/control_owner",
      rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::String::SharedPtr value) {
        std::lock_guard<std::mutex> lock(mutex_); owner_ = value->data;
      });
    status_sub_ = node->create_subscription<action_msgs::msg::GoalStatusArray>(
      "/execute_trajectory/_action/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](action_msgs::msg::GoalStatusArray::SharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        int64_t newest = -1;
        for (const auto & status : message->status_list) {
          const auto & stamp = status.goal_info.stamp;
          const int64_t time = static_cast<int64_t>(stamp.sec)*1000000000LL + stamp.nanosec;
          if (time >= newest) {newest = time; raw_status_ = status.status;}
        }
      });
  }
  void check_endpoints()
  {
    const auto publishers = node_->get_publishers_info_by_topic("/joint_states");
    if (publishers.size() != 1 || publishers.front().node_name() != "massage_mujoco")
      throw std::runtime_error("unexpected joint feedback source");
    int moveit = 0, simulator = 0;
    for (const auto & peer : node_->get_node_graph_interface()->get_node_names_and_namespaces()) {
      if (peer.first.find("driver") != std::string::npos)
        throw std::runtime_error("driver discovered in simulation domain");
      const auto services = node_->get_service_names_and_types_by_node(peer.first, peer.second);
      if (services.count("/execute_trajectory/_action/send_goal")) {
        if (peer.first != "move_group") throw std::runtime_error("foreign MoveIt execution server");
        ++moveit;
      }
      if (services.count("/jaka_s5_controller/follow_joint_trajectory/_action/send_goal")) {
        if (peer.first != "massage_mujoco") throw std::runtime_error("foreign FJT server");
        ++simulator;
      }
    }
    if (moveit != 1 || simulator != 1) throw std::runtime_error("motion servers not unique/ready");
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_.position.size() != 6 || Clock::now()-received_ > 1s)
      throw std::runtime_error("six-axis feedback missing or stale");
  }
  massage_motion::ExecutionResult execute(const massage_motion::ExecutionRequest & request) override
  {
    check_endpoints();
    {
      std::lock_guard<std::mutex> lock(mutex_); segment_ = request.request_id;
    }
    ++calls;
    technique_active = request.request_id.find("execute_technique") != std::string::npos;
    auto result = executor_.execute(request);
    technique_active = false;
    if (result.success) {
      const auto completed = Clock::now();
      std::this_thread::sleep_for(100ms);
      std::lock_guard<std::mutex> lock(mutex_);
      const auto & trajectory = request.robot_trajectory.joint_trajectory;
      double error = 0;
      for (size_t i = 0; i < trajectory.joint_names.size(); ++i) {
        const auto found = std::find(latest_.name.begin(), latest_.name.end(), trajectory.joint_names[i]);
        if (found == latest_.name.end()) throw std::runtime_error("missing endpoint joint");
        error = std::max(error, std::abs(latest_.position.at(found-latest_.name.begin()) -
          trajectory.points.back().positions.at(i)));
      }
      max_endpoint_error = std::max(max_endpoint_error, error);
      RCLCPP_INFO(node_->get_logger(), "ROUTE_SEGMENT id=%s endpoint_error=%.9f points=%zu",
        request.request_id.c_str(), error, trajectory.points.size());
      if (received_ < completed || error > 0.006) return {false,
        massage_motion::ExecutionError::kExecutionFailed, 0,
        "measured endpoint exceeds 0.006 rad or feedback stale", massage_motion::ExecutionStatus::kFailed, result.evidence, result.responsibility};
    }
    return result;
  }
  bool moving_technique()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return technique_active && owner_ == "FOLLOW_JOINT_TRAJECTORY" && raw_status_ == 2 &&
      Clock::now()-received_ < 1s && max_velocity_locked() > 0.0001;
  }
  bool settled()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return (owner_ == "idle" || owner_ == "IDLE") && Clock::now()-received_ < 1s &&
      latest_.velocity.size() == 6 && max_velocity_locked() < 0.001;
  }
  massage_motion::ExecutionResponsibility execution_responsibility() const override
  {return executor_.execution_responsibility();}
  massage_motion::CancelRequestResult request_cancel() override
  {return executor_.request_cancel();}
  bool cancel() override {return executor_.cancel();}
  int raw_status() {std::lock_guard<std::mutex> lock(mutex_); return raw_status_;}
  massage_motion::ExecutionStatus status() const override {return executor_.status();}
  std::atomic_bool technique_active{false};
  std::atomic_int calls{0};
  double max_endpoint_error{0};
private:
  double max_velocity_locked() const
  {
    double velocity = 0;
    for (double v : latest_.velocity) velocity = std::max(velocity, std::abs(v));
    return velocity;
  }
  rclcpp::Node::SharedPtr node_;
  massage_motion::MoveItTrajectoryExecutor executor_;
  std::mutex mutex_;
  sensor_msgs::msg::JointState latest_;
  std::string owner_, segment_;
  int raw_status_{0};
  Clock::time_point began_{Clock::now()}, received_{};
  std::ofstream trace_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr owner_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr status_sub_;
};
}  // 匿名命名空间

int main(int argc, char ** argv)
{
  const char * domain_text = std::getenv("ROS_DOMAIN_ID");
  const char * local = std::getenv("ROS_LOCALHOST_ONLY");
  char * end = nullptr;
  const long domain = domain_text ? std::strtol(domain_text, &end, 10) : -1;
  if (!domain_text || !end || *end || domain < 1 || domain > 232 || domain == 66 ||
    !local || std::string(local) != "1") return 2;
  rclcpp::InitOptions options; options.set_domain_id(static_cast<size_t>(domain));
  rclcpp::init(argc, argv, options);
  auto node = std::make_shared<rclcpp::Node>("mujoco_route_validation",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor ros(rclcpp::ExecutorOptions(), 3);
  ros.add_node(node);
  std::thread spin([&] {ros.spin();});
  int code = 1;
  std::vector<std::shared_ptr<void>> keepalive;
  try {
    std::string technique, trace_path;
    bool cancel_test = false;
    node->get_parameter("technique", technique); node->get_parameter("trace_path", trace_path);
    node->get_parameter_or("cancel_test", cancel_test, false);
    auto observer = std::make_shared<Observer>(node, trace_path);
    keepalive.push_back(observer);
    std::this_thread::sleep_for(1s);
    observer->check_endpoints();
    massage_motion::PlannerConfig config;
    config.planning_group = "jaka_s5"; config.end_effector_link = "massage_tool_tip";
    config.reference_frame = "world"; config.planning_pipeline = "pilz_industrial_motion_planner";
    auto sdk = std::make_shared<massage_motion::MotionPlanningSdk>(node, config);
    keepalive.push_back(sdk);
    auto competition = std::make_shared<massage_motion::CompetitiveMotionPlanner>(
      std::vector<massage_motion::PlanningSource>{{"motion_sdk", sdk, 5U}});
    keepalive.push_back(competition);
    auto loader = std::make_shared<robot_model_loader::RobotModelLoader>(node, "robot_description", true);
    keepalive.push_back(loader);
    const auto model = loader->getModel();
    if (!model) throw std::runtime_error("robot model unavailable");
    massage_motion::PoseIkCompetitivePlannerConfig ik;
    ik.planning_group = config.planning_group; ik.tip_link = config.end_effector_link;
    ik.ik.maximum_attempts = 32; ik.ik.maximum_unique_candidates = 8;
    auto planner = std::make_shared<massage_motion::PoseIkCompetitivePlanner>(node, competition, model, ik);
    keepalive.push_back(planner);
    auto technique_planner = std::make_shared<massage_task::MoveItTechniqueTrajectoryPlanner>(
      node, planner, .08, .05, 8.0);
    keepalive.push_back(technique_planner);
    auto alignment = std::make_shared<massage_task::MoveItToolAlignmentValidator>(node, model);
    keepalive.push_back(alignment);
    massage_task::MassageTaskStateMachine machine(planner, technique_planner, alignment,
      alignment, observer, nullptr, nullptr, nullptr);
    massage_task::MassageTaskRequest request;
    request.task_id = "full_sim_" + technique;
    if (technique == "press") request.technique = massage_motion::TechniquePathType::kPress;
    else if (technique == "push") request.technique = massage_motion::TechniquePathType::kPush;
    else if (technique == "knead") request.technique = massage_motion::TechniquePathType::kKnead;
    else throw std::runtime_error("invalid technique");
    request.execution_environment = "simulation"; request.execute = true;
    request.execution_mode = massage_task::MassageExecutionMode::kFreeSpace;
    request.standby_target = massage_motion::JointTarget{{-3.160921066038505, 1.6080484013290657,
      -2.6790895150928824, 2.6720179543589007, .027910401738015497, -2.4753825550678896}};
    request.contact_pose.header.frame_id = "world";
    request.contact_pose.pose.position.x = -.471238630147741;
    request.contact_pose.pose.position.y = .156275068796867;
    request.contact_pose.pose.position.z = .281381721182422;
    request.contact_pose.pose.orientation.w = 1;
    request.surface_normal.z = 1; request.surface_tangent.y = 1;
    request.free_space_velocity_scale = .15; request.execution_timing.margin = 8;
    request.push_repetitions = 3; request.return_to_standby = true;
    request.push.direction_y = 1; request.push.length = .08; request.push.speed = .01;
    request.push.sample_period = .02; request.push.maximum_speed = .02;
    request.press.stroke = .004; request.press.cycle_duration = 2; request.press.cycles = 3;
    request.press.sample_period = .02; request.press.maximum_speed = .02;
    request.knead.radius = .01; request.knead.cycle_duration = 4; request.knead.cycles = 3;
    request.knead.sample_period = .02; request.knead.maximum_speed = .02;
    std::atomic_bool done{false}, canceled{false};
    std::atomic_int calls_at_cancel{-1};
    std::thread canceler;
    if (cancel_test) canceler = std::thread([&] {
      while (!done) {
        if (observer->moving_technique()) {
          calls_at_cancel = observer->calls.load();
          canceled = machine.cancel();
          RCLCPP_INFO(node->get_logger(), "ROUTE_CANCEL moving=true accepted=%s", canceled ? "true" : "false");
          break;
        }
        std::this_thread::sleep_for(10ms);
      }
    });
    const auto began = Clock::now();
    massage_task::MassageTaskResult result;
    try {result = machine.run(request);}
    catch (...) {done = true; if (canceler.joinable()) canceler.join(); throw;}
    done = true; if (canceler.joinable()) canceler.join();
    const auto deadline = Clock::now() + 3s;
    while (!observer->settled() && Clock::now() < deadline) std::this_thread::sleep_for(10ms);
    bool stopped = observer->settled();
    std::this_thread::sleep_for(500ms);
    stopped = stopped && observer->settled();
    const bool cancel_terminal = observer->raw_status() == 5 || observer->raw_status() == 6;
    const bool accepted = cancel_test ? (canceled && cancel_terminal && result.primary_error == massage_task::MassageTaskError::kCanceled &&
      result.recovery_succeeded && calls_at_cancel == observer->calls) :
      (result.success && result.completed_technique_cycles == 3 && result.recovery_succeeded);
    std::string states;
    for (const auto state : result.state_trace) states += massage_task::to_string(state) + ",";
    RCLCPP_INFO(node->get_logger(),
      "ROUTE_RESULT technique=%s cancel_test=%s pass=%s task_success=%s recovery=%s stopped=%s "
      "cycles=%zu sent=%d end_error=%.9f elapsed=%.3f primary=%d error=%d raw_status=%d states=%s message=%s",
      technique.c_str(), cancel_test ? "true" : "false", accepted && stopped ? "true" : "false",
      result.success ? "true" : "false", result.recovery_succeeded ? "true" : "false", stopped ? "true" : "false",
      result.completed_technique_cycles, observer->calls.load(), observer->max_endpoint_error,
      std::chrono::duration<double>(Clock::now()-began).count(), static_cast<int>(result.primary_error),
      static_cast<int>(result.error), observer->raw_status(), states.c_str(), result.message.c_str());
    code = accepted && stopped ? 0 : 6;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "ROUTE_FAILURE %s", error.what()); code = 6;
  }
  ros.cancel(); if (spin.joinable()) spin.join();
  ros.remove_node(node);
  // 规划器和姿态校验对象持有模型插件实例；分离回调组后，
  // 须先销毁这些对象，再销毁对应的 RobotModelLoader。
  while (!keepalive.empty()) keepalive.pop_back();
  node.reset(); rclcpp::shutdown();
  return code;
}
