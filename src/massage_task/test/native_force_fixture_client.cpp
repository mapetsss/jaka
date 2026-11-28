// 无图形界面 MuJoCo 测试夹具的集成探测入口，不用于启动真机。
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_task/native_contact_motion_executor.hpp"

using namespace massage_motion;
using namespace massage_task;
using namespace std::chrono_literals;
namespace {
void require(bool value, const std::string & message) {if (!value) throw std::runtime_error(message);}
class FixturePlanner : public IMotionPlanner {
public:
  PlanResult plan(const MotionRequest &) override {PlanResult result; return result;}
};
PlanResult plan(bool circular) {
  PlanResult p; p.success = true;
  PlannedMotionSegment s; s.request_id = circular ? "fixture_circle" : "fixture_search";
  s.motion_type = circular ? MotionType::kCirc : MotionType::kLin;
  s.velocity_scale = .05; s.acceleration_scale = .1; s.desired_cartesian_speed_m_s = .005;
  s.trajectory.joint_trajectory.joint_names = {"joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"};
  trajectory_msgs::msg::JointTrajectoryPoint point; point.positions = std::vector<double>(6,0);
  s.trajectory.joint_trajectory.points.push_back(point); point.time_from_start.sec = 3;
  s.trajectory.joint_trajectory.points.push_back(point);
  PoseTarget target; target.pose.header.frame_id = "world"; target.pose.pose.orientation.w = 1;
  target.pose.pose.position.z = .008;
  if (circular) {
    CircularTarget circle; circle.goal_pose = target.pose; circle.interim_pose = target.pose;
    circle.goal_pose.pose.position.x = .002;
    circle.interim_pose.pose.position.x = .001; circle.interim_pose.pose.position.y = .001;
    circle.circle_count = 2; s.target = circle;
  } else s.target = target;
  p.trajectory = s.trajectory; p.execution_segments.push_back(s); return p;
}
}
int main(int argc, char ** argv) {
  // 直接运行时不得继承在线驱动的通信域；仅由隔离夹具运行入口
  // 在创建任何 ROS 对象之前提供此确认。
  const char * fixture_domain = std::getenv("JAKA_FIXTURE_DOMAIN_ID");
  const char * ros_domain = std::getenv("ROS_DOMAIN_ID");
  const char * localhost = std::getenv("ROS_LOCALHOST_ONLY");
  int domain = -1;
  try {
    if (!fixture_domain || !ros_domain || !localhost || std::string(localhost) != "1" ||
      std::string(fixture_domain) != ros_domain) throw std::invalid_argument("domain agreement missing");
    std::size_t consumed = 0;
    domain = std::stoi(fixture_domain, &consumed);
    if (consumed != std::string(fixture_domain).size() || domain < 1 || domain > 101 || domain == 66)
      throw std::invalid_argument("invalid fixture domain");
  } catch (const std::exception &) {
    std::cerr << "Use the isolated native_force_fixture_bridge runner; refusing ROS initialization\n";
    return 2;
  }
  rclcpp::InitOptions options;
  options.set_domain_id(static_cast<std::size_t>(domain));
  rclcpp::init(argc, argv, options);
  const bool expect_fault = argc > 1 && std::string(argv[1]) == "over_force";
  auto node = std::make_shared<rclcpp::Node>("native_force_fixture_client");
  rclcpp::executors::SingleThreadedExecutor spinner; spinner.add_node(node);
  std::thread thread([&] {spinner.spin();});
  massage_jaka::JakaNativeForceConfig fc;
  fc.service = "/fixture/force"; fc.wrench_topic = "/fixture/wrench";
  fc.wrench_frame = "world"; fc.joint_topic = "/fixture/joints";
  fc.damping[2] = 10; fc.compliance_speed_mm_s = 5; fc.approach_speed_mm_s = 5;
  fc.angular_speed_rad_s = .1; fc.service_timeout = 1; fc.feedback_timeout = .2;
  auto force = std::make_shared<massage_jaka::JakaNativeForceController>(node, fc);
  int exit_code = 0;
  try {
    const auto ready_deadline = std::chrono::steady_clock::now()+3s;
    while (force->feedback().stale && std::chrono::steady_clock::now()<ready_deadline)
      std::this_thread::sleep_for(10ms);
    require(!force->feedback().stale, "fixture feedback unavailable");
    auto publishers = node->get_publishers_info_by_topic("/fixture/joints");
    const auto discovery_deadline = std::chrono::steady_clock::now() + 1s;
    const auto fixture_publisher_ready = [&publishers] {
      return publishers.size() == 1 && publishers.front().node_name() == "native_force_fixture" &&
             publishers.front().node_namespace() == "/";
    };
    // Fast DDS 可能先发现端点，随后才收到节点名称元数据。
    // 端点归属仍未知时，不发送任何控制请求。
    while (!fixture_publisher_ready() && std::chrono::steady_clock::now() < discovery_deadline) {
      std::this_thread::sleep_for(10ms);
      publishers = node->get_publishers_info_by_topic("/fixture/joints");
    }
    for (const auto & publisher : publishers)
      std::cout << "Fixture joint publisher: " << publisher.node_namespace() << publisher.node_name() << '\n';
    require(fixture_publisher_ready(),
      "unexpected fixture joint feedback source");
    ComplianceRequest request; request.request_id = "fixture_session";
    request.enabled_axes[2] = true; request.target_wrench[2] = -2;
    request.max_absolute_wrench = {5,5,5,1,1,1}; request.max_joint_displacement = .2;
    request.max_linear_displacement = .03; request.timeout = 12;
    auto start = force->start(request); require(start.result.success, start.result.message);
    massage_jaka::JakaNativeCartesianExecutorConfig cc;
    cc.action_name = "/fixture/motion"; cc.rapid_rate_service = "/fixture/rapid";
    cc.joint_state_topic = "/fixture/joints"; cc.action_server_timeout = 1;
    cc.force_session_id = [force] {return force->session_id();};
    auto backend = std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node, cc);
    auto free_config = cc; free_config.force_session_id = {};
    massage_jaka::JakaNativeCartesianExecutor free_space(node, free_config);
    // 这些测试客户端在发布者已运行后创建；测试运动前，
    // 先等待 DDS 发现完成及首个 200 Hz 采样到达。
    std::this_thread::sleep_for(100ms);
    NativeContactMotionExecutor contact(backend, std::make_shared<FixturePlanner>(), force);
    bool reached_contact = false;
    auto search = contact.execute(plan(false), [&] {
      const auto f = force->feedback();
      if (f.stale || f.status != ComplianceStatus::kActive) return ContactMotionDecision::kFault;
      if (f.wrench[2] >= .1) {reached_contact = true; return ContactMotionDecision::kStop;}
      return ContactMotionDecision::kContinue;
    });
    require(search.success && reached_contact, "native search failed: " + search.message);
    const auto force_deadline = std::chrono::steady_clock::now()+4s;
    double measured = 0;
    do {
      const auto f = force->feedback();
      require(!f.stale && f.status == ComplianceStatus::kActive, "force lost while establishing contact");
      measured = f.wrench[2];
      if (std::abs(measured-2) <= .15) break;
      std::this_thread::sleep_for(10ms);
    } while (std::chrono::steady_clock::now()<force_deadline);
    require(std::abs(measured-2)<=.15, "target force was not established");
    auto circle = contact.execute(plan(true), [&] {
      const auto f = force->feedback();
      return f.stale || f.status != ComplianceStatus::kActive || f.wrench[2]>5 ?
        ContactMotionDecision::kFault : ContactMotionDecision::kContinue;
    });
    require(circle.success != expect_fault, "unexpected circular contact result: " + circle.message);
    const auto stopped = force->stop(); require(stopped.result.success, stopped.result.message);
    require(force->session_id().empty(), "force lease was not released");
    const auto p = plan(false);
    ExecutionRequest retreat;
    retreat.request_id = "fixture_retreat"; retreat.robot_trajectory = p.trajectory;
    retreat.has_motion_semantics = true; retreat.motion_type = MotionType::kLin;
    auto target = std::get<PoseTarget>(p.execution_segments[0].target);
    target.pose.pose.position.z = .035;
    retreat.motion_target = target; retreat.velocity_scale = .05;
    retreat.acceleration_scale = .1; retreat.timeout = 8;
    const auto released = free_space.execute(retreat); require(released.success, released.message);
    require(force->feedback().wrench[2]<.05, "contact force remained after retreat");
    std::cout << "FIXTURE PASS: search -> target force -> " << (expect_fault ? "overforce cancel" : "two circles")
      << " -> confirmed disable -> retreat; no real robot or SDK used\n";
  } catch (const std::exception & error) {
    std::cerr << "FIXTURE FAIL: " << error.what() << '\n';
    force->stop(); exit_code = 1;
  }
  spinner.cancel(); thread.join(); spinner.remove_node(node); rclcpp::shutdown();
  return exit_code;
}
