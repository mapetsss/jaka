#include "jaka_driver/force_descent_server.hpp"
#include "jaka_driver/driver_context.hpp"
#include "jaka_driver/stop_control.hpp"
#include "jaka_driver/sdk_diagnostic.hpp"
#include <cmath>
#include <functional>
#include "jaka_driver/compliance_sdk.hpp"
#include "jaka_driver/compliance_server.hpp"
#include "jaka_driver/lifecycle_preparation_server.hpp"
#include "jaka_driver/follow_joint_trajectory_server.hpp"
#include "jaka_driver/native_joint_move_server.hpp"
#include "jaka_driver/native_force_control_server.hpp"
#include "jaka_driver/guarded_position_control_server.hpp"
#include "jaka_driver/native_cartesian_move_server.hpp"
#include <chrono>
#include <clocale>
#include <limits>

using namespace std;

int main(int argc, char *argv[])
{

    setlocale(LC_ALL, "");
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("jaka_driver");
    rclcpp::Rate rate(125); 
    string default_ip;
    jaka_driver::DriverContext context(node->declare_parameter<std::string>("ip", default_ip));
    context.node = node;
    context.ft_frame_id = node->declare_parameter<std::string>("ft_frame_id", "Link_06");
    context.ft_healthy_status_codes=node->declare_parameter<std::vector<int64_t>>("ft_healthy_status_codes",std::vector<int64_t>{});
    context.ft_data_type = node->declare_parameter<int>("ft_data_type", 3);
    context.native_world_wrench_confirmed=node->declare_parameter<bool>("native_world_wrench_confirmed",false);
    if (context.ft_data_type < 0 || context.ft_data_type > 3)
    {
        RCLCPP_FATAL(node->get_logger(), "ft_data_type 必须在 [0, 3] 范围内");
        rclcpp::shutdown();
        return 2;
    }

    // //3.1 End position pose status information reporting
    context.tool_position_pub = node->create_publisher<geometry_msgs::msg::TwistStamped>("/jaka_driver/tool_position", 10);
    // //3.2 Joint status information reporting
    context.joint_position_pub = node->create_publisher<sensor_msgs::msg::JointState>("/jaka_driver/joint_position", 10);
    // 标准话题供 robot_state_publisher、MoveIt 和项目适配层复用。
    context.joint_state_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    // //3.3 Report robot event status information
    context.robot_state_pub = node->create_publisher<massage_msgs::msg::RobotMsg>("/jaka_driver/robot_states", 10);
    context.world_wrench_pub=node->create_publisher<geometry_msgs::msg::WrenchStamped>("/jaka_driver/wrench_world_tcp",rclcpp::SensorDataQoS());
    context.wrench_pub = node->create_publisher<geometry_msgs::msg::WrenchStamped>("/jaka_driver/wrench", 10);
    
    context.lifecycle_server=std::make_shared<jaka_driver::LifecyclePreparationServer>(node,context.robot,context.sdk_logged_in,context.control_owner,context.session_mutex);
    context.lifecycle_preparation=context.lifecycle_server;
    jaka_driver::register_lifecycle_services(*node, context);
    jaka_driver::register_configuration_services(*node, context);
    const auto operation_root=node->declare_parameter<std::string>("compliance_operation_root", "");
    const auto assembly_source=node->declare_parameter<std::string>("compliance_tool_assembly_file", "");
    context.compliance_device=std::make_unique<jaka_driver::JakaComplianceDevice>(context.robot,jaka_driver::compliance_runtime_identity(assembly_source));
    context.compliance_operations=std::make_unique<jaka_driver::ComplianceOperations>(*context.compliance_device,context.session_mutex,context.sdk_logged_in,context.control_owner,operation_root);
    context.controller_diagnostic_pub=node->create_publisher<std_msgs::msg::String>("/jaka_driver/controller_diagnostics",100);
    context.compliance_server=std::make_shared<jaka_driver::ComplianceServer>(node,*context.compliance_operations,context.sdk_callback_group);

    context.trajectory_action_server =
        std::make_shared<jaka_driver::FollowJointTrajectoryServer>(
            node,
            context.robot,
            context.sdk_logged_in,
            context.control_owner,
            context.session_mutex,
            "/jaka_s5_controller/follow_joint_trajectory");
    context.trajectory_server = context.trajectory_action_server;
    context.native_joint_action_server =
        std::make_shared<jaka_driver::NativeJointMoveServer>(
            node,
            context.robot,
            context.sdk_logged_in,
            context.control_owner,
            context.session_mutex,
            "/jaka_driver/execute_joint_move",
            [&context] {return context.compliance_operations->feedback_epoch();});
    context.native_joint_move_server = context.native_joint_action_server;
    context.native_force_server = std::make_shared<jaka_driver::NativeForceControlServer>(
        node, context.robot, context.sdk_logged_in, context.control_owner, context.session_mutex,context.canonical_read_identity);
    context.native_force_control_server = context.native_force_server;
    context.guarded_position_server=std::make_shared<jaka_driver::GuardedPositionControlServer>(
        node,context.robot,context.sdk_logged_in,context.control_owner,context.session_mutex,context.canonical_read_identity);
    context.native_cartesian_action_server =
        std::make_shared<jaka_driver::NativeCartesianMoveServer>(
            node,
            context.robot,
            context.sdk_logged_in,
            context.control_owner,
            context.session_mutex,
            "/jaka_driver/execute_cartesian_move", context.native_force_server->session(),context.guarded_position_server);
    context.native_cartesian_move_server = context.native_cartesian_action_server;
    context.force_descent_server=std::make_shared<jaka_driver::ForceDescentServer>(jaka_driver::ForceDescentResources{
      node,context.robot,context.sdk_logged_in,context.control_owner,context.session_mutex,context.native_force_server});

    // Sampling only transfers ownership. DDS and configuration diagnostic IO run
    // in bounded latest workers and cannot lengthen the SDK critical section.
    const auto steady_ns=[] {return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();};
    const auto publish=[steady_ns](const auto &e,std::size_t index,const auto &pub,const auto &message) {
        const auto start=steady_ns();pub->publish(message);const auto end=steady_ns();
        std::lock_guard<std::mutex> lock(e.trace->mutex);e.trace->publications[index]={start,end};
    };
    context.feedback_dispatcher=std::make_unique<jaka_driver::FeedbackDispatcher>(std::array<jaka_driver::FeedbackDispatcher::Work,3>{
      [&context,publish](const auto &e,uint64_t) {
        const auto &s=e.snapshot;
        if(e.safety_only) {
            if(s.robot_state)publish(e,3,context.robot_state_pub,*s.robot_state);
            return;
        }
        if(s.tool)publish(e,0,context.tool_position_pub,*s.tool);
        if(s.joints){publish(e,1,context.joint_position_pub,*s.joints);publish(e,2,context.joint_state_pub,*s.joints);}
      },
      [&context,publish](const auto &e,uint64_t) {
        if(e.snapshot.wrench)publish(e,4,context.wrench_pub,*e.snapshot.wrench);
        if(e.snapshot.world_wrench)publish(e,5,context.world_wrench_pub,*e.snapshot.world_wrench);
      },
      [&context,publish,last_overwritten=uint64_t{0}](const auto &e,uint64_t overwritten) mutable {
        jaka_driver::log_feedback_robot_state(e.snapshot);
        const auto &snapshot=e.snapshot;
        static rclcpp::Clock diagnostic_clock;
        if (snapshot.tool_error || snapshot.robot_state_error) {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("feedback_snapshot"), diagnostic_clock,
                5000, "SDK feedback read failed: tcp=%d robot_state=%d; failed samples omitted",
                snapshot.tool_error, snapshot.robot_state_error);
        }
        if (snapshot.joint_error)
        {
            RCLCPP_ERROR(rclcpp::get_logger("get_conn_socket_state"),
                         "Connection error or get_joint_position failed, error_code: %d, error: %s",
                         snapshot.joint_error, context.sdk_error_text(snapshot.joint_error).c_str());
        }

        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("feedback_timing"), diagnostic_clock,
            5000, "Feedback timing: lock_wait=%.3f ms, collection_span=%.3f ms, wrench=%.3f ms",
            (e.locked_ns-e.cycle_ns)/1e6,
            (e.collected_ns-e.locked_ns)/1e6,
            snapshot.reads[7] ? snapshot.reads[7]->duration_ms() : std::numeric_limits<double>::quiet_NaN());
        if (e.collected_ns-e.locked_ns>200000000LL) {
            const auto t = [&](std::size_t index) {
                return snapshot.reads[index] ? snapshot.reads[index]->duration_ms() : std::numeric_limits<double>::quiet_NaN();
            };
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("feedback_timing"), diagnostic_clock,
                1000, "SDK reads in slow collection span ms: joint=%.2f tcp=%.2f frame=%.2f motion=%.2f drag=%.2f status=%.2f program=%.2f force=%.2f ft_frame_before=%.2f ref_before=%.2f tool_id=%.2f tool_data=%.2f ref_after=%.2f ft_frame_after=%.2f",
                t(0), t(1), t(2), t(3), t(4), t(5), t(6), t(7), t(8), t(9), t(10), t(11), t(12), t(13));
        }
        auto diagnostic=e.snapshot.diagnostic;
        // Skipped diagnostics are never claimed as complete operation coverage.
        if(overwritten!=last_overwritten)diagnostic.valid=false;
        last_overwritten=overwritten;
        auto event=context.compliance_operations->ingest(diagnostic);
        event["feedback_sequence"]=Json::UInt64(e.sequence);
        event["diagnostic_slot_overwrites"]=Json::UInt64(overwritten);
        event["feedback_dispatcher_healthy"]=context.feedback_dispatcher_view->healthy();
        Json::Value overwrites(Json::arrayValue);
        for(const auto count:context.feedback_dispatcher_view->overwrites())overwrites.append(Json::UInt64(count));
        event["feedback_slot_overwrites_state_force_diagnostic"]=overwrites;
        event["feedback_timing"]=jaka_driver::feedback_timing_json(e.snapshot,e.cycle_ns,e.locked_ns,e.collected_ns,0);
        auto &timing=event["feedback_timing"];
        timing["schema_version"]=2;
        timing["collection_semantics"]="span_including_lock_free_safety_handoff_and_observation_lock_wait";
        timing["safety_handoff_monotonic_ns"]=Json::Int64(e.safety_handoff_ns);
        timing["observation_wait_start_monotonic_ns"]=Json::Int64(e.observation_wait_ns);
        timing["observation_lock_acquired_monotonic_ns"]=Json::Int64(e.observation_locked_ns);
        timing["observation_lock_wait_ms"]=(e.observation_locked_ns-e.observation_wait_ns)/1e6;
        timing["robot_state_delivery_path"]="safety_stage_only";
        timing["observation_skip_reason"]=e.observation_skip_reason;
        Json::Value times(Json::arrayValue);
        {std::lock_guard<std::mutex> lock(e.trace->mutex);
          for(const auto &t:e.trace->publications) {
            Json::Value row;row["start_monotonic_ns"]=t.first?Json::Value(Json::Int64(t.first)):Json::Value();
            row["end_monotonic_ns"]=t.second?Json::Value(Json::Int64(t.second)):Json::Value();times.append(row);
          }}
        event["feedback_timing"]["publication_intervals_at_diagnostic_build"]=times;
        event["feedback_timing"]["asynchronous_publications_may_be_pending"]=true;
        std_msgs::msg::String message;message.data=jaka_driver::compliance_json_text(event);
        publish(e,6,context.controller_diagnostic_pub,message);
      }});
    context.feedback_dispatcher_view=context.feedback_dispatcher.get();
    context.feedback_thread=thread([&context]{context.sample_feedback(*context.feedback_dispatcher);});

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "start");

    // rclcpp::spin(node);
    context.executor=std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
        rclcpp::ExecutorOptions(),
        3);

    context.executor->add_node(node);
    context.executor_node_added = true;
    context.executor->spin();
    context.shutdown();

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }

    return 0;
}
