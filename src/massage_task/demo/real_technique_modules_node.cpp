// Real-only assembly. The caller powers/enables; the outer flow prepares force.
#include "massage_task/real_technique_ros.hpp"
#include "massage_task/descent_to_force_ros.hpp"
#include "massage_task/descent_driver_client.hpp"
#include "massage_task/real_technique_preparation.hpp"
#include "massage_task/real_technique_position_backend.hpp"
#include "massage_task/real_technique_model_frame.hpp"
#include "real_technique_execution_config.hpp"
#include "massage_task/real_flow_feedback.hpp"
#include "massage_task/real_task_shutdown.hpp"
#include "massage_task/real_task_process_lock.hpp"
#include "massage_task/native_contact_motion_executor.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_jaka/cabinet_table_client.hpp"
#include "massage_motion/motion_planning_sdk.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <atomic>
#include "tf2/LinearMath/Matrix3x3.h"
#include <cmath>
#include <exception>
#include <sstream>
#include <thread>
#include "massage_msgs/device_motion_capabilities.hpp"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "moveit/robot_state/robot_state.h"

int main(int argc,char **argv)
{
  rclcpp::init(argc,argv);
  std::unique_ptr<massage_task::real::RealTaskProcessLock> instance;
  try
  {
    instance = std::make_unique<massage_task::real::RealTaskProcessLock>(
        rclcpp::contexts::get_global_default_context()->get_domain_id());
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("real_technique_modules_node"), "%s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  auto node=std::make_shared<rclcpp::Node>("real_technique_modules_node",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try
  {
    const auto parameter=[&](const std::string &name,auto missing) {
      if(!node->has_parameter(name))node->declare_parameter(name,missing);
      return node->get_parameter(name).get_value<decltype(missing)>();
    };
    const auto session_id = parameter("task_session_id", std::string{});
    const auto task_endpoint = parameter("task_endpoint", std::string{});
    // Outlive config's model capture and all backend/planner/RobotState users.
    robot_model_loader::RobotModelLoader loader(node,"robot_description",true);
    const auto robot_model=loader.getModel();
    massage_task::realtech::PositionBackendConfig config;
    std::optional<double> acceleration;
    if(node->has_parameter("device_cartesian_max_acceleration_mm_s2"))
      acceleration=node->get_parameter("device_cartesian_max_acceleration_mm_s2").as_double();
    const auto acceleration_source=parameter("device_cartesian_acceleration_source",std::string{});
    auto native=massage_task::realtech::technique_execution_config(acceleration,acceleration_source);
    config.device_limits={native.maximum_linear_speed_mm_s*.001,native.maximum_linear_acceleration_mm_s2*.001,
      "JAKA S5 V09 table5-1 TCP maximum 3000 mm/s; controller/IK still apply",
      acceleration_source.empty()?"existing native executor/driver programmed acceleration bound":acceleration_source};
    config.maximum_feedback_age_s=parameter("robot_state_timeout",config.maximum_feedback_age_s);
    config.planning_timeout_s=parameter("planning_timeout",config.planning_timeout_s);
    config.execution_margin_s=parameter("execution_timeout_margin",config.execution_margin_s);
    massage_motion::PlannerConfig model;
    model.planning_group="jaka_s5";model.end_effector_link="massage_tool_tip";
    model.reference_frame="world";model.planning_pipeline="pilz_industrial_motion_planner";
    auto planner=std::make_shared<massage_motion::MotionPlanningSdk>(node,model);
    if(!robot_model || !robot_model->getJointModelGroup(model.planning_group) || !robot_model->hasLinkModel(model.end_effector_link))
      throw std::runtime_error("real robot model/group/TCP unavailable");
    const auto base_frame_error=massage_task::realtech::base_frame_model_error(*robot_model);
    const bool base_frame_enabled=parameter("base_frame_confirmed",base_frame_error.empty());
    config.base_frame_confirmed=base_frame_enabled && base_frame_error.empty();
    if(!base_frame_error.empty())
      RCLCPP_ERROR(node->get_logger(),"BASE_FRAME_MODEL_INVALID: %s",base_frame_error.c_str());
    config.model_context_check=[robot_model,model,logger=node->get_logger(),translation=config.translation_tolerance_m,rotation=config.rotation_tolerance_rad](const massage_task::FlowObservation &o) {
      if(!o.tcp || o.state.joint_state.name.size()!=o.state.joint_state.position.size())return std::string{"incomplete same-batch joints/TCP"};
      moveit::core::RobotState state(robot_model);state.setToDefaultValues();
      for(const auto &name:robot_model->getJointModelGroup(model.planning_group)->getVariableNames())
      {
        const auto it=std::find(o.state.joint_state.name.begin(),o.state.joint_state.name.end(),name);
        if(it==o.state.joint_state.name.end())return std::string{"model joint missing from measured batch: "}+name;
        const double value=o.state.joint_state.position[std::distance(o.state.joint_state.name.begin(),it)];
        if(!std::isfinite(value))return std::string{"nonfinite measured joint"};
        state.setVariablePosition(name,value);
      }
      state.update();const auto &expected=state.getGlobalLinkTransform(model.end_effector_link);
      const auto &p=o.tcp->pose.position;const auto &q=o.tcp->pose.orientation;
      const double linear=(expected.translation()-Eigen::Vector3d(p.x,p.y,p.z)).norm();
      const double angular=Eigen::Quaterniond(expected.rotation()).angularDistance(Eigen::Quaterniond(q.w,q.x,q.y,q.z));
      if(linear>translation || angular>rotation)
      {
        std::ostringstream detail;detail.precision(9);
        detail<<"actual controller TCP/tool/base does not match loaded calibrated model"
          <<"; translation_error_mm="<<linear*1000<<" translation_tolerance_mm="<<translation*1000
          <<" rotation_error_rad="<<angular<<" rotation_tolerance_rad="<<rotation
          <<" batch="<<o.sequence<<" idle="<<o.idle<<" tool_id="<<o.tool_id
          <<" actual_tcp_mm=["<<p.x*1000<<","<<p.y*1000<<","<<p.z*1000<<"]"
          <<" model_tcp_mm=["<<expected.translation().x()*1000<<","<<expected.translation().y()*1000
          <<","<<expected.translation().z()*1000<<"] measured_joints_rad=[";
        for(std::size_t j=0;j<o.state.joint_state.position.size();++j)
          detail<<(j?",":"")<<o.state.joint_state.position[j];
        detail<<"]";
        const auto message=detail.str();
        RCLCPP_ERROR(logger,"MODEL_CONTEXT_INVALID: %s",message.c_str());
        return message;
      }
      return std::string{};
    };
    native.joint_state_timeout=config.maximum_feedback_age_s;
    auto executor=std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node,native);
    // Enable canonical read-only observation; motion admission is in PositionBackend.
    // Reading STATE is not a claim that contact or a free-space path was prepared.
    const auto execution_location = parameter("execution_location", std::string{"host"});
    auto feedback=std::make_shared<massage_task::real::RealFlowFeedback>(
        node,config.maximum_feedback_age_s,true,execution_location == "cabinet");
    massage_task::MotionFlowConfig flow_config;
    flow_config.joint_names={"joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"};
    flow_config.maximum_feedback_age_s=config.maximum_feedback_age_s;
    auto flow=std::make_shared<massage_task::MotionFlow>(flow_config,planner,executor,
      [feedback]{return feedback->observe();});
    auto monitored=std::make_shared<massage_task::NativeContactMotionExecutor>(executor,planner,nullptr);
    auto backend=std::make_shared<massage_task::realtech::PositionBackend>(planner,monitored,
      [feedback]{return feedback->observe();},config);
    if (execution_location != "host" && execution_location != "cabinet")
      throw std::invalid_argument("execution_location must be host or cabinet");
    if (execution_location == "cabinet")
    {
      auto tables = std::make_shared<massage_jaka::CabinetTableClient>(node);
      backend->set_table_executor(
        [tables](const massage_msgs::action::ExecutePointTable::Goal &goal,
                 massage_task::realtech::Cancel canceled, massage_task::realtech::Progress progress)
        {
          const auto wire = tables->run(goal, canceled, [progress, technique = goal.technique](const auto &feedback) {
            if (!progress || feedback.stage.empty()) return;
            using Stage = massage_task::realtech::StageKind;
            const auto &stage = feedback.stage;
            massage_task::realtech::Result current;
            current.completed_cycles = feedback.completed_cycles;
            progress(current, stage == "PRESS_DOWN" ? Stage::PressDown : stage == "PRESS_RETURN" ? Stage::PressReturn :
                     stage == "KNEAD_EXPAND" ? Stage::Expand : stage == "KNEAD_OUTER" ? Stage::Outer :
                     stage == "KNEAD_CONTRACT" ? Stage::Contract :
                     technique == "knead" ? Stage::Contract :
                     technique == "press" ? Stage::PressReturn : Stage::Push);
          });
          massage_task::realtech::Result result;
          result.success = wire.success; result.error_code = wire.error_code; result.message = wire.message;
          result.completed_cycles = wire.completed_cycles;
          result.evidence.success = wire.success;
          result.evidence.stop_confirmed = wire.stop_confirmed;
          result.evidence.recovery_required = wire.recovery_required || !wire.force_disabled ||
              !wire.configuration_restored || !wire.control_released;
          result.evidence.actual_position_valid = wire.actual_pose_valid;
          result.evidence.observed_peak_force_n = wire.peak_force_n;
          result.evidence.control_identity = goal.task_id;
          return result;
        },
        [robot_model, model](const std::vector<std::string> &names, const std::vector<double> &joints)
        {
          moveit::core::RobotState state(robot_model); state.setToDefaultValues();
          for (std::size_t i = 0; i < names.size(); ++i)
            state.setVariablePosition(names[i], joints.at(i));
          state.update();
          const auto &tcp = state.getGlobalLinkTransform(model.end_effector_link);
          const Eigen::Quaterniond q(tcp.rotation());
          tf2::Quaternion orientation(q.x(), q.y(), q.z(), q.w());
          double roll, pitch, yaw;
          tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
          return std::array<double, 6>{tcp.translation().x() * 1000, tcp.translation().y() * 1000,
                                      tcp.translation().z() * 1000, roll, pitch, yaw};
        },
        [tables, base = config.device_limits]() mutable {
          auto effective = base;
          effective.velocity_m_s = std::min(effective.velocity_m_s, tables->linear_limit_mm_s() * .001);
          effective.velocity_source = "cabinet approach limit, configured force approach ceiling and read rapid rate";
          return effective;
        });
    }
    auto driver=std::make_shared<massage_task::DescentDriverClient>(node);
    auto preparation=std::make_shared<massage_task::realtech::TechniquePreparation>(backend,
      [driver](double force,std::shared_ptr<massage_motion::ExecutionCancellation> token) {
        return driver->run(force,std::move(token)).result;
      });
    std::unique_ptr<massage_task::realtech::RealTechniqueRos> interface;
    std::unique_ptr<massage_task::DescentToForceRos> descent;
    massage_task::real::RealTaskShutdown shutdown(node, flow,
        [&]
        {
          return interface && descent && interface->finish() && descent->finish() &&
                 executor->execution_responsibility() ==
                     massage_motion::ExecutionResponsibility::None;
        },
        [feedback](int64_t after) { return feedback->confirm_stop(after); },
        session_id, task_endpoint,
        [feedback](int64_t after) { return feedback->confirm_completion(after); },
        [backend] { return backend->readiness(); });
    const auto admit = [&shutdown](const std::string &endpoint,
                                  const rclcpp_action::GoalUUID &id)
    {
      return shutdown.admit(endpoint, id);
    };
    interface=std::make_unique<massage_task::realtech::RealTechniqueRos>(node,flow,backend,
      [backend]{return backend->last_observation();},
      [preparation,logger=node->get_logger()](const massage_task::realtech::Input &input,
        std::shared_ptr<massage_motion::ExecutionCancellation> token) {
        auto result=preparation->prepare(input,std::move(token));
        if(result.success)RCLCPP_INFO(logger,"TECHNIQUE_PREPARATION_COMPLETE: %s",result.message.c_str());
        return result;
      },admit);
    descent=std::make_unique<massage_task::DescentToForceRos>(node,flow,
      [backend]{backend->clear_preparation();backend->context();},driver,
      std::function<void(double,const massage_task::DescentToForceRos::Action::Result &)>{},admit);
    RCLCPP_INFO(node->get_logger(),"REAL_TECHNIQUE_MODULES_INTERFACES_STARTED /massage_task/descend_to_force /massage_task/press /massage_task/push /massage_task/knead; feedback readiness is checked separately before submission");
    rclcpp::executors::MultiThreadedExecutor ros(rclcpp::ExecutorOptions(),4);
    ros.add_node(node);
    std::atomic_bool spinning{true};
    std::exception_ptr spin_error;
    std::thread spinner([&] {
      try
      {
        ros.spin();
      }
      catch (...)
      {
        spin_error = std::current_exception();
      }
      spinning.store(false);
    });
    try
    {
      while (rclcpp::ok() && spinning.load())
      {
        const auto result = shutdown.poll();
        if (result.success)
        {
          RCLCPP_INFO(node->get_logger(), "REAL_TECHNIQUE_MODULES_EXIT: %s; the next run command "
                      "starts a new task node; no task will resume", result.message.c_str());
          break;
        }
        if (!result.message.empty())
          RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "%s",
                               result.message.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    catch (...)
    {
      ros.cancel();
      spinner.join();
      throw;
    }
    // Drain running callbacks before destroying interfaces. Their workers have
    // already sent terminal results and joined on the normal exit path.
    ros.cancel();
    spinner.join();
    ros.remove_node(node);
    if (spin_error)
      std::rethrow_exception(spin_error);
  }
  catch(const std::exception &e){RCLCPP_FATAL(node->get_logger(),"REAL_TECHNIQUE_MODULES_FAIL: %s",e.what());rclcpp::shutdown();return 2;}
  rclcpp::shutdown();return 0;
}
