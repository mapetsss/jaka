#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <future>
#include <mutex>
#include <thread>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <massage_msgs/srv/set_rapid_rate.hpp>
#include <massage_motion/ptp_planner.hpp>
#include "massage_bringup/knead_ptp_request.hpp"
#include <massage_motion/moveit_trajectory_executor.hpp>
#include <massage_jaka/jaka_native_joint_executor.hpp>

using namespace std::chrono_literals;
using Trajectory = moveit_msgs::msg::RobotTrajectory;
using Action = control_msgs::action::FollowJointTrajectory;
static volatile std::sig_atomic_t interrupted = 0;
static void on_signal(int) { interrupted = 1; }
static double delta(const std::vector<double>& a,const std::vector<double>& b) {
  if(a.size()!=b.size()) throw std::runtime_error("关节维数不同");
  double e=0; for(size_t j=0;j<a.size();++j)e=std::max(e,std::abs(a[j]-b[j])); return e;
}

int main(int argc,char** argv) {
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,on_signal); std::signal(SIGTERM,on_signal);
  auto node=std::make_shared<rclcpp::Node>("knead_servo_demo",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor; executor.add_node(node);
  std::thread spin([&](){executor.spin();}); int code=0;
  auto param=[&](const std::string& name,auto value){node->get_parameter_or(name,value,value);return value;};
  try {
    const auto backend=param("backend",std::string("mujoco"));
    const bool real=backend=="real",execute=param("execute",false);
    const double rpm=param("rpm",2.), diameter=param("diameter_mm",100.),ramp=param("ramp_seconds",3.);
    const int cycles=param("cycles",1);
    const double source_period=param("source_period",.016);
    const double travel=param("native_ptp_max_speed",.25), accel=param("native_ptp_max_acceleration",.12);
    const double rate=param("rapid_rate",.5), error_limit=param("tracking_limit_mm",10.)/1000.;
    const auto out=param("output_directory",std::string("/tmp/knead_servo"));
    if(!std::isfinite(source_period)||source_period<.008||source_period>.032)
      throw std::runtime_error("source_period 必须在8至32ms内");
    if((backend!="real"&&backend!="mujoco") || !std::isfinite(rpm)||rpm<=0||rpm>80||
       !std::isfinite(diameter)||diameter<=0||diameter>100||cycles<1||cycles>20||
       !std::isfinite(ramp)||ramp<=0||!std::isfinite(travel)||travel<=0||travel>1.57||
       !std::isfinite(accel)||accel<=0||!std::isfinite(rate)||rate<=0||rate>1||
       !std::isfinite(error_limit)||error_limit<=0||error_limit>.010 ||
       (real&&execute&&!param("real_execution_confirmed",false)))
      throw std::runtime_error("参数无效或缺少实机执行确认");
    if(!real&&node->get_node_base_interface()->get_context()->get_domain_id()==66)
      throw std::runtime_error("仿真禁止使用实机域66");
    const double cruise=cycles*60./rpm-ramp,duration=cruise+2*ramp;
    if(cruise<0||duration>120)throw std::runtime_error("圈数不足以容纳启停或总时间超过120秒");
    const double omega=rpm*2*M_PI/60;
    auto phase=[&](double t){
      if(t<ramp)return omega*(t/2-ramp*std::sin(M_PI*t/ramp)/(2*M_PI));
      if(t<ramp+cruise)return omega*(t-ramp/2);
      double u=std::min(ramp,t-ramp-cruise);
      return omega*(ramp/2+cruise+u/2+ramp*std::sin(M_PI*u/ramp)/(2*M_PI));
    };
    std::filesystem::create_directories(out);
    auto telemetry=std::make_shared<std::ofstream>(out+"/tracking.csv"); *telemetry<<std::setprecision(15)<<"time,x,y,z,desired_x,desired_y,desired_z,error_mm\n";
    if(!*telemetry)throw std::runtime_error("不能创建跟踪日志");
    robot_model_loader::RobotModelLoader loader(node,"robot_description"); auto model=loader.getModel();
    if(!model)throw std::runtime_error("无机器人模型");
    auto group=model->getJointModelGroup("jaka_s5");
    if(!group||!model->hasLinkModel("Link_06"))throw std::runtime_error("缺少jaka_s5/Link_06");
    const auto names=group->getVariableNames();
    struct JointFeedback { std::mutex mutex; std::vector<double> q; std::chrono::steady_clock::time_point stamp; };
    auto joint_feedback=std::make_shared<JointFeedback>();
    auto subscription=node->create_subscription<sensor_msgs::msg::JointState>("/joint_states",1,[joint_feedback,names](sensor_msgs::msg::JointState::ConstSharedPtr msg){
      std::vector<double> q;
      for(const auto& name:names){auto i=std::find(msg->name.begin(),msg->name.end(),name);if(i==msg->name.end()||size_t(i-msg->name.begin())>=msg->position.size())return;q.push_back(msg->position[i-msg->name.begin()]);}
      for(double v:q)if(!std::isfinite(v))return;
      std::lock_guard<std::mutex> lock(joint_feedback->mutex);joint_feedback->q=q;joint_feedback->stamp=std::chrono::steady_clock::now();
    });
    auto current=[&](){std::lock_guard<std::mutex> lock(joint_feedback->mutex);if(joint_feedback->q.size()!=6||std::chrono::steady_clock::now()-joint_feedback->stamp>500ms)throw std::runtime_error("关节反馈缺失或超过500ms");return joint_feedback->q;};
    auto scene_client=node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    auto scene=std::make_shared<planning_scene::PlanningScene>(model);
    auto refresh=[&](){if(!scene_client->wait_for_service(10s))throw std::runtime_error("场景服务不可用");auto req=std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();req->components.components=1023;auto f=scene_client->async_send_request(req);if(f.wait_for(10s)!=std::future_status::ready)throw std::runtime_error("场景读取超时");scene->setPlanningSceneMsg(f.get()->scene);};
    refresh();
    const auto state_deadline=std::chrono::steady_clock::now()+5s;
    while(true){bool ready;{std::lock_guard<std::mutex> lock(joint_feedback->mutex);ready=joint_feedback->q.size()==6;}
      if(ready)break;
      if(std::chrono::steady_clock::now()>state_deadline)throw std::runtime_error("等待初始反馈超时");
      std::this_thread::sleep_for(20ms);}
    if(real&&execute){
      auto parameters=std::make_shared<rclcpp::AsyncParametersClient>(node,"/jaka_driver");
      if(!parameters->wait_for_service(5s))throw std::runtime_error("驱动参数服务不可用");
      auto f=parameters->get_parameters({"trajectory_stream_feedback","trajectory_servo_filter_mode"});
      if(f.wait_for(5s)!=std::future_status::ready)throw std::runtime_error("驱动参数读回超时");
      auto p=f.get();
      if(p.size()!=2||p[0].get_type()!=rclcpp::ParameterType::PARAMETER_BOOL||!p[0].as_bool()||p[1].as_string()!="none")
        throw std::runtime_error("请先用knead_servo_system启动新驱动：需要流反馈和none滤波，禁止重复启动");
    }
    const std::vector<double> work{-M_PI,M_PI/2,-M_PI/2,M_PI/2,M_PI/2,-65*M_PI/180};
    if(execute&&delta(current(),work)>.002)throw std::runtime_error("当前不在work；请先使用move_to_start_real target:=work，未发送运动");
    moveit::core::RobotState state(scene->getCurrentState()); state.setJointGroupPositions(group,work);state.update();
    const Eigen::Vector3d center(param("center_x",-.471238630147741),param("center_y",.156275068796867),param("center_z",.281381721182422));
    if(!center.allFinite())throw std::runtime_error("圆心非有限数");
    const Eigen::Matrix3d rotation=(Eigen::Matrix3d()<<0,1,0,1,0,0,0,0,-1).finished();
    auto checked=[&](const std::vector<double>& q){state.setJointGroupPositions(group,q);state.update();if(!state.satisfiesBounds(group)||scene->isStateColliding(state,"jaka_s5"))throw std::runtime_error("轨迹越界或碰撞");};
    Trajectory circle;circle.joint_trajectory.joint_names=names;
    const size_t count=std::ceil(duration/source_period);
    std::vector<double> previous;
    for(size_t i=0;i<=count;++i){
      if(interrupted)throw std::runtime_error("规划已取消");
      double t=duration*i/count,p=phase(t);Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.linear()=rotation;pose.translation()=center+Eigen::Vector3d(diameter*.0005*std::cos(p),diameter*.0005*std::sin(p),0);
      if(!state.setFromIK(group,pose,"Link_06",.05))throw std::runtime_error("连续圆IK失败");
      state.update();
      std::vector<double> q;state.copyJointGroupPositions(group,q);checked(q);
      if(i&&delta(previous,q)>.05)throw std::runtime_error("IK分支跳变");
      const auto fk=state.getGlobalLinkTransform("Link_06");
      if((fk.translation()-pose.translation()).norm()>1e-4||Eigen::AngleAxisd(fk.linear().transpose()*rotation).angle()>.001)throw std::runtime_error("IK位姿误差超限");
      trajectory_msgs::msg::JointTrajectoryPoint point;point.positions=q;point.time_from_start=rclcpp::Duration::from_seconds(t);circle.joint_trajectory.points.push_back(point);previous=q;
    }
    double peak_v=0,peak_a=0;const double dt=duration/count;auto& points=circle.joint_trajectory.points;
    for(size_t i=0;i<points.size();++i){points[i].velocities.resize(6);for(size_t j=0;j<6;++j){double v=(i==0||i==count)?0:(points[i+1].positions[j]-points[i-1].positions[j])/(2*dt);points[i].velocities[j]=v;peak_v=std::max(peak_v,std::abs(v));}}
    for(size_t i=1;i<points.size();++i)for(size_t j=0;j<6;++j)peak_a=std::max(peak_a,std::abs(points[i].velocities[j]-points[i-1].velocities[j])/dt);
    if(peak_v>1.57)throw std::runtime_error("圆轨迹速度超过1.57rad/s");
    if(delta(points.front().positions,points.back().positions)>.002)throw std::runtime_error("圆轨迹未闭合");
    massage_motion::PlannerConfig config{"jaka_s5","Link_06","world","pilz_industrial_motion_planner"};
    massage_motion::PtpPlanner planner(node,config);
    auto plan_ptp=[&](const std::vector<double>& from,const std::vector<double>& to){massage_motion::MotionRequest req;req.motion_type=massage_motion::MotionType::kPtp;req.target=massage_motion::JointTarget{to};req.velocity_scale=1;req.acceleration_scale=1;req.planning_timeout=10;moveit_msgs::msg::RobotState start;start.joint_state.name=names;start.joint_state.position=from;start.is_diff=true;req.start_state=start;auto result=planner.plan(req);if(!result.success)throw std::runtime_error(result.message);return result.trajectory;};
    auto approach=plan_ptp(work,points.front().positions);auto retreat=plan_ptp(points.back().positions,work);
    std::ofstream trajectory_file(out+"/planned_circle.csv");trajectory_file<<std::setprecision(15)<<"time_from_start_s,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6\n";
    for(const auto& p:points){trajectory_file<<rclcpp::Duration(p.time_from_start).seconds();for(double v:p.positions)trajectory_file<<','<<v;trajectory_file<<'\n';}
    RCLCPP_INFO(node->get_logger(),"全流程预规划通过: diameter=%.1fmm rpm=%.2f cycles=%d duration=%.3fs points=%zu peak_v=%.6frad/s peak_a=%.6frad/s2; Link_06, tracking_limit=%.1fmm, no force control",diameter,rpm,cycles,duration,points.size(),peak_v,peak_a,error_limit*1000);
    if(execute){
      if(interrupted)throw std::runtime_error("已取消，未发送运动");
      if(real){auto c=node->create_client<massage_msgs::srv::SetRapidRate>("/jaka_driver/set_rapid_rate");if(!c->wait_for_service(5s))throw std::runtime_error("倍率服务不可用");auto req=std::make_shared<massage_msgs::srv::SetRapidRate::Request>();req->rapid_rate=rate;auto f=c->async_send_request(req);if(f.wait_for(5s)!=std::future_status::ready)throw std::runtime_error("倍率设置超时");auto reply=f.get();if(!reply->success||std::abs(reply->actual_rapid_rate-rate)>1e-6)throw std::runtime_error("倍率读回失败");}
      std::shared_ptr<massage_motion::ITrajectoryExecutor> ptp;
      std::shared_ptr<massage_jaka::JakaNativeJointExecutor> native_ptp;
      if(real){massage_jaka::JakaNativeJointExecutorConfig cfg;cfg.ptp.maximum_speed=travel;cfg.ptp.maximum_acceleration=accel;native_ptp=std::make_shared<massage_jaka::JakaNativeJointExecutor>(node,cfg);ptp=native_ptp;}else ptp=std::make_shared<massage_motion::MoveItTrajectoryExecutor>(node);
      auto settle=[&](const std::vector<double>& target){auto end=std::chrono::steady_clock::now()+5s;int stable=0;while(std::chrono::steady_clock::now()<end){if(interrupted)throw std::runtime_error("已取消，不自动回work");try{if(delta(current(),target)<=.002){if(++stable>=10)return;}else stable=0;}catch(const std::runtime_error&){stable=0;}std::this_thread::sleep_for(50ms);}throw std::runtime_error("终点未收敛");};
      auto transfer=[&](Trajectory& plan,const std::vector<double>& target,const std::string& name){if(native_ptp&&!native_ptp->wait_for_joint_state(2.0))throw std::runtime_error(name+": 等待原生执行器关节反馈超时，未发送Goal");if(interrupted)throw std::runtime_error("已取消，未发送PTP Goal");refresh();auto q=current();if(delta(q,plan.joint_trajectory.points.front().positions)>.002){plan=plan_ptp(q,target);RCLCPP_INFO(node->get_logger(),"%s实际起点超限，重规划",name.c_str());}for(const auto& p:plan.joint_trajectory.points)checked(p.positions);auto req=massage_bringup::make_knead_ptp_request(plan,target,name);auto f=std::async(std::launch::async,[&](){return ptp->execute(req);});while(f.wait_for(20ms)!=std::future_status::ready){if(interrupted)ptp->cancel();}auto result=f.get();if(!result.success)throw std::runtime_error(name+": "+result.message);settle(target);};
      transfer(approach,points.front().positions,"work_to_circle");
      refresh();for(const auto& p:points)checked(p.positions);
      if(delta(current(),points.front().positions)>.002)throw std::runtime_error("圆起点偏差超限，拒绝Servo");
      auto client=rclcpp_action::create_client<Action>(node,"/jaka_s5_controller/follow_joint_trajectory");
      if(!client->wait_for_action_server(5s))throw std::runtime_error("Servo轨迹Action不可用");
      struct LiveFeedback {std::mutex mutex;std::atomic<double> max_error{0};std::atomic<bool> failed{false};std::atomic<int> count{0};std::chrono::steady_clock::time_point stamp=std::chrono::steady_clock::now();};
      auto live=std::make_shared<LiveFeedback>();
      rclcpp_action::Client<Action>::SendGoalOptions options;
      options.feedback_callback=[live,model,group,names,error_limit,telemetry](auto,const std::shared_ptr<const Action::Feedback> msg){
        std::lock_guard<std::mutex> lock(live->mutex);live->stamp=std::chrono::steady_clock::now();
        if(msg->joint_names!=names||msg->actual.positions.size()!=6||msg->desired.positions.size()!=6){live->failed=true;return;}
        moveit::core::RobotState measured_state(model),desired_state(model);measured_state.setToDefaultValues();desired_state.setToDefaultValues();measured_state.setJointGroupPositions(group,msg->actual.positions);desired_state.setJointGroupPositions(group,msg->desired.positions);measured_state.update();desired_state.update();
        const auto xyz=measured_state.getGlobalLinkTransform("Link_06").translation().eval();const auto desired=desired_state.getGlobalLinkTransform("Link_06").translation().eval();double e=(xyz-desired).norm();
        if(!std::isfinite(e)){live->failed=true;return;}live->max_error=std::max(live->max_error.load(),e);++live->count;if(e>error_limit)live->failed=true;
        *telemetry<<rclcpp::Time(msg->header.stamp).seconds()<<','<<xyz.x()<<','<<xyz.y()<<','<<xyz.z()<<','<<desired.x()<<','<<desired.y()<<','<<desired.z()<<','<<e*1000<<'\n';
      };
      auto abandoned=std::make_shared<std::atomic<bool>>(false);
      options.goal_response_callback=[client,abandoned](auto goal_handle){if(goal_handle&&abandoned->load())client->async_cancel_goal(goal_handle);};
      Action::Goal goal;goal.trajectory=circle.joint_trajectory;
      auto emergency_stop=[&](){
        if(real){auto stop=node->create_client<std_srvs::srv::Trigger>("/jaka_driver/stop_move");
          if(stop->wait_for_service(1s)){auto f=stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());if(f.wait_for(3s)==std::future_status::ready)RCLCPP_WARN(node->get_logger(),"独立停止响应: %s",f.get()->message.c_str());}}
      };
      auto accepted=client->async_send_goal(goal,options);if(accepted.wait_for(5s)!=std::future_status::ready){abandoned->store(true);if(accepted.wait_for(0s)==std::future_status::ready){auto late=accepted.get();if(late)client->async_cancel_goal(late);}emergency_stop();throw std::runtime_error("Servo Goal响应超时，禁止自动回程");}auto handle=accepted.get();if(!handle)throw std::runtime_error("Servo Goal被拒绝");
      RCLCPP_INFO(node->get_logger(),"SERVO GOAL ACCEPTED: continuous trajectory, Ctrl-C cancels, no automatic retreat on failure");
      auto result=client->async_get_result(handle);auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(duration+20);bool canceled=false;
      while(result.wait_for(10ms)!=std::future_status::ready){bool stale;{std::lock_guard<std::mutex> lock(live->mutex);stale=std::chrono::steady_clock::now()-live->stamp>1s;}if(interrupted||live->failed||stale||std::chrono::steady_clock::now()>deadline){client->async_cancel_goal(handle);canceled=true;if(result.wait_for(10s)!=std::future_status::ready){emergency_stop();throw std::runtime_error("取消未确认，禁止自动返回；请查看网页状态");}break;}}
      auto done=result.get();telemetry->flush();
      RCLCPP_INFO(node->get_logger(),"Servo反馈: samples=%d maximum_position_error=%.3fmm",live->count.load(),live->max_error.load()*1000);
      if(canceled||done.code!=rclcpp_action::ResultCode::SUCCEEDED||done.result->error_code!=0||live->count==0)throw std::runtime_error("Servo未通过或已取消，不自动回work: "+done.result->error_string);
      settle(points.back().positions);transfer(retreat,work,"circle_to_work");
      RCLCPP_INFO(node->get_logger(),"KNEAD SERVO PASS: completed and returned work; logs=%s",out.c_str());
    }else RCLCPP_INFO(node->get_logger(),"PLAN ONLY PASS: 未发送运动Goal; logs=%s",out.c_str());
  }catch(const std::exception& e){RCLCPP_ERROR(node->get_logger(),"KNEAD SERVO FAIL: %s",e.what());code=2;}
  executor.cancel();spin.join();rclcpp::shutdown();return code;
}
