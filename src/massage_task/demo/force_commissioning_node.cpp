// One bounded commissioning run, assembled from the production force, planning,
// native execution and recording components. Never sets business readiness.
#include "real_contact_adapters.hpp"
#include "commissioning_startup.hpp"
#include <iomanip>
#include "../src/commissioning_evidence.hpp"
#include "../src/press/press_force_stages.hpp"
#include "massage_task/native_contact_motion_executor.hpp"
#include "massage_task/moveit_tool_alignment_validator.hpp"
#include "massage_jaka/jaka_native_force_controller.hpp"
#include "massage_jaka/jaka_native_cartesian_executor.hpp"
#include "massage_motion/motion_planning_sdk.hpp"
#include "massage_msgs/robot_state_evidence.hpp"
#include "moveit/robot_model_loader/robot_model_loader.h"
#include "moveit/robot_state/robot_state.h"
#include <csignal>
#include <thread>

namespace {
using namespace massage_task;
using namespace massage_task::press_detail;
volatile std::sig_atomic_t interrupted=0;
void signal_stop(int){interrupted=1;}
void require(bool value,const std::string &why){if(!value)throw std::runtime_error(why);}

class Commissioning {
 public:
  explicit Commissioning(rclcpp::Node::SharedPtr node):node_(node),p_(load_press_force_profile(node)) {
    require(std::getenv("ROS_DOMAIN_ID") && std::string(std::getenv("ROS_DOMAIN_ID"))=="66" &&
      std::getenv("ROS_LOCALHOST_ONLY") && std::string(std::getenv("ROS_LOCALHOST_ONLY"))=="0",
      "commissioning requires explicit authorized field domain66/localhost0");
    const auto action=node_->declare_parameter<std::string>("commissioning_action","");
    require(action=="air_stop_then_2n","explicit commissioning_action required");
    expected_reader_=node_->declare_parameter<std::string>("expected_reader_prefix","");
    require(!expected_reader_.empty(),"bound physical driver reader required");
    // This is a distinct small-force request; do not fabricate ready/mode proof.
    require(!p_.ready && !p_.mode_switch_confirmed && p_.sensor_frame_confirmed && p_.scene_confirmed,
      "commissioning requires unverified mode and confirmed sensor/scene");
    p_.minimum_force=p_.maximum_target_force=2;
    p_.maximum_normal_force=5;p_.maximum_wrench=p_.maximum_sensor_wrench={5,5,5,1,1,1};
    p_.contact_threshold=1;p_.stable_tolerance=.5;p_.stable_duration=.3;
    require(p_.feedback_timeout==massage_msgs::FeedbackTimingPolicy::control_seconds && p_.native_force_sign==-1 && p_.compressive_force_sign==1,
      "unexpected timing or force sign");
    startup_check_only_=node_->declare_parameter<bool>("startup_check_only",false);
    sources_=std::make_shared<massage_jaka::FeedbackSourceRegistry>(node_);
    startup_deadline_ns_=std::chrono::duration_cast<std::chrono::nanoseconds>(
      sources_->discovery_deadline().time_since_epoch()).count();
    massage_jaka::JakaNativeForceConfig config;config.sources=sources_;
    config.wrench_topic="/jaka_driver/wrench_world_tcp";config.feedback_timeout=p_.feedback_timeout;
    config.damping[2]=p_.damping;config.rebound[2]=p_.rebound;
    config.compliance_speed_mm_s=p_.compliance_speed*1000;
    config.approach_speed_mm_s=p_.load_speed*1000;config.angular_speed_rad_s=p_.angular_speed;
    force_=std::make_shared<massage_jaka::JakaNativeForceController>(node_,config);
    robot_=node_->create_subscription<massage_msgs::msg::RobotMsg>("/jaka_driver/robot_states",10,
      [this](const massage_msgs::msg::RobotMsg::SharedPtr s,const rclcpp::MessageInfo &info){
        const auto now=massage_msgs::host_clock::monotonic_ns();
        const bool accepted=sources_->accepts("/jaka_driver/robot_states",info);
        std::ostringstream gid;
        for(auto v:info.get_rmw_message_info().publisher_gid.data)
          gid<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(v);
        const auto source=sources_->status();
        const auto rejection=source.confirmed && !source.fault?"publisher_gid_not_bound":source.reason;
        safety_cache_.receive(*s,accepted,now,gid.str(),accepted?"":rejection);
      });
    // A read-only probe never constructs scene/motion/zero or planning components.
    if(!startup_check_only_) {
    massage_motion::PlannerConfig pc;pc.planning_group="jaka_s5";
    pc.end_effector_link="massage_tool_tip";pc.reference_frame="world";
    pc.planning_pipeline="pilz_industrial_motion_planner";
    planner_=std::make_shared<massage_motion::MotionPlanningSdk>(node_,pc);
    robot_model_loader::RobotModelLoader loader(node_,"robot_description",true);model_=loader.getModel();
    require(bool(model_),"matching robot model unavailable");
    alignment_=std::make_shared<MoveItToolAlignmentValidator>(node_,model_,"massage_tool_tip");
    scene_=std::make_shared<real::RealContactSceneManager>(node_,p_,"massage_head_link");
    massage_jaka::JakaNativeCartesianExecutorConfig cc;
    cc.joint_state_timeout=p_.feedback_timeout;cc.maximum_linear_speed_mm_s=10;
    cc.maximum_linear_acceleration_mm_s2=150;cc.translation_tolerance_mm=.5;
    cc.orientation_speed_rad_s=.01;cc.orientation_acceleration_rad_s2=.06;
    air_native_=std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node_,cc);
    air_motion_=std::make_shared<NativeContactMotionExecutor>(air_native_,planner_,force_);
    cc.force_session_id=[force=force_]{return force->session_id();};
    native_=std::make_shared<massage_jaka::JakaNativeCartesianExecutor>(node_,cc);
    motion_=std::make_shared<NativeContactMotionExecutor>(native_,planner_,force_);
    zero_=node_->create_client<std_srvs::srv::Trigger>("/jaka_driver/zero_ft_sensor");
    }
    request_.task_id="commission/"+std::to_string(massage_msgs::host_clock::monotonic_ns());
    request_.root_task_id=request_.task_id;request_.task_revision=p_.revision;
    request_.execution_environment="real";
    request_.press_force_profile=p_;request_.press_force.target_normal_force=2;
    request_.native_cartesian_max_speed=.01;request_.native_cartesian_max_acceleration=.15;
    request_.maximum_tool_axis_error=.05;request_.planning_timeout=1.5;
    request_.contact_pose.header.frame_id="world";
    request_.contact_pose.pose.position.x=p_.surface[0];
    request_.contact_pose.pose.position.y=p_.surface[1];
    request_.contact_pose.pose.position.z=p_.surface[2];
    PressRecordingConfig recording;recording.required=true;
    recording.root=node_->declare_parameter<std::string>("recording_root","");
    require(!recording.root.empty(),"recording_root required");
    recording.session_id=request_.task_id;
    request_.press_recorder=std::make_shared<PressTrialRecorder>(recording);
    require(request_.press_recorder->begin(request_),"recording begin failed");
  }

  int run() {
    if(startup_check_only_)return run_startup_check();
    MassageTaskResult result;
    try {
      await_startup();
      auto initial=read("precontact");idle(initial);
      require(std::hypot(initial.tcp_position[0]-p_.surface[0],initial.tcp_position[1]-p_.surface[1])<=.0005 &&
        std::abs(initial.tcp_position[2]-p_.surface[2]-.005)<=.0005,"actual precontact position not within0.5mm");
      require(bool(check_no_contact(initial,p_,.0032)),"precontact loaded or insufficient gap");
      moveit::core::RobotState state(model_);state.setToDefaultValues();
      state.setVariablePositions(initial.joint_names,initial.joint_positions);state.update();
      const auto transform=state.getGlobalLinkTransform("massage_tool_tip");
      require((transform.translation()-Eigen::Vector3d(initial.tcp_position.data())).norm()<=.0002,
        "model/cabinet TCP differ by more than0.2mm");
      require(transform.rotation()(2,2)<=-std::cos(.05),"tool Z not world -Z");
      Eigen::Quaterniond q(transform.rotation());auto &orientation=request_.contact_pose.pose.orientation;
      orientation.x=q.x();orientation.y=q.y();orientation.z=q.z();orientation.w=q.w();
      scene_attempted_=true;
      if(!scene_->prepare())throw std::runtime_error(scene_failure_message("prepare",*scene_));
      if(!scene_->allow_tool_contact(true))throw std::runtime_error(scene_failure_message("allow tool contact",*scene_));
      air_stop();
      zero_baseline();
      auto load=plan(read("search_plan_start"),p_.surface[2]-p_.maximum_depth,"search",false);
      // Check nominal outward path before commissioning. Actual release is replanned.
      auto end=initial;end.joint_names=load.trajectory.joint_trajectory.joint_names;
      end.joint_positions=load.trajectory.joint_trajectory.points.back().positions;
      plan(end,p_.surface[2]+p_.clearance,"release_preflight",true);
      initial=read("commission_origin");idle(initial);
      require(bool(check_no_contact(initial,p_,.0032)),"commission origin not unloaded");
      auto operation=force_->commission(make_press_force_request(request_,0));
      record_command(request_,"COMMISSION",operation);
      require(operation.result.success,operation.result.message);
      const auto session=force_->session_id();require(!session.empty(),"commission lease missing");
      SearchBuildProgress progress(Clock::now());bool stable=false;
      auto monitor=[&]{
        const auto f=read("search_build");
        const auto d=evaluate_search_build(progress,f,p_,2,session,Clock::now(),interrupted);
        require(d.action!=PressStageDecision::Action::kFail,d.message);
        stable=d.action==PressStageDecision::Action::kComplete;
        return stable?ContactMotionDecision::kStop:ContactMotionDecision::kContinue;
      };
      const auto motion=motion_->execute(load,monitor);last_stop_=motion.stop_confirmed;
      execution_evidence_=massage_motion::accumulate_execution_evidence(execution_evidence_,motion.execution_evidence);
      execution_responsibility_=motion.execution_responsibility;
      request_.press_recorder->event("search_result",motion.message);
      require(motion.success && motion.stop_confirmed,motion.message);
      // A completed nominal reference can still be building force, with no replay.
      while(!stable){monitor();force_->wait_for_feedback(force_->feedback().read_batch.start_monotonic_ns,.01);}
      const auto loaded=read("loaded_stop");require(loaded.stop_confirmed,"loaded native stop unconfirmed");
      require(p_.compressive_force_sign*loaded.wrench[2]>=1,"loaded sign observation insufficient");
      operation=force_->begin_release();record_command(request_,"BEGIN_RELEASE",operation);
      require(operation.result.success,operation.result.message);const auto release_start=Clock::now();
      const auto off=read("force_off_start");
      ModeSwitchEvidence mode(session,loaded.tcp_position[2],off.read_batch.start_monotonic_ns);
      while(!mode.observe(read("loaded_force_off"),p_)) {
        require(elapsed(release_start)<2,"force-off observation deadline");
        force_->wait_for_feedback(force_->feedback().read_batch.start_monotonic_ns,.01);
      }
      request_.press_recorder->event("mode_switch_observed","duration_s="+std::to_string(mode.duration())+
        ";minimum_outward_delta_m="+std::to_string(mode.minimum_delta()));
      const auto before=read("release_plan_start");
      require(p_.surface[2]+p_.clearance>=before.tcp_position[2] &&
        p_.surface[2]+p_.clearance-before.tcp_position[2]<=p_.maximum_release_distance,"release outside outward bound");
      auto release=plan(before,p_.surface[2]+p_.clearance,"release",true);
      require(elapsed(release_start)<p_.release_timeout,"release expired during planning");
      const auto released=motion_->execute_release(release,[&]{
        const auto f=read("outward_release");
        require(!f.force_enabled && f.release_active && f.session_id==session,"release mode/lease changed");
        require(elapsed(release_start)<p_.release_timeout,"release deadline");return ContactMotionDecision::kContinue;
      });last_stop_=released.stop_confirmed;
      execution_evidence_=massage_motion::accumulate_execution_evidence(execution_evidence_,released.execution_evidence);
      execution_responsibility_=released.execution_responsibility;
      require(released.success && released.stop_confirmed,released.message);
      PressReadCursor cursor;std::optional<int64_t> since;bool confirmed=false;
      while(elapsed(release_start)<p_.release_timeout) {
        const auto f=read("separation_confirmation");
        require(!f.force_enabled && f.release_active && f.session_id==session,"release confirmation lease changed");
        const auto interval=cursor.accept(f,p_.feedback_timeout);
        require(interval.continuity!=ReadContinuity::kInvalid,"release batch order/identity");
        if(interval.continuity==ReadContinuity::kGap)since.reset();
        if(interval.is_new()) {
          if(!check_no_contact(f,p_,p_.minimum_clearance+p_.surface_uncertainty+p_.tcp_uncertainty))since.reset();
          else if(!since)since=interval.read_ns;
          if(since && read_seconds_since(*since,interval.read_ns)>=p_.release_confirmation_duration &&
             f.unloaded && f.separated && f.stop_confirmed){confirmed=true;break;}
        }
        force_->wait_for_feedback(f.read_batch.start_monotonic_ns,.01);
      }
      require(confirmed,"unload/separation not confirmed before release deadline");
      operation=force_->complete_release();record_command(request_,"COMPLETE_RELEASE",operation);
      require(operation.result.success,operation.result.message);
      const auto final=read("release_complete");require(commissioning_release_complete(final,p_),"final physical restoration evidence missing");
      if(!scene_->restore())throw std::runtime_error(scene_failure_message("restore",*scene_));
      scene_attempted_=false;
      result.success=true;result.message="air stop, baseline,2N loaded mode switch, guarded release and physical restoration confirmed";
    }catch(const std::exception &e){
      // Stop before emitting a failure record. No unknown write or goal is replayed.
      motion_->cancel();air_motion_->cancel();const auto stopped=force_->stop();
      record_command(request_,"FAULT_STOP",stopped);
      if(failure_feedback_)record_sample(request_,*failure_feedback_,Contact{},"fault_sample",e.what());
      result.message=e.what();result.error=MassageTaskError::kRecoveryFailed;
      const auto f=decision_sample(force_->feedback());
      const auto safety=safety_cache_.snapshot();
      const bool measured_stationary=safety.accepted &&
        massage_msgs::robot_source_fresh(safety.message,massage_msgs::host_clock::monotonic_ns(),
          massage_msgs::FeedbackTimingPolicy::control_ns) && safety.message.motion_state==0;
      last_stop_=last_stop_ && fresh(f,p_) && !f.force_enabled && measured_stationary &&
        (force_->session_id().empty() || f.stop_confirmed);
      if(scene_attempted_ && last_stop_ && force_->session_id().empty()) {
        if(scene_->restore())scene_attempted_=false;else result.message+=";scene restoration pending";
      }
    }
    execution_responsibility_ =
      motion_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending ||
      air_motion_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending ?
      massage_motion::ExecutionResponsibility::Pending : massage_motion::ExecutionResponsibility::None;
    result.success = result.success && execution_responsibility_ == massage_motion::ExecutionResponsibility::None;
    result.last_execution_result.evidence=execution_evidence_;
    result.last_execution_result.responsibility=execution_responsibility_;
    if(execution_evidence_.submission!=massage_motion::MotionSubmission::NotSubmitted)
      result.last_execution_result.evidence.stop=last_stop_?massage_motion::StopEvidence::Confirmed:massage_motion::StopEvidence::Unconfirmed;
    result.recovery_succeeded=last_stop_ && force_->session_id().empty() && !scene_attempted_ &&
      execution_responsibility_ == massage_motion::ExecutionResponsibility::None;
    const auto recording=request_.press_recorder->finalize(result);
    RCLCPP_INFO(node_->get_logger(),"COMMISSION_RESULT success=%d stop=%d recovery=%d recording=%d dir=%s message=%s",
      result.success,last_stop_,result.recovery_succeeded,recording.complete,recording.directory.c_str(),result.message.c_str());
    if(!result.recovery_succeeded){
      RCLCPP_ERROR(node_->get_logger(),"RECOVERY_RESPONSIBILITY_RETAINED session=%s; no automatic replay",force_->session_id().c_str());
      // Retain the original controller, source observer, planner and lease identity.
      while(rclcpp::ok())std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return result.success && recording.complete?0:2;
  }
 private:
  CommissioningObservation observation() {
    CommissioningObservation o;
    o.sources=sources_->status();
    o.force=force_->feedback();
    o.safety=safety_cache_.snapshot();
    o.use_ns=massage_msgs::host_clock::monotonic_ns();
    o.force=decision_sample(std::move(o.force),Clock::time_point(std::chrono::nanoseconds(o.use_ns)));
    // Recheck source loss after copying. Independent reader/cache locks do not
    // make a global atomic snapshot; actual use always checks again below.
    const auto current=sources_->status();
    if(current.fault || !current.confirmed)o.sources=current;
    return o;
  }
  void diagnose(const std::string &phase,const CommissioningObservation &o,
                const CommissioningDecision &d) {
    const auto detail=commissioning_diagnostic(phase,o,d,startup_deadline_ns_);
    request_.press_recorder->event("commissioning_evidence",detail);
    RCLCPP_INFO(node_->get_logger(),"COMMISSION_EVIDENCE %s",detail.c_str());
  }
  void await_startup() {
    std::string last_reason;
    while(true) {
      const auto o=observation();
      const auto d=check_commissioning(o,p_,expected_reader_,true,startup_deadline_ns_,interrupted || !rclcpp::ok());
      if(d.reason!=last_reason || d.state!=CommissioningDecision::kWait){diagnose("startup",o,d);last_reason=d.reason;}
      require(request_.press_recorder->healthy(),"startup recording failed");
      if(d.state==CommissioningDecision::kReady)return;
      require(d.state==CommissioningDecision::kWait,
        std::string(d.state==CommissioningDecision::kTimeout?"startup timeout: ":"startup rejected: ")+d.reason);
      // The cache condition releases its mutex; 20ms only bounds cancel
      // polling. This is a predicate wait, never a fixed warm-up delay.
      safety_cache_.wait_for_change(o.safety.received,
        std::min(.02,std::max(0.,(startup_deadline_ns_-o.use_ns)*1e-9)));
    }
  }
  int run_startup_check() {
    bool ready=false;std::string message;
    try {
      await_startup();
      const auto f=read("startup_check_use");idle(f);
      ready=true;message="startup_ready; no contact trial or physical recovery attempted";
    }catch(const std::exception &e){message=e.what();}
    // This branch has no action backend and never invokes the contact catch's
    // cancel/FAULT_STOP. A refusal creates no motion/lease/scene responsibility.
    request_.press_recorder->event("startup_check_result",
      std::string("startup_ready=")+(ready?"1":"0")+";write_commands_sent=0;trial_started=false;"+message);
    MassageTaskResult result;result.message=message;
    const auto recording=request_.press_recorder->finalize(result);
    RCLCPP_INFO(node_->get_logger(),"STARTUP_CHECK_RESULT startup_ready=%d recording=%d writes=0 trial_started=0 dir=%s message=%s",
      ready,recording.complete,recording.directory.c_str(),message.c_str());
    return ready && recording.complete?0:2;
  }
  ComplianceFeedback read(const std::string &phase) {
    auto o=observation();
    const auto d=check_commissioning(o,p_,expected_reader_,false,startup_deadline_ns_,interrupted || !rclcpp::ok());
    if(d.state!=CommissioningDecision::kReady) {
      failure_feedback_=o.force;diagnose(phase,o,d);
      throw std::runtime_error(phase+": "+d.reason);
    }
    require(request_.press_recorder->healthy(),"recording failed");
    if(phase=="precontact" || phase=="startup_check_use")diagnose(phase,o,d);
    record_sample(request_,o.force,Contact{},phase,"accepted");
    // Recheck at actual use after recording; no waiting for replacement frames.
    o.use_ns=massage_msgs::host_clock::monotonic_ns();
    o.force=decision_sample(std::move(o.force),Clock::time_point(std::chrono::nanoseconds(o.use_ns)));
    o.sources=sources_->status();
    // Observe newly latched faults without substituting a newer, fresher frame
    // for the exact safety sample already being adopted.
    const auto current_safety=safety_cache_.snapshot();
    if(!current_safety.fault.empty())o.safety.fault=current_safety.fault;
    const auto used=check_commissioning(o,p_,expected_reader_,false,startup_deadline_ns_,interrupted || !rclcpp::ok());
    if(used.state!=CommissioningDecision::kReady) {
      failure_feedback_=o.force;diagnose(phase+"_actual_use",o,used);
      throw std::runtime_error(phase+": "+used.reason);
    }
    return o.force;
  }
  void idle(const ComplianceFeedback &f){
    require(!f.force_enabled && f.session_id.empty(),"requires idle force-off");
    const auto o=observation();
    const auto d=check_commissioning(o,p_,expected_reader_,false,startup_deadline_ns_,interrupted || !rclcpp::ok());
    if(d.state!=CommissioningDecision::kReady){diagnose("idle",o,d);throw std::runtime_error("idle: "+d.reason);}
    require(!o.force.force_enabled && o.force.session_id.empty() && !o.force.release_active,
      "idle mode/lease changed at actual use");
    require(o.safety.message.motion_state==0,"requires current measured stationary robot");
  }
  ComplianceFeedback await_idle(const std::string &phase) {
    const auto after=massage_msgs::host_clock::monotonic_ns();
    const auto began=Clock::now();
    while(elapsed(began)<3) {
      auto f=read(phase);
      require(!f.force_enabled && f.session_id.empty(),"idle transition changed force mode/lease");
      const auto safety=safety_cache_.snapshot();
      const bool stopped=safety.accepted && safety.message.read_start_monotonic_ns>=after &&
        safety.message.motion_state==0 && massage_msgs::robot_source_fresh(safety.message,
          massage_msgs::host_clock::monotonic_ns(),massage_msgs::FeedbackTimingPolicy::control_ns);
      if(stopped && f.read_batch.start_monotonic_ns>=after)return f;
      force_->wait_for_feedback(f.read_batch.start_monotonic_ns,.01);
    }
    throw std::runtime_error("post-action measured stationary transition deadline");
  }
  PlanResult plan(const ComplianceFeedback &f,double z,const std::string &suffix,bool release) {
    auto pose=request_.contact_pose;pose.pose.position.x=f.tcp_position[0];pose.pose.position.y=f.tcp_position[1];pose.pose.position.z=z;
    const auto m=lin_request(request_,pose,"/"+suffix,release?PressMotionPurpose::kOutwardRelease:PressMotionPurpose::kLoading,joints(f));
    const auto began=Clock::now();auto p=planner_->plan(m);require(elapsed(began)<=request_.planning_timeout,"planning deadline exceeded");
    validate_force_plan(p,request_,*alignment_);native_segment(p,m,release?p_.release_speed:p_.load_speed);return p;
  }
  void air_stop() {
    const auto origin=read("air_origin");idle(origin);
    auto up=plan(origin,origin.tcp_position[2]+.003,"air_stop",false);
    std::optional<ComplianceFeedback> trigger;
    const auto moved=air_motion_->execute(up,[&]{const auto f=read("air_stop_monitor");idle_mode(f);
      if(f.tcp_position[2]>=origin.tcp_position[2]+.001){trigger=f;return ContactMotionDecision::kStop;}
      return ContactMotionDecision::kContinue;});last_stop_=moved.stop_confirmed;
      execution_evidence_=massage_motion::accumulate_execution_evidence(execution_evidence_,moved.execution_evidence);
      execution_responsibility_=moved.execution_responsibility;
    require(moved.success && moved.stop_confirmed && trigger.has_value(),"air stop not confirmed: "+moved.message);
    const auto stopped=await_idle("air_stopped");
    const auto extra=stopped.tcp_position[2]-trigger->tcp_position[2];
    request_.press_recorder->event("air_stop_measured","extra_outward_m="+std::to_string(extra)+";single observed stop, not a physical upper bound");
    require(extra>=-.0005 && extra<=p_.position_tolerance,"air stop measured displacement exceeds0.5mm");
    auto back=plan(stopped,p_.surface[2]+p_.clearance,"air_return",false);
    const auto returned=air_motion_->execute(back,[&]{idle_mode(read("air_return"));return ContactMotionDecision::kContinue;});
    last_stop_=returned.stop_confirmed;
      execution_evidence_=massage_motion::accumulate_execution_evidence(execution_evidence_,returned.execution_evidence);
      execution_responsibility_=returned.execution_responsibility;require(returned.success && returned.stop_confirmed,returned.message);
    const auto f=await_idle("air_return_complete");
    require(std::abs(f.tcp_position[2]-p_.surface[2]-p_.clearance)<=.0005,"air return endpoint mismatch");
  }
  void idle_mode(const ComplianceFeedback &f){require(!f.force_enabled && f.session_id.empty() &&
    bool(check_no_contact(f,p_,.0032)),"air motion mode/load invalid");}
  void zero_baseline() {
    const auto f=read("before_zero");idle(f);require(bool(check_no_contact(f,p_,.0032)),"zero requires no contact");
    require(zero_->wait_for_service(std::chrono::seconds(2)),"FT zero NOT_SENT: unavailable");
    auto future=zero_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if(future.wait_for(std::chrono::seconds(3))!=std::future_status::ready) {
      zero_->remove_pending_request(future);throw std::runtime_error("FT zero result UNKNOWN; no retry");
    }
    const auto response=future.get();require(response->success,"FT zero rejected: "+response->message);
    request_.press_recorder->event("ft_zero",response->message);
    const auto after=massage_msgs::host_clock::monotonic_ns();const auto start=Clock::now();PressReadCursor cursor;int samples=0;
    while(elapsed(start)<3 && samples<10) {
      const auto sample=read("zero_baseline");idle(sample);
      require(bool(check_no_contact(sample,p_,.0032)),"zero baseline not low force/torque");
      const auto interval=cursor.accept(sample,p_.feedback_timeout);
      require(interval.continuity!=ReadContinuity::kInvalid,"baseline batch identity/order changed");
      if(interval.is_new() && interval.read_ns>=after)++samples;
      force_->wait_for_feedback(sample.read_batch.start_monotonic_ns,.01);
    }
    require(samples==10,"baseline requires ten actual post-zero batches");
  }
  rclcpp::Node::SharedPtr node_;PressForceProfile p_;MassageTaskRequest request_;
  std::string expected_reader_;std::shared_ptr<massage_jaka::FeedbackSourceRegistry> sources_;
  std::shared_ptr<massage_jaka::JakaNativeForceController> force_;
  std::shared_ptr<massage_motion::MotionPlanningSdk> planner_;
  moveit::core::RobotModelConstPtr model_;std::shared_ptr<MoveItToolAlignmentValidator> alignment_;
  std::shared_ptr<real::RealContactSceneManager> scene_;
  std::shared_ptr<massage_jaka::JakaNativeCartesianExecutor> native_,air_native_;
  std::shared_ptr<NativeContactMotionExecutor> motion_,air_motion_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr zero_;
  rclcpp::Subscription<massage_msgs::msg::RobotMsg>::SharedPtr robot_;
  CommissioningSafetyCache safety_cache_;
  bool startup_check_only_{false};int64_t startup_deadline_ns_{0};
  std::optional<ComplianceFeedback> failure_feedback_;
  massage_motion::ExecutionEvidence execution_evidence_;
  massage_motion::ExecutionResponsibility execution_responsibility_{massage_motion::ExecutionResponsibility::None};
  bool scene_attempted_{false},last_stop_{true};
};
}
int main(int argc,char **argv) {
  rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);
  auto node=std::make_shared<rclcpp::Node>("force_commissioning");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
  executor.add_node(node);std::thread spin([&]{executor.spin();});int code=2;
  try{Commissioning commissioning(node);code=commissioning.run();}
  catch(const std::exception &e){RCLCPP_ERROR(node->get_logger(),"commissioning initialization: %s",e.what());}
  executor.cancel();spin.join();rclcpp::shutdown();return code;
}
