#include "massage_task/real_technique_ros.hpp"
#include <iomanip>
#include <sstream>

namespace massage_task::realtech
{
Input real_request(const massage_msgs::action::RunPress::Goal &g)
{return PressInput{g.maximum_force_n,g.duration_s,g.frequency_per_min};}
Input real_request(const massage_msgs::action::RunPush::Goal &g)
{
  if(g.direction_deg.size()!=1)throw ContractError("MISSING_DIRECTION","direction_deg must contain exactly one explicit value");
  return PushInput{g.maximum_force_n,g.duration_s,g.frequency_per_min,g.stroke_mm,g.direction_deg.front()};
}
Input real_request(const massage_msgs::action::RunKnead::Goal &g)
{return KneadInput{g.maximum_force_n,g.duration_s,g.frequency_per_min,g.radius_mm};}

RealTechniqueRos::RealTechniqueRos(rclcpp::Node::SharedPtr node,std::shared_ptr<MotionFlow> flow,
    std::shared_ptr<IModuleBackend> backend,std::function<FlowObservation()> actual_exit,Prepare prepare,
    AdmitGoal admit)
  : node_(std::move(node)), flow_(std::move(flow)), backend_(std::move(backend)),
    actual_exit_(std::move(actual_exit)), prepare_(std::move(prepare)), admit_(std::move(admit))
{
  if(!node_ || !flow_ || !backend_)throw std::invalid_argument("real technique ROS needs common ownership and backend");
  press_=create<massage_msgs::action::RunPress>("/massage_task/press");
  push_=create<massage_msgs::action::RunPush>("/massage_task/push");
  knead_=create<massage_msgs::action::RunKnead>("/massage_task/knead");
}
RealTechniqueRos::~RealTechniqueRos()
{
  std::thread worker;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(cancellation_)cancellation_->cancel();
    worker = std::move(worker_);
  }
  if(worker.joinable())worker.join();
}

bool RealTechniqueRos::finish()
{
  bool ready;
  std::thread worker;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!flow_->closing() || active_)
      return false;
    ready = terminal_published_ && task_stop_ready_ && !recovery_required_;
    worker = std::move(worker_);
  }
  if (worker.joinable())
    worker.join();
  return ready;
}
template<class Action>
typename rclcpp_action::Server<Action>::SharedPtr RealTechniqueRos::create(const std::string &endpoint)
{
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  return rclcpp_action::create_server<Action>(node_,endpoint,
    [this,endpoint](const rclcpp_action::GoalUUID &id,const std::shared_ptr<const typename Action::Goal> goal) {
      try{cadence(real_request(*goal));}
      catch(const std::exception &e){RCLCPP_ERROR(node_->get_logger(),"%s",e.what());return rclcpp_action::GoalResponse::REJECT;}
      std::lock_guard<std::mutex> lock(mutex_);
      if(active_ || flow_->closing() || flow_->blocked())return rclcpp_action::GoalResponse::REJECT;
      if (admit_ && !admit_(endpoint, id))
        return rclcpp_action::GoalResponse::REJECT;
      terminal_published_=false;
      task_stop_ready_=false;
      active_=true;active_id_=id;cancellation_=std::make_shared<massage_motion::ExecutionCancellation>();
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [this](const std::shared_ptr<Handle> handle) {
      std::lock_guard<std::mutex> lock(mutex_);
      if(!active_ || handle->get_goal_id()!=active_id_)return rclcpp_action::CancelResponse::REJECT;
      cancellation_->cancel();return rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](const std::shared_ptr<Handle> handle) {
      std::thread previous;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        previous = std::move(worker_);
      }
      if(previous.joinable())previous.join();
      try
      {
        std::lock_guard<std::mutex> lock(mutex_);
        worker_ = std::thread([this, handle, token=cancellation_]
        {
          execute<Action>(handle, token);
        });
      }
      catch(const std::exception &e)
      {
        auto result=std::make_shared<typename Action::Result>();result->result.error_code="WORKER_START_FAILED";result->result.message=e.what();
        handle->abort(result);
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = false;
        terminal_published_ = true;
        task_stop_ready_ = true;
      }
    });
}
template<class Action>
void RealTechniqueRos::execute(std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>> handle,
    std::shared_ptr<massage_motion::ExecutionCancellation> token)
{
  auto wire=std::make_shared<typename Action::Result>();
  bool terminal_published = false;
  bool task_started = false;
  std::unique_ptr<MotionFlow::Session> session;
  try
  {
    std::ostringstream task_identity;
    for (const auto byte : handle->get_goal_id())
      task_identity << std::hex << std::setfill('0') << std::setw(2) << unsigned(byte);
    backend_->set_goal_identity(task_identity.str());
    const auto input=real_request(*handle->get_goal());
    const auto c=cadence(input);
    session=flow_->acquire(false,token);
    Result result;
    if(!session)
    {
      result.error_code="MOTION_FLOW_BUSY";result.message="common MotionFlow is owned or awaiting recovery";
      result.requested_cycles=c.requested_cycles;result.requested_duration_s=c.requested_duration_s;
      result.requested_maximum_force_n=std::visit([](const auto &r){return r.maximum_force_n;},input);
      result.force_role=std::holds_alternative<PushInput>(input)?ForceRole::ReservedUnused:ForceRole::DepthReference;
    }
    else
    {
      task_started = true;
      Prepare prepare;
      if(prepare_)
      {
        auto feedback=std::make_shared<typename Action::Feedback>();
        feedback->progress.stage="PREPARING_FORCE";feedback->progress.requested_cycles=c.requested_cycles;
        feedback->progress.requested_period_s = std::holds_alternative<PressInput>(input) ?
            c.requested_duration_s / double(c.requested_cycles) : c.period_s;
        handle->publish_feedback(feedback);
        prepare = [this, &task_started](const Input &request,
            std::shared_ptr<massage_motion::ExecutionCancellation> cancellation)
        {
          auto result = prepare_(request, std::move(cancellation));
          // A pre-dispatch rejection has no task stop receipt. Shutdown still
          // requires independent fresh stop/mode/ownership evidence and cleanup.
          task_started = result.success || !result.motion_not_started;
          return result;
        };
      }
      result=run_prepared_series(input,*backend_,token,prepare,
        [handle](const Result &r,StageKind stage) {
          auto feedback=std::make_shared<typename Action::Feedback>();auto &v=feedback->progress;
          v.requested_cycles=r.requested_cycles;v.completed_cycles=r.completed_cycles;v.stage=stage_name(stage);
          v.requested_period_s=r.requested_period_s;v.planned_period_s=r.planned_period_s;
          v.extended=r.extended;v.reasons=r.reasons;handle->publish_feedback(feedback);
        });
      if(result.evidence.recovery_required)flow_->block();
    }
    auto &value=wire->result;
    value.success=result.success;value.error_code=result.error_code;value.message=result.message;
    std::ostringstream identity;for(auto byte:handle->get_goal_id())identity<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(byte);
    value.goal_identity=identity.str();value.requested_cycles=result.requested_cycles;value.completed_cycles=result.completed_cycles;
    value.requested_duration_s=result.requested_duration_s;value.planned_duration_s=result.planned_duration_s;
    value.actual_duration_s=result.actual_duration_s;value.requested_maximum_force_n=result.requested_maximum_force_n;
    value.preparation_succeeded=result.preparation_succeeded;
    value.preparation_duration_s=result.preparation_duration_s;
    value.force_role=result.force_role==ForceRole::ReservedUnused?
      (prepare_?"PREPARATION_ONLY":"RESERVED_UNUSED"):"DEPTH_REFERENCE";
    value.force_input_applied=prepare_?result.preparation_force_applied:result.force_role==ForceRole::DepthReference &&
      (result.completed_cycles>0 || (result.evidence.actual_position_valid && !result.evidence.control_identity.empty()));
    value.observed_peak_force_valid=result.evidence.observed_peak_force_n.has_value();
    if(value.observed_peak_force_valid)value.observed_peak_force_n=*result.evidence.observed_peak_force_n;
    value.extended=result.extended;value.reasons=result.reasons;value.stop_confirmed=result.evidence.stop_confirmed;
    value.recovery_required=result.evidence.recovery_required;value.control_identity=result.evidence.control_identity;
    if(actual_exit_ && result.evidence.actual_position_valid)
    {
      const auto actual=actual_exit_();value.actual_exit_valid=actual.valid && actual.tcp.has_value();
      if(value.actual_exit_valid)value.actual_exit=*actual.tcp;
    }
    if(handle->is_canceling())handle->canceled(wire);
    else if(value.success)handle->succeed(wire);
    else handle->abort(wire);
    terminal_published = true;
  }
  catch(const std::exception &e)
  {
    wire->result.error_code="ACTION_EXECUTION_EXCEPTION";wire->result.message=e.what();
    wire->result.success=false;wire->result.actual_exit_valid=false;wire->result.stop_confirmed=false;
    wire->result.recovery_required=true;flow_->block();
    try
    {
      if (handle->is_canceling())
        handle->canceled(wire);
      else
        handle->abort(wire);
      terminal_published = true;
    }
    catch (...) {}
  }
  catch(...)
  {
    wire->result.error_code="ACTION_EXECUTION_EXCEPTION";wire->result.message="unknown execution exception; motion responsibility unresolved";
    wire->result.success=false;wire->result.actual_exit_valid=false;wire->result.stop_confirmed=false;
    wire->result.recovery_required=true;flow_->block();
    try
    {
      if (handle->is_canceling())
        handle->canceled(wire);
      else
        handle->abort(wire);
      terminal_published = true;
    }
    catch (...) {}
  }
  session.reset();
  if (!wire->result.success)
    RCLCPP_WARN(node_->get_logger(), "TECHNIQUE_TERMINAL: %s; %s; stop_confirmed=%d recovery_required=%d",
                wire->result.error_code.c_str(), wire->result.message.c_str(),
                wire->result.stop_confirmed, wire->result.recovery_required);
  std::lock_guard<std::mutex> lock(mutex_);
  terminal_published_ = terminal_published;
  recovery_required_ = wire->result.recovery_required;
  task_stop_ready_ = !task_started || wire->result.stop_confirmed;
  active_ = false;
  cancellation_.reset();
}
}
