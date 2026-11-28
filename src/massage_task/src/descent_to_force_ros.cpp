#include "massage_task/descent_to_force_ros.hpp"
#include <cmath>
namespace massage_task
{
DescentToForceRos::DescentToForceRos(rclcpp::Node::SharedPtr n,std::shared_ptr<MotionFlow> f,
    std::function<void()> preflight,std::shared_ptr<DescentDriverClient> driver,
    std::function<void(double,const Action::Result&)> completed,AdmitGoal admit)
  : node_(std::move(n)), flow_(std::move(f)), preflight_(std::move(preflight)),
    driver_(std::move(driver)), completed_(std::move(completed)), admit_(std::move(admit))
{
  if(!node_ || !flow_)throw std::invalid_argument("force descent requires shared MotionFlow");
  if(!driver_)driver_=std::make_shared<DescentDriverClient>(node_);
  server_=rclcpp_action::create_server<Action>(node_,"/massage_task/descend_to_force",
    [this](const auto &id,std::shared_ptr<const Action::Goal> g){
      std::lock_guard<std::mutex> lock(mutex_);
      if(active_ || flow_->closing() || flow_->blocked() || !std::isfinite(g->target_force_n) ||
        g->target_force_n<=0 || g->target_force_n>=13)return rclcpp_action::GoalResponse::REJECT;
      if (admit_ && !admit_("/massage_task/descend_to_force", id))
        return rclcpp_action::GoalResponse::REJECT;
      active_ = true;
      terminal_published_ = false;
      task_stop_ready_ = false;
      id_ = id;
      token_ = std::make_shared<massage_motion::ExecutionCancellation>();
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [this](std::shared_ptr<Handle> h){std::lock_guard<std::mutex> lock(mutex_);
      if(!active_ || h->get_goal_id()!=id_)return rclcpp_action::CancelResponse::REJECT;
      token_->cancel();return rclcpp_action::CancelResponse::ACCEPT;},
    [this](std::shared_ptr<Handle> h){
      std::thread previous;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        previous = std::move(worker_);
      }
      if(previous.joinable())previous.join();
      try
      {
        std::lock_guard<std::mutex> lock(mutex_);
        worker_ = std::thread([this, h, token=token_]
        {
          execute(h, token);
        });
      }
      catch(const std::exception &e){auto r=std::make_shared<Action::Result>();r->error_code="WORKER_START_FAILED";r->message=e.what();h->abort(r);
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = false;
        terminal_published_ = true;
        task_stop_ready_ = true;
      }
    });
}
DescentToForceRos::~DescentToForceRos()
{
  std::thread worker;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(token_)token_->cancel();
    worker = std::move(worker_);
  }
  if(worker.joinable())worker.join();
}

bool DescentToForceRos::finish()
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
void DescentToForceRos::execute(std::shared_ptr<Handle> h,std::shared_ptr<massage_motion::ExecutionCancellation> token)
{
  auto result=std::make_shared<Action::Result>();bool driver_pending=false;
  bool driver_started = false;
  std::unique_ptr<MotionFlow::Session> session;
  try
  {
    session=flow_->acquire(false,token);
    if(!session){result->error_code="MOTION_FLOW_BUSY";result->message="another task or unresolved recovery owns motion";}
    else
    {
      if(preflight_)preflight_();
      driver_started = true;
      driver_pending=true;
      auto outcome=driver_->run(h->get_goal()->target_force_n,token,
        [h](const Action::Feedback &feedback){h->publish_feedback(std::make_shared<Action::Feedback>(feedback));});
      driver_pending=false;
      *result=std::move(outcome.result);
      if(result->recovery_required)flow_->block();
      // Cache the measured preparation while this same MotionFlow session still
      // owns the robot. Bind it to the requested force, never infer that target.
      if(completed_ && result->success && !result->recovery_required &&
        result->stop_confirmed && result->actual_pose_valid)
        completed_(h->get_goal()->target_force_n,*result);
    }
  }
  catch(const std::exception &e)
  {
    result->success=false;result->error_code="DESCENT_BRIDGE_EXCEPTION";result->message=e.what();
    if(driver_pending){
      result->target_reached=false;result->stop_confirmed=false;result->actual_pose_valid=false;
      result->recovery_required=true;flow_->block();
    }
  }
  catch(...)
  {
    result->success=false;result->error_code="DESCENT_BRIDGE_EXCEPTION";
    result->message="non-standard force descent bridge exception";
    if(driver_pending){
      *result=Action::Result();result->error_code="DESCENT_BRIDGE_EXCEPTION";
      result->message="driver outcome unknown after non-standard bridge exception";
      result->recovery_required=true;flow_->block();
    }
  }
  // Unknown exceptions latch the block before ownership can leave this scope.
  session.reset();
  bool terminal_published = false;
  try
  {
    if (h->is_canceling())
      h->canceled(result);
    else if (result->success)
      h->succeed(result);
    else
      h->abort(result);
    terminal_published = true;
  }
  catch(const std::exception &e){RCLCPP_ERROR(node_->get_logger(),"force descent result publication failed: %s",e.what());}
  catch(...){RCLCPP_ERROR(node_->get_logger(),"force descent result publication failed with non-standard exception");}
  if (!result->success)
    RCLCPP_WARN(node_->get_logger(), "DESCENT_TERMINAL: %s; %s; stop_confirmed=%d recovery_required=%d",
                result->error_code.c_str(), result->message.c_str(), result->stop_confirmed,
                result->recovery_required);
  std::lock_guard<std::mutex> lock(mutex_);
  terminal_published_ = terminal_published;
  recovery_required_ = result->recovery_required;
  task_stop_ready_ = !driver_started || result->stop_confirmed;
  active_ = false;
  token_.reset();
}
}
