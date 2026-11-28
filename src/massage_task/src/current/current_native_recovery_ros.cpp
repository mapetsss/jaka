#include "massage_task/current_native_recovery_ros.hpp"
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace massage_task
{
namespace
{
using Contact = massage_msgs::msg::PressContactState;
Contact contact_evidence(const CurrentStageReceipt &r)
{
  Contact c;
  c.stage = r.recovery_required ? Contact::BLOCKED : Contact::SEPARATED;
  if (r.force_feedback)
  {
    const auto &f = *r.force_feedback;
    c.session_id = f.session_id;
    c.normal_force = f.wrench[2];
    c.wrench_age = f.age;
    c.tcp_age = f.tcp_age;
    c.mode_age = f.mode_age;
  }
  c.stop_confirmed = r.stop_confirmed;
  c.force_disabled = r.mode_exited;
  c.configuration_restored = r.configuration_restored;
  c.unloaded = r.unloaded;
  c.separated = r.separated;
  return c;
}
bool completely_released(const CurrentStageReceipt &r)
{
  return r.success && r.feedback_valid && r.motion_ended && r.stop_confirmed &&
         r.control_released && r.mode_exited && r.configuration_restored && r.unloaded &&
         r.separated && !r.recovery_required;
}
} // namespace
std::string current_recovery_identity_json(const NativeCurrentTechniqueBackend::PendingIdentity &p)
{
  const auto quoted = [](const std::string &value)
  {
    std::ostringstream out;
    out << '"';
    for (unsigned char c : value)
    {
      if (c == '"' || c == '\\')
        out << '\\' << static_cast<char>(c);
      else if (c < 0x20)
        out << "\\u" << std::hex << std::setfill('0') << std::setw(4) << static_cast<unsigned>(c);
      else
        out << static_cast<char>(c);
    }
    out << '"';
    return out.str();
  };
  std::ostringstream out;
  out << "{\"identity_kind\":\"frozen_recovery_responsibility_not_measurement\",\"pending\":"
      << (p.pending ? "true" : "false") << ",\"task_id\":" << quoted(p.task_id)
      << ",\"revision\":" << p.revision << ",\"force_session_id\":" << quoted(p.force_session_id)
      << ",\"control_kind\":" << static_cast<unsigned>(p.control_kind)
      << ",\"position_guard_id\":" << quoted(p.position_guard_id) << '}';
  return out.str();
}

std::string
validate_current_recovery_goal(const massage_msgs::action::RecoverPressContact::Goal &g,
                               const NativeCurrentTechniqueBackend::PendingIdentity &pending)
{
  if (g.communication_probe)
    return "communication_probe始终拒绝且不产生副作用";
  if (!g.execute || !g.parameters_confirmed)
    return "恢复执行/参数尚未明确确认";
  if (g.recovery_id.empty() || g.task_id.empty() || !g.expected_revision)
    return "恢复身份字段缺失";
  if (!pending.pending)
    return "没有未解决的current原会话责任";
  if (g.task_id != pending.task_id || g.expected_revision != pending.revision ||
      g.force_session_id != pending.force_session_id ||
      g.control_kind != pending.control_kind || g.position_guard_id != pending.position_guard_id)
    return "恢复task/revision/force_session_id与冻结责任不匹配";
  if ((g.control_kind == 0U && !g.position_guard_id.empty()) ||
      (g.control_kind == 1U && (g.position_guard_id.empty() || !g.force_session_id.empty())) ||
      g.control_kind > 1U)
    return "恢复控制种类与原始租约身份无效";
  return {};
}
CurrentNativeRecoveryRos::CurrentNativeRecoveryRos(
    const rclcpp::Node::SharedPtr &node, std::shared_ptr<NativeCurrentTechniqueBackend> backend,
    std::shared_ptr<MotionFlow> flow, double timeout)
    : backend_(std::move(backend)), flow_(std::move(flow)), timeout_(timeout)
{
  if (!node || !backend_ || !flow_ || !std::isfinite(timeout_) || timeout_ <= 0)
    throw std::invalid_argument("current recovery dependencies/timeout invalid");
  group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  query_ = node->create_service<std_srvs::srv::Trigger>(
      "/massage_task/get_current_contact_recovery",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        response->success = true;
        response->message = current_recovery_identity_json(backend_->pending_identity());
      },
      rmw_qos_profile_services_default, group_);
  server_ = rclcpp_action::create_server<Action>(
      node, "/massage_task/recover_current_contact",
      std::bind(&CurrentNativeRecoveryRos::goal, this, std::placeholders::_1,
                std::placeholders::_2),
      std::bind(&CurrentNativeRecoveryRos::cancel, this, std::placeholders::_1),
      std::bind(&CurrentNativeRecoveryRos::accepted, this, std::placeholders::_1),
      rcl_action_server_get_default_options(), group_);
}
CurrentNativeRecoveryRos::~CurrentNativeRecoveryRos()
{
  query_.reset();
  server_.reset();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shutting_down_ = true;
    if (cancellation_)
      cancellation_->cancel();
  }
  if (worker_.joinable())
    worker_.join();
}
rclcpp_action::GoalResponse CurrentNativeRecoveryRos::goal(const rclcpp_action::GoalUUID &id,
                                                           std::shared_ptr<const Action::Goal> g)
{
  if (g->communication_probe)
    return rclcpp_action::GoalResponse::REJECT;
  const auto invalid = validate_current_recovery_goal(*g, backend_->pending_identity());
  std::lock_guard<std::mutex> lock(mutex_);
  if (!invalid.empty() || shutting_down_ || reserved_ || active_ || !flow_->blocked() ||
      recovery_ids_.count(g->recovery_id) || recovery_ids_.size() >= 4096)
    return rclcpp_action::GoalResponse::REJECT;
  reserved_ = true;
  reserved_id_ = id;
  recovery_ids_.insert(g->recovery_id);
  cancellation_ = std::make_shared<massage_motion::ExecutionCancellation>();
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}
rclcpp_action::CancelResponse CurrentNativeRecoveryRos::cancel(std::shared_ptr<Handle> h)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if ((reserved_ && h->get_goal_id() == reserved_id_) || active_ == h)
  {
    if (cancellation_)
      cancellation_->cancel();
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  return rclcpp_action::CancelResponse::REJECT;
}
void CurrentNativeRecoveryRos::accepted(std::shared_ptr<Handle> h)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_ || !reserved_ || h->get_goal_id() != reserved_id_)
    {
      auto r = std::make_shared<Action::Result>();
      r->recovery_required = true;
      r->message = "current恢复预留已失效";
      h->abort(r);
      return;
    }
    reserved_ = false;
    active_ = h;
  }
  if (worker_.joinable())
    worker_.join();
  worker_ = std::thread([this, h] { run(h); });
}
void CurrentNativeRecoveryRos::run(std::shared_ptr<Handle> h)
{
  auto result = std::make_shared<Action::Result>();
  result->recovery_required = true;
  result->control_kind = h->get_goal()->control_kind;
  result->position_guard_id = h->get_goal()->position_guard_id;
  std::shared_ptr<massage_motion::ExecutionCancellation> token;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    token = cancellation_;
  }
  try
  {
    const auto &g = *h->get_goal();
    auto owner = flow_->acquire(true, token);
    if (!owner)
      result->message = "MotionFlow由其他任务持有，恢复未执行";
    else if (token->canceled())
      result->message = "current恢复在提交前取消";
    else
    {
      auto invalid = validate_current_recovery_goal(g, backend_->pending_identity());
      if (!invalid.empty())
        result->message = invalid;
      else
      {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(timeout_));
        const auto receipt = backend_->recover(g.task_id, g.expected_revision, token, deadline);
        result->contact = contact_evidence(receipt);
        result->stop_confirmed = receipt.stop_confirmed;
        result->message = receipt.message;
        auto update = std::make_shared<Action::Feedback>();
        update->contact = result->contact;
        update->message = result->message;
        h->publish_feedback(update);
        if (completely_released(receipt))
        {
          const auto confirmed = flow_->confirm_recovery(*owner, result->contact);
          result->success = result->recovery_confirmed = confirmed.success;
          result->recovery_required = !confirmed.success;
          if (!confirmed.success)
            result->message += "; Flow复核: " + confirmed.message;
        }
      }
    }
  }
  catch (const std::exception &e)
  {
    result->message = std::string("current恢复异常，责任保留: ") + e.what();
  }
  catch (...)
  {
    result->message = "current恢复未知异常，责任保留";
  }
  if (result->recovery_required)
  {
    backend_->retain_recovery_identity();
    flow_->block();
  }
  try
  {
    if (token->canceled() || h->is_canceling())
      h->canceled(result);
    else if (result->success)
      h->succeed(result);
    else
      h->abort(result);
  }
  catch (...)
  {
    flow_->block();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  active_.reset();
}
} // namespace massage_task
