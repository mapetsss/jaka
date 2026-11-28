#include "massage_task/current_technique_ros.hpp"
#include "adaptive_motion.hpp"

#include <stdexcept>

namespace massage_task
{
CurrentTechniqueConfig load_current_technique_config(const rclcpp::Node::SharedPtr &node,
                                                     const PressForceProfile &profile)
{
  CurrentTechniqueConfig config;
  config.force_profile = profile;
  const auto read = [&](const std::string &name, auto fallback) {
    const auto key = "current_technique." + name;
    if (!node->has_parameter(key))
      node->declare_parameter(key, fallback);
    return node->get_parameter(key).get_value<decltype(fallback)>();
  };
  config.frame_id = read("frame_id", std::string{});
  const auto normal = read("normal", std::vector<double>{});
  const auto tangent = read("tangent", std::vector<double>{});
  if (normal.size() == 3U)
    config.normal = std::array<double, 3>{normal[0], normal[1], normal[2]};
  else if (!normal.empty())
    throw std::invalid_argument("current_technique.normal 必须为3个单位向量分量");
  if (tangent.size() == 3U)
    config.tangent = std::array<double, 3>{tangent[0], tangent[1], tangent[2]};
  else if (!tangent.empty())
    throw std::invalid_argument("current_technique.tangent 必须为3个单位向量分量");
  config.press_zero_bias_confirmed = read("zero_bias_confirmed", false);
  config.press_compensation_confirmed = read("compensation_confirmed", false);
  config.press_maximum_travel_m = read("press_maximum_travel_mm", 0.0) * 0.001;
  const std::string threshold_key = "contact_defaults.press_contact_threshold_n";
  if (!node->has_parameter(threshold_key)) node->declare_parameter(threshold_key, 0.0);
  config.press_contact_threshold_n = node->get_parameter(threshold_key).as_double();
  config.push_length_m = read("push_length_mm", 0.0) * 0.001;
  config.spiral_turns = read("spiral_turns", 0.0);
  config.spiral_clockwise = read("spiral_clockwise", true);
  const std::string force_key = "contact_defaults.target_force_n";
  if (!node->has_parameter(force_key))
    node->declare_parameter(force_key, 0.0);
  config.default_force_n = node->get_parameter(force_key).as_double();
  config.lift_m = read("lift_mm", 0.0) * 0.001;
  config.return_speed_m_s = read("return_speed_mm_s", 0.0) * 0.001;
  config.acceleration_m_s2 = read("acceleration_mm_s2", 0.0) * 0.001;
  config.sample_period_s = read("sample_period_s", 0.0);
  const auto points = read("maximum_points", int64_t{10000});
  if (points < 3 || points > 1000000)
    throw std::invalid_argument("current_technique.maximum_points 必须在 [3,1000000] 内");
  config.maximum_points = static_cast<std::size_t>(points);
  config.operation_timeout_s = read("operation_timeout_s", config.operation_timeout_s);
  config.maximum_feedback_age_s = read("maximum_feedback_age_s", config.maximum_feedback_age_s);
  config.limits.press_maximum_force_n = read("limits.press.maximum_force_n", 0.0);
  config.limits.knead_maximum_force_n = read("limits.knead.maximum_force_n", 0.0);
  config.limits.push_maximum_length_m = read("limits.push.maximum_length_mm", 0.0) * 0.001;
  config.limits.knead_maximum_radius_m = read("limits.knead.maximum_radius_mm", 0.0) * 0.001;
  config.limits.push_maximum_requested_duration_s = read("limits.push.maximum_requested_duration_s", 0.0);
  config.limits.knead_maximum_requested_duration_s = read("limits.knead.maximum_requested_duration_s", 0.0);
  return config;
}

CurrentTechniqueRosInterface::CurrentTechniqueRosInterface(rclcpp::Node::SharedPtr node,
    std::shared_ptr<CurrentTechniqueRunner> runner, std::function<bool()> task_busy)
: node_(std::move(node)), runner_(std::move(runner)), task_busy_(std::move(task_busy))
{
  server_ = rclcpp_action::create_server<Action>(node_, "/massage_task/run_current_technique",
      [this](const auto &goal_id, const std::shared_ptr<const Action::Goal> &goal) {
        const auto request = current_request(goal->task_id, goal->revision,
            static_cast<massage_motion::TechniquePathType>(goal->technique), goal->parameters);
        // Reject malformed wire requests here. Configuration/preflight failures
        // belong in an accepted Action result so the client receives the cause.
        const auto invalid = validate_current_request(request, true);
        if (!invalid.empty()) RCLCPP_ERROR(node_->get_logger(), "%s", invalid.c_str());
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_ || (task_busy_ && task_busy_()) || !goal->parameters.enabled ||
            !invalid.empty())
          return rclcpp_action::GoalResponse::REJECT;
        const auto previous = revisions_.find(goal->task_id);
        if (previous != revisions_.end() && goal->revision <= previous->second)
        {
          RCLCPP_ERROR(node_->get_logger(), "Repeated/stale current task revision: task_id=%s",
                       goal->task_id.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (previous == revisions_.end() && revisions_.size() >= 256U)
        {
          RCLCPP_ERROR(node_->get_logger(),
              "Current task identity capacity exhausted (256 retained identities); task_id=%s; "
              "persistent clients can continue existing identities with increasing revisions",
              goal->task_id.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        revisions_[goal->task_id] = goal->revision;
        goal_id_ = goal_id;
        active_ = true;
        cancellation_ = std::make_shared<massage_motion::ExecutionCancellation>();
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle> &handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!active_ || handle->get_goal_id() != goal_id_)
          return rclcpp_action::CancelResponse::REJECT;
        if (cancellation_)
          cancellation_->cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> &handle) {
        if (worker_.joinable())
          worker_.join();
        try
        {
          worker_ = std::thread([this, handle, token = cancellation_] { execute(handle, token); });
        }
        catch (const std::exception &error)
        {
          auto result = std::make_shared<Action::Result>();
          result->message = error.what();
          handle->abort(result);
          std::lock_guard<std::mutex> lock(mutex_);
          active_ = false;
        }
      });
}

CurrentTechniqueRosInterface::~CurrentTechniqueRosInterface()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cancellation_)
      cancellation_->cancel();
  }
  if (worker_.joinable())
    worker_.join();
}

void CurrentTechniqueRosInterface::execute(const std::shared_ptr<GoalHandle> &handle,
    const std::shared_ptr<massage_motion::ExecutionCancellation> &token)
{
  const auto goal = handle->get_goal();
  const auto resolved = runner_->resolve_request(current_request(goal->task_id, goal->revision,
      static_cast<massage_motion::TechniquePathType>(goal->technique), goal->parameters));
  const auto performance = adaptive_motion::report(resolved);
  const auto value = runner_->run(current_request(goal->task_id, goal->revision,
      static_cast<massage_motion::TechniquePathType>(goal->technique), goal->parameters), token,
      [&](std::size_t cycles, CurrentTechniqueStage stage) {
        auto feedback = std::make_shared<Action::Feedback>();
        feedback->completed_cycles = static_cast<uint32_t>(cycles);
        feedback->stage = current_stage_name(stage);
        if (!performance.empty()) feedback->stage += "; " + performance;
        handle->publish_feedback(feedback);
      });
  auto result = std::make_shared<Action::Result>();
  result->success = value.success && !token->canceled();
  result->error = static_cast<uint8_t>(token->canceled() ? FlowError::kCanceled : value.error);
  result->message = value.message;
  if (value.evidence.force_feedback)
    result->force_session_id = value.evidence.force_feedback->session_id;
  result->control_kind = goal->technique == Action::Goal::PRESS ? 1U : 0U;
  result->position_guard_id = value.position_guard_id;
  result->trigger_valid = value.force_trigger_valid;
  result->trigger_force_n = value.trigger_force_n;
  if (value.force_trigger_feedback)
    result->force_trigger_batch = value.force_trigger_feedback->read_batch;
  result->maximum_force_n = value.maximum_force_n;
  result->maximum_travel_mm = value.maximum_travel_m * 1000.0;
  result->press_positions_learned = value.press_positions_learned;
  result->press_upper_pose = value.press_upper_pose;
  result->press_lower_pose = value.press_lower_pose;
  result->task_id = goal->task_id;
  result->revision = goal->revision;
  result->completed_cycles = static_cast<uint32_t>(value.completed_cycles);
  result->requested_duration_s = value.requested_duration_s;
  result->actual_duration_s = value.actual_duration_s;
  result->effective_duration_s = value.effective_duration_s;
  result->actual_run_duration_s = value.actual_run_duration_s;
  result->feedback_valid = value.evidence.feedback_valid;
  result->motion_ended = value.evidence.motion_ended;
  result->stop_confirmed = value.evidence.stop_confirmed;
  result->control_released = value.evidence.control_released;
  result->mode_exited = value.evidence.mode_exited;
  result->configuration_restored = value.evidence.configuration_restored;
  result->unloaded = value.evidence.unloaded;
  result->separated = value.evidence.separated;
  result->recovery_required = value.recovery_required;
  result->actual_exit_valid = value.handoff.has_value();
  if (result->actual_exit_valid)
    result->actual_exit = *value.handoff->actual_exit.tcp;
  try
  {
    if (handle->is_canceling())
      handle->canceled(result);
    else if (result->success)
      handle->succeed(result);
    else
      handle->abort(result);
  }
  catch (const std::exception &error)
  {
    RCLCPP_ERROR(node_->get_logger(), "当前位置手法结果发布失败: %s", error.what());
  }
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = false;
}
}  // namespace massage_task
