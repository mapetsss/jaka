#include "massage_task/motion_flow.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

#include "massage_motion/execution_validation.hpp"
#include "massage_motion/motion_validation.hpp"
#include "massage_motion/trajectory_endpoint_error.hpp"

namespace massage_task
{
namespace
{
FlowResult failure(FlowError error, const std::string &message)
{
  FlowResult result;
  result.error = error;
  result.message = message;
  return result;
}

FlowResult confirmed(const FlowObservation &actual)
{
  FlowResult result;
  result.success = true;
  result.message = "实测到位确认";
  result.actual = actual;
  return result;
}

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool pose_valid(const geometry_msgs::msg::PoseStamped &pose)
{
  const auto &p = pose.pose.position;
  const auto &q = pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return !pose.header.frame_id.empty() && std::isfinite(p.x) && std::isfinite(p.y) &&
         std::isfinite(p.z) && std::isfinite(norm) && std::abs(norm - 1.0) <= 1.0e-6;
}
}  // namespace

MotionFlow::Session::Session(MotionFlow &owner, std::unique_lock<std::mutex> lock,
                            std::shared_ptr<massage_motion::ExecutionCancellation> token)
: cancellation(token ? std::move(token) :
      std::make_shared<massage_motion::ExecutionCancellation>()), owner_(owner),
  lock_(std::move(lock))
{
  std::lock_guard<std::mutex> guard(owner_.cancellation_mutex_);
  owner_.active_cancellation_ = cancellation;
  if (owner_.closing())
    cancellation->cancel();
}

MotionFlow::Session::~Session()
{
  std::lock_guard<std::mutex> guard(owner_.cancellation_mutex_);
  owner_.active_cancellation_.reset();
}

MotionFlow::MotionFlow(MotionFlowConfig config,
                       std::shared_ptr<massage_motion::IMotionPlanner> planner,
                       std::shared_ptr<massage_motion::ITrajectoryExecutor> executor, Observe observe)
: config_(std::move(config)), planner_(std::move(planner)), executor_(std::move(executor)),
  observe_(std::move(observe))
{
  const std::set<std::string> names(config_.joint_names.begin(), config_.joint_names.end());
  if (!planner_ || !executor_ || !observe_ || config_.joint_names.empty() || names.count("") ||
      names.size() != config_.joint_names.size() || !positive(config_.joint_tolerance_rad) ||
      !positive(config_.translation_tolerance_m) || !positive(config_.rotation_tolerance_rad) ||
      !positive(config_.maximum_feedback_age_s) || !positive(config_.operation_timeout_s) ||
      !positive(config_.planning_timeout_s) || !positive(config_.velocity_scale) ||
      config_.velocity_scale > 1.0 || !positive(config_.acceleration_scale) ||
      config_.acceleration_scale > 1.0)
    throw std::invalid_argument("运动流程依赖、关节名称或数值配置无效");
}

std::unique_ptr<MotionFlow::Session> MotionFlow::acquire(
    bool recovery, std::shared_ptr<massage_motion::ExecutionCancellation> token)
{
  std::unique_lock<std::mutex> lock(owner_mutex_, std::try_to_lock);
  if (!lock.owns_lock() || (!recovery && (blocked() || closing())))
    return {};
  auto session = std::unique_ptr<Session>(new Session(*this, std::move(lock), std::move(token)));
  if (!recovery && closing())
    return {};
  return session;
}

FlowResult MotionFlow::observe_entry(Session &session, FlowObservation &actual)
{
  return inspect(session, actual);
}

bool MotionFlow::blocked() const
{
  return blocked_.load() || executor_->execution_responsibility() !=
                              massage_motion::ExecutionResponsibility::None;
}

void MotionFlow::block()
{
  blocked_.store(true);
}

void MotionFlow::close()
{
  closing_.store(true);
  cancel();
}

bool MotionFlow::closing() const
{
  return closing_.load();
}

void MotionFlow::cancel()
{
  // 同一把锁覆盖停止请求与 Session 析构，避免迟到的取消落到下一所有者。
  std::lock_guard<std::mutex> guard(cancellation_mutex_);
  if (active_cancellation_)
    active_cancellation_->cancel();
  if (executing_.load())
  {
    try
    {
      (void)executor_->request_cancel();
    }
    catch (...)
    {
      // 取消意图仍已锁存；停止调用异常不能解除执行责任。
      block();
    }
  }
}

FlowResult MotionFlow::inspect(Session &session, FlowObservation &actual, bool recovering)
{
  if (&session.owner_ != this || !session.lock_.owns_lock())
    return failure(FlowError::kBusy, "缺少当前运动所有权");
  if (session.cancellation->canceled())
    return failure(FlowError::kCanceled, "运动流程已取消，禁止普通回位");
  if ((!recovering && blocked_.load()) || executor_->execution_responsibility() !=
                                           massage_motion::ExecutionResponsibility::None)
    return failure(FlowError::kPrecondition, "停止或执行责任未知，禁止后续运动");
  actual = observe_();
  const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - actual.sampled_at).count();
  const auto &joints = actual.state.joint_state;
  const auto joint_check = massage_motion::calculate_joint_target_error(
      config_.joint_names, std::vector<double>(config_.joint_names.size(), 0.0), joints);
  if (!actual.valid || actual.source.empty() || actual.sequence == 0U || age < 0.0 ||
      age > config_.maximum_feedback_age_s || !joint_check.valid || actual.state.is_diff)
    return failure(FlowError::kFeedbackInvalid, "机器人反馈未知、过期或关节数据无效");
  if (!session.source_.empty() &&
      (session.source_ != actual.source || actual.sequence < session.sequence_ ||
       actual.sampled_at < session.sampled_at_ ||
       (actual.sequence == session.sequence_ && actual.sampled_at != session.sampled_at_)))
  {
    block();
    return failure(FlowError::kFeedbackInvalid, "运动会话内反馈身份或采样顺序发生变化");
  }
  session.source_ = actual.source;
  session.sequence_ = actual.sequence;
  session.sampled_at_ = actual.sampled_at;
  if (session.tool_reference_)
  {
    const auto &reference = *session.tool_reference_;
    if (!actual.tool_valid || actual.tool_id != reference.tool_id ||
        actual.user_frame_id != reference.user_frame_id ||
        actual.tool_tcp_mm_rad != reference.tool_tcp_mm_rad)
    {
      block();
      return failure(FlowError::kFeedbackInvalid, "运动会话内工具或坐标系发生变化");
    }
  }
  else if (actual.tool_valid)
    session.tool_reference_ = actual;
  if (!actual.powered || !actual.enabled || !actual.motion_allowed || !actual.idle ||
      !actual.mode_valid || !actual.force_disabled || actual.recovery_required)
    return failure(FlowError::kPrecondition, "上电、使能、静止、模式退出或恢复条件不满足");
  if (session.cancellation->canceled())
    return failure(FlowError::kCanceled, "反馈确认期间取消");
  return confirmed(actual);
}

bool MotionFlow::target_valid(const massage_motion::MotionTarget &target) const
{
  if (const auto *joint = std::get_if<massage_motion::JointTarget>(&target))
    return joint->positions.size() == config_.joint_names.size() &&
           std::all_of(joint->positions.begin(), joint->positions.end(),
                       [](double value) { return std::isfinite(value); });
  if (const auto *pose = std::get_if<massage_motion::PoseTarget>(&target))
    return pose_valid(pose->pose) && pose->linear_cycle_count == 0U &&
           pose->linear_hold_duration == 0.0;
  // 命名位必须先在装配层解析；圆弧不是本层的业务终点。
  return false;
}

bool MotionFlow::reached(const massage_motion::MotionTarget &target,
                         const FlowObservation &actual) const
{
  if (const auto *joint = std::get_if<massage_motion::JointTarget>(&target))
    return massage_motion::joint_target_reached(massage_motion::calculate_joint_target_error(
        config_.joint_names, joint->positions, actual.state.joint_state), config_.joint_tolerance_rad);
  const auto *pose = std::get_if<massage_motion::PoseTarget>(&target);
  if (!pose || !actual.tcp || !pose_valid(*actual.tcp) ||
      pose->pose.header.frame_id != actual.tcp->header.frame_id)
    return false;
  const auto &p = pose->pose.pose.position;
  const auto &a = actual.tcp->pose.position;
  const auto &q = pose->pose.pose.orientation;
  const auto &r = actual.tcp->pose.orientation;
  const double dot = std::abs(q.x * r.x + q.y * r.y + q.z * r.z + q.w * r.w);
  return std::hypot(std::hypot(p.x - a.x, p.y - a.y), p.z - a.z) <=
             config_.translation_tolerance_m &&
         2.0 * std::acos(std::min(1.0, dot)) <= config_.rotation_tolerance_rad;
}

FlowResult MotionFlow::validate_path(
    const std::optional<std::vector<massage_motion::MotionRequest>> &path,
    const massage_motion::MotionTarget &target) const
{
  if (!target_valid(target) || !path || path->empty())
    return failure(FlowError::kNotConfigured, "入口/返回目标或显式路径缺失");
  for (const auto &leg : *path)
  {
    const auto validation = massage_motion::validate_motion_request(leg);
    if (!validation.valid || !target_valid(leg.target) || !leg.avoid_collisions ||
        (leg.motion_type != massage_motion::MotionType::kPtp &&
         leg.motion_type != massage_motion::MotionType::kLin))
      return failure(FlowError::kNotConfigured, "路径段无效或未启用路径碰撞检查: " + validation.message);
  }
  FlowObservation endpoint;
  if (const auto *joint = std::get_if<massage_motion::JointTarget>(&path->back().target))
  {
    endpoint.state.joint_state.name = config_.joint_names;
    endpoint.state.joint_state.position = joint->positions;
  }
  else
    endpoint.tcp = std::get<massage_motion::PoseTarget>(path->back().target).pose;
  if (!reached(target, endpoint))
    return failure(FlowError::kNotConfigured, "显式路径终点与业务目标不一致");
  FlowResult result;
  result.success = true;
  return result;
}

FlowResult MotionFlow::move(Session &session, const massage_motion::MotionTarget &target,
                            const std::vector<massage_motion::MotionRequest> &path, bool verify_only,
                            bool allow_target_shortcut)
{
  if (!target_valid(target))
    return failure(FlowError::kNotConfigured, "业务目标缺失或无效");
  if (!path.empty())
  {
    const auto checked = validate_path(path, target);
    if (!checked.success)
      return checked;
  }
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(config_.operation_timeout_s);
  FlowObservation actual;
  auto checked = inspect(session, actual);
  if (!checked.success)
    return checked;
  const auto initial = actual;
  massage_motion::ExecutionResult last_execution;
  const bool already_reached = reached(target, actual);
  if (verify_only && !already_reached)
    return failure(FlowError::kPrecondition, "业务位置未到位，未发送修正运动");
  if (!already_reached || !allow_target_shortcut)
  {
    checked = validate_path(path, target);
    if (!checked.success)
      return checked;
    for (auto leg : path)
    {
      if (std::chrono::steady_clock::now() >= deadline)
        return failure(FlowError::kTimeout, "运动流程超过期限");
      checked = inspect(session, actual);
      if (!checked.success)
        return checked;
      if (reached(leg.target, actual))
        continue;
      leg.planning_timeout = std::min(leg.planning_timeout,
          std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count());
      if (leg.planning_timeout <= 0.0)
        return failure(FlowError::kTimeout, "流程规划预算耗尽");
      leg.start_state = actual.state;
      const auto planning_started = std::chrono::steady_clock::now();
      const auto plan = planner_->plan(leg);
      if (session.cancellation->canceled())
        return failure(FlowError::kCanceled, "规划期间取消，未提交运动");
      if (std::chrono::steady_clock::now() >= deadline)
        return failure(FlowError::kTimeout, "规划超过流程期限，未提交运动");
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - planning_started).count() >
          leg.planning_timeout)
        return failure(FlowError::kTimeout, "规划超过单段预算，未提交运动");
      if (!plan.success)
        return failure(FlowError::kPlanningFailed, "流程规划失败: " + plan.message);
      massage_motion::ExecutionRequest request;
      request.request_id = leg.request_id;
      request.robot_trajectory = plan.trajectory;
      request.timeout = std::chrono::duration<double>(deadline -
          std::chrono::steady_clock::now()).count();
      request.cancellation = session.cancellation;
      request.has_motion_semantics = true;
      request.motion_type = leg.motion_type;
      request.motion_target = leg.target;
      request.velocity_scale = leg.velocity_scale;
      request.acceleration_scale = leg.acceleration_scale;
      request.planner_id = plan.planner_id;
      const auto validation = massage_motion::validate_execution_request(request);
      if (!validation.valid)
        return failure(FlowError::kPlanningFailed, "规划路径无效: " + validation.message);
      const auto &planned = request.robot_trajectory.joint_trajectory;
      const std::set<std::string> planned_names(planned.joint_names.begin(), planned.joint_names.end());
      const std::set<std::string> required_names(config_.joint_names.begin(), config_.joint_names.end());
      if (planned.points.empty() || planned_names != required_names ||
          !request.robot_trajectory.multi_dof_joint_trajectory.points.empty())
        return failure(FlowError::kPlanningFailed, "规划未提供完整关节路径");
      if (const auto *joint = std::get_if<massage_motion::JointTarget>(&leg.target))
      {
        sensor_msgs::msg::JointState endpoint;
        endpoint.name = planned.joint_names;
        endpoint.position = planned.points.back().positions;
        const auto goal_error = massage_motion::calculate_joint_target_error(
            config_.joint_names, joint->positions, endpoint);
        if (!massage_motion::joint_target_reached(goal_error, config_.joint_tolerance_rad))
          return failure(FlowError::kPlanningFailed, "规划路径终点与关节业务目标不符");
      }
      FlowObservation before;
      checked = inspect(session, before);
      if (!checked.success)
        return checked;
      const auto &trajectory = request.robot_trajectory.joint_trajectory;
      const auto start_error = massage_motion::calculate_joint_target_error(
          trajectory.joint_names, trajectory.points.front().positions, before.state.joint_state);
      if (!massage_motion::joint_target_reached(start_error, config_.joint_tolerance_rad) ||
          before.source != actual.source || before.sequence < actual.sequence)
        return failure(FlowError::kFeedbackInvalid, "规划后实际起点或反馈源变化，拒绝执行");
      request.timeout = std::chrono::duration<double>(
          deadline - std::chrono::steady_clock::now()).count();
      if (request.timeout <= 0.0)
        return failure(FlowError::kTimeout, "运动提交前预算耗尽");
      // 异常返回默认保留阻断；仅独立确认终点和责任已释放后解除。
      blocked_.store(true);
      executing_.store(true);
      massage_motion::ExecutionResult execution;
      try
      {
        execution = executor_->execute(request);
      }
      catch (...)
      {
        // execute 异常不证明未提交；传播停止请求，继续保留未知责任阻断。
        try
        {
          (void)executor_->request_cancel();
        }
        catch (...)
        {
        }
        executing_.store(false);
        throw;
      }
      executing_.store(false);
      const auto accumulated = massage_motion::accumulate_execution_evidence(
          last_execution.evidence, execution.evidence);
      last_execution = execution;
      last_execution.evidence = accumulated;
      if (execution.evidence.submission != massage_motion::MotionSubmission::Unknown &&
          execution.evidence.stop != massage_motion::StopEvidence::Unconfirmed &&
          execution.responsibility == massage_motion::ExecutionResponsibility::None &&
          executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::None &&
          (execution.success || execution.stop_confirmed() ||
           execution.evidence.submission == massage_motion::MotionSubmission::NotSubmitted))
        blocked_.store(false);
      if (!execution.success || blocked())
      {
        auto result = failure(session.cancellation->canceled() ? FlowError::kCanceled :
            execution.error == massage_motion::ExecutionError::kTimeout ? FlowError::kTimeout :
            FlowError::kExecutionFailed, "流程运动失败: " + execution.message);
        result.execution = execution;
        return result;
      }
      checked = inspect(session, actual);
      if (!checked.success)
      {
        block();
        return checked;
      }
      if (actual.source != before.source || actual.sequence <= before.sequence ||
          actual.sampled_at <= before.sampled_at || !reached(leg.target, actual))
      {
        block();
        return failure(FlowError::kFeedbackInvalid, "运动结束后缺少新的实际到位证据");
      }
    }
  }
  checked = inspect(session, actual);
  if (!checked.success)
    return checked;
  if (std::chrono::steady_clock::now() >= deadline)
    return failure(FlowError::kTimeout, "实际到位确认超过期限");
  if (actual.source != initial.source || actual.sequence <= initial.sequence ||
      actual.sampled_at <= initial.sampled_at || !reached(target, actual))
    return failure(FlowError::kFeedbackInvalid, "最终目标缺少独立的新鲜到位证据");
  auto result = confirmed(actual);
  result.execution = last_execution;
  return result;
}

FlowResult MotionFlow::confirm_recovery(
    Session &session, const massage_msgs::msg::PressContactState &evidence)
{
  if (evidence.stage != massage_msgs::msg::PressContactState::SEPARATED ||
      !evidence.stop_confirmed || !evidence.force_disabled || !evidence.configuration_restored ||
      !evidence.unloaded || !evidence.separated)
    return failure(FlowError::kPrecondition, "恢复缺少停止、关力控、配置恢复及卸力脱离证据");
  FlowObservation actual;
  const auto checked = inspect(session, actual, true);
  if (!checked.success)
    return checked;
  blocked_.store(false);
  return checked;
}

FlowResult MotionFlow::current_to_initial(Session &session)
{
  if (!config_.initial_target)
    return failure(FlowError::kNotConfigured, "初始位未配置");
  massage_motion::MotionRequest leg;
  leg.request_id = "flow_current_to_initial";
  leg.target = *config_.initial_target;
  leg.velocity_scale = config_.velocity_scale;
  leg.acceleration_scale = config_.acceleration_scale;
  leg.planning_timeout = config_.planning_timeout_s;
  return move(session, *config_.initial_target, {leg});
}

FlowResult MotionFlow::confirm_target(Session &session, const massage_motion::MotionTarget &target)
{
  return move(session, target, {}, true);
}

FlowResult MotionFlow::confirm_initial(Session &session)
{
  if (!config_.initial_target)
    return failure(FlowError::kNotConfigured, "初始位未配置");
  return move(session, *config_.initial_target, {}, true);
}

FlowResult MotionFlow::current_to_ready(Session &session)
{
  // 两个目标须在首条运动前确认，缺预备位不能先产生初始位运动。
  const auto configured = validate_start(true);
  if (!configured.success)
    return configured;
  const auto initial = current_to_initial(session);
  if (!initial.success)
    return initial;
  return initial_to_ready(session);
}

FlowResult MotionFlow::initial_to_ready(Session &session)
{
  if (!config_.ready_target)
    return failure(FlowError::kNotConfigured, "预备位 ready_target 未配置，不能以 work/start 代替");
  const auto initial = confirm_initial(session);
  if (!initial.success)
    return initial;
  massage_motion::MotionRequest leg;
  leg.request_id = "flow_initial_to_ready";
  leg.target = *config_.ready_target;
  leg.velocity_scale = config_.velocity_scale;
  leg.acceleration_scale = config_.acceleration_scale;
  leg.planning_timeout = config_.planning_timeout_s;
  return move(session, *config_.ready_target, {leg});
}

FlowResult MotionFlow::preflight_routes(Session &session,
    const std::vector<TechniqueFlowContract> &contracts, bool include_initial)
{
  const auto configured = validate_start(!contracts.empty());
  if (!configured.success)
    return configured;
  std::vector<massage_motion::MotionRequest> paths;
  const auto append = [&](const auto &target, const std::string &id) {
    massage_motion::MotionRequest leg;
    leg.request_id = id;
    leg.target = target;
    leg.velocity_scale = config_.velocity_scale;
    leg.acceleration_scale = config_.acceleration_scale;
    leg.planning_timeout = config_.planning_timeout_s;
    paths.push_back(leg);
  };
  if (include_initial)
  {
    append(*config_.initial_target, "flow_preplan_initial");
    if (!contracts.empty())
      append(*config_.ready_target, "flow_preplan_ready");
  }
  for (std::size_t index = 0U; index < contracts.size(); ++index)
  {
    const auto checked = validate_contract(contracts[index]);
    if (!checked.success)
      return checked;
    if (index == 0U)
      paths.insert(paths.end(), contracts[index].entry_path->begin(),
                   contracts[index].entry_path->end());
    // 下一入口及最终回初始的显式转场均需提前过规划器；局部接触退出仍待实测。
    paths.insert(paths.end(), contracts[index].exit_route.path->begin(),
                 contracts[index].exit_route.path->end());
  }
  FlowObservation actual;
  auto checked = inspect(session, actual);
  if (!checked.success)
    return checked;
  const auto initial = actual;
  auto predicted = actual.state;
  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(config_.operation_timeout_s);
  for (auto leg : paths)
  {
    if (session.cancellation->canceled())
      return failure(FlowError::kCanceled, "完整转场预规划期间取消，未发送运动");
    const auto remaining = std::chrono::duration<double>(deadline -
        std::chrono::steady_clock::now()).count();
    if (remaining <= 0.0)
      return failure(FlowError::kTimeout, "完整转场预规划期限耗尽");
    leg.planning_timeout = std::min(leg.planning_timeout, remaining);
    leg.start_state = predicted;
    const auto started = std::chrono::steady_clock::now();
    const auto plan = planner_->plan(leg);
    if (session.cancellation->canceled())
      return failure(FlowError::kCanceled, "转场规划期间取消，未发送运动");
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() >
        leg.planning_timeout)
      return failure(FlowError::kTimeout, "转场预规划超过单段预算");
    massage_motion::ExecutionRequest validation_request;
    validation_request.robot_trajectory = plan.trajectory;
    validation_request.timeout = leg.planning_timeout;
    const auto validation = massage_motion::validate_execution_request(validation_request);
    if (!plan.success || !validation.valid)
      return failure(FlowError::kPlanningFailed, "完整转场预规划失败: " + plan.message +
          "; " + validation.message);
    const auto &trajectory = plan.trajectory.joint_trajectory;
    const std::set<std::string> names(trajectory.joint_names.begin(), trajectory.joint_names.end());
    const std::set<std::string> required(config_.joint_names.begin(), config_.joint_names.end());
    if (names != required || !plan.trajectory.multi_dof_joint_trajectory.points.empty())
      return failure(FlowError::kPlanningFailed, "转场预规划缺少完整关节路径");
    if (const auto *joint = std::get_if<massage_motion::JointTarget>(&leg.target))
    {
      sensor_msgs::msg::JointState endpoint;
      endpoint.name = trajectory.joint_names;
      endpoint.position = trajectory.points.back().positions;
      const auto error = massage_motion::calculate_joint_target_error(
          config_.joint_names, joint->positions, endpoint);
      if (!massage_motion::joint_target_reached(error, config_.joint_tolerance_rad))
        return failure(FlowError::kPlanningFailed, "转场预规划终点与业务目标不一致");
    }
    predicted.joint_state.name = trajectory.joint_names;
    predicted.joint_state.position = trajectory.points.back().positions;
    predicted.is_diff = false;
  }
  checked = inspect(session, actual);
  if (!checked.success)
    return checked;
  const auto moved = massage_motion::calculate_joint_target_error(config_.joint_names,
      initial.state.joint_state.position, actual.state.joint_state);
  if (actual.source != initial.source ||
      !massage_motion::joint_target_reached(moved, config_.joint_tolerance_rad))
    return failure(FlowError::kFeedbackInvalid, "预规划期间实际起点变化，未发送运动");
  auto result = confirmed(actual);
  result.message = "名义自由空间转场预规划通过；实际接触出口及每段提交前仍须反馈重检";
  return result;
}

FlowResult MotionFlow::validate_start(bool require_ready) const
{
  if (!config_.initial_target || !target_valid(*config_.initial_target))
    return failure(FlowError::kNotConfigured, "初始位目标未配置或无效");
  if (require_ready && (!config_.ready_target || !target_valid(*config_.ready_target)))
    return failure(FlowError::kNotConfigured, "预备位 ready_target 未配置或无效");
  FlowResult result;
  result.success = true;
  return result;
}

FlowResult MotionFlow::validate_contract(const TechniqueFlowContract &contract) const
{
  if (!contract.supported)
    return failure(FlowError::kUnsupported, contract.message);
  if (!contract.entry_target || !contract.entry_path || contract.entry_path->empty() ||
      !contract.exit_route.path || contract.exit_route.path->empty())
    return failure(FlowError::kNotConfigured, "手法入口目标、入口路径或退出转场路径缺失");
  const auto entry = validate_path(contract.entry_path, *contract.entry_target);
  if (!entry.success)
    return entry;
  for (const auto &leg : *contract.exit_route.path)
  {
    if (!massage_motion::validate_motion_request(leg).valid || !target_valid(leg.target) ||
        !leg.avoid_collisions)
      return failure(FlowError::kNotConfigured, "退出路径配置无效");
  }
  const auto &exit = contract.exit_route;
  if (exit.local_exit_required)
  {
    if (!exit.direction || exit.direction->header.frame_id.empty() || !exit.clearance_m ||
        !positive(*exit.clearance_m))
      return failure(FlowError::kNotConfigured, "局部退出方向、坐标系或间隙缺失");
    const auto &d = exit.direction->vector;
    const double norm = d.x * d.x + d.y * d.y + d.z * d.z;
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1.0e-6)
      return failure(FlowError::kNotConfigured, "退出方向必须为有限单位向量");
  }
  FlowResult result;
  result.success = true;
  return result;
}

FlowResult MotionFlow::validate_sequence(const std::vector<TechniqueFlowContract> &contracts) const
{
  const auto configured = validate_start(!contracts.empty());
  if (!configured.success)
    return configured;
  for (std::size_t index = 0U; index < contracts.size(); ++index)
  {
    const auto checked = validate_contract(contracts[index]);
    if (!checked.success)
      return checked;
    if (index + 1U < contracts.size() && !contracts[index + 1U].entry_target)
      return failure(FlowError::kNotConfigured, "后续动作缺少明确入口目标");
    const auto &destination = index + 1U < contracts.size() ?
        *contracts[index + 1U].entry_target : *config_.initial_target;
    const auto route = validate_path(contracts[index].exit_route.path, destination);
    if (!route.success)
      return route;
  }
  FlowResult result;
  result.success = true;
  return result;
}

FlowResult MotionFlow::first_entry(Session &session, const TechniqueFlowContract &next)
{
  const auto contract = validate_contract(next);
  if (!contract.success)
    return contract;
  if (!config_.ready_target)
    return failure(FlowError::kNotConfigured, "预备位未配置");
  const auto ready = move(session, *config_.ready_target, {}, true);
  if (!ready.success)
    return ready;
  return move(session, *next.entry_target, *next.entry_path);
}

FlowResult MotionFlow::exit_and_move(Session &session, const TechniqueHandoff &previous,
                                     const FlowExitRoute &exit,
                                     const massage_motion::MotionTarget &target)
{
  if (!previous.success || !previous.motion_ended || !previous.stop_confirmed ||
      !previous.control_released ||
      previous.recovery_required || !previous.configuration_restored ||
      (previous.release_required && (!previous.unloaded || !previous.separated)))
    return failure(FlowError::kPrecondition, "手法执行、控制权交接、模式恢复或卸力脱离未确认");
  TechniqueFlowContract contract;
  contract.supported = true;
  contract.entry_target = target;
  contract.entry_path = exit.path;
  contract.exit_route = exit;
  auto checked = validate_contract(contract);
  if (!checked.success)
    return checked;
  checked = validate_path(exit.path, target);
  if (!checked.success)
    return checked;
  FlowObservation actual;
  checked = inspect(session, actual);
  if (!checked.success)
    return checked;
  const auto &last = previous.actual_exit;
  const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last.sampled_at).count();
  const auto error = massage_motion::calculate_joint_target_error(
      last.state.joint_state.name, last.state.joint_state.position, actual.state.joint_state);
  if (!last.valid || !last.idle || !last.powered || !last.enabled || !last.motion_allowed ||
      !last.mode_valid || !last.force_disabled || last.recovery_required || last.source.empty() ||
      last.source != actual.source || last.sequence == 0U || actual.sequence < last.sequence ||
      age < 0.0 || age > config_.maximum_feedback_age_s ||
      last.state.joint_state.name.size() != config_.joint_names.size() ||
      !massage_motion::joint_target_reached(error, config_.joint_tolerance_rad))
    return failure(FlowError::kFeedbackInvalid, "手法实际出口无效、过期或已偏离实测位置");
  auto path = *exit.path;
  if (exit.local_exit_required)
  {
    if (!last.tcp || !actual.tcp || !pose_valid(*last.tcp) ||
        exit.direction->header.frame_id != last.tcp->header.frame_id ||
        !reached(massage_motion::PoseTarget{*last.tcp}, actual))
      return failure(FlowError::kPrecondition, "退出坐标系或实际 TCP 证据不匹配");
    auto pose = *last.tcp;
    pose.pose.position.x += exit.direction->vector.x * *exit.clearance_m;
    pose.pose.position.y += exit.direction->vector.y * *exit.clearance_m;
    pose.pose.position.z += exit.direction->vector.z * *exit.clearance_m;
    massage_motion::MotionRequest leg;
    leg.request_id = "flow_local_exit";
    leg.motion_type = massage_motion::MotionType::kLin;
    leg.target = massage_motion::PoseTarget{pose};
    leg.velocity_scale = config_.velocity_scale;
    leg.acceleration_scale = config_.acceleration_scale;
    leg.planning_timeout = config_.planning_timeout_s;
    path.insert(path.begin(), leg);
  }
  return move(session, target, path, false, !exit.local_exit_required);
}

FlowResult MotionFlow::transition(Session &session, const TechniqueHandoff &previous,
                                  const FlowExitRoute &exit, const TechniqueFlowContract &next)
{
  const auto contract = validate_contract(next);
  if (!contract.success)
    return contract;
  return exit_and_move(session, previous, exit, *next.entry_target);
}

FlowResult MotionFlow::finish_return(Session &session, const TechniqueHandoff &previous,
                                     const FlowExitRoute &exit)
{
  if (!config_.initial_target)
    return failure(FlowError::kNotConfigured, "最终初始位未配置");
  const auto returned = exit_and_move(session, previous, exit, *config_.initial_target);
  if (!returned.success)
    return returned;
  auto confirmed_return = confirm_initial(session);
  confirmed_return.execution = returned.execution;
  return confirmed_return;
}
}  // namespace massage_task
