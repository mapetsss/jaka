/**
 * @file press_force_recovery.cpp
 * @brief 保存恢复进度，按原身份执行受保护释放及剩余清理，禁止重放按压周期。
 */
#include "press_force_support.hpp"
#include "press_read_continuity.hpp"
#include <sstream>
#include <thread>

namespace massage_task
{
using namespace press_detail;
using massage_motion::ExecutionCancellation;
Contact MassageTaskStateMachine::contact_feedback() const
{
  std::lock_guard<std::mutex> lock(contact_mutex_);
  return contact_state_;
}
bool MassageTaskStateMachine::press_recovery_required() const
{
  std::lock_guard<std::mutex> lock(contact_mutex_);
  return blocked_press_.has_value();
}
bool MassageTaskStateMachine::press_recovery_matches(const std::string & id, std::uint64_t revision,
  const std::string & session) const
{
  std::lock_guard<std::mutex> lock(contact_mutex_);
  return blocked_press_ && !session.empty() && blocked_press_->request.root_task_id == id &&
         blocked_press_->request.task_revision == revision && blocked_press_->identity == session;
}
std::optional<MassageTaskRequest> MassageTaskStateMachine::press_recovery_recording_request(
  const std::string &id,std::uint64_t revision,const std::string &session) const
{
  std::lock_guard<std::mutex> lock(contact_mutex_);
  if(!blocked_press_ || session.empty() || blocked_press_->request.root_task_id!=id ||
    blocked_press_->request.task_revision!=revision || blocked_press_->identity!=session)return {};
  return blocked_press_->request;
}

void MassageTaskStateMachine::begin_press_recovery(const MassageTaskRequest &request)
{
  auto frozen = request;
  frozen.on_contact_feedback = {};
  frozen.press_recorder.reset();
  frozen.on_cycle_completed = {};
  frozen.planning_canceled = {};
  frozen.decide_return_to_standby = {};
  frozen.plan_cache.reset();
  std::lock_guard<std::mutex> lock(contact_mutex_);
  blocked_press_ = PressRecoveryContext{std::move(frozen), request.task_id + "/cleanup", {}};
}

MassageTaskStateMachine::PressRecoveryProgress MassageTaskStateMachine::record_press_recovery(
  PressRecoveryEvent event, const std::string &identity, bool prior_motion_clear)
{
  std::lock_guard<std::mutex> lock(contact_mutex_);
  if (!blocked_press_)
    throw std::logic_error("press recovery journal was not initialized");
  auto &progress = blocked_press_->progress;
  const auto prior = progress;
  switch (event)
  {
    case PressRecoveryEvent::kSceneAttempted: progress.scene = RecoveryStep::kPending; break;
    case PressRecoveryEvent::kSceneRestored: progress.scene = RecoveryStep::kConfirmed; break;
    case PressRecoveryEvent::kMotionSubmitted:
    case PressRecoveryEvent::kStopUnconfirmed: progress.stop_confirmed = false; break;
    case PressRecoveryEvent::kMotionNotSubmitted:
      // No new physical proof: preserve only this lexical attempt's old known
      // clarity. Force/session/release/reset/scene debts are never rolled back.
      if (prior_motion_clear) progress.stop_confirmed = true;
      break;
    case PressRecoveryEvent::kStopConfirmed: progress.stop_confirmed = true; break;
    case PressRecoveryEvent::kPreparationLeaseUnconfirmed:
    case PressRecoveryEvent::kForceStartSubmitted:
      progress.force_start = ForceStartEvidence::kUnknown;
      progress.release = RecoveryStep::kPending;
      progress.backend_reset = false;
      break;
    case PressRecoveryEvent::kForceStartIdentityObserved: break;
    case PressRecoveryEvent::kForceStartConfirmed:
      progress.force_start = ForceStartEvidence::kConfirmed;
      break;
    case PressRecoveryEvent::kReleaseConfirmed:
      progress.release = RecoveryStep::kConfirmed;
      progress.stop_confirmed = true;
      break;
    case PressRecoveryEvent::kBackendReset: progress.backend_reset = true; break;
  }
  if (!identity.empty())
  {
    blocked_press_->identity = identity;
    contact_state_.session_id = identity;
  }
  return prior;
}

MassageTaskStateMachine::PressRecoveryProgress MassageTaskStateMachine::press_recovery_progress() const
{
  std::lock_guard<std::mutex> lock(contact_mutex_);
  return blocked_press_ ? blocked_press_->progress : PressRecoveryProgress{};
}

bool MassageTaskStateMachine::stop_force_press(MassageTaskResult & result, const PressForceProfile & profile,
  const MassageTaskRequest &request)
{
  try
  {
    const auto stop_receipt = compliance_->stop();
    result.compliance_result = stop_receipt.result;
    record_command(request,"STOP",stop_receipt);
    const auto sample = decision_sample(compliance_->feedback());
    const bool stopped = result.compliance_result.success && fresh(sample, profile) && !sample.force_enabled && sample.stop_confirmed;
    if (!stopped)
    {
      const auto freshness = check_fresh(sample, profile);
      std::string reason;
      if (!result.compliance_result.success)
        reason = "停止请求失败: " + result.compliance_result.message;
      else if (!freshness)
        reason = freshness.message();
      else if (sample.force_enabled)
        reason = "停止后恒力仍开启";
      else
        reason = "停止反馈未确认 stop_confirmed";
      result.message += "；恒力停止未确认: " + reason;
    }
    result.last_execution_result.evidence.stop =
      result.last_execution_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted ?
      massage_motion::StopEvidence::Unobserved : (stopped ?
      massage_motion::StopEvidence::Confirmed : massage_motion::StopEvidence::Unconfirmed);
    auto contact=contact_feedback();measure(contact,sample,profile);contact.stop_confirmed=stopped;
    observe_peak(result, sample, request.press_force_profile);
    record_sample(request,sample,contact,"stop_confirmation",stopped ? "confirmed" : "unconfirmed");
    record_press_recovery(stopped ? PressRecoveryEvent::kStopConfirmed : PressRecoveryEvent::kStopUnconfirmed);
    std::lock_guard<std::mutex> lock(contact_mutex_);
    measure(contact_state_, sample, profile);
    contact_state_.stop_confirmed = stopped;
    return stopped;
  }
  catch (const std::exception & error)
  {
    result.compliance_result.message = error.what();
    result.message += std::string("；恒力停止异常: ") + error.what();
  }
  catch (...)
  {
    result.compliance_result.message = "停止后端发生未知异常";
    result.message += "；恒力停止后端发生未知异常";
  }
  result.last_execution_result.evidence.stop =
      result.last_execution_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted ?
      massage_motion::StopEvidence::Unobserved : massage_motion::StopEvidence::Unconfirmed;
  record_press_recovery(PressRecoveryEvent::kStopUnconfirmed);
  std::lock_guard<std::mutex> lock(contact_mutex_);
  contact_state_.stop_confirmed = false;
  contact_state_.force_disabled = false;
  return false;
}

bool MassageTaskStateMachine::restore_force_scene(MassageTaskResult & result)
{
  try
  {
    // restore owns permission and object checkpoints, including unknown ADDs.
    // A separate permission call here can block recovery before ownership is read back.
    if (!scene_manager_->restore())
    {
      result.message = scene_failure_message("场景恢复失败", *scene_manager_);
      return false;
    }
    record_press_recovery(PressRecoveryEvent::kSceneRestored);
    return true;
  }
  catch (const std::exception & error)
  {
    result.message = std::string("场景恢复异常: ") + error.what();
  }
  catch (...)
  {
    result.message = "场景恢复发生未知异常";
  }
  return false;
}

bool MassageTaskStateMachine::release_force_press(const MassageTaskRequest & request, MassageTaskResult & result)
{
  const auto & profile = request.press_force_profile;
  auto contact = contact_feedback();
  contact.stage = Contact::RELEASING;
  std::string monitor_fault;
  const auto emit = [&] {
    if(request.press_recorder)request.press_recorder->phase(contact);
    std::lock_guard<std::mutex> lock(contact_mutex_);
    contact_state_ = contact;
    result.contact = contact;
  };
  const auto monitor = [&] {
    auto sample = decision_sample(compliance_->feedback());
    measure(contact, sample, profile);
    emit();
    if (request.on_contact_feedback)
      request.on_contact_feedback(contact);
    // Recheck this exact batch at the actual continuation decision, including
    // time spent in a feedback callback. Never read another source to repair it.
    sample=decision_sample(std::move(sample));measure(contact,sample,profile);
    observe_peak(result, sample, request.press_force_profile);
    record_sample(request,sample,contact,"release_monitor",check_protected_sample(sample,profile).message());
    if (!cancel_requested_.load() && protected_sample(sample, profile) && !sample.force_enabled &&
      sample.release_active && sample.session_id == contact.session_id)
      return ContactMotionDecision::kContinue;
    std::ostringstream diagnostic;
    diagnostic << "cancel=" << cancel_requested_.load() << " stale=" << sample.stale << " status=" << static_cast<int>(sample.status)
               << " mode_valid=" << sample.mode_valid << " enabled=" << sample.force_enabled << " release=" << sample.release_active
               << " ages=" << sample.age << '/' << sample.tcp_age << '/' << sample.mode_age << " session=" << sample.session_id
               << " expected=" << contact.session_id << " force_z=" << sample.wrench[2] << " depth=" << contact.normal_displacement
               << " lateral=" << contact.lateral_displacement;
    const auto protection = check_protected_sample(sample, profile);
    if (!protection)
      diagnostic << "; protection=" << protection.message();
    if (monitor_fault.empty())
      monitor_fault = diagnostic.str();
    return ContactMotionDecision::kFault;
  };
  state_.store(MassageTaskState::kReleaseNormalForce);
  emit();
  if (request.on_contact_feedback)
    request.on_contact_feedback(contact);
  if (cancel_requested_.load())
  {
    result.message = "释放开始前取消，保持恢复锁存";
    return false;
  }
  // 关闭恒力后仍保留原会话控制权和保护，允许同租约下的受限外法向 LIN。
  const auto release_receipt = compliance_->begin_release();
  result.compliance_result = release_receipt.result;
  record_command(request,"BEGIN_RELEASE",release_receipt);
  if (!result.compliance_result.success)
  {
    result.message = result.compliance_result.message;
    return false;
  }
  const auto started = Clock::now();
  auto sample = decision_sample(compliance_->feedback());
  const auto start_check = check_protected_sample(sample, profile);
  observe_peak(result, sample, request.press_force_profile);
  record_sample(request,sample,contact,"release_start",start_check ? "accepted" : start_check.message());
  if (!start_check)
  {
    result.message = "释放起点反馈不可用: " + start_check.message();
    return false;
  }
  // 从实际 TCP 保持 X/Y 向外退出到预接触高度，避免回追旧名义接触位置。
  auto pose = request.contact_pose;
  pose.pose.position.x = sample.tcp_position[0];
  pose.pose.position.y = sample.tcp_position[1];
  pose.pose.position.z = profile.surface[2] + profile.clearance;
  if (pose.pose.position.z + 1e-9 < sample.tcp_position[2] || pose.pose.position.z - sample.tcp_position[2] > profile.maximum_release_distance)
  {
    result.message = "释放目标不是受限外法向";
    return false;
  }
  if (pose.pose.position.z - sample.tcp_position[2] > profile.position_tolerance)
  {
    auto release_motion = lin_request(request, pose, "/release", PressMotionPurpose::kOutwardRelease, joints(sample));
    auto plan = motion_planner_->plan(release_motion);
    validate_force_plan(plan, request, *alignment_validator_);
    if (cancel_requested_.load())
    {
      result.message = "释放规划期间取消";
      return false;
    }
    native_segment(plan, release_motion, profile.release_speed);
    record_press_recovery(PressRecoveryEvent::kMotionSubmitted);
    if(request.press_recorder)request.press_recorder->event("release_lin_requested",release_motion.request_id+";target="+rosidl_generator_traits::to_yaml(pose));
    const auto motion = contact_executor_->execute_release(plan, monitor);
    if(request.press_recorder)request.press_recorder->event("release_lin_result",motion.message+";success="+std::to_string(motion.success)+";stop="+std::to_string(motion.stop_confirmed));
    result.last_execution_result.evidence = massage_motion::accumulate_execution_evidence(
          result.last_execution_result.evidence, motion.execution_evidence);
    result.last_execution_result.responsibility = motion.execution_responsibility;
    record_press_recovery(motion.stop_confirmed ? PressRecoveryEvent::kStopConfirmed : PressRecoveryEvent::kStopUnconfirmed);
    if (!motion.success)
    {
      result.message = motion.message + "; " + monitor_fault;
      return false;
    }
  }
  std::optional<int64_t> since;
  PressReadCursor reads;
  while (elapsed(started) < profile.release_timeout) {
    if (monitor() == ContactMotionDecision::kFault)
    {
      result.message = "释放反馈/保护/取消门禁失败: " + monitor_fault;
      return false;
    }
    sample = decision_sample(compliance_->feedback());
    const auto confirmation_check = check_protected_sample(sample, profile);
    observe_peak(result, sample, request.press_force_profile);
    record_sample(request,sample,contact,"release_confirmation",confirmation_check ? "accepted" : confirmation_check.message());
    if (!confirmation_check)
    {
      result.message = "释放确认样本保护失败: " + confirmation_check.message();
      return false;
    }
    if (sample.force_enabled)
    {
      result.message = "释放确认期间恒力仍开启";
      return false;
    }
    if (!sample.release_active)
    {
      result.message = "释放确认期间后端释放状态失效";
      return false;
    }
    if (sample.session_id != contact.session_id)
    {
      result.message = "释放确认会话不匹配: actual=" + sample.session_id + ", expected=" + contact.session_id;
      return false;
    }
    const auto interval=reads.accept(sample,profile.feedback_timeout);
    if (interval.continuity==ReadContinuity::kInvalid) {
      result.message="释放确认读取身份/时序无效，保留恢复责任";
      return false;
    }
    if (interval.continuity==ReadContinuity::kGap) since.reset();
    if (interval.is_new())
    {
      const bool separated = norm(sample.wrench, 0) <= profile.release_threshold && norm(sample.wrench, 3) <= profile.release_torque_threshold &&
        sample.tcp_position[2] - profile.surface[2] >= profile.minimum_clearance + profile.surface_uncertainty + profile.tcp_uncertainty;
      if (!separated)
        since.reset();
      else if (!since)
        since = std::max(interval.read_ns,
            std::chrono::duration_cast<std::chrono::nanoseconds>(started.time_since_epoch()).count());
      // 低力/低力矩与间隙须持续满足，并同时取得后端卸力、脱离和停稳确认。
      // 最后才 complete_release() 恢复配置并交还会话控制权。
      if (since && read_seconds_since(*since,interval.read_ns) >= profile.release_confirmation_duration && sample.separated && sample.unloaded && sample.stop_confirmed)
      {
        const auto complete_receipt = compliance_->complete_release();
        result.compliance_result = complete_receipt.result;
        record_command(request,"COMPLETE_RELEASE",complete_receipt);
        if (!result.compliance_result.success)
        {
          result.message = result.compliance_result.message;
          return false;
        }
        record_press_recovery(PressRecoveryEvent::kReleaseConfirmed);
        contact.stage = Contact::SEPARATED;
        contact.stop_confirmed = contact.force_disabled = contact.unloaded = contact.separated = contact.configuration_restored = true;
        emit();
        if (request.on_contact_feedback)
          request.on_contact_feedback(contact);
        const auto reset_result = compliance_->reset_with_result();
        record_command(request,"RESET",reset_result);
        if (!reset_result.result.success)
        {
          result.compliance_result = reset_result.result;
          result.message = "释放后后端复位失败: " + reset_result.result.message +
              "; backend_error_code=" + std::to_string(reset_result.result.backend_error_code);
          return false;
        }
        record_press_recovery(PressRecoveryEvent::kBackendReset);
        return true;
      }
    }
    compliance_->wait_for_feedback(sample.read_batch.start_monotonic_ns,0.02);
  }
  result.message = "释放墙钟期限内未确认持续卸力与间隙";
  return false;
}
MassageTaskResult MassageTaskStateMachine::recover_press_contact(const std::string & id, std::uint64_t revision,
  const std::string & session, const std::function<void(const Contact &)> & feedback,
  std::shared_ptr<PressTrialRecorder> recorder)
{
  MassageTaskResult result;
  result.recovery_attempted = true;
  std::unique_lock<std::mutex> run(run_mutex_, std::try_to_lock);
  if (!run.owns_lock())
  {
    result.message = "恢复被拒绝: 执行链仍占用";
    return result;
  }
  if (!press_recovery_matches(id, revision, session))
  {
    result.message = "恢复被拒绝: task/revision/session 身份不匹配";
    return result;
  }
  MassageTaskRequest request;
  {
    std::lock_guard<std::mutex> lock(contact_mutex_);
    request = blocked_press_->request;
    result.last_execution_result.evidence = blocked_press_->execution_evidence;
  }
  request.on_contact_feedback = feedback;
  request.press_recorder=std::move(recorder);
  {
    std::lock_guard<std::mutex> lock(cancel_mutex_);
    run_active_ = true;
    cancel_requested_ = false;
    state_ = MassageTaskState::kReleaseNormalForce;
    cancellation_ = std::make_shared<massage_motion::ExecutionCancellation>();
  }
  struct ActiveGuard
  {
    std::mutex & mutex;
    bool & active;
    ~ActiveGuard()
    {
      std::lock_guard<std::mutex> lock(mutex);
      active = false;
    }
  }
  guard{cancel_mutex_, run_active_};
  if(request.press_recorder)request.press_recorder->event("recovery_resume","remaining journal steps only; no new stimulus");
  const char *recovery_step = "受保护释放";
  try
  {
    if (press_recovery_progress().release == RecoveryStep::kPending)
    {
      if (!release_force_press(request, result))
        throw std::runtime_error(result.message);
    }
    if (cancel_requested_.load())
      throw std::runtime_error("恢复已取消，保留剩余清理进度");
    recovery_step = "后端复位";
    if (!press_recovery_progress().backend_reset)
    {
      const auto reset_result = compliance_->reset_with_result();
      record_command(request,"RESET",reset_result);
      if (!reset_result.result.success)
      {
        result.compliance_result = reset_result.result;
        throw std::runtime_error("后端复位失败: " + reset_result.result.message +
            "; backend_error_code=" + std::to_string(reset_result.result.backend_error_code));
      }
      record_press_recovery(PressRecoveryEvent::kBackendReset);
    }
    recovery_step = "新鲜停稳确认";
    if (!press_recovery_progress().stop_confirmed)
    {
      // 非接触运动结果未知时，不自动补运动，只以新鲜反馈确认停止。
      const auto sample = decision_sample(compliance_->feedback());
      const bool stopped = fresh(sample, request.press_force_profile) && sample.stop_confirmed && !sample.force_enabled;
      observe_peak(result, sample, request.press_force_profile);
      record_sample(request,sample,contact_feedback(),"recovery_stop",stopped ? "accepted" : "not_confirmed");
      if (!stopped)
        throw std::runtime_error("尚无新鲜停稳确认");
      record_press_recovery(PressRecoveryEvent::kStopConfirmed);
      std::lock_guard<std::mutex> lock(contact_mutex_);
      measure(contact_state_, sample, request.press_force_profile);
    }
    recovery_step = "场景恢复";
    if (press_recovery_progress().scene == RecoveryStep::kPending)
    {
      const bool restored = restore_force_scene(result);
      if(request.press_recorder)request.press_recorder->event("scene_restore",restored ? "succeeded" : result.message);
      if (!restored)
        throw std::runtime_error(result.message);
    }
    result.last_execution_result.responsibility =
      (executor_ && executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) ||
      (contact_executor_ && contact_executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) ?
      massage_motion::ExecutionResponsibility::Pending : massage_motion::ExecutionResponsibility::None;
    if (result.last_execution_result.responsibility == massage_motion::ExecutionResponsibility::Pending)
      throw std::runtime_error("trajectory backend responsibility remains pending");
    result.success = true;
  }
  catch (const std::exception & error)
  {
    result.message = std::string(recovery_step) + ": " + error.what();
  }
  catch (...)
  {
    result.message = std::string(recovery_step) + "发生未知异常；保留剩余恢复责任";
  }
  if (!result.success)
  {
    // Read the journal; confirmed release/reset/stop are already committed.
    if (press_recovery_progress().release == RecoveryStep::kPending)
      stop_force_press(result, request.press_force_profile,request);
  }
  std::lock_guard<std::mutex> final_lock(cancel_mutex_);
  if (cancel_requested_.load())
  {
    result.success = false;
    result.message = "恢复已取消";
  }
  result.last_execution_result.responsibility =
    (executor_ && executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) ||
    (contact_executor_ && contact_executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) ?
    massage_motion::ExecutionResponsibility::Pending : massage_motion::ExecutionResponsibility::None;
  if (result.last_execution_result.responsibility == massage_motion::ExecutionResponsibility::Pending)
    result.success = false;
  recovery_required_ = !result.success;
  result.recovery_succeeded = result.success;
  const auto final_progress = press_recovery_progress();
  if (result.success)
  {
    std::lock_guard<std::mutex> lock(contact_mutex_);
    blocked_press_.reset();
    contact_state_.stage = Contact::SEPARATED;
    result.message = "卸力、后端复位与场景恢复均已确认";
  }
  else
  {
    std::lock_guard<std::mutex> lock(contact_mutex_);
    blocked_press_->execution_evidence = result.last_execution_result.evidence;
    contact_state_.stage = Contact::BLOCKED;
    result.error = MassageTaskError::kRecoveryFailed;
  }
  result.contact = contact_feedback();
  result.last_execution_result.evidence.stop =
      result.last_execution_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted ?
      massage_motion::StopEvidence::Unobserved : (final_progress.stop_confirmed ?
      massage_motion::StopEvidence::Confirmed : massage_motion::StopEvidence::Unconfirmed);
  result.final_state = result.success?MassageTaskState::kComplete:MassageTaskState::kFault;
  state_ = result.final_state;
  return result;
}
}  // 命名空间 massage_task
