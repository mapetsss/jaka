/**
 * @file press_force_execution.cpp
 * @brief 实现正式恒力按压的搜索建力、有效保持、受保护释放与原会话恢复。
 */

#include "press_force_support.hpp"
#include "press_force_stages.hpp"
#include "../task_request_validation.hpp"
#include <algorithm>
#include <thread>
#include <stdexcept>
#include <sstream>
#include <utility>

namespace massage_task
{
using namespace press_detail;
using massage_motion::ComplianceRequest;
using massage_motion::ExecutionRequest;
using massage_motion::ToolOrientationRequest;

ComplianceRequest make_press_force_request(const MassageTaskRequest &request, std::size_t cycle)
{
  const auto &profile = request.press_force_profile;
  ComplianceRequest force_request;
  force_request.request_id = request.task_id + "/force/" + std::to_string(cycle);
  force_request.enabled_axes = {false, false, true, false, false, false};
  force_request.target_wrench = {0, 0, profile.native_force_sign * request.press_force.target_normal_force, 0, 0, 0};
  force_request.max_absolute_wrench = profile.maximum_wrench;
  force_request.maximum_sensor_wrench = profile.maximum_sensor_wrench;
  force_request.max_joint_displacement = profile.maximum_joint_displacement;
  force_request.max_linear_displacement = profile.maximum_total_displacement;
  force_request.timeout = profile.session_timeout;
  force_request.require_release_confirmation = true;
  force_request.mode_switch_confirmed = profile.mode_switch_confirmed;
  force_request.sensor_frame_confirmed = profile.sensor_frame_confirmed;
  force_request.expected_tool_id = profile.tool_id;
  force_request.surface_position = profile.surface;
  force_request.surface_uncertainty = profile.surface_uncertainty + profile.tcp_uncertainty;
  force_request.minimum_release_clearance = profile.minimum_clearance + force_request.surface_uncertainty;
  force_request.maximum_press_depth = profile.maximum_depth;
  force_request.maximum_lateral_displacement = profile.maximum_lateral;
  force_request.maximum_release_distance = profile.maximum_release_distance;
  force_request.release_speed = profile.release_speed;
  force_request.release_acceleration = profile.release_acceleration;
  force_request.release_force_threshold = profile.release_threshold;
  force_request.release_torque_threshold = profile.release_torque_threshold;
  force_request.release_confirmation_duration = profile.release_confirmation_duration;
  force_request.release_timeout = profile.release_timeout;
  force_request.feedback_timeout = profile.feedback_timeout;
  force_request.compressive_force_sign = profile.compressive_force_sign;
  return force_request;
}

MassageTaskResult MassageTaskStateMachine::run_force_press(const MassageTaskRequest & input)
{
  MassageTaskRequest request = input;
  const auto & profile = request.press_force_profile;
  MassageTaskResult result;
  result.recovery_succeeded = true;
  const auto retain_trajectory = [&](massage_motion::ExecutionResult next) {
      next.evidence = massage_motion::accumulate_execution_evidence(
        result.last_execution_result.evidence, next.evidence);
      result.last_execution_result = std::move(next);
    };
  Contact contact;
  contact.stage = Contact::PREPARING;
  contact.profile_id = profile.id;
  contact.profile_revision = profile.revision;
  contact.profile_summary = profile.summary();
  contact.target_normal_force = request.press_force.target_normal_force;
  ComplianceFeedback observed_sample;
  int logged_stage = -1;
  int64_t logged_stamp = 0;
  const auto emit = [&] {
    if(request.press_recorder)request.press_recorder->phase(contact);
    const auto & sample = observed_sample;
    // 冻结配置只记录一次；逐样本日志保留身份、测量与确认值，避免重复输出整个 profile。
    if (logged_stage < 0)
      RCLCPP_INFO(rclcpp::get_logger("press_contact"),
        "PRESS PROFILE task=%s revision=%llu summary=%s", request.root_task_id.c_str(),
        static_cast<unsigned long long>(request.task_revision), contact.profile_summary.c_str());
    if (logged_stage != contact.stage || logged_stamp != sample.wrench_stamp_nanoseconds)
    {
      if(logged_stage!=contact.stage && request.press_recorder)
        request.press_recorder->event("phase",rosidl_generator_traits::to_yaml(contact));
      logged_stage = contact.stage;
      logged_stamp = sample.wrench_stamp_nanoseconds;
      RCLCPP_INFO(rclcpp::get_logger("press_contact"),
        "PRESS task=%s revision=%llu session=%s profile=%s@%llu stage=%u cycle=%u sample_ns=%lld force=[%.6f %.6f %.6f] torque=[%.6f %.6f %.6f] tcp=[%.6f %.6f %.6f] normal=%.6f effective=%.6f wall=%.6f age=[%.6f %.6f %.6f] stop=%d off=%d unloaded=%d separated=%d",
        request.root_task_id.c_str(), static_cast<unsigned long long>(request.task_revision), contact.session_id.c_str(),
        contact.profile_id.c_str(), static_cast<unsigned long long>(contact.profile_revision),
        contact.stage, contact.current_cycle, static_cast<long long>(sample.wrench_stamp_nanoseconds),
        sample.wrench[0], sample.wrench[1], sample.wrench[2], sample.wrench[3], sample.wrench[4], sample.wrench[5],
        sample.tcp_position[0], sample.tcp_position[1], sample.tcp_position[2], contact.normal_force,
        contact.effective_hold_duration, contact.hold_wall_duration, contact.wrench_age, contact.tcp_age, contact.mode_age,
        contact.stop_confirmed, contact.force_disabled, contact.unloaded, contact.separated);
    }
    {
      std::lock_guard<std::mutex> lock(contact_mutex_);
      contact_state_ = contact;
    }
    result.contact = contact;
    if (request.on_contact_feedback)
      request.on_contact_feedback(contact);
  };
  const auto fail = [&](MassageTaskError error, const std::string & msg) {
    if (result.primary_error == MassageTaskError::kNone)
    {
      result.primary_error = error;
      result.primary_message = msg;
      result.failure_contact_stage = contact.stage;
    }
  };
  const auto canceled = [&] {
    return cancel_requested_.load() || (request.planning_canceled && request.planning_canceled());
  };
  const auto require_not_canceled = [&] {
    if(request.press_recorder && !request.press_recorder->healthy())
      throw ForcePressFailure(MassageTaskError::kExecutionFailed,"记录器失败，停止并保留恢复责任: "+request.press_recorder->error());
    if (canceled())
      throw ForcePressFailure(MassageTaskError::kCanceled, "按压已取消，拒绝后续写入或运动");
  };
  const bool plan_only = request.execution_mode == MassageExecutionMode::kPlanOnly;
  MassageTaskError operation_error = MassageTaskError::kInvalidRequest;
  try
  {
    const auto request_error = detail::validate_force_request(request);
    if (!request_error.empty())
      throw std::invalid_argument(request_error);
    if (!compliance_)
      throw std::invalid_argument("接触执行缺少原生恒力后端 compliance");
    if (!ft_manager_)
      throw std::invalid_argument("接触执行缺少 FT 管理器 ft_manager");
    if (!scene_manager_)
      throw std::invalid_argument("接触执行缺少场景管理器 scene_manager");
    if (!contact_executor_)
      throw std::invalid_argument("接触执行缺少接触执行器 contact_executor");
    if (!compliance_->capabilities().force_target_management)
      throw std::invalid_argument("compliance 后端不支持目标力管理");
    if(!plan_only && force_preparation_) {
      state_.store(MassageTaskState::kPrepareForceControl);
      require_not_canceled();
      PressPreparationRecord preparation;
      const auto retain_preparation_lease = [&] {
        std::optional<std::string> observed_session;
        if (preparation.configuration)
          observed_session=observed_receipt_session(*preparation.configuration,profile);
        // This is the original control-purpose owner read, not a logging read.
        // Cached/unavailable receipt fields cannot establish an absent lease.
        auto session=observed_session ? *observed_session : compliance_->force_session_id();
        const bool receipt_debt=preparation.configuration &&
          preparation.configuration->evidence.recovery_required;
        if (session.empty() && receipt_debt)
        {
          const auto &target=preparation.configuration->evidence.command_identity.target_session_id;
          if (target) session=*target;
        }
        if (!session.empty() || receipt_debt)
        {
          begin_press_recovery(request);
          record_press_recovery(PressRecoveryEvent::kPreparationLeaseUnconfirmed,session);
        }
      };
      const auto record_preparation = [&] {
        if (request.press_recorder) request.press_recorder->preparation(preparation);
      };
      try
      {
        result.compliance_result=force_preparation_->prepare(
          make_press_force_request(request,0),cancellation_,
          [&](const massage_motion::ComplianceOperationResult &receipt) {
            preparation.configuration=receipt;
          });
        preparation.summary=result.compliance_result;
      }
      catch (const std::exception &error)
      {
        preparation.exception=error.what();
        record_preparation();
        retain_preparation_lease();
        throw;
      }
      catch (...)
      {
        preparation.exception="unknown preparation exception";
        record_preparation();
        retain_preparation_lease();
        throw;
      }
      record_preparation();
      if(!result.compliance_result.success) {
        retain_preparation_lease();
        throw ForcePressFailure(canceled()?MassageTaskError::kCanceled:MassageTaskError::kComplianceFailed,result.compliance_result.message);
      }
      require_not_canceled();
      state_.store(MassageTaskState::kForceReady);
    }
    // 在普通转场或 FT 写入之前，先只读检查物理初始状态门禁。
    operation_error = MassageTaskError::kComplianceFailed;
    const auto initial = decision_sample(compliance_->feedback());
    observed_sample = initial;
    const auto initial_check = check_no_contact(initial, profile,
        profile.minimum_clearance + profile.surface_uncertainty + profile.tcp_uncertainty + profile.margin);
    observe_peak(result, initial, request.press_force_profile);
    record_sample(request,initial,contact,"initial_no_contact",initial_check ? "accepted" : initial_check.message());
    if (!initial_check)
      throw std::invalid_argument("初始无接触门禁失败，禁止进场/清零: " + initial_check.message());
    if (!compliance_->force_session_id().empty())
      throw std::invalid_argument("初始无接触门禁失败: 后端仍持有力控会话 " + compliance_->force_session_id());
    ToolOrientationRequest orientation_request;
    orientation_request.surface_normal_world = {0, 0, 1};
    orientation_request.tangent_direction_world = {request.surface_tangent.x, request.surface_tangent.y, request.surface_tangent.z};
    const auto orientation = make_surface_aligned_tool_orientation(orientation_request);
    if (!orientation.valid)
      throw std::invalid_argument("工具姿态输入无效");
    request.contact_pose.pose.orientation = orientation.orientation;
    operation_error = MassageTaskError::kPlanningFailed;
    // The execution owner registers scene responsibility before the first write.
    begin_press_recovery(request);
    record_press_recovery(PressRecoveryEvent::kSceneAttempted);
    operation_error = MassageTaskError::kSceneFailed;
    if (!scene_manager_->prepare())
      throw ForcePressFailure(MassageTaskError::kSceneFailed, scene_failure_message("工装场景设置失败", *scene_manager_));
    operation_error = MassageTaskError::kPlanningFailed;
    const auto route = plan_force_approach(request, initial, *motion_planner_, *alignment_validator_);
    operation_error = MassageTaskError::kSceneFailed;
    if (!scene_manager_->allow_tool_contact(true))
      throw ForcePressFailure(MassageTaskError::kSceneFailed, scene_failure_message("限定工具接触权限失败", *scene_manager_));
    operation_error = MassageTaskError::kPlanningFailed;
    const auto exit = plan_force_contact_route(request, route, *motion_planner_, *alignment_validator_);
    if (request.return_to_standby)
    {
      operation_error = MassageTaskError::kSceneFailed;
      if (!scene_manager_->allow_tool_contact(false))
        throw ForcePressFailure(MassageTaskError::kSceneFailed, scene_failure_message("回待机预检权限恢复失败", *scene_manager_));
      operation_error = MassageTaskError::kPlanningFailed;
      plan_force_return_route(request, route, exit, *motion_planner_, *return_safety_validator_);
      operation_error = MassageTaskError::kSceneFailed;
      if (!scene_manager_->allow_tool_contact(true))
        throw ForcePressFailure(MassageTaskError::kSceneFailed, scene_failure_message("接触权限无法恢复", *scene_manager_));
    }
    const auto & precontact_pose = route.precontact;
    const auto & search_target = route.search;
    const auto & approach = route.approach;
    const auto & approach_plan = route.approach_plan;
    const auto & alignment_config = route.alignment;
    emit();
    if (canceled())
      fail(MassageTaskError::kCanceled, "接触预检期间取消，未下发运动");
    if (result.primary_error == MassageTaskError::kNone && !plan_only)
    {
      state_.store(MassageTaskState::kMovePreContact);
      ExecutionRequest execution_request;
      execution_request.request_id = approach.request_id;
      execution_request.robot_trajectory = approach_plan.trajectory;
      execution_request.has_motion_semantics = true;
      execution_request.motion_type = approach.motion_type;
      execution_request.motion_target = approach.target;
      execution_request.velocity_scale = approach.velocity_scale;
      execution_request.acceleration_scale = approach.acceleration_scale;
      execution_request.timeout = request.planning_timeout + 30;
      execution_request.cancellation = cancellation_;
      result.trial_started = true;
      const auto approach_prior = record_press_recovery(PressRecoveryEvent::kMotionSubmitted);
      operation_error = MassageTaskError::kExecutionFailed;
      if(request.press_recorder)request.press_recorder->event("approach_motion_requested",execution_request.request_id);
      auto approach_result = executor_->execute(execution_request);
      const bool approach_not_submitted =
        approach_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted &&
        approach_result.evidence.stop == massage_motion::StopEvidence::Unobserved &&
        approach_result.responsibility == massage_motion::ExecutionResponsibility::None;
      record_press_recovery(approach_not_submitted ? PressRecoveryEvent::kMotionNotSubmitted :
        (approach_result.stop_confirmed() ? PressRecoveryEvent::kStopConfirmed : PressRecoveryEvent::kStopUnconfirmed),
        {}, approach_prior.stop_confirmed);
      retain_trajectory(std::move(approach_result));
      if(request.press_recorder)request.press_recorder->event("approach_motion_result",result.last_execution_result.message);
      if (!result.last_execution_result.success)
        throw ForcePressFailure(cancel_requested_.load() ? MassageTaskError::kCanceled : MassageTaskError::kExecutionFailed,
                "预接触执行失败: " + result.last_execution_result.message);
      operation_error = MassageTaskError::kToolAlignmentFailed;
      const auto aligned = alignment_validator_->validate_current("world", alignment_config);
      if (!aligned.valid || !aligned.accepted)
        throw ForcePressFailure(MassageTaskError::kToolAlignmentFailed,
                "无接触预备位实际工具姿态不符: " + aligned.message);
      for (std::size_t cycle = 0; cycle < request.press.cycles && !canceled(); ++cycle)
      {
        contact.current_cycle = static_cast<uint32_t>(cycle + 1);
        contact.effective_hold_duration = 0;
        contact.hold_wall_duration = 0;
        contact.stage = Contact::PREPARING;
        contact.session_id.clear();
        emit();
        const auto before = decision_sample(compliance_->feedback());
        operation_error = MassageTaskError::kComplianceFailed;
        const auto zero_check = check_no_contact(before, profile,
            profile.minimum_clearance + profile.surface_uncertainty + profile.tcp_uncertainty);
        observe_peak(result, before, request.press_force_profile);
        record_sample(request,before,contact,"prezero_no_contact",zero_check ? "accepted" : zero_check.message());
        if (!zero_check)
          throw std::runtime_error("禁止 FT 清零: " + zero_check.message());
        const double height_error = std::abs(before.tcp_position[2] - precontact_pose.pose.position.z);
        if (height_error > profile.position_tolerance)
          throw std::runtime_error(detail::relation_error("预备位高度误差 <= position_tolerance",
                  height_error, profile.position_tolerance, "m"));
        const double lateral_error = std::hypot(before.tcp_position[0] - profile.surface[0], before.tcp_position[1] - profile.surface[1]);
        if (lateral_error > profile.position_tolerance)
          throw std::runtime_error(detail::relation_error("预备位横向误差 <= position_tolerance",
                  lateral_error, profile.position_tolerance, "m"));
        state_.store(MassageTaskState::kZeroAndValidateFt);
        require_not_canceled();
        operation_error = MassageTaskError::kFtValidationFailed;
        result.ft_result = ft_manager_->zero_and_validate();
        if(request.press_recorder)request.press_recorder->event("ft_zero_validate",result.ft_result.message);
        if (!result.ft_result.success)
          throw ForcePressFailure(MassageTaskError::kFtValidationFailed, result.ft_result.message);
        if (canceled())
          break;
        operation_error = MassageTaskError::kComplianceFailed;
        const auto reset_result = compliance_->reset_with_result();
        record_command(request,"RESET",reset_result);
        if (!reset_result.result.success)
        {
          result.compliance_result = reset_result.result;
          throw std::runtime_error("恒力后端未复位: " + reset_result.result.message +
              "; backend_error_code=" + std::to_string(reset_result.result.backend_error_code));
        }
        auto force_request = make_press_force_request(request, cycle + 1);
        force_request.cancellation=cancellation_;
        require_not_canceled();
        // START 即使抛异常也可能已到达柜端；先冻结可恢复的身份。
        contact.session_id = force_request.request_id;
        record_press_recovery(PressRecoveryEvent::kForceStartSubmitted, contact.session_id);
        result.force_start_attempted = true;
        const auto start_receipt = compliance_->start(force_request);
        result.compliance_result = start_receipt.result;
        record_command(request,"START",start_receipt);
        const auto session_observation = observed_receipt_session(start_receipt,profile);
        const auto actual_session = session_observation ? *session_observation : compliance_->force_session_id();
        if (!actual_session.empty())
        {
          contact.session_id = actual_session;
          record_press_recovery(PressRecoveryEvent::kForceStartIdentityObserved, actual_session);
        }
        emit();
        if (!result.compliance_result.success || actual_session.empty())
          throw std::runtime_error("恒力START未确认: " + result.compliance_result.message);
        record_press_recovery(PressRecoveryEvent::kForceStartConfirmed, contact.session_id);
        state_.store(MassageTaskState::kGuardedContactEntry);
        contact.stage = Contact::SEARCHING;
        SearchBuildProgress search_progress(Clock::now());
        std::string monitor_fault;
        MassageTaskError monitor_error = MassageTaskError::kComplianceFailed;
        const auto reject_sample = [&](MassageTaskError error, const std::string & message) {
          if (monitor_fault.empty())
          {
            monitor_error = error;
            monitor_fault = message;
          }
          return ContactMotionDecision::kFault;
        };
        // 接触阈值和目标力均要求连续满足，防止单个力尖峰被当作接触或建力成功。
        // kStop 是达到阶段条件后的提前停止，仍须由执行后端确认运动停止。
        const auto monitor = [&]() {
          if(request.press_recorder && !request.press_recorder->healthy())
            return reject_sample(MassageTaskError::kExecutionFailed,"记录器失败: "+request.press_recorder->error());
          if (canceled())
            return reject_sample(MassageTaskError::kCanceled, "搜索/建力期间取消");
          auto feedback = decision_sample(compliance_->feedback());
          const auto decision_time=Clock::now();feedback=decision_sample(std::move(feedback),decision_time);
          observed_sample = feedback;
          measure(contact, feedback, profile);
          const auto decision = evaluate_search_build(search_progress, feedback, profile,
              contact.target_normal_force, contact.session_id, decision_time, canceled());
          observe_peak(result, feedback, request.press_force_profile);
          record_sample(request,feedback,contact,"search_build",decision.message.empty() ? std::to_string(static_cast<int>(decision.action)) : decision.message);
          emit();
          result.peak_normal_force = std::max(result.peak_normal_force, search_progress.peak_normal_force);
          if (decision.action == PressStageDecision::Action::kFail)
            return reject_sample(decision.error, decision.message);
          if (search_progress.contact_detected)
          {
            result.contact_detected = true;
            contact.stage = Contact::BUILDING_FORCE;
          }
          return decision.action == PressStageDecision::Action::kComplete ?
              ContactMotionDecision::kStop : ContactMotionDecision::kContinue;
        };
        const auto live = decision_sample(compliance_->feedback());
        observe_peak(result, live, request.press_force_profile);
        record_sample(request,live,contact,"search_plan_start","observed");
        operation_error = MassageTaskError::kPlanningFailed;
        auto search_motion = lin_request(request, search_target, "/search", PressMotionPurpose::kLoading, joints(live));
        auto plan = motion_planner_->plan(search_motion);
        validate_force_plan(plan, request, *alignment_validator_);
        require_not_canceled();
        native_segment(plan, search_motion, profile.load_speed);
        operation_error = MassageTaskError::kExecutionFailed;
        result.trial_started = true;
      record_press_recovery(PressRecoveryEvent::kMotionSubmitted);
        if(request.press_recorder)request.press_recorder->event("loading_lin_requested",search_motion.request_id+";target="+rosidl_generator_traits::to_yaml(search_target));
        const auto motion = contact_executor_->execute(plan, monitor);
        if(request.press_recorder)request.press_recorder->event("loading_lin_result",motion.message+";success="+std::to_string(motion.success)+";stop="+std::to_string(motion.stop_confirmed));
        result.last_execution_result.evidence = massage_motion::accumulate_execution_evidence(
          result.last_execution_result.evidence, motion.execution_evidence);
    result.last_execution_result.responsibility = motion.execution_responsibility;
        record_press_recovery(motion.stop_confirmed ? PressRecoveryEvent::kStopConfirmed : PressRecoveryEvent::kStopUnconfirmed);
        if (!motion.success)
          throw ForcePressFailure(cancel_requested_.load() ? MassageTaskError::kCanceled :
            (monitor_fault.empty() ? MassageTaskError::kExecutionFailed : monitor_error),
                  "搜索/建力保护停止: " + monitor_fault + "; " + motion.message);
        operation_error = MassageTaskError::kComplianceFailed;
        while (!search_progress.stable) {
          if (monitor() == ContactMotionDecision::kFault)
            throw ForcePressFailure(monitor_error, "等待达力稳定失败: " + monitor_fault);
          compliance_->wait_for_feedback(observed_sample.read_batch.start_monotonic_ns,0.02);
        }
        result.target_force_reached = true;
        state_.store(MassageTaskState::kExecuteTechnique);
        contact.stage = Contact::HOLDING;
        HoldProgress hold_progress(Clock::now());
        while (hold_progress.effective_duration < request.press.hold_duration)
        {
          if (canceled())
            throw ForcePressFailure(MassageTaskError::kCanceled, "保持期间取消");
          require_not_canceled();
          auto feedback = decision_sample(compliance_->feedback());
          const auto decision_time=Clock::now();feedback=decision_sample(std::move(feedback),decision_time);
          observed_sample = feedback;
          measure(contact, feedback, profile);
          const auto decision = evaluate_hold(hold_progress, feedback, profile,
              contact.target_normal_force, request.press.hold_duration, contact.session_id, decision_time);
          contact.hold_wall_duration = hold_progress.wall_duration;
          contact.effective_hold_duration = hold_progress.effective_duration;
          observe_peak(result, feedback, request.press_force_profile);
          record_sample(request,feedback,contact,"effective_hold",decision.message.empty() ? std::to_string(static_cast<int>(decision.action)) : decision.message);
          if (decision.action == PressStageDecision::Action::kFail)
            throw ForcePressFailure(decision.error, "保持保护触发: " + decision.message);
          emit();
          compliance_->wait_for_feedback(observed_sample.read_batch.start_monotonic_ns,0.02);
        }
        emit();
        result.contact = contact;
        const bool released = release_force_press(request, result);
        contact = result.contact;
        if (!released)
          throw std::runtime_error("释放失败: " + result.message);
        // 完整周期包含卸力、脱离及配置恢复，保持结束本身不计为完成周期。
        ++result.completed_technique_cycles;
        ++result.completed_repetitions;
        if (request.on_cycle_completed)
          request.on_cycle_completed(result.completed_technique_cycles);
      }
      if (canceled())
        fail(MassageTaskError::kCanceled, "按压取消，禁止自动回待机或重放周期");
      else if (request.return_to_standby)
      {
        operation_error = MassageTaskError::kSceneFailed;
        if (!scene_manager_->allow_tool_contact(false))
          throw ForcePressFailure(MassageTaskError::kSceneFailed, scene_failure_message("脱离后碰撞权限恢复失败", *scene_manager_));
        auto back = approach;
        back.request_id = request.task_id + "/return";
        back.target = request.standby_target;
        back.start_state.reset();
        require_not_canceled();
        operation_error = MassageTaskError::kPlanningFailed;
        const auto plan = motion_planner_->plan(back);
        validate_force_return(plan, request, *return_safety_validator_);
        execution_request.request_id = back.request_id;
        execution_request.motion_target = back.target;
        execution_request.robot_trajectory = plan.trajectory;
        require_not_canceled();
        result.trial_started = true;
        const auto return_prior = record_press_recovery(PressRecoveryEvent::kMotionSubmitted);
        operation_error = MassageTaskError::kExecutionFailed;
        auto return_result = executor_->execute(execution_request);
        const bool return_not_submitted =
          return_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted &&
          return_result.evidence.stop == massage_motion::StopEvidence::Unobserved &&
          return_result.responsibility == massage_motion::ExecutionResponsibility::None;
        record_press_recovery(return_not_submitted ? PressRecoveryEvent::kMotionNotSubmitted :
          (return_result.stop_confirmed() ? PressRecoveryEvent::kStopConfirmed : PressRecoveryEvent::kStopUnconfirmed),
          {}, return_prior.stop_confirmed);
        retain_trajectory(std::move(return_result));
        if (!result.last_execution_result.success)
          throw ForcePressFailure(cancel_requested_.load() ? MassageTaskError::kCanceled : MassageTaskError::kExecutionFailed,
                  "脱离后回待机执行失败: " + result.last_execution_result.message);
      }
    }
  }
  catch (const ForcePressFailure & error)
  {
    fail(error.error, error.what());
  }
  catch (const std::invalid_argument & error)
  {
    fail(MassageTaskError::kInvalidRequest, error.what());
  }
  catch (const std::exception & error)
  {
    fail(cancel_requested_.load()?MassageTaskError::kCanceled:operation_error, error.what());
  }
  catch (...)
  {
    fail(operation_error, "接触执行发生未知异常，阶段=" + std::to_string(static_cast<int>(state_.load())));
  }

  // Finalization reads the same journal updated by each operation. It never
  // reconstructs checkpoints from local flags or overwrites newer progress.
  if (press_recovery_progress().release == RecoveryStep::kPending)
  {
    result.recovery_attempted = true;
    stop_force_press(result, profile,request);
    contact = contact_feedback();
    contact.stage = Contact::BLOCKED;
  }
  else if (press_recovery_progress().scene == RecoveryStep::kPending)
  {
    restore_force_scene(result);
  }
  const auto progress = press_recovery_progress();
  std::lock_guard<std::mutex> final_lock(cancel_mutex_);
  if (cancel_requested_.load())
    fail(MassageTaskError::kCanceled, "按压已取消");
  result.last_execution_result.responsibility =
    (executor_ && executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) ||
    (contact_executor_ && contact_executor_->execution_responsibility() == massage_motion::ExecutionResponsibility::Pending) ?
    massage_motion::ExecutionResponsibility::Pending : massage_motion::ExecutionResponsibility::None;
  result.recovery_succeeded = progress.complete() &&
    result.last_execution_result.responsibility == massage_motion::ExecutionResponsibility::None;
  recovery_required_ = !result.recovery_succeeded;
  {
    std::lock_guard<std::mutex> lock(contact_mutex_);
    if (recovery_required_)
    {
      contact.stage = Contact::BLOCKED;
      if (blocked_press_) {
        blocked_press_->execution_evidence = result.last_execution_result.evidence;
        contact.session_id = blocked_press_->identity;
      }
    }
    else blocked_press_.reset();
  }
  result.success = result.primary_error == MassageTaskError::kNone && result.recovery_succeeded;
  result.error = recovery_required_?MassageTaskError::kRecoveryFailed:result.primary_error;
  const auto cleanup_message = result.message;
  result.message = result.primary_message;
  if (recovery_required_)
    result.message += "；恢复步骤尚未完成: " + cleanup_message;
  if (result.success)
    result.message = plan_only?"接触路线预检通过，未写入力控/清零或执行运动":"按压有效保持、逐周期卸力脱离通过";
  result.final_state = result.success?MassageTaskState::kComplete:
    (result.primary_error == MassageTaskError::kCanceled?MassageTaskState::kCanceled:MassageTaskState::kFault);
  state_.store(result.final_state);
  {
    std::lock_guard<std::mutex> lock(contact_mutex_);
    contact_state_ = contact;
  }
  result.contact = contact;
  result.last_execution_result.evidence.stop =
      result.last_execution_result.evidence.submission == massage_motion::MotionSubmission::NotSubmitted ?
      massage_motion::StopEvidence::Unobserved : (progress.stop_confirmed ?
      massage_motion::StopEvidence::Confirmed : massage_motion::StopEvidence::Unconfirmed);
  return result;
}

}  // 命名空间 massage_task
