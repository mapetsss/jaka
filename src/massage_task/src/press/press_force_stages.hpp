#ifndef MASSAGE_TASK__PRESS_FORCE_STAGES_HPP_
#define MASSAGE_TASK__PRESS_FORCE_STAGES_HPP_

#include "massage_task/press_sample_checks.hpp"
#include "press_read_continuity.hpp"
#include <algorithm>
#include "massage_msgs/feedback_timing_policy.hpp"
#include <chrono>
#include <optional>

namespace massage_task::press_detail
{
using StageClock = std::chrono::steady_clock;
enum class ForceTargetPolicy { kSymmetricTolerance, kAllowTargetExcess };
inline double target_error(double actual, double target, ForceTargetPolicy policy)
{
  // Do not change measured samples or the independent protection checks.
  return policy == ForceTargetPolicy::kAllowTargetExcess ?
      std::max(0.0, target - actual) : std::abs(actual - target);
}
inline double seconds_between(StageClock::time_point from, StageClock::time_point now)
{
  return std::chrono::duration<double>(now - from).count();
}
struct PressStageDecision
{
  enum class Action { kContinue, kComplete, kFail };
  Action action{Action::kContinue};
  MassageTaskError error{MassageTaskError::kNone};
  std::string message;
};
inline PressStageDecision stage_failure(MassageTaskError error, const std::string &message)
{
  return {PressStageDecision::Action::kFail, error, message};
}
// Common live guard. Stage-specific force mode and session expectations are
// explicit; physical release evidence is still checked independently by driver.
inline PressStageDecision check_force_stage_sample(const ComplianceFeedback &sample,
    const PressForceProfile &profile, const std::string &session, const char *stage, StageClock::time_point now)
{
  const auto now_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
  const auto &batch=sample.read_batch;
  if(batch.host_id!=massage_msgs::host_clock::host_id() || batch.boot_id!=massage_msgs::host_clock::boot_id() ||
    batch.feedback_source!="state_sdk" || batch.reader_instance_id.empty() || batch.start_monotonic_ns<=0 ||
    batch.end_monotonic_ns<batch.start_monotonic_ns || batch.end_monotonic_ns>now_ns)
    return stage_failure(MassageTaskError::kComplianceFailed,"实际决策时读取时钟/身份/区间无效");
  const auto decision_age=now_ns-batch.start_monotonic_ns;
  if(!massage_msgs::FeedbackTimingPolicy::accepts(decision_age,massage_msgs::FeedbackTimingPolicy::nanoseconds(profile.feedback_timeout)))
    return stage_failure(MassageTaskError::kComplianceFailed,"实际决策时读取批次已过期或时间区间无效");
  const auto protection = check_protected_sample(sample, profile);
  if (!protection) return stage_failure(protection.error, protection.message());
  if (!sample.force_enabled)
    return stage_failure(MassageTaskError::kComplianceFailed, std::string(stage) + "时恒力未开启");
  if (sample.session_id != session)
    return stage_failure(MassageTaskError::kComplianceFailed, std::string(stage) +
        "会话不匹配: actual=" + sample.session_id + ", expected=" + session);
  return {};
}
struct SearchBuildProgress
{
  explicit SearchBuildProgress(StageClock::time_point now) : started(now) {}
  StageClock::time_point started;
  std::optional<int64_t> contact_since, stable_since;
  PressReadCursor reads;
  bool contact_detected{false};
  bool stable{false};
  double peak_normal_force{0};
};
inline PressStageDecision evaluate_search_build(SearchBuildProgress &progress,
    const ComplianceFeedback &sample, const PressForceProfile &profile, double target,
    const std::string &session, StageClock::time_point now, bool canceled = false,
    ForceTargetPolicy target_policy = ForceTargetPolicy::kSymmetricTolerance)
{
  const auto guard = check_force_stage_sample(sample, profile, session, "搜索/建力", now);
  if (guard.action == PressStageDecision::Action::kFail) return guard;
  if (canceled) return stage_failure(MassageTaskError::kCanceled, "搜索/建力期间取消");
  progress.peak_normal_force = std::max(progress.peak_normal_force,
      profile.compressive_force_sign * sample.wrench[2]);
  const double wall = seconds_between(progress.started, now);
  if (!progress.contact_detected && wall > profile.search_timeout)
    return stage_failure(MassageTaskError::kContactNotDetected,
        "搜索超时: elapsed=" + std::to_string(wall) + " s, limit=" + std::to_string(profile.search_timeout) + " s");
  if (progress.contact_detected && wall > profile.search_timeout + profile.build_timeout)
    return stage_failure(MassageTaskError::kTargetForceNotReached,
        "建力超时: elapsed=" + std::to_string(wall) + " s, limit=" +
        std::to_string(profile.search_timeout + profile.build_timeout) + " s");
  const auto interval=progress.reads.accept(sample, profile.feedback_timeout);
  if (interval.continuity==ReadContinuity::kInvalid)
    return stage_failure(MassageTaskError::kComplianceFailed,"搜索/建力读取身份/时序无效");
  if (interval.continuity==ReadContinuity::kGap) {
    progress.contact_since.reset(); progress.stable_since.reset(); progress.stable=false;
  }
  if (interval.is_new())
  {
    const double force = profile.compressive_force_sign * sample.wrench[2];
    if (force >= profile.contact_threshold)
    {
      if (!progress.contact_since) progress.contact_since = std::max(interval.read_ns,
          std::chrono::duration_cast<std::chrono::nanoseconds>(progress.started.time_since_epoch()).count());
    }
    else progress.contact_since.reset();
    if (!progress.contact_detected && progress.contact_since &&
        read_seconds_since(*progress.contact_since, interval.read_ns) >= profile.contact_duration)
      progress.contact_detected = true;
    if (progress.contact_detected && target_error(force, target, target_policy) <= profile.stable_tolerance)
    {
      if (!progress.stable_since) progress.stable_since = std::max(interval.read_ns,
          std::chrono::duration_cast<std::chrono::nanoseconds>(progress.started.time_since_epoch()).count());
      progress.stable = read_seconds_since(*progress.stable_since, interval.read_ns) >= profile.stable_duration;
    }
    else progress.stable_since.reset();
  }
  return {progress.stable ? PressStageDecision::Action::kComplete : PressStageDecision::Action::kContinue, MassageTaskError::kNone, {}};
}
struct HoldProgress
{
  explicit HoldProgress(StageClock::time_point now) : started(now) {}
  StageClock::time_point started;
  std::optional<int64_t> stable_since;
  std::optional<StageClock::time_point> unstable_since;
  PressReadCursor reads;
  bool counting{true};
  double effective_duration{0}, wall_duration{0};
};
inline PressStageDecision evaluate_hold(HoldProgress &progress, const ComplianceFeedback &sample,
    const PressForceProfile &profile, double target, double requested_duration,
    const std::string &session, StageClock::time_point now,
    ForceTargetPolicy target_policy = ForceTargetPolicy::kSymmetricTolerance)
{
  progress.wall_duration = seconds_between(progress.started, now);
  const auto guard = check_force_stage_sample(sample, profile, session, "保持期间", now);
  if (guard.action == PressStageDecision::Action::kFail) return guard;
  if (progress.wall_duration > requested_duration + profile.hold_wall_margin)
    return stage_failure(MassageTaskError::kComplianceFailed,
        "保持墙钟超时: elapsed=" + std::to_string(progress.wall_duration) + " s, limit=" +
        std::to_string(requested_duration + profile.hold_wall_margin) + " s");
  if (progress.unstable_since && seconds_between(*progress.unstable_since, now) > profile.unstable_grace)
    return stage_failure(MassageTaskError::kComplianceFailed, "保持失稳超过恢复宽限");
  const auto interval=progress.reads.accept(sample,profile.feedback_timeout);
  if (interval.continuity==ReadContinuity::kInvalid)
    return stage_failure(MassageTaskError::kComplianceFailed,"保持读取身份/时序无效");
  if (interval.continuity==ReadContinuity::kGap) {
    progress.counting=false; progress.stable_since.reset();
    if (!progress.unstable_since) progress.unstable_since=now;
  }
  if (interval.is_new())
  {
    const double error = target_error(profile.compressive_force_sign * sample.wrench[2], target, target_policy);
    if (error > profile.hold_tolerance)
    {
      progress.counting = false;
      progress.stable_since.reset();
      if (!progress.unstable_since) progress.unstable_since = now;
    }
    else if (!progress.counting)
    {
      if (error <= profile.stable_tolerance)
      {
        if (!progress.stable_since) progress.stable_since = interval.read_ns;
        if (read_seconds_since(*progress.stable_since, interval.read_ns) >= profile.stable_duration)
        {
          progress.counting = true;
          progress.unstable_since.reset();
        }
      }
      else progress.stable_since.reset();
    }
    else if (interval.continuity==ReadContinuity::kContinuous) {
      const auto stage_start=std::chrono::duration_cast<std::chrono::nanoseconds>(progress.started.time_since_epoch()).count();
      // A cached search batch may be the first hold endpoint. Never credit
      // its pre-stage interval; the raw read gap is still checked unchanged.
      progress.effective_duration += std::max(0.0,std::min(interval.seconds,
          (interval.read_ns-stage_start)*1e-9));
    }
  }
  if (progress.unstable_since && seconds_between(*progress.unstable_since, now) > profile.unstable_grace)
    return stage_failure(MassageTaskError::kComplianceFailed, "保持失稳超过恢复宽限");
  return {progress.effective_duration >= requested_duration ? PressStageDecision::Action::kComplete
                                                          : PressStageDecision::Action::kContinue, MassageTaskError::kNone, {}};
}
} // namespace massage_task::press_detail
#endif
