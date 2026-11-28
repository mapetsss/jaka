#include "massage_task/real_technique_coordinator.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <iomanip>
#include <sstream>

namespace massage_task::realtech
{
namespace
{
void reason(Result &result,const std::string &text)
{
  if(std::find(result.reasons.begin(),result.reasons.end(),text)==result.reasons.end())result.reasons.push_back(text);
  result.extended=true;
}
void accumulate(Result &result,const Receipt &receipt)
{
  for(const auto &limit:receipt.limiting_reasons)
    if(std::find(result.reasons.begin(),result.reasons.end(),limit)==result.reasons.end())result.reasons.push_back(limit);
  auto peak=result.evidence.observed_peak_force_n;
  result.evidence=receipt;
  if(peak && (!receipt.observed_peak_force_n || *peak>*receipt.observed_peak_force_n))
    result.evidence.observed_peak_force_n=peak;
}
void press_timing(Result &result, double elapsed, double boundary)
{
  const std::string prefix = "PRESS_SERIES_TIMING: ";
  std::ostringstream detail;
  detail << std::fixed << std::setprecision(9) << prefix
         << "target_period_s=" << result.requested_period_s
         << " target_duration_s=" << result.requested_duration_s
         << " target_completion_s=" << boundary
         << " actual_duration_s=" << elapsed
         << " remaining_overrun_s=" << std::max(0.0, elapsed - boundary);
  const auto previous = std::find_if(result.reasons.begin(), result.reasons.end(),
      [&](const std::string &text) { return text.compare(0, prefix.size(), prefix) == 0; });
  if (previous == result.reasons.end())
    result.reasons.push_back(detail.str());
  else
    *previous = detail.str();
}
Result run(const Input &input,IModuleBackend &backend,Cancel canceled,Progress progress,bool series)
{
  Result result;
  const double started=backend.now_s();
  const bool compensate_press = series && std::holds_alternative<PressInput>(input);
  std::optional<double> loop_started;
  try
  {
    const auto requested=cadence(input);
    result.requested_cycles=requested.requested_cycles;
    result.requested_duration_s=requested.requested_duration_s;
    result.requested_period_s=requested.period_s;
    if (compensate_press)
      result.requested_period_s =
          requested.requested_duration_s / double(requested.requested_cycles);
    result.requested_maximum_force_n=std::visit([](const auto &r){return r.maximum_force_n;},input);
    result.force_role=std::holds_alternative<PushInput>(input)?ForceRole::ReservedUnused:ForceRole::DepthReference;
    if(canceled && canceled())throw ContractError("CANCELED","before preparation");
    const auto context=backend.context();
    auto plan=make_plan(input,context,backend.limits());
    result.force_role=plan.force_role;result.planned_period_s=plan.duration_s;
    const std::uint64_t count=series?requested.requested_cycles:1;
    const double remainder = series && !compensate_press ? requested.remainder_s : 0.0;
    result.planned_duration_s=double(count)*plan.duration_s+remainder;
    if(!std::isfinite(result.planned_duration_s))throw ContractError("TIMING_OVERFLOW","total duration not representable");
    for(const auto &text:plan.extension_reasons)reason(result,text);
    if(series && count>1 && plan.technique==Technique::Push && !backend.has_push_reset())
      throw ContractError("PUSH_RESET_REQUIRED","outer flow must provide a return-to-start module before repeating push");
    const auto error=backend.preflight(plan,context,canceled);
    if(!error.empty())throw ContractError("POSITION_PREFLIGHT_FAILED",error);
    result.planned_period_s=plan.duration_s;
    result.planned_duration_s=double(count)*plan.duration_s+remainder;
    for(const auto &text:plan.extension_reasons)reason(result,text);
    const double clock_room=std::chrono::duration<double>(std::chrono::steady_clock::time_point::max()-std::chrono::steady_clock::now()).count();
    if(!std::isfinite(result.planned_duration_s) || result.planned_duration_s>clock_room)
      throw ContractError("TIMING_OVERFLOW","complete series exceeds monotonic-clock representation");
    if (auto complete = backend.execute_precomputed(plan, count, remainder, canceled,
          [&](const Result &current, StageKind stage) {
            result.completed_cycles = current.completed_cycles;
            if (progress) progress(result, stage);
          }))
    {
      result.completed_cycles = complete->completed_cycles;
      result.evidence = complete->evidence;
      result.planned_duration_s = complete->planned_duration_s;
      result.planned_period_s = complete->planned_period_s;
      result.error_code = complete->error_code;
      result.message = complete->message;
      result.success = complete->success && result.evidence.stop_confirmed &&
          !result.evidence.recovery_required && result.completed_cycles == count;
      result.actual_duration_s = std::max(0.0, backend.now_s() - started);
      for (const auto &text : complete->reasons)
        reason(result, text);
      if (result.success)
        result.message = result.extended ? "COMPLETED_WITH_EXTENSION" : "COMPLETED";
      return result;
    }
    if (compensate_press)
      loop_started = backend.now_s();
    for(std::uint64_t i=0;i<count;++i)
    {
      if(canceled && canceled())throw ContractError("CANCELED","between modules");
      const double cycle_start=backend.now_s();
      if (compensate_press)
        plan.press_deadline_s = *loop_started + double(i + 1) * result.requested_period_s;
      const auto receipt=backend.execute_once(plan,canceled,[&](StageKind stage) {
        if (compensate_press)
          press_timing(result, backend.now_s() - *loop_started,
                       double(i + 1) * result.requested_period_s);
        if(progress)progress(result,stage);
      });
      accumulate(result,receipt);
      if(!receipt.success || !receipt.stop_confirmed || receipt.recovery_required)
        throw ContractError(canceled && canceled()?"CANCELED":"POSITION_EXECUTION_FAILED",receipt.message);
      ++result.completed_cycles;
      if (compensate_press && backend.now_s() > *plan.press_deadline_s)
        reason(result, "HEALTHY_EXECUTION_DELAY: press completed after cumulative target");
      if(!compensate_press && backend.now_s()-cycle_start>plan.duration_s)
        reason(result,"HEALTHY_EXECUTION_DELAY: actual module duration exceeded planned period");
      // Press uses the original cumulative clock; other techniques retain their local cadence.
      const double remaining = compensate_press ? *plan.press_deadline_s - backend.now_s() :
          plan.duration_s - (backend.now_s() - cycle_start);
      if(series && remaining>0)
      {
        const auto waited=backend.wait(remaining,canceled);accumulate(result,waited);
        if(!waited.success || !waited.stop_confirmed || waited.recovery_required)
          throw ContractError(canceled && canceled()?"CANCELED":"FEEDBACK_FAULT",waited.message);
      }
      if (compensate_press)
      {
        press_timing(result, backend.now_s() - *loop_started,
                     double(result.completed_cycles) * result.requested_period_s);
        if (progress)
          progress(result, StageKind::PressReturn);
      }
      if(i+1<count && plan.technique==Technique::Push)
      {
        const double reset_start=backend.now_s();
        const auto reset=backend.reset_push(plan,canceled);accumulate(result,reset);
        if(!reset.success || !reset.stop_confirmed || reset.recovery_required)
          throw ContractError("PUSH_RESET_FAILED",reset.message);
        if(!reset.actual_position_valid ||
          std::hypot(std::hypot(reset.actual_position_m[0]-plan.origin_m[0],reset.actual_position_m[1]-plan.origin_m[1]),
              reset.actual_position_m[2]-plan.origin_m[2])>context.translation_tolerance_m)
          throw ContractError("PUSH_RESET_ENDPOINT_MISMATCH","outer reset did not confirm the original start");
        result.planned_duration_s+=backend.now_s()-reset_start;
        reason(result,"EXTERNAL_PUSH_RESET_TIME: return is outside the effective push module");
      }
    }
    if(remainder>0)
    {
      const auto waited=backend.wait(remainder,canceled);accumulate(result,waited);
      if(!waited.success || !waited.stop_confirmed || waited.recovery_required)
        throw ContractError(canceled && canceled()?"CANCELED":"FEEDBACK_FAULT",waited.message);
    }
    const auto final=backend.confirm();accumulate(result,final);
    if(!final.success || !final.stop_confirmed || final.recovery_required)
      throw ContractError("FINAL_POSITION_UNCONFIRMED",final.message);
    if(canceled && canceled())throw ContractError("CANCELED","after last completed module");
    result.success=true;
    result.message=result.extended?"COMPLETED_WITH_EXTENSION":"COMPLETED";
  }
  catch(const ContractError &error){result.error_code=error.code;result.message=error.what();}
  catch(const std::exception &error)
  {result.error_code="INTERNAL_ERROR";result.message=error.what();result.evidence.recovery_required=true;
   result.evidence.stop_confirmed=false;result.evidence.actual_position_valid=false;}
  catch(...)
  {result.error_code="INTERNAL_ERROR";result.message="nonstandard backend exception; position responsibility unresolved";
   result.evidence.recovery_required=true;result.evidence.stop_confirmed=false;result.evidence.actual_position_valid=false;}
  result.actual_duration_s=std::max(0.,backend.now_s()-started);
  if (loop_started)
  {
    const double elapsed = std::max(0.0, backend.now_s() - *loop_started);
    const double boundary = result.requested_duration_s;
    press_timing(result, elapsed, boundary);
    if (result.success && elapsed > boundary)
    {
      reason(result, "HEALTHY_EXECUTION_DELAY: press elapsed time exceeded requested duration");
      result.message = "COMPLETED_WITH_EXTENSION";
    }
  }
  return result;
}
}
Result run_single(const Input &input,IModuleBackend &backend,Cancel canceled,Progress progress)
{return run(input,backend,std::move(canceled),std::move(progress),false);}
Result run_series(const Input &input,IModuleBackend &backend,Cancel canceled,Progress progress)
{return run(input,backend,std::move(canceled),std::move(progress),true);}
}
