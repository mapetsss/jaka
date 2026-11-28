#include "executor.hpp"
#include <algorithm>

namespace jaka_driver::cabinet
{
namespace
{
double distance(const std::array<double, 6> &a, const std::array<double, 6> &b, bool normal)
{
  return std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), normal ? a[2] - b[2] : 0.0);
}
bool at(const Sample &s, const Point &p, const Table &t, bool normal, double tolerance = -1)
{
  if (distance(s.pose, p.pose, normal) > (tolerance > 0 ? tolerance : t.translation_tolerance_mm))
    return false;
  for (unsigned i = 3; i < 6; ++i)
    if (std::abs(std::remainder(s.pose[i] - p.pose[i], 2 * M_PI)) > t.rotation_tolerance_rad)
      return false;
  return true;
}
}
Table parse_table(const Json::Value &v)
{
  Table t;
  t.task_id = v["task_id"].asString();
  t.technique = v["technique"].asString();
  if (t.task_id.empty() || (t.technique != "press" && t.technique != "push" && t.technique != "knead"))
    throw std::runtime_error("task identity/technique missing");
  t.tool_id = v["tool_id"].asInt();
  t.tool = six(v["tool"]);
  t.translation_tolerance_mm = positive(v, "translation_tolerance_mm");
  t.rotation_tolerance_rad = positive(v, "rotation_tolerance_rad");
  const auto &points = v["points"];
  if (!points.isArray() || points.size() < 2 || points.size() > kMaximumPoints)
    throw std::runtime_error("complete table needs 2..1000000 points");
  std::uint64_t previous_cycle = 0, completed_marker = 0;
  for (const auto &entry : points)
  {
    Point p;
    p.pose = six(entry["pose"]);
    p.stage = entry["stage"].asString();
    p.cycle = entry["cycle"].asUInt64();
    p.stage_end = entry["stage_end"].asBool();
    p.cycle_end = entry["cycle_end"].asBool();
    if (p.stage.empty() || p.cycle < previous_cycle || (p.cycle_end && !p.stage_end))
      throw std::runtime_error("invalid table stage/cycle boundary");
    const bool outside_cycle = completed_marker > 0 && p.cycle == completed_marker &&
        (p.stage == "PUSH_RETURN" || p.stage == "WAIT");
    if (p.cycle != completed_marker + 1 && !outside_cycle)
      throw std::runtime_error("cycle markers must be complete, contiguous and nonrepeating");
    if (p.cycle_end)
    {
      if (outside_cycle) throw std::runtime_error("return/wait cannot complete a cycle");
      completed_marker = p.cycle;
    }
    previous_cycle = p.cycle;
    t.points.push_back(p);
  }
  if (!completed_marker || !t.points.back().stage_end)
    throw std::runtime_error("complete table needs a final measured boundary and at least one cycle");
  return t;
}
Json::Value table_json(const Table &t)
{
  Json::Value v;
  v["task_id"] = t.task_id;
  v["technique"] = t.technique;
  v["tool_id"] = t.tool_id;
  v["tool"] = array(t.tool);
  v["translation_tolerance_mm"] = t.translation_tolerance_mm;
  v["rotation_tolerance_rad"] = t.rotation_tolerance_rad;
  for (const auto &p : t.points)
  {
    Json::Value item;
    item["pose"] = array(p.pose);
    item["stage"] = p.stage;
    item["cycle"] = Json::UInt64(p.cycle);
    item["stage_end"] = p.stage_end;
    item["cycle_end"] = p.cycle_end;
    v["points"].append(item);
  }
  return v;
}
Json::Value sample_json(const Sample &s)
{
  Json::Value v;
  v["valid"] = s.valid; v["idle"] = s.idle;
  v["powered"] = s.powered; v["enabled"] = s.enabled;
  v["motion_allowed"] = s.motion_allowed; v["mode_valid"] = s.mode_valid;
  v["force_enabled"] = s.force_enabled; v["servo_enabled"] = s.servo_enabled;
  v["tool_id"] = s.tool_id; v["user_frame_id"] = s.user_frame_id;
  v["force_frame"] = s.force_frame; v["torque_reference"] = s.torque_reference;
  v["controller_code"] = s.controller_code; v["collision_state"] = s.collision_state;
  v["source"] = s.source; v["sequence"] = Json::UInt64(s.sequence);
  v["read_start_ns"] = Json::Int64(s.start_ns); v["read_end_ns"] = Json::Int64(s.end_ns);
  v["pose"] = array(s.pose); v["joints"] = array(s.joints);
  v["wrench"] = array(s.wrench); v["raw_wrench"] = array(s.raw_wrench); v["tool"] = array(s.tool); v["error"] = s.error;
  return v;
}
Json::Value outcome_json(const Outcome &r)
{
  Json::Value v;
  v["success"] = r.success; v["error_code"] = r.error; v["message"] = r.message;
  v["submitted_points"] = Json::UInt64(r.submitted);
  v["completed_cycles"] = Json::UInt64(r.completed_cycles);
  v["stop_confirmed"] = r.stop_confirmed; v["force_disabled"] = r.force_disabled;
  v["configuration_restored"] = r.configuration_restored;
  v["control_released"] = r.control_released; v["recovery_required"] = r.recovery_required;
  v["peak_force_n"] = r.peak_force_n; v["stage"] = r.stage;
  v["endpoint_confirmed"] = r.endpoint_confirmed; v["actual"] = sample_json(r.actual);
  return v;
}
Profile parse_profile(const Json::Value &v, bool force_enabled)
{
  Profile p;
  p.force_enabled = force_enabled;
  p.maximum_wrench = six(v["maximum_wrench"]);
  for (const auto x : p.maximum_wrench)
    if (x <= 0)
      throw std::runtime_error("explicit positive six-axis stop limits required");
  p.maximum_displacement_mm = positive(v, "maximum_displacement_mm");
  p.maximum_reference_lead_mm = positive(v, "maximum_reference_lead_mm");
  p.endpoint_timeout_s = positive(v, "endpoint_timeout_s");
  p.feedback_timeout_s = positive(v, "feedback_timeout_s");
  if (force_enabled)
  {
    p.maximum_sensor_wrench = six(v["maximum_sensor_wrench"]);
    for (const auto value : p.maximum_sensor_wrench)
      if (value <= 0) throw std::runtime_error("explicit positive sensor-frame limits required");
    p.target_force_n = positive(v, "target_force_n");
    if (!v["native_force_sign"].isNumeric() ||
        (v["native_force_sign"].asDouble() != -1 && v["native_force_sign"].asDouble() != 1))
      throw std::runtime_error("explicit native_force_sign (-1 or +1) required");
    p.native_force_sign = v["native_force_sign"].asDouble();
    p.damping = positive(v, "damping");
    p.compliance_speed_mm_s = positive(v, "compliance_speed_mm_s");
    p.approach_speed_mm_s = positive(v, "approach_speed_mm_s");
    if (p.target_force_n >= p.maximum_wrench[2])
      throw std::runtime_error("constant target must be below the independent stop limit");
  }
  if (v.isMember("acceleration_mm_s2"))
    p.acceleration_mm_s2 = positive(v, "acceleration_mm_s2");
  const double delay = v.get("fixed_delay_s", 0.0).asDouble();
  if (!std::isfinite(delay) || delay < 0 || delay > p.feedback_timeout_s)
    throw std::runtime_error("invalid fixed delay alignment");
  p.fixed_delay_ns = static_cast<std::int64_t>(delay * 1e9);
  return p;
}
Outcome execute(const Table &t, const Profile &p, IO &io, const std::function<bool()> &canceled,
                std::vector<Trace> &trace, const std::function<void(const Outcome &)> &publish)
{
  Outcome r;
  trace.clear();
  trace.reserve(t.points.size());
  bool begun = false;
  Sample origin;
  std::array<double, 6> previous_boundary{};
  const auto boundary_tolerance = [&](const std::array<double, 6> &target) {
    const double length = distance(previous_boundary, target, !p.force_enabled);
    return length > 0 ? std::min(t.translation_tolerance_mm, std::nextafter(length / 2, 0.0)) :
                        t.translation_tolerance_mm;
  };
  std::uint64_t previous_sequence = 0;
  const auto check = [&](const Sample &s, bool running)
  {
    r.actual = s;
    if (!s.valid || !s.mode_valid || !s.powered || !s.enabled || !s.motion_allowed ||
        s.start_ns <= 0 || s.end_ns < s.start_ns || s.end_ns > io.now_ns() ||
        io.now_ns() - s.start_ns > p.feedback_timeout_s * 1e9 || s.sequence <= previous_sequence)
      throw std::runtime_error("FEEDBACK_INVALID_OR_STALE");
    previous_sequence = s.sequence;
    if (s.tool_id != t.tool_id || s.user_frame_id != 0 || s.tool != t.tool ||
        (!origin.source.empty() && s.source != origin.source))
      throw std::runtime_error("TOOL_OR_SOURCE_CHANGED");
    if (s.torque_reference != 1 ||
        (running && s.force_frame != (p.force_enabled ? 1 : origin.force_frame)))
      throw std::runtime_error("FORCE_FRAME_CHANGED");
    if (s.force_enabled != (running && p.force_enabled) || s.servo_enabled != running)
      throw std::runtime_error("CONTROL_MODE_CHANGED");
    if (std::isfinite(s.wrench[2])) r.peak_force_n = std::max(r.peak_force_n, s.wrench[2]);
    for (unsigned axis = 0; axis < 6; ++axis)
      if (!std::isfinite(s.wrench[axis]) || std::abs(s.wrench[axis]) > p.maximum_wrench[axis])
        throw std::runtime_error("WRENCH_LIMIT_EXCEEDED");
    if (p.force_enabled)
      for (unsigned axis = 0; axis < 6; ++axis)
        if (!std::isfinite(s.raw_wrench[axis]) || std::abs(s.raw_wrench[axis]) > p.maximum_sensor_wrench[axis])
          throw std::runtime_error("SENSOR_WRENCH_LIMIT_EXCEEDED");
    if (running && std::abs(s.pose[2] - origin.pose[2]) > p.maximum_displacement_mm)
      throw std::runtime_error("DISPLACEMENT_LIMIT_EXCEEDED");
  };
  try
  {
    if (t.points.empty())
      throw std::runtime_error("EMPTY_TABLE");
    if (canceled())
      throw std::runtime_error("CANCELED");
    origin = io.observe();
    previous_boundary = t.points.front().pose;
    check(origin, false);
    if (!origin.idle || !at(origin, t.points.front(), t, true))
      throw std::runtime_error("TABLE_START_MISMATCH");
    // Set before begin: a failed mode write still creates cleanup responsibility.
    begun = true;
    io.begin(p);
    const auto start = io.now_ns();
    for (std::size_t i = 0; i < t.points.size(); ++i)
    {
      const auto deadline = start + static_cast<std::int64_t>(i) * kPeriodNs;
      io.wait_until(deadline);
      if (canceled())
        throw std::runtime_error("CANCELED");
      const auto s = io.observe();
      check(s, true);
      if (io.now_ns() - deadline >= kPeriodNs)
        throw std::runtime_error("PERIOD_OVERRUN");
      const auto &point = t.points[i];
      if (p.force_enabled && std::abs(point.pose[2] - t.points.front().pose[2]) > t.translation_tolerance_mm)
        throw std::runtime_error("FORCE_REFERENCE_NORMAL_CHANGED");
      if (distance(s.pose, point.pose, !p.force_enabled) > p.maximum_reference_lead_mm)
        throw std::runtime_error("REFERENCE_LEAD_EXCEEDED");
      r.endpoint_confirmed = false;
      if (i && t.points[i - 1].stage_end)
      {
        const auto &boundary = t.points[i - 1];
        r.endpoint_confirmed = at(s, boundary, t, !p.force_enabled, boundary_tolerance(boundary.pose));
        if (boundary.cycle_end && r.endpoint_confirmed)
          r.completed_cycles = boundary.cycle;
        // Never pass a missing boundary and later fabricate completion.
        if (!r.endpoint_confirmed)
          throw std::runtime_error("STAGE_ENDPOINT_NOT_CONFIRMED");
        previous_boundary = boundary.pose;
      }
      // Exactly one submission in this absolute period; never loop over
      // accumulated debt or shift every following deadline after a late wakeup.
      if (canceled())
        throw std::runtime_error("CANCELED");
      if (io.now_ns() - deadline >= kPeriodNs)
        throw std::runtime_error("PERIOD_OVERRUN");
      const auto before = io.now_ns();
      io.send(point.pose);
      const auto after = io.now_ns();
      trace.push_back({i, deadline, before, after, s});
      ++r.submitted;
      r.stage = point.stage;
      if (after - deadline >= 2 * kPeriodNs)
        throw std::runtime_error("PERIOD_OVERRUN");
      if (publish)
        publish(r);
    }
    const auto until = io.now_ns() + static_cast<std::int64_t>(p.endpoint_timeout_s * 1e9);
    do
    {
      if (canceled())
        throw std::runtime_error("CANCELED");
      io.wait_until(io.now_ns() + kPeriodNs);
      const auto s = io.observe();
      check(s, true);
      if (at(s, t.points.back(), t, !p.force_enabled, boundary_tolerance(t.points.back().pose)))
      {
        r.endpoint_confirmed = true;
        if (t.points.back().cycle_end)
          r.completed_cycles = t.points.back().cycle;
        r.success = true;
        break;
      }
    } while (io.now_ns() < until);
    if (!r.success)
      throw std::runtime_error("FINAL_ENDPOINT_TIMEOUT");
  }
  catch (const std::exception &e)
  {
    r.success = false;
    r.error = e.what();
    r.message = std::string(e.what()) + (r.actual.error.empty() ? "" : "; " + r.actual.error);
  }
  if (begun)
  {
    Outcome cleanup;
    try { cleanup = io.finish(); }
    catch (const std::exception &e) { cleanup.recovery_required = true; cleanup.message = e.what(); }
    catch (...) { cleanup.recovery_required = true; cleanup.message = "unknown SDK cleanup failure"; }
    r.message += cleanup.message;
    r.stop_confirmed = cleanup.stop_confirmed;
    r.force_disabled = cleanup.force_disabled;
    r.configuration_restored = cleanup.configuration_restored;
    r.control_released = cleanup.control_released;
    r.recovery_required = cleanup.recovery_required;
    r.actual = cleanup.actual;
    if (!r.stop_confirmed || !r.force_disabled || !r.configuration_restored || !r.control_released)
    {
      r.success = false;
      r.recovery_required = true;
      r.message += "; cleanup incomplete";
    }
  }
  else
  {
    // A canceled-before-start job still needs measured stop evidence. Reading
    // state does not enter servo or turn an unsubmitted task into a success.
    try { r.actual = io.observe(); }
    catch (...) { r.actual.valid = false; }
    r.stop_confirmed = r.actual.valid && r.actual.idle && !r.actual.servo_enabled;
    r.force_disabled = r.actual.mode_valid && !r.actual.force_enabled;
    r.configuration_restored = true;
    r.control_released = r.stop_confirmed && r.force_disabled;
    r.recovery_required = !r.control_released;
  }
  return r;
}
}  // namespace jaka_driver::cabinet
