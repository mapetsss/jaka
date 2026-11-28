#pragma once
#include <jsoncpp/json/json.h>
#include <array>
#include <cstdint>
#include <limits>
#include <set>
#include <string>
#include <utility>

namespace a2::output {
namespace detail {
inline bool unsigned_count(const Json::Value & value, std::uint64_t & result) {
  if (value.type() == Json::uintValue) {
    result = value.asUInt64();
    return true;
  }
  if (value.type() == Json::intValue && value.asInt64() >= 0) {
    result = static_cast<std::uint64_t>(value.asInt64());
    return true;
  }
  return false; // JsonCpp numeric convertibility would also accept 1.0 or bool.
}
inline bool add_count(std::uint64_t & total, std::uint64_t value) {
  if (value > std::numeric_limits<std::uint64_t>::max() - total) {
    return false;
  }
  total += value;
  return true;
}
inline bool boolean(const Json::Value & value, bool expected) {
  return value.isBool() && value.asBool() == expected;
}
} // namespace detail

// Cold JSON export only: no ROS, process/file reads, or reconstruction of live slots.
// A true return means the selected application data is complete; raw counters
// remain unavailable, and this function never establishes P0/performance parity.
inline bool export_measurements(Json::Value & output, bool observer) {
  output["schema"] = "a2-owned-output-v1";
  output["measurement_export_complete"] = false;
  output["measurement_export_error"] = Json::Value();
  for (const char * field : {"functional_witnesses", "observations"}) {
    output[field] = Json::Value(Json::objectValue);
    output[field]["reference_kind"] = "json_pointer";
    output[field]["json_pointer"] = "/scenarios";
  }
  auto & latency = output["latency"];
  latency = Json::Value(Json::objectValue);
  latency["scope"] = "caller_public_call_wall";
  latency["valid"] = false;
  latency["elapsed_ns"] = Json::Value();
  latency["operation_ids"] = Json::Value(Json::arrayValue);
  latency["boundary"] = "same public-call wall sum as the original main; includes blocking wait and hook overhead, not worker CPU or stage lifetime";
  latency["excluded"] = "fixture sleeps/startup/cold hash and JSON outside calls; successful_monitor reset/status/destructor are not timed; nested monitor has operations only";
  output["elapsed_ns"] = Json::Value();
  auto & resources = output["resources"];
  resources = Json::Value(Json::objectValue);
  resources["scope"] = "selected_project_body_union";
  resources["valid"] = false;
  resources["stage_validation_complete"] = false;
  resources["stage_ids"] = Json::Value(Json::arrayValue);
  resources["boundary"] = "closed named complete method/callback bodies across actual threads, including early returns; distinct owner+epoch once, not full ROS causality";
  resources["unavailable_reason"] = observer ? Json::Value() :
    Json::Value("raw has the same hooks and bodies but no A/L/T interposer; required counters are unavailable, not N/A");
  const std::array<const char *, 3> counter_names{{"allocations", "locks", "threads"}};
  for (const char * field : counter_names) {
    resources[field] = Json::Value();
  }
  const auto reject = [&](const std::string & why) {
    output["measurement_export_error"] = why;
    resources["unavailable_reason"] = why;
    return false;
  };
  if (!output["case"].isString()) {
    return reject("missing application case");
  }
  const auto name = output["case"].asString();
  const unsigned expected = name == "pending_mode" ? 1 : name == "compliance_receipt" ? 3 : 0;
  const auto & scenarios = output["scenarios"];
  if (!expected || !scenarios.isArray() || scenarios.size() != expected) {
    return reject("application case/scenario cardinality incomplete or unsupported");
  }
  std::uint64_t elapsed = 0;
  std::array<std::uint64_t, 3> counts{};
  std::set<std::pair<std::uint64_t, std::uint64_t>> identities;
  const auto append_phase = [&](const Json::Value & phase, const std::string & path,
      bool include_observations) {
    if (!phase.isObject() || !phase["owned_stage"].isObject()) {
      return reject(path + ": required owned stage missing");
    }
    const auto & stage = phase["owned_stage"];
    std::uint64_t owner = 0, epoch = 0, core_errors = 0, hook_errors = 0;
    std::uint64_t entered = 0, exited = 0;
    if (!detail::unsigned_count(stage["owner"], owner) || !owner ||
        !detail::unsigned_count(stage["epoch"], epoch) || !epoch) {
      return reject(path + ": invalid owner/epoch");
    }
    if (!identities.emplace(owner, epoch).second) {
      return reject(path + ": duplicate owner+epoch; refusing to silently deduplicate");
    }
    for (const char * field : {"close_return", "external_closure_attested", "quiescent",
        "core_valid", "functional_complete", "records_complete", "application_scope_complete"}) {
      if (!detail::boolean(stage[field], true)) {
        return reject(path + ": incomplete " + field);
      }
    }
    if (!stage["closure"].isObject()) {
      return reject(path + ": missing closure");
    }
    for (const char * field : {"timer_quiesced", "fake_executor_joined",
        "executor_destroyed_before_nodes", "controller_destroyed", "services_destroyed",
        "publishers_destroyed", "nodes_destroyed"}) {
      if (!detail::boolean(stage["closure"][field], true)) {
        return reject(path + ": incomplete closure." + field);
      }
    }
    if (!stage["closure"]["cleanup_threw"].isBool()) {
      return reject(path + ": closure.cleanup_threw must be a boolean");
    }
    if (stage["closure"]["cleanup_threw"].asBool()) {
      return reject(path + ": closure.cleanup_threw must be false");
    }
    if (!stage["observer_interposer_linked"].isBool()) {
      return reject(path + ": observer_interposer_linked must be a boolean");
    }
    if (stage["observer_interposer_linked"].asBool() != observer) {
      return reject(path + ": observer_interposer_linked mode mismatch");
    }
    if (!detail::unsigned_count(stage["core_errors"], core_errors)) {
      return reject(path + ": core_errors must be a nonnegative JSON integer");
    }
    if (core_errors != 0) {
      return reject(path + ": core_errors is nonzero: " + std::to_string(core_errors));
    }
    if (!detail::unsigned_count(stage["hook_errors"], hook_errors)) {
      return reject(path + ": hook_errors must be a nonnegative JSON integer");
    }
    if (hook_errors != 0) {
      return reject(path + ": hook_errors is nonzero: " + std::to_string(hook_errors));
    }
    if (!detail::unsigned_count(stage["workers_entered"], entered)) {
      return reject(path + ": workers_entered must be a nonnegative JSON integer");
    }
    if (!detail::unsigned_count(stage["workers_exited"], exited)) {
      return reject(path + ": workers_exited must be a nonnegative JSON integer");
    }
    if (entered != exited) {
      return reject(path + ": workers_entered=" + std::to_string(entered) +
        " differs from workers_exited=" + std::to_string(exited));
    }
    const auto & aggregate = stage["aggregate_counts"];
    if (observer) {
      if (!aggregate.isObject()) {
        return reject(path + ": observer aggregate counts unavailable");
      }
      for (std::size_t index = 0; index < counter_names.size(); ++index) {
        std::uint64_t value = 0;
        if (!detail::unsigned_count(aggregate[counter_names[index]], value) ||
            !detail::add_count(counts[index], value)) {
          return reject(path + ": invalid/overflowing " + counter_names[index]);
        }
      }
    } else if (!aggregate.isNull()) {
      return reject(path + ": raw unexpectedly contains interposer aggregate counts");
    }
    Json::Value identity(Json::objectValue);
    identity["owner"] = Json::UInt64(owner);
    identity["epoch"] = Json::UInt64(epoch);
    identity["json_pointer"] = path + "/owned_stage";
    resources["stage_ids"].append(identity);
    if (!phase["operations"].isArray() || phase["operations"].empty()) {
      return reject(path + ": required caller operations missing");
    }
    for (const char * collection : {"operations", "observations"}) {
      if (std::string(collection) == "observations" && !include_observations) {
        continue; // The original main only timed nested successful_monitor operations.
      }
      const auto & calls = phase[collection];
      if (calls.isNull()) {
        continue; // Some phases have no explicit feedback observation.
      }
      if (!calls.isArray()) {
        return reject(path + ": invalid caller collection " + collection);
      }
      for (Json::ArrayIndex index = 0; index < calls.size(); ++index) {
        const auto & call = calls[index];
        const auto call_path = path + "/" + collection + "/" + std::to_string(index);
        if (!call.isObject() || !call["caller_diagnostic"].isObject() ||
            (std::string(collection) == "operations" && !detail::boolean(call["returned"], true)) ||
            (call.isMember("threw") && !detail::boolean(call["threw"], false))) {
          return reject(call_path + ": public call did not return a valid diagnostic");
        }
        const auto & diagnostic = call["caller_diagnostic"];
        std::uint64_t value = 0;
        if (!detail::boolean(diagnostic["measurement_invalid"], false) ||
            !detail::unsigned_count(diagnostic["elapsed_ns"], value) ||
            !detail::add_count(elapsed, value)) {
          return reject(call_path + ": invalid/overflowing caller wall duration");
        }
        latency["operation_ids"].append(call_path);
      }
    }
    return true;
  };
  for (Json::ArrayIndex index = 0; index < scenarios.size(); ++index) {
    const auto path = "/scenarios/" + std::to_string(index);
    if (!append_phase(scenarios[index], path, true)) {
      return false;
    }
    if (name == "compliance_receipt" && index == 1 &&
        !append_phase(scenarios[index]["successful_monitor"], path + "/successful_monitor", false)) {
      return false;
    }
  }
  if (!elapsed) {
    return reject("no positive recorded caller wall duration");
  }
  latency["valid"] = true;
  latency["elapsed_ns"] = Json::UInt64(elapsed);
  output["elapsed_ns"] = Json::UInt64(elapsed);
  resources["stage_validation_complete"] = true;
  if (observer) {
    resources["valid"] = true;
    for (std::size_t index = 0; index < counter_names.size(); ++index) {
      resources[counter_names[index]] = Json::UInt64(counts[index]);
    }
  }
  output["measurement_export_complete"] = true;
  return true;
}
} // namespace a2::output
