#include "measurement_output.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cstdint>
#include <limits>
#include <string>

namespace {
Json::Value closed_stage(std::uint64_t owner, std::uint64_t epoch,
    std::uint64_t allocations, std::uint64_t locks, std::uint64_t threads,
    bool observer = true) {
  Json::Value stage(Json::objectValue);
  stage["owner"] = Json::UInt64(owner);
  stage["epoch"] = Json::UInt64(epoch);
  stage["observer_interposer_linked"] = observer;
  for (const char * field : {"close_return", "external_closure_attested", "quiescent",
      "core_valid", "functional_complete", "records_complete", "application_scope_complete"}) {
    stage[field] = true;
  }
  stage["core_errors"] = Json::UInt64(0);
  stage["hook_errors"] = Json::UInt64(0);
  stage["workers_entered"] = stage["workers_exited"] = Json::UInt64(2);
  for (const char * field : {"timer_quiesced", "fake_executor_joined",
      "executor_destroyed_before_nodes", "controller_destroyed", "services_destroyed",
      "publishers_destroyed", "nodes_destroyed"}) {
    stage["closure"][field] = true;
  }
  stage["closure"]["cleanup_threw"] = false;
  stage["aggregate_counts"] = Json::Value();
  if (observer) {
    stage["aggregate_counts"]["allocations"] = Json::UInt64(allocations);
    stage["aggregate_counts"]["locks"] = Json::UInt64(locks);
    stage["aggregate_counts"]["threads"] = Json::UInt64(threads);
  }
  return stage;
}

Json::Value timed_call(const char * name, std::uint64_t elapsed) {
  Json::Value call(Json::objectValue);
  call["name"] = name;
  call["returned"] = true;
  call["caller_diagnostic"]["elapsed_ns"] = Json::UInt64(elapsed);
  call["caller_diagnostic"]["measurement_invalid"] = false;
  return call;
}

Json::Value phase(const Json::Value & stage, std::uint64_t first_elapsed) {
  Json::Value row(Json::objectValue);
  row["owned_stage"] = stage;
  row["operations"].append(timed_call("first", first_elapsed));
  row["operations"].append(timed_call("second", first_elapsed + 1));
  auto observation = timed_call("feedback", first_elapsed + 2);
  observation.removeMember("returned"); // observe() has no command-return marker.
  row["observations"].append(observation);
  return row;
}

Json::Value pending(bool observer = true) {
  Json::Value output(Json::objectValue);
  output["case"] = "pending_mode";
  output["scenarios"].append(phase(closed_stage(101, 1, 7, 11, 2, observer), 10));
  output["trace"] = output["scenarios"]; // Existing compatibility copy is preserved.
  return output;
}

Json::Value compliance(bool observer = true) {
  Json::Value output(Json::objectValue);
  output["case"] = "compliance_receipt";
  output["scenarios"].append(phase(closed_stage(101, 1, 7, 11, 2, observer), 10));
  output["scenarios"].append(phase(closed_stage(102, 1, 13, 17, 0, observer), 20));
  output["scenarios"].append(phase(closed_stage(103, 1, 19, 23, 0, observer), 30));
  output["scenarios"][1]["successful_monitor"] =
    phase(closed_stage(104, 1, 29, 31, 1, observer), 40);
  output["scenarios"][1]["successful_monitor"].removeMember("observations");
  output["trace"] = output["scenarios"];
  return output;
}

void expect_rejected(Json::Value & output, bool observer = true) {
  EXPECT_FALSE(a2::output::export_measurements(output, observer));
  EXPECT_FALSE(output["resources"]["valid"].asBool());
  EXPECT_TRUE(output["resources"]["allocations"].isNull());
  EXPECT_TRUE(output["resources"]["locks"].isNull());
  EXPECT_TRUE(output["resources"]["threads"].isNull());
  ASSERT_TRUE(output["measurement_export_error"].isString());
  EXPECT_FALSE(output["measurement_export_error"].asString().empty());
}

TEST(A2MeasurementOutput, PendingExportsActualCallWallAndClosedObserverUnion) {
  auto output = pending();
  ASSERT_TRUE(a2::output::export_measurements(output, true));
  EXPECT_EQ(output["schema"].asString(), "a2-owned-output-v1");
  EXPECT_TRUE(output["latency"]["valid"].asBool());
  EXPECT_EQ(output["elapsed_ns"].asUInt64(), 33u);
  EXPECT_EQ(output["latency"]["elapsed_ns"].asUInt64(), 33u);
  EXPECT_EQ(output["latency"]["operation_ids"].size(), 3u);
  EXPECT_EQ(output["latency"]["operation_ids"][2].asString(), "/scenarios/0/observations/0");
  EXPECT_TRUE(output["resources"]["valid"].asBool());
  EXPECT_EQ(output["resources"]["stage_ids"].size(), 1u);
  EXPECT_EQ(output["resources"]["allocations"].asUInt64(), 7u);
  EXPECT_EQ(output["resources"]["locks"].asUInt64(), 11u);
  EXPECT_EQ(output["resources"]["threads"].asUInt64(), 2u);
}

TEST(A2MeasurementOutput, FourDistinctComplianceStagesCountMonitorOnce) {
  auto output = compliance();
  const auto scenarios = output["scenarios"];
  const auto old_trace = output["trace"];
  ASSERT_TRUE(a2::output::export_measurements(output, true));
  EXPECT_EQ(output["resources"]["stage_ids"].size(), 4u);
  EXPECT_EQ(output["resources"]["allocations"].asUInt64(), 68u);
  EXPECT_EQ(output["resources"]["locks"].asUInt64(), 82u);
  EXPECT_EQ(output["resources"]["threads"].asUInt64(), 3u);
  EXPECT_EQ(output["latency"]["elapsed_ns"].asUInt64(), 270u);
  EXPECT_EQ(output["latency"]["operation_ids"].size(), 11u);
  EXPECT_EQ(output["scenarios"], scenarios);
  EXPECT_EQ(output["trace"], old_trace);
}

TEST(A2MeasurementOutput, RawHasCompleteStagesButUnavailableCounters) {
  auto output = compliance(false);
  ASSERT_TRUE(a2::output::export_measurements(output, false));
  EXPECT_TRUE(output["resources"]["stage_validation_complete"].asBool());
  EXPECT_FALSE(output["resources"]["valid"].asBool());
  EXPECT_TRUE(output["resources"]["allocations"].isNull());
  EXPECT_TRUE(output["resources"]["locks"].isNull());
  EXPECT_TRUE(output["resources"]["threads"].isNull());
  EXPECT_FALSE(output["resources"]["unavailable_reason"].asString().empty());
  EXPECT_EQ(output["latency"]["elapsed_ns"].asUInt64(), 270u);
}

TEST(A2MeasurementOutput, ScenariosReferencesDoNotDuplicateRawRecords) {
  auto output = pending();
  ASSERT_TRUE(a2::output::export_measurements(output, true));
  for (const char * field : {"functional_witnesses", "observations"}) {
    SCOPED_TRACE(field);
    EXPECT_TRUE(output[field].isObject());
    EXPECT_EQ(output[field]["reference_kind"].asString(), "json_pointer");
    EXPECT_EQ(output[field]["json_pointer"].asString(), "/scenarios");
  }
}

TEST(A2MeasurementOutput, DuplicateOwnerEpochCannotBeSilentlyDeduplicated) {
  auto output = compliance();
  output["scenarios"][1]["owned_stage"]["owner"] = Json::UInt64(101);
  const auto reached = output["scenarios"];
  expect_rejected(output);
  EXPECT_EQ(output["scenarios"], reached);
  EXPECT_NE(output["measurement_export_error"].asString().find("duplicate"), std::string::npos);
}

TEST(A2MeasurementOutput, OwnerAndEpochTogetherIdentifyDistinctStages) {
  auto output = compliance();
  output["scenarios"][1]["owned_stage"]["owner"] = Json::UInt64(101);
  output["scenarios"][1]["owned_stage"]["epoch"] = Json::UInt64(2);
  ASSERT_TRUE(a2::output::export_measurements(output, true));
  EXPECT_EQ(output["resources"]["allocations"].asUInt64(), 68u);
}

TEST(A2MeasurementOutput, EveryRequiredStageIncludingNestedMonitorMustExist) {
  for (unsigned selected = 0; selected < 4; ++selected) {
    SCOPED_TRACE(selected);
    auto output = compliance();
    if (selected < 3) {
      output["scenarios"][selected].removeMember("owned_stage");
    } else {
      output["scenarios"][1].removeMember("successful_monitor");
    }
    expect_rejected(output);
  }
}

TEST(A2MeasurementOutput, ClosureAndProducerValidityCannotBeOverriddenByAggregateCounts) {
  for (const char * field : {"close_return", "external_closure_attested", "quiescent",
      "core_valid", "functional_complete", "records_complete", "application_scope_complete"}) {
    SCOPED_TRACE(field);
    auto output = pending();
    output["scenarios"][0]["owned_stage"][field] = false;
    expect_rejected(output);
  }
  for (const char * field : {"timer_quiesced", "fake_executor_joined",
      "executor_destroyed_before_nodes", "controller_destroyed", "services_destroyed",
      "publishers_destroyed", "nodes_destroyed"}) {
    SCOPED_TRACE(field);
    auto output = pending();
    output["scenarios"][0]["owned_stage"]["closure"][field] = false;
    expect_rejected(output);
  }
  auto output = pending();
  output["scenarios"][0]["owned_stage"]["closure"]["cleanup_threw"] = true;
  expect_rejected(output);
}

TEST(A2MeasurementOutput, ErrorsWorkerMismatchAndModeMismatchRejectUnion) {
  for (const char * field : {"core_errors", "hook_errors", "workers_exited"}) {
    SCOPED_TRACE(field);
    auto output = pending();
    output["scenarios"][0]["owned_stage"][field] = Json::UInt64(1);
    expect_rejected(output);
  }
  auto output = pending();
  output["scenarios"][0]["owned_stage"]["observer_interposer_linked"] = false;
  expect_rejected(output);
}

TEST(A2MeasurementOutput, CounterTypesAreExactIntegersAndMissingCountsReject) {
  const std::array<Json::Value, 5> invalid = {
    Json::Value(-1), Json::Value(1.0), Json::Value(true), Json::Value("1"), Json::Value()};
  for (const char * field : {"allocations", "locks", "threads"}) {
    for (const auto & value : invalid) {
      SCOPED_TRACE(field);
      SCOPED_TRACE(value.toStyledString());
      auto output = pending();
      output["scenarios"][0]["owned_stage"]["aggregate_counts"][field] = value;
      expect_rejected(output);
    }
  }
  auto signed_count = pending();
  signed_count["scenarios"][0]["owned_stage"]["aggregate_counts"]["threads"] = Json::Int64(0);
  EXPECT_TRUE(a2::output::export_measurements(signed_count, true));
}

TEST(A2MeasurementOutput, CounterOverflowNeverPublishesPartialOrWrappedUnion) {
  for (const char * field : {"allocations", "locks", "threads"}) {
    SCOPED_TRACE(field);
    auto output = compliance();
    output["scenarios"][0]["owned_stage"]["aggregate_counts"][field] =
      Json::UInt64(std::numeric_limits<std::uint64_t>::max());
    output["scenarios"][1]["owned_stage"]["aggregate_counts"][field] = Json::UInt64(1);
    expect_rejected(output);
  }
}

TEST(A2MeasurementOutput, InvalidMissingAndOverflowingCallerTimesReject) {
  const std::array<Json::Value, 5> invalid = {
    Json::Value(-1), Json::Value(1.0), Json::Value(true), Json::Value("1"), Json::Value()};
  for (const auto & value : invalid) {
    SCOPED_TRACE(value.toStyledString());
    auto output = pending();
    output["scenarios"][0]["operations"][0]["caller_diagnostic"]["elapsed_ns"] = value;
    expect_rejected(output);
    EXPECT_FALSE(output["latency"]["valid"].asBool());
  }
  auto invalid_clock = pending();
  invalid_clock["scenarios"][0]["operations"][0]["caller_diagnostic"]["measurement_invalid"] = true;
  expect_rejected(invalid_clock);
  auto no_return = pending();
  no_return["scenarios"][0]["operations"][0].removeMember("returned");
  expect_rejected(no_return);
  auto overflow = pending();
  overflow["scenarios"][0]["operations"][0]["caller_diagnostic"]["elapsed_ns"] =
    Json::UInt64(std::numeric_limits<std::uint64_t>::max());
  expect_rejected(overflow);
  EXPECT_TRUE(overflow["latency"]["elapsed_ns"].isNull());
}

TEST(A2MeasurementOutput, UnknownCasesMissingScenarioAndPartialFailureRemainUnavailable) {
  auto unknown = pending();
  unknown["case"] = "other";
  expect_rejected(unknown);
  auto empty = pending();
  empty["scenarios"] = Json::Value(Json::arrayValue);
  expect_rejected(empty);
  auto extra = pending();
  extra["scenarios"].append(extra["scenarios"][0]);
  expect_rejected(extra);
  auto partial = pending();
  partial["scenarios"][0]["operations"][0]["threw"] = true;
  partial["error"] = "original failure must remain";
  const auto reached = partial["scenarios"];
  const auto old_trace = partial["trace"];
  expect_rejected(partial);
  EXPECT_EQ(partial["error"].asString(), "original failure must remain");
  EXPECT_EQ(partial["scenarios"], reached);
  EXPECT_EQ(partial["trace"], old_trace);
}

TEST(A2MeasurementOutput, DistinctClosureFieldDiagnosticsIdentifyTypeValueAndWorkerPair) {
  struct Fault {
    const char * field;
    Json::Value value;
    const char * reason;
    bool in_closure;
  };
  const std::array<Fault, 12> faults{{
    {"cleanup_threw", Json::Value(true), "false", true},
    {"cleanup_threw", Json::Value(0), "boolean", true},
    {"observer_interposer_linked", Json::Value(false), "mismatch", false},
    {"observer_interposer_linked", Json::Value(1), "boolean", false},
    {"core_errors", Json::Value(Json::UInt64(1)), "nonzero", false},
    {"core_errors", Json::Value(1.0), "integer", false},
    {"hook_errors", Json::Value(Json::UInt64(1)), "nonzero", false},
    {"hook_errors", Json::Value(1.0), "integer", false},
    {"workers_entered", Json::Value(1.0), "integer", false},
    {"workers_entered", Json::Value(-1), "integer", false},
    {"workers_exited", Json::Value(1.0), "integer", false},
    {"workers_exited", Json::Value(-1), "integer", false}
  }};
  for (const auto & fault : faults) {
    SCOPED_TRACE(fault.field);
    SCOPED_TRACE(fault.value.toStyledString());
    auto output = pending();
    auto & stage = output["scenarios"][0]["owned_stage"];
    if (fault.in_closure) {
      stage["closure"][fault.field] = fault.value;
    } else {
      stage[fault.field] = fault.value;
    }
    expect_rejected(output);
    const auto error = output["measurement_export_error"].asString();
    EXPECT_NE(error.find(fault.field), std::string::npos) << error;
    EXPECT_NE(error.find(fault.reason), std::string::npos) << error;
  }
  auto mismatch = pending();
  mismatch["scenarios"][0]["owned_stage"]["workers_entered"] = Json::UInt64(3);
  expect_rejected(mismatch);
  const auto error = mismatch["measurement_export_error"].asString();
  EXPECT_NE(error.find("workers_entered"), std::string::npos) << error;
  EXPECT_NE(error.find("workers_exited"), std::string::npos) << error;
}
} // namespace
