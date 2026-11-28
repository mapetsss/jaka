#pragma once
#include "owned_measurement.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace a2_callback {
using a2_owned::Role;
enum class Mode {Measure, ProbeOnly, OmitWorkerProbe, OmitMonitorProbe};
enum class Backend {Native, Legacy, Tool};
enum class Site : std::uint64_t {
  Construct, Destroy, Report, Evidence, Call, CallMode, Configure, Start,
  Commission, StartOperation, Stop, FeedbackSnapshot, WaitFeedback, AdoptMode,
  RefreshMode, ReleaseCommand, BeginRelease, CompleteRelease, Reset, ResetResult,
  Status, Session, Timer, StateResponse, Tcp, Joint, Wrench, ServiceWorker,
  FeedbackWorker,
  LegacyConstruct, LegacyDestroy, LegacyCapabilities, LegacyStart, LegacyConfigure,
  LegacyStop, LegacyUpdate, LegacyUpdateResult, LegacyFeedback, LegacyTranslation,
  LegacyCapture, LegacyReset, LegacyResetResult, LegacyStatus, LegacySoftLimits,
  LegacyFrame, LegacyAxes, LegacyVerify, LegacyRobotReady, LegacyEnable,
  LegacyMonitorLoop, LegacyMonitorIteration, LegacyMonitorGuardPassed, LegacyResult,
  LegacyJoint, LegacyRobot, LegacyWrench, MonitorWorker,
  ToolConstruct, ToolSetAxis, ToolConfigure, ToolStart, ToolStop, ToolState, ToolVerify,
  Count
};
constexpr std::size_t kRecords = 16384;
struct Record {
  std::uint64_t owner{}, epoch{}, tid{}, instance{};
  Site site{Site::Count};
  Backend backend{Backend::Native};
  Role role{Role::Unspecified};
  std::uint64_t expected_allocations{}, expected_locks{}, expected_threads{};
  int probe_result{};
  bool probe_counted{}, exited{}, worker{}, registration_bound{}, region_entered{};
  std::uint64_t pause_entry_window_id{}, pause_exit_window_id{};
};
struct Recorder {
  std::array<Record,kRecords> rows{};
  std::atomic<std::uint64_t> used{0}, errors{0};
  std::array<std::atomic<std::uint64_t>,static_cast<std::size_t>(Site::Count)> entries{};
  std::atomic<std::uint64_t> workers_entered{0}, workers_exited{0};
  // Single-window completion metadata only; never an event ownership switch.
  std::atomic<std::uint64_t> pause_window_id{0};
  std::atomic<std::uint64_t> pause_timer_completed_record{0}, pause_tcp_completed_record{0};
};
// Metadata is copied into closures before worker startup. It is NOT a global
// active window, and never confers ownership on fixture/DDS threads.
struct Context {
  a2_owned::Measurement *measurement{};
  a2_owned::Token token;
  Recorder *recorder{};
  Role role{Role::Caller};
  Mode mode{Mode::ProbeOnly};
  Backend backend{Backend::Native};
};
class ConstructionScope {
  Context previous_;
public:
  explicit ConstructionScope(Context) noexcept;
  ~ConstructionScope();
  ConstructionScope(const ConstructionScope&)=delete;
};
class ConstructionRole {
  Role previous_;
public:
  explicit ConstructionRole(Role) noexcept;
  ~ConstructionRole();
};
Context construction() noexcept;
Context construction(Role) noexcept;
inline Context with_role(Context c,Role role) noexcept {c.role=role;return c;}
void bind_object(const void*,Context) noexcept;
// Fixture is single-caller: only AFTER destructor and ALL callers/workers quiesce.
void forget_object(const void*) noexcept;
void forget_failed_construction(Context) noexcept;
Context object_context(const void*) noexcept;
const char *site_name(Site) noexcept;
const char *backend_name(Backend) noexcept;
const char *source_name(const Record&) noexcept;

class WorkerRegistration {
  Context context_;
  std::optional<a2_owned::Registration> registration_;
  std::size_t record_{kRecords};
  bool installed_{};
public:
  explicit WorkerRegistration(Context) noexcept;
  ~WorkerRegistration();
  WorkerRegistration(const WorkerRegistration&)=delete;
};
class Scope {
  Context context_;
  std::optional<a2_owned::Registration> registration_;
  std::optional<a2_owned::Region> region_;
  std::size_t record_{kRecords};
  bool temporary_{};
public:
  Scope(Context,Site) noexcept;
  ~Scope();
  Scope(const Scope&)=delete;
};
} // namespace a2_callback
