#ifndef LIKON_NATIVE_FORCE__CONTROL_HPP_
#define LIKON_NATIVE_FORCE__CONTROL_HPP_

#include <array>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace likon_native_force
{
using Vector3 = std::array<double, 3>;

enum class Stage
{
  kPreparation,
  kApproach,
  kContactConfirmation,
  kTransition,
  kMassage,
  kRecovery,
  kStopping,
  kUnloading,
  kDisabling,
  kRetreat,
  kSeparationConfirmation,
  kComplete,
  kAbnormalStop,
  kUnknown
};

enum class CommandKind
{
  kStartNative,
  kApproach,
  kInstallSchedule,
  kMassage,
  kRecover,
  kStopMotion,
  kUnload,
  kStopNative,
  kBeginRelease,
  kRetreat,
  kCompleteRelease
};

enum class Outcome
{
  kAccepted,
  kRejected,
  kUnknown
};

struct Result
{
  bool success{false};
  std::string message;
};

// All false until the concrete adapter has version-specific evidence. These are
// backend contracts, never user parameters that enable missing robot features.
struct Capabilities
{
  bool native_lifecycle{false};
  bool hold_trigger{false};
  bool local_event_bounds{false};
  bool local_reverse_condition{false};
  bool local_watchdog{false};
  bool source_freshness{false};
  bool local_target_schedule{false};
  bool controlled_unload{false};
  bool guarded_retreat{false};
  bool tangent_motion{false};
};

struct TargetProfile
{
  double contact_n{0.0};
  double massage_n{0.0};
  double transition_s{0.0};
  // Zero amplitude selects constant hold. Nonzero selects a smooth cosine cycle.
  double amplitude_n{0.0};
  double period_s{0.0};
  double maximum_rate_n_s{0.0};
};

double target_force(const TargetProfile &profile, double elapsed_s);
double cabinet_target(double compressive_n, double cabinet_sign);
double cabinet_relative_target(double baseline_n, double relative_n, double cabinet_sign);

struct Request
{
  std::string task_id;
  std::uint64_t revision{0U};
  std::string session_id;
  std::string clock_domain;
  std::string force_reference;
  Vector3 inward_normal{};  // Fixed unit vector in world; n = -current_technique.normal.
  TargetProfile target;
  double speed_m_s{0.0};    // Required from THIS task, never a historical default.
  double massage_duration_s{0.0};
  double wall_timeout_s{0.0};
  double stage_timeout_s{0.0};
  double feedback_timeout_s{0.0};
  double contact_tolerance_n{0.0};
  double contact_dwell_s{0.0};
  double loss_force_n{0.0};
  double regain_force_n{0.0};
  double loss_dwell_s{0.0};
  double deviation_n{0.0};
  double deviation_dwell_s{0.0};
  double reverse_n{0.0};
  double reverse_hysteresis_n{0.0};
  double reverse_dwell_s{0.0};
  std::array<double, 6> maximum_wrench{};  // World TCP, N / N m; independent of baseline.
  double release_force_n{0.0};
  double release_clearance_m{0.0};
  double release_distance_m{0.0};
  double release_dwell_s{0.0};
  bool tangent_required{false};
};

Result validate(const Request &request);
Result preflight(const Request &request, const Capabilities &capabilities);

// Acquisition is a separate field. A new host read/receive timestamp cannot
// supply it. All *_s fields below must share the declared monotonic domain.
struct Observation
{
  std::string session_id;
  std::string clock_domain;
  std::string force_reference;
  std::string reader_epoch;
  std::uint64_t batch_id{0U};
  double read_started_s{0.0};
  double read_finished_s{0.0};
  double host_received_s{0.0};
  std::optional<double> acquisition_s;
  bool acquisition_verified{false};
  bool valid{false};
  std::array<double, 6> raw_wrench{};  // Optional raw electrical reference, recorded only.
  bool raw_wrench_valid{false};
  std::array<double, 6> compensated_world_wrench{};
  Vector3 tcp_m{};
  Vector3 velocity_m_s{};
  bool velocity_valid{false};
  bool fixed_frame_confirmed{false};
  bool mode_valid{false};
  bool force_enabled{false};
  bool motion_stopped{false};
  bool unloaded{false};
  bool separated{false};
  bool configuration_restored{false};
  bool control_released{false};
  bool tangent_active{false};
  bool cabinet_reverse_latched{false};
  bool cabinet_fault{false};
  // Phase evidence must echo the last command sequence. Acceptance is insufficient.
  std::uint64_t phase_sequence{0U};
  bool phase_complete{false};
};

// 40 mm is TOTAL normal path variation, not +/-40 mm. One approach ledger,
// and one task-wide cumulative recovery ledger; segment changes never reset it.
class EventBudget
{
public:
  Result begin(double now_s, const Vector3 &tcp_m, const Vector3 &normal);
  Result update(double now_s, const Vector3 &tcp_m);
  void close();
  bool active() const;
  double distance_m() const;
  double elapsed_s() const;

private:
  Vector3 normal_{};
  Vector3 previous_{};
  double previous_s_{0.0};
  double distance_m_{0.0};
  double elapsed_s_{0.0};
  bool active_{false};
};

struct Command
{
  CommandKind kind{CommandKind::kStartNative};
  std::string task_id;
  std::uint64_t revision{0U};
  std::string session_id;
  std::uint64_t sequence{0U};
  double issued_s{0.0};
  double deadline_s{0.0};
  double target_n{0.0};
  double speed_m_s{0.0};
  double remaining_distance_m{0.0};
  double remaining_event_s{0.0};
  TargetProfile schedule;
};

struct Receipt
{
  Command command;
  Outcome outcome{Outcome::kUnknown};
  int backend_error{0};
  std::string message;
  double submitted_s{0.0};
  double returned_s{0.0};
};

struct Snapshot
{
  Stage stage{Stage::kPreparation};
  bool recovery_required{false};
  bool fault_latched{false};
  bool reverse_latched{false};
  bool canceled{false};
  bool success{false};
  std::optional<double> baseline_n;
  double target_n{0.0};
  double effective_s{0.0};
  std::string reason;
};

// Pure task supervisor. No SDK, ROS node, worker, force-error integration or
// position/velocity correction. Caller serializes start/step/ack/cancel.
class Supervisor
{
public:
  Supervisor() = default;
  // Multi-cycle adapters inject ONE task-owned ledger across contact sessions.
  // It must outlive all supervisors; the existing task owner serializes access.
  explicit Supervisor(EventBudget &task_recovery_budget);
  Supervisor(const Supervisor &) = delete;
  Supervisor &operator=(const Supervisor &) = delete;
  Result start(const Request &request, const Capabilities &capabilities,
               const Observation &observation, double now_s);
  void step(const Observation &observation, double now_s);
  void ack(const Receipt &receipt);
  void cancel();
  std::optional<Command> take_command();
  const Snapshot &snapshot() const;
  const EventBudget &approach_budget() const;
  const EventBudget &recovery_budget() const;

private:
  Result check_observation(const Observation &observation, double now_s) const;
  bool dwell(bool condition, std::optional<double> &since, double duration_s, double now_s);
  bool phase_done(const Observation &observation) const;
  void enter(Stage stage, double now_s);
  void issue(CommandKind kind, double now_s);
  void fail(const std::string &reason, double now_s);
  void unknown(const std::string &reason);
  double compression(const Observation &observation) const;
  Request request_;
  Snapshot snapshot_;
  EventBudget approach_;
  EventBudget owned_recovery_;
  EventBudget *recovery_{&owned_recovery_};
  std::optional<Command> outgoing_;
  std::optional<Command> pending_;
  bool accepted_{false};
  bool used_{false};
  bool release_begun_{false};
  std::uint64_t sequence_{0U};
  std::uint64_t last_batch_{0U};
  std::string reader_epoch_;
  double started_s_{0.0};
  double stage_started_s_{0.0};
  double last_now_s_{0.0};
  double last_acquisition_s_{0.0};
  double transition_started_s_{0.0};
  double massage_started_s_{0.0};
  Vector3 retreat_origin_{};
  Observation last_observation_;
  std::optional<double> contact_since_;
  std::optional<double> loss_since_;
  std::optional<double> deviation_since_;
  std::optional<double> reverse_since_;
  std::optional<double> release_since_;
};

const char *stage_name(Stage stage);
const char *command_name(CommandKind kind);
// Caller owns/open-checks the stream; failed writes return false and must cause
// refusal/stop according to the embedding task's recording policy.
void write_csv_header(std::ostream &stream);
bool write_csv_sample(std::ostream &stream, const Request &request, const Observation &observation,
                      const Snapshot &snapshot, double used_s, const std::string &event);
bool write_csv_receipt(std::ostream &stream, const Receipt &receipt);

} // namespace likon_native_force
#endif // LIKON_NATIVE_FORCE__CONTROL_HPP_
