#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

// Private test apparatus. No installed production/B0 observer includes this.
namespace a2_owned
{
constexpr std::size_t kSlots = 8;
enum class Role : std::uint64_t {Unspecified, Caller, Service, Feedback, Monitor, Control};
enum class Binding : std::uint64_t {Worker = 1, Callback = 2};
enum class Event {Allocation, Lock, Thread};
enum class Error : std::uint64_t {
  WrongOwner = 1ULL << 0, StaleEpoch = 1ULL << 1, UnknownWorker = 1ULL << 2,
  NestedRegistration = 1ULL << 3, Capacity = 1ULL << 4, OuterPause = 1ULL << 5,
  Closing = 1ULL << 6, CloseBusy = 1ULL << 7, ResetInFlight = 1ULL << 8,
  LeakedScope = 1ULL << 9, NotQuiescent = 1ULL << 10, InvalidRole = 1ULL << 11,
  EpochOverflow = 1ULL << 12, ExternalClosureOpen = 1ULL << 13,
  CounterOverflow = 1ULL << 14
};
constexpr std::uint64_t bit(Error error) noexcept {return static_cast<std::uint64_t>(error);}
struct Token {
  std::uint64_t owner{}, epoch{};
  explicit operator bool() const noexcept {return owner != 0 && epoch != 0;}
};
struct Counts {std::uint64_t allocations{}, locks{}, threads{};};
// Caller precondition: core quiescence cannot prove transport request closure.
struct ExternalClosure {bool original_request_identities_closed{false};};
struct SlotSnapshot {
  std::uint64_t tid{}, thread_instance{}, registrations{}, entries{}, exits{};
  Role role{Role::Unspecified};
  Binding binding{Binding::Worker};
  Counts counts;
};
struct Snapshot {
  Token token;
  Counts counts;
  std::array<SlotSnapshot, kSlots> slots{};
  std::size_t used{};
  std::uint64_t errors{};
  bool quiescent{}, core_valid{}, external_closure_attested{};
  // Pure controls cannot attest Native/legacy callback or request coverage.
  bool production_callback_coverage_complete{false};
};

class Registration;
class Region;
// Caller supplies a cookie unique among live owners and keeps Measurement
// alive through every registration/Region, external closure and final snapshot.
class Measurement final
{
public:
  Measurement() = default;
  Measurement(const Measurement &) = delete;
  Measurement & operator=(const Measurement &) = delete;
  Token begin(std::uint64_t owner) noexcept;
  // This seals core counts only, not original async request obligations.
  bool close(Token token, ExternalClosure closure = {}) noexcept;
  Snapshot snapshot() noexcept;
  std::uint64_t errors() const noexcept {return errors_.load(std::memory_order_acquire);}

private:
  friend class Registration;
  friend class Region;
  friend void observe(Event) noexcept;
  enum class Phase : std::uint64_t {Closed, Resetting, Open, Closing, Reading, Sealing};
  static constexpr unsigned kShift = 61;
  static constexpr unsigned kLeaseBits = 16;
  static constexpr std::uint64_t kLeaseMask = (1ULL << kLeaseBits) - 1;
  static constexpr std::uint64_t kEpochMax = (1ULL << (kShift - kLeaseBits)) - 1;
  static constexpr std::uint64_t phase(Phase value) noexcept
  {return static_cast<std::uint64_t>(value) << kShift;}
  static Phase phase_of(std::uint64_t gate) noexcept
  {return static_cast<Phase>(gate >> kShift);}
  static std::uint64_t gate_epoch(std::uint64_t gate) noexcept
  {return (gate >> kLeaseBits) & kEpochMax;}
  static std::uint64_t make_gate(Phase state, std::uint64_t epoch,
    std::uint64_t leases = 0) noexcept
  {return phase(state) | (epoch << kLeaseBits) | leases;}
  struct Slot {
    // Free -> Initializing -> Bound -> Released. Released metadata is immutable
    // until reset; only the SAME thread instance/role/kind may reuse its slot.
    std::atomic<std::uint64_t> state{0};
    std::uint64_t tid{}, instance{};
    Role role{Role::Unspecified};
    Binding binding{Binding::Worker};
    std::atomic<std::uint64_t> registrations{0}, entries{0}, exits{0};
    std::atomic<std::uint64_t> allocations{0}, locks{0}, threads{0};
  };
  void fail(Error error) noexcept {errors_.fetch_or(bit(error), std::memory_order_relaxed);}
  bool token_matches(Token token) noexcept;
  bool acquire_lease(Token token) noexcept;
  void release_lease() noexcept {gate_.fetch_sub(1, std::memory_order_release);}
  bool bind(Token token, Role role, Binding binding) noexcept;
  bool unbind() noexcept;
  bool enter(Token token) noexcept;
  void leave(std::size_t slot) noexcept;
  std::array<Slot, kSlots> slots_{};
  // Epoch, phase and registration leases share one CAS linearization point: no
  // close/reset can pass between a registration check and its reservation.
  std::atomic<std::uint64_t> gate_{phase(Phase::Closed)};
  std::atomic<std::uint64_t> owner_{0}, active_{0}, errors_{0}, external_closure_{0};
};

class Registration final
{
public:
  Registration(Measurement & measurement, Token token, Role role,
    Binding binding = Binding::Worker) noexcept;
  ~Registration();
  Registration(const Registration &) = delete;
  Registration & operator=(const Registration &) = delete;
  bool bound() const noexcept {return bound_;}
  bool release() noexcept;
private:
  Measurement * measurement_;
  bool bound_;
};

class Region final
{
public:
  Region(Measurement & measurement, Token token) noexcept;
  ~Region();
  Region(const Region &) = delete;
  Region & operator=(const Region &) = delete;
  bool entered() const noexcept {return entered_;}
private:
  Measurement * measurement_;
  std::size_t slot_;
  bool entered_;
};

class Pause final
{
public:
  Pause() noexcept;
  ~Pause();
  Pause(const Pause &) = delete;
  Pause & operator=(const Pause &) = delete;
};

void observe(Event event) noexcept;
bool prepare_interposer() noexcept;
}  // namespace a2_owned
