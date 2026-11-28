#include "owned_measurement.hpp"

#include <limits>
#include <sys/syscall.h>
#include <unistd.h>

namespace a2_owned
{
static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
  "Owned interposition requires lock-free 64-bit atomics");
namespace
{
struct ThreadState {
  Measurement * measurement{};
  Token token;
  std::size_t slot{kSlots};
  std::uint64_t instance{}, depth{}, pauses{};
};
thread_local ThreadState current;
std::atomic<std::uint64_t> next_instance{1};
constexpr std::uint64_t kFree = 0, kInitializing = 1, kBound = 2, kReleased = 3;
}

bool Measurement::token_matches(Token token) noexcept
{
  if (!token.owner || token.owner != owner_.load(std::memory_order_acquire)) {
    fail(Error::WrongOwner); return false;
  }
  if (!token.epoch || token.epoch != gate_epoch(gate_.load(std::memory_order_acquire))) {
    fail(Error::StaleEpoch); return false;
  }
  return true;
}

Token Measurement::begin(std::uint64_t owner) noexcept
{
  if (!owner) {fail(Error::WrongOwner); return {};}
  auto expected = gate_.load(std::memory_order_acquire);
  const auto previous = gate_epoch(expected);
  if (phase_of(expected) != Phase::Closed || (expected & kLeaseMask) ||
    !gate_.compare_exchange_strong(expected, make_gate(Phase::Resetting, previous),
      std::memory_order_acq_rel))
  {
    fail(Error::ResetInFlight); return {};
  }
  if (previous == kEpochMax) {
    fail(Error::EpochOverflow);
    gate_.store(make_gate(Phase::Closed, previous), std::memory_order_release); return {};
  }
  for (auto & slot : slots_) {
    slot.tid = slot.instance = 0;
    slot.role = Role::Unspecified; slot.binding = Binding::Worker;
    slot.registrations.store(0, std::memory_order_relaxed);
    slot.entries.store(0, std::memory_order_relaxed); slot.exits.store(0, std::memory_order_relaxed);
    slot.allocations.store(0, std::memory_order_relaxed);
    slot.locks.store(0, std::memory_order_relaxed); slot.threads.store(0, std::memory_order_relaxed);
    slot.state.store(kFree, std::memory_order_relaxed);
  }
  active_.store(0, std::memory_order_relaxed);
  // Errors are lifetime-sticky: a late old-epoch attempt cannot be erased by
  // the next begin/reset. A rejected control sample needs a new core object.
  external_closure_.store(0, std::memory_order_relaxed);
  owner_.store(owner, std::memory_order_relaxed);
  gate_.store(make_gate(Phase::Open, previous + 1), std::memory_order_release);
  return {owner, previous + 1};
}

bool Measurement::acquire_lease(Token token) noexcept
{
  auto gate = gate_.load(std::memory_order_acquire);
  for (;;) {
    if (gate_epoch(gate) != token.epoch) {fail(Error::StaleEpoch); return false;}
    if (phase_of(gate) != Phase::Open) {fail(Error::Closing); return false;}
    if ((gate & kLeaseMask) == kLeaseMask) {fail(Error::Capacity); return false;}
    if (gate_.compare_exchange_weak(gate, gate + 1, std::memory_order_acq_rel)) return true;
  }
}

bool Measurement::bind(Token token, Role role, Binding binding) noexcept
{
  if (current.measurement) {fail(Error::NestedRegistration); return false;}
  if (current.pauses) {fail(Error::OuterPause); return false;}
  if (role <= Role::Unspecified || role > Role::Control ||
    (binding != Binding::Worker && binding != Binding::Callback))
  {fail(Error::InvalidRole); return false;}
  if (!token_matches(token) || !acquire_lease(token)) return false;
  // Recheck AFTER reserving a lease, so a stale token racing begin cannot
  // acquire the newly published epoch by observing an earlier validation.
  if (!token_matches(token)) {release_lease(); return false;}
  if (!current.instance) {
    auto instance = next_instance.load(std::memory_order_relaxed);
    for (;;) {
      if (!instance || instance == std::numeric_limits<std::uint64_t>::max()) {
        fail(Error::EpochOverflow); release_lease(); return false;
      }
      if (next_instance.compare_exchange_weak(instance, instance + 1,
          std::memory_order_relaxed))
      {current.instance = instance; break;}
    }
  }
  std::size_t selected = kSlots;
  for (std::size_t i = 0; i < kSlots; ++i) {
    auto & slot = slots_[i];
    auto expected = kReleased;
    if (slot.state.load(std::memory_order_acquire) == kReleased &&
      slot.instance == current.instance && slot.role == role && slot.binding == binding &&
      slot.state.compare_exchange_strong(expected, kBound, std::memory_order_acq_rel))
    {selected = i; break;}
  }
  if (selected == kSlots) {
    for (std::size_t i = 0; i < kSlots; ++i) {
      auto & slot = slots_[i]; auto expected = kFree;
      if (slot.state.compare_exchange_strong(expected, kInitializing, std::memory_order_acq_rel)) {
        slot.tid = static_cast<std::uint64_t>(::syscall(SYS_gettid));
        slot.instance = current.instance; slot.role = role; slot.binding = binding;
        slot.state.store(kBound, std::memory_order_release); selected = i; break;
      }
    }
  }
  if (selected == kSlots) {fail(Error::Capacity); release_lease(); return false;}
  slots_[selected].registrations.fetch_add(1, std::memory_order_relaxed);
  current.measurement = this; current.token = token; current.slot = selected;
  current.depth = 0;
  return true;
}

bool Measurement::unbind() noexcept
{
  if (current.measurement != this) {fail(Error::UnknownWorker); return false;}
  if (current.depth || current.pauses) {fail(Error::LeakedScope); return false;}
  slots_[current.slot].state.store(kReleased, std::memory_order_release);
  current.measurement = nullptr; current.token = {}; current.slot = kSlots;
  release_lease(); return true;
}

bool Measurement::enter(Token token) noexcept
{
  if (current.measurement != this) {fail(Error::UnknownWorker); return false;}
  if (!token_matches(token)) return false;
  if (current.token.owner != token.owner || current.token.epoch != token.epoch) {
    fail(Error::StaleEpoch); return false;
  }
  if (current.pauses) {fail(Error::OuterPause); return false;}
  if (phase_of(gate_.load(std::memory_order_acquire)) != Phase::Open) {
    fail(Error::Closing); return false;
  }
  active_.fetch_add(1, std::memory_order_acq_rel);
  if (phase_of(gate_.load(std::memory_order_acquire)) != Phase::Open) {
    active_.fetch_sub(1, std::memory_order_release); fail(Error::Closing); return false;
  }
  ++current.depth;
  slots_[current.slot].entries.fetch_add(1, std::memory_order_relaxed);
  return true;
}

void Measurement::leave(std::size_t slot) noexcept
{
  if (current.measurement != this || current.slot != slot || !current.depth) {
    fail(Error::LeakedScope); return;
  }
  --current.depth; slots_[slot].exits.fetch_add(1, std::memory_order_relaxed);
  active_.fetch_sub(1, std::memory_order_release);
}

bool Measurement::close(Token token, ExternalClosure closure) noexcept
{
  if (!closure.original_request_identities_closed) {fail(Error::ExternalClosureOpen); return false;}
  if (!token_matches(token)) return false;
  auto gate = gate_.load(std::memory_order_acquire);
  for (;;) {
    if (gate_epoch(gate) != token.epoch) {fail(Error::StaleEpoch); return false;}
    if (phase_of(gate) == Phase::Open) {
      const auto closing = make_gate(Phase::Closing, token.epoch, gate & kLeaseMask);
      if (!gate_.compare_exchange_weak(gate, closing, std::memory_order_acq_rel)) continue;
      gate = closing;
    }
    if (phase_of(gate) != Phase::Closing) {fail(Error::Closing); return false;}
    if ((gate & kLeaseMask) || active_.load(std::memory_order_acquire)) {
      fail(Error::CloseBusy); return false;
    }
    if (gate_.compare_exchange_weak(gate, make_gate(Phase::Sealing, token.epoch),
        std::memory_order_acq_rel))
    {
      // Only the winner may publish this attestation. Publishing after Closed
      // would race begin's reset of the NEXT epoch's attestation.
      external_closure_.store(1, std::memory_order_relaxed);
      gate_.store(make_gate(Phase::Closed, token.epoch), std::memory_order_release);
      return true;
    }
  }
}

Snapshot Measurement::snapshot() noexcept
{
  Snapshot out; auto expected = gate_.load(std::memory_order_acquire);
  const auto epoch = gate_epoch(expected);
  if (phase_of(expected) != Phase::Closed || (expected & kLeaseMask) ||
    !gate_.compare_exchange_strong(expected, make_gate(Phase::Reading, epoch), std::memory_order_acq_rel))
  {
    fail(Error::NotQuiescent); out.errors = errors(); return out;
  }
  out.token = {owner_.load(std::memory_order_acquire), epoch};
  out.quiescent = true;
  out.external_closure_attested = external_closure_.load(std::memory_order_acquire) != 0;
  for (const auto & slot : slots_) {
    if (slot.state.load(std::memory_order_acquire) == kFree) continue;
    auto & row = out.slots[out.used++];
    row.tid = slot.tid; row.thread_instance = slot.instance;
    row.role = slot.role; row.binding = slot.binding;
    row.registrations = slot.registrations.load(std::memory_order_relaxed);
    row.entries = slot.entries.load(std::memory_order_relaxed);
    row.exits = slot.exits.load(std::memory_order_relaxed);
    row.counts = {slot.allocations.load(std::memory_order_relaxed),
      slot.locks.load(std::memory_order_relaxed), slot.threads.load(std::memory_order_relaxed)};
    const auto add = [this](std::uint64_t & total, std::uint64_t value) {
        if (value > std::numeric_limits<std::uint64_t>::max() - total) {
          fail(Error::CounterOverflow);
        } else total += value;
      };
    add(out.counts.allocations, row.counts.allocations);
    add(out.counts.locks, row.counts.locks); add(out.counts.threads, row.counts.threads);
    if (slot.state.load(std::memory_order_relaxed) != kReleased || row.entries != row.exits) {
      fail(Error::LeakedScope);
    }
  }
  out.errors = errors(); out.core_valid = bool(out.token) && out.external_closure_attested && out.errors == 0;
  gate_.store(make_gate(Phase::Closed, epoch), std::memory_order_release);
  return out;
}

Registration::Registration(Measurement & measurement, Token token, Role role, Binding binding) noexcept
: measurement_(&measurement), bound_(measurement.bind(token, role, binding)) {}
Registration::~Registration() {if (bound_) release();}
bool Registration::release() noexcept
{
  if (!bound_) return false;
  if (!measurement_->unbind()) return false;
  bound_ = false; return true;
}
Region::Region(Measurement & measurement, Token token) noexcept
: measurement_(&measurement), slot_(current.slot), entered_(measurement.enter(token)) {}
Region::~Region() {if (entered_) measurement_->leave(slot_);}
Pause::Pause() noexcept {++current.pauses;}
Pause::~Pause() {--current.pauses;}

void observe(Event event) noexcept
{
  if (!current.measurement || !current.depth || current.pauses) return;
  auto & slot = current.measurement->slots_[current.slot];
  std::uint64_t previous = 0;
  switch (event) {
    case Event::Allocation: previous = slot.allocations.fetch_add(1, std::memory_order_relaxed); break;
    case Event::Lock: previous = slot.locks.fetch_add(1, std::memory_order_relaxed); break;
    case Event::Thread: previous = slot.threads.fetch_add(1, std::memory_order_relaxed); break;
  }
  if (previous == std::numeric_limits<std::uint64_t>::max()) {
    current.measurement->fail(Error::CounterOverflow);
  }
}
}  // namespace a2_owned
