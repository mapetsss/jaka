#include "owned_measurement.hpp"

#include <gtest/gtest.h>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <optional>
#include <pthread.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>

extern "C" int a2_owned_dso_allocate_and_lock(unsigned) noexcept;
namespace
{
using namespace a2_owned;
constexpr std::uint64_t kOwner = 0xa201;
// Pure controls create no transport request. Production integration must supply
// real request-identity evidence; this constant must NOT be reused as that.
constexpr ExternalClosure kPureNoRequests{true};

bool wait_for(std::atomic<unsigned> & value, unsigned expected) noexcept
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (value.load(std::memory_order_acquire) != expected) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::yield();
  }
  return true;
}

Snapshot finish(Measurement & core, Token token)
{
  EXPECT_TRUE(core.close(token, kPureNoRequests));
  auto snapshot = core.snapshot();
  EXPECT_TRUE(snapshot.quiescent);
  EXPECT_FALSE(snapshot.production_callback_coverage_complete);
  return snapshot;
}

void expect_counts(const Snapshot & snapshot, unsigned n)
{
  EXPECT_TRUE(snapshot.core_valid);
  EXPECT_EQ(snapshot.counts.allocations, n);
  EXPECT_EQ(snapshot.counts.locks, n);
  EXPECT_EQ(snapshot.counts.threads, 0U);
}

bool owned_probe(Measurement & core, Token token, unsigned n,
  Role role = Role::Control, Binding binding = Binding::Worker) noexcept
{
  Registration registration(core, token, role, binding);
  if (!registration.bound()) return false;
  Region region(core, token);
  return region.entered() && a2_owned_dso_allocate_and_lock(n) == 0;
}
}  // namespace

TEST(A2OwnedWorker, SeparateDsoMakesRealAllocationsAndPublicLocks)
{
  Measurement core; const auto token = core.begin(kOwner);
  ASSERT_TRUE(bool(token));
  ASSERT_TRUE(owned_probe(core, token, 7));
  const auto snapshot = finish(core, token);
  expect_counts(snapshot, 7);
  ASSERT_EQ(snapshot.used, 1U);
  EXPECT_GT(snapshot.slots[0].tid, 0U);
  EXPECT_GT(snapshot.slots[0].thread_instance, 0U);
  EXPECT_EQ(snapshot.slots[0].role, Role::Control);
  EXPECT_EQ(snapshot.slots[0].entries, snapshot.slots[0].exits);
}

TEST(A2OwnedWorker, CallerOnlyScopeMissesActualWorkerProbeAndCannotPassKnownN)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<bool> completed{false};
  {
    Registration caller(core, token, Role::Caller);
    // Deliberately reproduce caller-only attribution: the real DSO worker
    // has no registered production scope, so its events are unobserved.
    // Thread construction/wait are fixture work, not the known-N payload.
    Region region(core, token);
    Pause fixture;
    std::thread worker([&] {completed.store(a2_owned_dso_allocate_and_lock(7) == 0);});
    worker.join();
  }
  ASSERT_TRUE(completed.load());
  const auto snapshot = finish(core, token);
  EXPECT_EQ(snapshot.counts.allocations, 0U);
  EXPECT_EQ(snapshot.counts.locks, 0U);
  // This is the RED oracle, not a successful all-worker measurement claim.
  EXPECT_NE(snapshot.counts.allocations, 7U);
  EXPECT_NE(snapshot.counts.locks, 7U);
  EXPECT_FALSE(snapshot.production_callback_coverage_complete);
}

TEST(A2OwnedWorker, ExplicitWorkerRegistrationCountsTheSameRealKnownN)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<bool> completed{false};
  std::thread worker([&] {completed.store(owned_probe(core, token, 7));});
  worker.join();
  ASSERT_TRUE(completed.load());
  expect_counts(finish(core, token), 7);
}

TEST(A2OwnedWorker, PublicTrylockCountsOnlyTheRealSuccessfulAcquisition)
{
  Measurement core; const auto token = core.begin(kOwner);
  pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
  ASSERT_EQ(pthread_mutex_lock(&mutex), 0);  // fixture lock, outside Region
  int busy = -1;
  {
    Registration registration(core, token, Role::Caller); Region region(core, token);
    busy = pthread_mutex_trylock(&mutex);
  }
  const int unlocked = pthread_mutex_unlock(&mutex);
  int acquired = -1;
  {
    Registration registration(core, token, Role::Caller); Region region(core, token);
    acquired = pthread_mutex_trylock(&mutex);
    if (!acquired) pthread_mutex_unlock(&mutex);
  }
  EXPECT_EQ(busy, EBUSY); EXPECT_EQ(unlocked, 0); EXPECT_EQ(acquired, 0);
  EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
  const auto snapshot = finish(core, token);
  EXPECT_TRUE(snapshot.core_valid);
  EXPECT_EQ(snapshot.counts.allocations, 0U);
  EXPECT_EQ(snapshot.counts.locks, 1U);
  EXPECT_EQ(snapshot.counts.threads, 0U);
}

TEST(A2OwnedWorker, TwoOwnedWorkersRunConcurrentlyWhileUnownedEventsDoNotPollute)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<unsigned> ready{0}, release{0};
  std::array<std::atomic<bool>, 3> completed{};
  std::array<std::uint64_t, 2> worker_tids{};
  for (auto & flag : completed) flag.store(false, std::memory_order_relaxed);
  auto owned = [&](unsigned index, unsigned n) {
      Registration registration(core, token, Role::Control);
      // Capture the actual OS identity outside Region; join publishes this POD.
      worker_tids[index] = static_cast<std::uint64_t>(syscall(SYS_gettid));
      Region region(core, token);
      bool good = registration.bound() && region.entered();
      {
        Pause fixture; ready.fetch_add(1, std::memory_order_release);
        good = wait_for(release, 1) && good;
      }
      completed[index].store(good && a2_owned_dso_allocate_and_lock(n) == 0);
    };
  std::thread first(owned, 0, 7), second(owned, 1, 11);
  std::thread unrelated([&] {
      ready.fetch_add(1, std::memory_order_release);
      completed[2].store(wait_for(release, 1) && a2_owned_dso_allocate_and_lock(13) == 0);
    });
  const bool rendezvous = wait_for(ready, 3);
  release.store(1, std::memory_order_release);
  first.join(); second.join(); unrelated.join();
  ASSERT_TRUE(rendezvous);
  for (auto & good : completed) ASSERT_TRUE(good.load());
  const auto snapshot = finish(core, token);
  expect_counts(snapshot, 18);
  ASSERT_EQ(snapshot.used, 2U);
  EXPECT_NE(snapshot.slots[0].tid, snapshot.slots[1].tid);
  EXPECT_NE(snapshot.slots[0].thread_instance, snapshot.slots[1].thread_instance);
  EXPECT_EQ(snapshot.slots[0].counts.allocations + snapshot.slots[1].counts.allocations, 18U);
  ASSERT_GT(worker_tids[0], 0U);
  ASSERT_GT(worker_tids[1], 0U);
  ASSERT_NE(worker_tids[0], worker_tids[1]);
  const std::array<unsigned, 2> expected{7, 11};
  for (unsigned worker = 0; worker < worker_tids.size(); ++worker) {
    const SlotSnapshot * matched = nullptr;
    unsigned matches = 0;
    for (unsigned slot = 0; slot < snapshot.used; ++slot) {
      if (snapshot.slots[slot].tid == worker_tids[worker]) {
        matched = &snapshot.slots[slot];
        ++matches;
      }
    }
    ASSERT_EQ(matches, 1U);
    ASSERT_NE(matched, nullptr);
    EXPECT_GT(matched->thread_instance, 0U);
    EXPECT_EQ(matched->role, Role::Control);
    EXPECT_EQ(matched->binding, Binding::Worker);
    EXPECT_EQ(matched->registrations, 1U);
    EXPECT_EQ(matched->entries, 1U);
    EXPECT_EQ(matched->exits, 1U);
    EXPECT_EQ(matched->counts.allocations, expected[worker]);
    EXPECT_EQ(matched->counts.locks, expected[worker]);
    EXPECT_EQ(matched->counts.threads, 0U);
  }
}

TEST(A2OwnedWorker, CallerPauseDoesNotSuppressAnotherOwnedWorker)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<bool> completed{false};
  int paused_probe = -1;
  {
    Registration caller(core, token, Role::Caller);
    Region region(core, token);
    Pause outer; Pause inner;
    paused_probe = a2_owned_dso_allocate_and_lock(5);
    std::thread worker([&] {completed.store(owned_probe(core, token, 7));});
    worker.join();
  }
  ASSERT_EQ(paused_probe, 0); ASSERT_TRUE(completed.load());
  expect_counts(finish(core, token), 7);
}

TEST(A2OwnedWorker, NestedLocalPauseDoesNotSuppressConcurrentOtherScope)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<unsigned> paused{0}, release{0};
  std::array<std::atomic<bool>, 2> completed{};
  for (auto & flag : completed) flag.store(false, std::memory_order_relaxed);
  std::thread first([&] {
      Registration registration(core, token, Role::Control); Region region(core, token);
      bool good = registration.bound() && region.entered();
      {
        Pause outer; Pause inner;
        good = a2_owned_dso_allocate_and_lock(5) == 0 && good;
        paused.store(1, std::memory_order_release);
        good = wait_for(release, 1) && good;
      }
      completed[0].store(good && a2_owned_dso_allocate_and_lock(3) == 0);
    });
  std::thread second([&] {
      const bool good = wait_for(paused, 1) && owned_probe(core, token, 7);
      completed[1].store(good); release.store(1, std::memory_order_release);
    });
  first.join(); second.join();
  ASSERT_TRUE(completed[0].load()); ASSERT_TRUE(completed[1].load());
  expect_counts(finish(core, token), 10);
}

TEST(A2OwnedWorker, ProductionEntryBehindOuterPauseIsRejected)
{
  Measurement core; const auto token = core.begin(kOwner);
  bool entered = true;
  {
    Registration registration(core, token, Role::Caller);
    Pause fixture; Region hidden(core, token); entered = hidden.entered();
  }
  EXPECT_FALSE(entered);
  const auto snapshot = finish(core, token);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_NE(snapshot.errors & bit(Error::OuterPause), 0U);
}

TEST(A2OwnedWorker, TemporaryCallbackBindingDoesNotOwnTheFixtureThreadOutsideCallback)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<bool> completed{false};
  std::thread fixture([&] {
      bool good = a2_owned_dso_allocate_and_lock(13) == 0;
      good = owned_probe(core, token, 3, Role::Feedback, Binding::Callback) && good;
      good = a2_owned_dso_allocate_and_lock(17) == 0 && good;
      good = owned_probe(core, token, 4, Role::Feedback, Binding::Callback) && good;
      completed.store(good);
    });
  fixture.join(); ASSERT_TRUE(completed.load());
  const auto snapshot = finish(core, token); expect_counts(snapshot, 7);
  ASSERT_EQ(snapshot.used, 1U);
  EXPECT_EQ(snapshot.slots[0].binding, Binding::Callback);
  EXPECT_EQ(snapshot.slots[0].registrations, 2U);
  EXPECT_EQ(snapshot.slots[0].entries, 2U);
  EXPECT_EQ(snapshot.slots[0].exits, 2U);
}

TEST(A2OwnedWorker, WrongOwnerStaleEpochAndUnregisteredEntryAreRejected)
{
  Measurement core; const auto token = core.begin(kOwner);
  {
    Registration wrong(core, {token.owner + 1, token.epoch}, Role::Control);
    EXPECT_FALSE(wrong.bound());
    Registration stale(core, {token.owner, token.epoch + 1}, Role::Control);
    EXPECT_FALSE(stale.bound());
    Region unknown(core, token); EXPECT_FALSE(unknown.entered());
  }
  const auto snapshot = finish(core, token);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_NE(snapshot.errors & bit(Error::WrongOwner), 0U);
  EXPECT_NE(snapshot.errors & bit(Error::StaleEpoch), 0U);
  EXPECT_NE(snapshot.errors & bit(Error::UnknownWorker), 0U);
  EXPECT_EQ(snapshot.counts.allocations, 0U);
}

TEST(A2OwnedWorker, ResetDuringScopeDoesNotEraseEventsOrErrors)
{
  Measurement core; const auto token = core.begin(kOwner);
  bool reset = true; int probe = -1;
  {
    Registration registration(core, token, Role::Control); Region region(core, token);
    reset = bool(core.begin(kOwner)); probe = a2_owned_dso_allocate_and_lock(3);
  }
  EXPECT_FALSE(reset); ASSERT_EQ(probe, 0);
  const auto snapshot = finish(core, token);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_NE(snapshot.errors & bit(Error::ResetInFlight), 0U);
  EXPECT_EQ(snapshot.counts.allocations, 3U); EXPECT_EQ(snapshot.counts.locks, 3U);
  const auto next = core.begin(kOwner);
  EXPECT_TRUE(bool(next));
  const auto after_reset = finish(core, next);
  EXPECT_NE(after_reset.errors & bit(Error::ResetInFlight), 0U);
  EXPECT_FALSE(after_reset.core_valid);  // lifetime-sticky, never silently reset
}

TEST(A2OwnedWorker, CloseWaitsForBindingsAndExistingScopesKeepTheirCounts)
{
  Measurement core; const auto token = core.begin(kOwner);
  bool early_closed = true, later_entered = true; int probe = -1;
  {
    Registration registration(core, token, Role::Control); Region region(core, token);
    early_closed = core.close(token, kPureNoRequests);
    Region after_close(core, token); later_entered = after_close.entered();
    probe = a2_owned_dso_allocate_and_lock(5);
  }
  EXPECT_FALSE(early_closed); EXPECT_FALSE(later_entered); ASSERT_EQ(probe, 0);
  const auto snapshot = finish(core, token);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_NE(snapshot.errors & bit(Error::CloseBusy), 0U);
  EXPECT_NE(snapshot.errors & bit(Error::Closing), 0U);
  EXPECT_EQ(snapshot.counts.allocations, 5U); EXPECT_EQ(snapshot.counts.locks, 5U);
}

TEST(A2OwnedWorker, MissingExternalClosureIsNotInferredFromZeroInflight)
{
  Measurement core; const auto token = core.begin(kOwner);
  EXPECT_FALSE(core.close(token));
  const auto snapshot = finish(core, token);
  EXPECT_NE(snapshot.errors & bit(Error::ExternalClosureOpen), 0U);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_TRUE(snapshot.external_closure_attested);  // explicit pure-control precondition only
}

TEST(A2OwnedWorker, LateOldEpochCannotWriteNewEpochOrLoseItsError)
{
  Measurement core; const auto old = core.begin(kOwner);
  ASSERT_TRUE(core.close(old, kPureNoRequests));
  const auto current = core.begin(kOwner);
  ASSERT_GT(current.epoch, old.epoch);
  {
    Registration late(core, old, Role::Control); EXPECT_FALSE(late.bound());
  }
  ASSERT_TRUE(owned_probe(core, current, 2));
  const auto snapshot = finish(core, current);
  EXPECT_NE(snapshot.errors & bit(Error::StaleEpoch), 0U);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_EQ(snapshot.counts.allocations, 2U);
}

TEST(A2OwnedWorker, CapacityOverflowRejectsRatherThanReusingAnUnrelatedSlot)
{
  Measurement core; const auto token = core.begin(kOwner);
  std::atomic<unsigned> attempts{0}, release{0}, accepted{0}, successful_probes{0};
  std::array<std::thread, kSlots + 1> workers;
  for (auto & worker : workers) {
    worker = std::thread([&] {
        Registration registration(core, token, Role::Control);
        attempts.fetch_add(1, std::memory_order_release);
        if (!registration.bound()) return;
        accepted.fetch_add(1, std::memory_order_relaxed);
        Region region(core, token); bool good = region.entered();
        {Pause fixture; good = wait_for(release, 1) && good;}
        if (good && a2_owned_dso_allocate_and_lock(1) == 0) successful_probes.fetch_add(1);
      });
  }
  const bool rendezvous = wait_for(attempts, kSlots + 1);
  release.store(1, std::memory_order_release);
  for (auto & worker : workers) worker.join();
  ASSERT_TRUE(rendezvous); EXPECT_EQ(accepted.load(), kSlots);
  EXPECT_EQ(successful_probes.load(), kSlots);
  const auto snapshot = finish(core, token);
  EXPECT_NE(snapshot.errors & bit(Error::Capacity), 0U);
  EXPECT_FALSE(snapshot.core_valid);
  EXPECT_EQ(snapshot.counts.allocations, kSlots); EXPECT_EQ(snapshot.counts.locks, kSlots);
}

TEST(A2OwnedWorker, LeakedScopeAndUnquiescedSnapshotAreRejected)
{
  Measurement core; const auto token = core.begin(kOwner);
  Registration registration(core, token, Role::Control);
  std::optional<Region> held; held.emplace(core, token);
  const bool entered = held->entered();
  const bool released_early = registration.release();
  const auto premature = core.snapshot();
  const int probe = a2_owned_dso_allocate_and_lock(2);
  held.reset();
  const bool released = registration.release();
  EXPECT_TRUE(entered); EXPECT_FALSE(released_early); EXPECT_FALSE(premature.quiescent);
  ASSERT_EQ(probe, 0); EXPECT_TRUE(released);
  const auto snapshot = finish(core, token);
  EXPECT_NE(snapshot.errors & bit(Error::LeakedScope), 0U);
  EXPECT_NE(snapshot.errors & bit(Error::NotQuiescent), 0U);
  EXPECT_EQ(snapshot.counts.allocations, 2U);
}

namespace
{
struct ThreadProbe {Measurement * core; Token token; std::atomic<bool> completed{false};};
void * pthread_probe(void * pointer) noexcept
{
  auto & input = *static_cast<ThreadProbe *>(pointer);
  input.completed.store(owned_probe(*input.core, input.token, 3)); return nullptr;
}
}
TEST(A2OwnedWorker, RealSuccessfulPthreadCreateIsCountedAtTheParentOnly)
{
  Measurement core; const auto token = core.begin(kOwner);
  ThreadProbe input{&core, token}; pthread_t worker{};
  int created = -1, joined = -1;
  {
    Registration caller(core, token, Role::Caller); Region region(core, token);
    created = pthread_create(&worker, nullptr, pthread_probe, &input);
    if (!created) {Pause fixture; joined = pthread_join(worker, nullptr);}
  }
  ASSERT_EQ(created, 0); ASSERT_EQ(joined, 0); ASSERT_TRUE(input.completed.load());
  const auto snapshot = finish(core, token);
  EXPECT_TRUE(snapshot.core_valid); EXPECT_EQ(snapshot.counts.threads, 1U);
  bool child_seen = false;
  for (std::size_t i = 0; i < snapshot.used; ++i) {
    const auto & row = snapshot.slots[i];
    if (row.role == Role::Control) {
      child_seen = true; EXPECT_EQ(row.counts.allocations, 3U);
      EXPECT_EQ(row.counts.locks, 3U); EXPECT_EQ(row.counts.threads, 0U);
    }
  }
  EXPECT_TRUE(child_seen);
  // libc thread setup allocations are retained, never guessed/subtracted.
  EXPECT_GE(snapshot.counts.allocations, 3U);
}

TEST(A2OwnedWorker, AdmissionCloseAndResetRaceCannotWriteOldCountsIntoNewEpoch)
{
  // Finite concurrency control, not performance samples or resampling.
  for (unsigned attempt = 0; attempt < 8; ++attempt) {
    SCOPED_TRACE(attempt);
    Measurement core; const auto first = core.begin(kOwner);
    std::atomic<unsigned> release{0}; std::atomic<bool> entered{false}, completed{false};
    std::thread worker([&] {
        if (!wait_for(release, 1)) return;
        Registration registration(core, first, Role::Control);
        if (!registration.bound()) {completed.store(true); return;}
        Region region(core, first); entered.store(region.entered());
        if (region.entered()) completed.store(a2_owned_dso_allocate_and_lock(1) == 0);
        else completed.store(true);
      });
    release.store(1, std::memory_order_release);
    const bool first_closed = core.close(first, kPureNoRequests);
    Token final = first;
    if (first_closed) final = core.begin(kOwner);
    worker.join(); ASSERT_TRUE(completed.load()); ASSERT_TRUE(bool(final));
    const auto snapshot = finish(core, final);
    EXPECT_EQ(snapshot.counts.allocations, first_closed ? 0U : unsigned(entered.load()));
    EXPECT_EQ(snapshot.counts.locks, snapshot.counts.allocations);
    for (std::size_t i = 0; i < snapshot.used; ++i) {
      EXPECT_EQ(snapshot.slots[i].entries, snapshot.slots[i].exits);
    }
  }
}

int main(int argc, char ** argv)
{
  if (!a2_owned::prepare_interposer()) return 2;
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
