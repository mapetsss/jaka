#pragma once
#include <atomic>

namespace jaka_driver
{
enum class CleanupResponsibility {NotRequested, PossiblyEnabled, ExitConfirmed};

// Value-owned cleanup debt only: no commands, allocation or destructor cleanup.
// Server mutations and resolved() use its existing session mutex. EDG alone
// has existing concurrent guard readers outside that mutex, hence its atomic.
class ServoCleanupContext
{
public:
  void mark_servo_requested() noexcept {servo_ = CleanupResponsibility::PossiblyEnabled;}
  void mark_edg_requested() noexcept {edg_.store(CleanupResponsibility::PossiblyEnabled);}
  void confirm_servo_exit() noexcept {servo_ = CleanupResponsibility::ExitConfirmed;}
  void confirm_edg_exit() noexcept {edg_.store(CleanupResponsibility::ExitConfirmed);}
  bool edg_pending() const noexcept {return edg_.load() == CleanupResponsibility::PossiblyEnabled;}
  bool resolved() const noexcept
  {return servo_ != CleanupResponsibility::PossiblyEnabled && !edg_pending();}
private:
  static_assert(std::atomic<CleanupResponsibility>::is_always_lock_free,
    "EDG guard must not introduce a hidden lock");
  CleanupResponsibility servo_{CleanupResponsibility::NotRequested};
  std::atomic<CleanupResponsibility> edg_{CleanupResponsibility::NotRequested};
};
} // namespace jaka_driver
