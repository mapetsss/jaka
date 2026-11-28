#ifndef JAKA_DRIVER__FEEDBACK_DISPATCHER_HPP_
#define JAKA_DRIVER__FEEDBACK_DISPATCHER_HPP_
#include "jaka_driver/feedback_snapshot.hpp"
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
namespace jaka_driver {
struct FeedbackEnvelope {
  FeedbackSnapshot snapshot;
  int64_t cycle_ns{0}, locked_ns{0}, collected_ns{0};
  int64_t safety_handoff_ns{0}, observation_wait_ns{0}, observation_locked_ns{0};
  uint64_t sequence{0};
  bool safety_only{false};
  std::string observation_skip_reason;
  struct Trace {
    std::mutex mutex;
    std::array<std::pair<int64_t,int64_t>,7> publications{};
  };
  std::shared_ptr<Trace> trace{std::make_shared<Trace>()};
};
// Three workers: state, force, and diagnostic/transaction ingestion. State has
// separate bounded latest slots for safety and observations; safety goes first.
// Workers never acquire the SDK lock. Overwrites and worker failures are visible.
class FeedbackDispatcher final {
public:
  using Work=std::function<void(const FeedbackEnvelope &, uint64_t)>;
  explicit FeedbackDispatcher(std::array<Work,3> work);
  ~FeedbackDispatcher();
  void submit(std::shared_ptr<const FeedbackEnvelope> sample);
  void submit_safety(std::shared_ptr<const FeedbackEnvelope> sample);
  bool healthy() const {return !failed_.load();}
  std::array<uint64_t,3> overwrites() const {return {overwritten_[0].load(),overwritten_[1].load(),overwritten_[2].load()};}
private:
  struct Lane {
    std::mutex mutex;
    std::condition_variable changed;
    std::shared_ptr<const FeedbackEnvelope> latest;
    std::shared_ptr<const FeedbackEnvelope> safety_latest;
    uint64_t overwritten{0};
    bool closing{false};
    std::thread worker;
  };
  std::array<Lane,3> lanes_;
  std::atomic_bool failed_{false};
  std::array<std::atomic<uint64_t>,3> overwritten_{};
};
}
#endif
