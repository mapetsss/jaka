#ifndef MASSAGE_TASK__PRESS_READ_CONTINUITY_HPP_
#define MASSAGE_TASK__PRESS_READ_CONTINUITY_HPP_
#include "massage_motion/compliance_types.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"

namespace massage_task::press_detail
{
enum class ReadContinuity { kFirst, kDuplicate, kContinuous, kGap, kInvalid };
struct ReadInterval
{
  ReadContinuity continuity{ReadContinuity::kInvalid};
  int64_t read_ns{0};
  double seconds{0};
  bool is_new() const
  {
    return continuity==ReadContinuity::kFirst || continuity==ReadContinuity::kContinuous ||
      continuity==ReadContinuity::kGap;
  }
};
// This cursor stores observation identity only. It does not own contact state.
// The selected SDK cannot prove a new sensor sample; this is a host-read proxy.
class PressReadCursor
{
public:
  ReadInterval accept(const massage_motion::ComplianceFeedback &sample, double maximum_gap)
  {
    const auto &b=sample.read_batch;
    if (!b.valid || b.feedback_source!="state_sdk" || sample.feedback_source!="state_sdk" ||
      b.host_id.empty() || b.host_id!=massage_msgs::host_clock::host_id() ||
      b.boot_id.empty() || b.boot_id!=massage_msgs::host_clock::boot_id() ||
      b.reader_instance_id.empty() || !b.batch_id || b.start_monotonic_ns<=0 ||
      b.end_monotonic_ns<b.start_monotonic_ns ||
      b.end_monotonic_ns>sample.used_monotonic_ns || b.session_id!=sample.session_id)
      return {};
    if (batch_ && (instance_!=b.reader_instance_id || session_!=b.session_id ||
      b.batch_id<batch_ || b.start_monotonic_ns<read_ns_)) return {};
    if (batch_ && b.batch_id==batch_)
      return {b.start_monotonic_ns==read_ns_ ? ReadContinuity::kDuplicate : ReadContinuity::kInvalid,
        b.start_monotonic_ns,0};
    if (batch_ && b.start_monotonic_ns<=read_ns_) return {};
    const double seconds=batch_ ? (b.start_monotonic_ns-read_ns_)*1e-9 : 0;
    const auto continuity=!batch_ ? ReadContinuity::kFirst :
      (b.start_monotonic_ns-read_ns_>massage_msgs::FeedbackTimingPolicy::nanoseconds(maximum_gap) ? ReadContinuity::kGap : ReadContinuity::kContinuous);
    instance_=b.reader_instance_id; session_=b.session_id;
    batch_=b.batch_id; read_ns_=b.start_monotonic_ns;
    return {continuity,read_ns_,seconds};
  }
private:
  std::string instance_,session_;
  uint64_t batch_{0};
  int64_t read_ns_{0};
};
inline double read_seconds_since(int64_t since, int64_t read_ns)
{
  return (read_ns-since)*1e-9;
}
}  // namespace massage_task::press_detail
#endif
