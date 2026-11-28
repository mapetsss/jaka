#ifndef MASSAGE_JAKA__TOPIC_FEEDBACK_FRESHNESS_HPP_
#define MASSAGE_JAKA__TOPIC_FEEDBACK_FRESHNESS_HPP_
#include <chrono>
#include "sensor_msgs/msg/joint_state.hpp"
#include "massage_msgs/feedback_timing_policy.hpp"
namespace massage_jaka {
inline bool joint_feedback_fresh(const sensor_msgs::msg::JointState &s,
    std::chrono::steady_clock::time_point received,int64_t ros_now,double timeout) {
  if(received==std::chrono::steady_clock::time_point{})return false;
  const auto limit=massage_msgs::FeedbackTimingPolicy::nanoseconds(timeout);
  const auto receipt_age=std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now()-received).count();
  const auto stamp=int64_t(s.header.stamp.sec)*1000000000LL+s.header.stamp.nanosec;
  return stamp>0 && massage_msgs::FeedbackTimingPolicy::accepts(receipt_age,limit) &&
    massage_msgs::FeedbackTimingPolicy::accepts(ros_now-stamp,limit);
}
}
#endif
