#include "massage_motion/wrench_subscriber.hpp"
#include "massage_motion/wrench_sample_validation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace massage_motion
{

namespace
{

WrenchVector wrench_values(const geometry_msgs::msg::Wrench & wrench)
{
    return {
        wrench.force.x,
        wrench.force.y,
        wrench.force.z,
        wrench.torque.x,
        wrench.torque.y,
        wrench.torque.z};
}

}  // namespace

WrenchSubscriber::WrenchSubscriber(
    rclcpp::Node::SharedPtr node,
    WrenchSubscriberConfig config,
    const rclcpp::QoS & qos)
    : config_(std::move(config))
{
    if (!node)
    {
        throw std::invalid_argument("六维力订阅器节点不能为空");
    }
    if (config_.topic_name.empty())
    {
        throw std::invalid_argument("六维力话题名称不能为空");
    }
    if (!std::isfinite(config_.stale_timeout) ||
        config_.stale_timeout <= 0.0)
    {
        throw std::invalid_argument("六维力反馈超时时间必须是有限正数");
    }

    clock_ = node->get_clock();
    rclcpp::SubscriptionOptions options;options.callback_group=config_.callback_group;
    subscription_ =
        node->create_subscription<geometry_msgs::msg::WrenchStamped>(
        config_.topic_name,
        qos,
        [this](geometry_msgs::msg::WrenchStamped::SharedPtr message,const rclcpp::MessageInfo &info)
        {
            if(config_.source_allowed && !config_.source_allowed(info)) {
                std::lock_guard<std::mutex> lock(mutex_);received_=false;++rejected_samples_;last_rejection_="source not confirmed";return;
            }
            handle_message(std::move(message));
        },options);
}

WrenchSubscriptionState WrenchSubscriber::latest() const
{
    WrenchSubscriptionState result;
    std::lock_guard<std::mutex> lock(mutex_);
    result.received = received_;
    result.accepted_samples = accepted_samples_;
    result.rejected_samples = rejected_samples_;
    result.last_rejection = last_rejection_;
    if (!received_)
    {
        result.age = std::numeric_limits<double>::infinity();
        return result;
    }

    result.sample = latest_sample_;
    result.age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - latest_receive_time_).count();
    result.source_age = (clock_->now().nanoseconds() - latest_sample_.stamp_nanoseconds) * 1e-9;
    result.stale = result.age > config_.stale_timeout;
    if (config_.check_source_age)
        result.stale = result.stale || result.source_age < 0.0 || result.source_age > config_.stale_timeout;
    return result;
}

const WrenchSubscriberConfig & WrenchSubscriber::config() const
{
    return config_;
}

void WrenchSubscriber::handle_message(
    const geometry_msgs::msg::WrenchStamped::SharedPtr message)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto reject = [this](const std::string & error) {
        ++rejected_samples_;
        last_rejection_ = error;
    };
    if (!message) return reject("wrench message is null");
    if (message->header.frame_id.empty()) return reject("frame_id must not be empty");
    if (!config_.expected_frame_id.empty() && message->header.frame_id != config_.expected_frame_id)
        return reject("frame_id=" + message->header.frame_id + " required=" + config_.expected_frame_id);
    const auto values = wrench_values(message->wrench);
    if (auto error = detail::check_wrench_values(values, "raw_wrench"); !error.empty()) return reject(error);
    if (auto error = detail::check_source_stamp(message->header.stamp); !error.empty()) return reject(error);
    const auto stamp = static_cast<std::int64_t>(message->header.stamp.sec) * 1000000000LL + message->header.stamp.nanosec;
    if (config_.require_increasing_source_stamp && received_ && stamp <= latest_sample_.stamp_nanoseconds)
        return reject("source_stamp=" + std::to_string(stamp) + " ns required > " +
            std::to_string(latest_sample_.stamp_nanoseconds) + " ns");
    if (config_.check_source_age) {
        const double age = (clock_->now().nanoseconds() - stamp) * 1e-9;
        if (age < 0.0 || age > config_.stale_timeout)
            return reject("source_age=" + detail::number(age) + " s required [0," +
                detail::number(config_.stale_timeout) + "] s");
    }
    latest_sample_ = {stamp, message->header.frame_id, values};
    latest_receive_time_ = std::chrono::steady_clock::now();
    ++accepted_samples_;
    received_ = true;
}

}  // namespace massage_motion
