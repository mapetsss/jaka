#ifndef MASSAGE_TASK__PRESS_WRENCH_RECORDING_HPP_
#define MASSAGE_TASK__PRESS_WRENCH_RECORDING_HPP_
#include "massage_task/technique_task_dispatcher.hpp"
#include "massage_msgs/host_read_clock.hpp"
#include "rclcpp/rclcpp.hpp"
#include <set>
namespace massage_task
{
// Passive observation taps only. The dispatcher owns the sole trial recorder.
inline std::vector<rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr>
attach_press_wrench_recording(const rclcpp::Node::SharedPtr &node,
  const std::shared_ptr<TechniqueTaskDispatcher> &dispatcher,const PressRecordingConfig &config)
{
  if(config.wrench_topics.size()!=config.wrench_processing.size() ||
      config.wrench_topics.size()!=config.wrench_parents.size())
    throw std::invalid_argument("wrench topic metadata lengths differ");
  std::vector<rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr> taps;
  std::set<std::string> unique;
  for(std::size_t i=0;i<config.wrench_topics.size();++i) {
    const auto source=config.wrench_topics[i],processing=config.wrench_processing[i],parent=config.wrench_parents[i];
    if(source.empty() || !unique.insert(source).second)
      throw std::invalid_argument("recorded wrench sources must be nonempty and unique");
    taps.push_back(node->create_subscription<geometry_msgs::msg::WrenchStamped>(
      source,rclcpp::SensorDataQoS(),[dispatcher,source,processing,parent](
        geometry_msgs::msg::WrenchStamped::ConstSharedPtr message) {
        dispatcher->observe_wrench(source,processing,parent,*message,
          massage_msgs::host_clock::monotonic_ns(),massage_msgs::host_clock::unix_ns());
      }));
  }
  return taps;
}
}
#endif
