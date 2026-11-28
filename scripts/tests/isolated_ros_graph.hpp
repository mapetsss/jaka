#ifndef JAKA_TESTS__ISOLATED_ROS_GRAPH_HPP_
#define JAKA_TESTS__ISOLATED_ROS_GRAPH_HPP_
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>
namespace jaka::test {
// Fail before sending a command if discovery includes any unexpected identity.
inline void require_graph(const rclcpp::Node::SharedPtr &node,
  const std::set<std::string> &allowed,
  const std::vector<std::pair<std::string,std::string>> &services,
  const std::vector<std::pair<std::string,std::string>> &topics = {})
{
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
  for (;;) {
    bool missing=false;std::set<std::string> seen;
    const auto peers=node->get_node_graph_interface()->get_node_names_and_namespaces();
    for(const auto &peer:peers)
      if(peer.second!="/" || !allowed.count(peer.first) || !seen.insert(peer.first).second)
        throw std::runtime_error("foreign or duplicate isolated ROS peer");
    for(const auto &endpoint:services) {
      std::vector<std::string> owners;
      for(const auto &peer:peers)
        if(node->get_service_names_and_types_by_node(peer.first,peer.second).count(endpoint.first))owners.push_back(peer.first);
      if(owners.empty())missing=true;
      else if(owners!=std::vector<std::string>{endpoint.second})throw std::runtime_error("foreign or duplicate service owner: "+endpoint.first);
    }
    for(const auto &topic:topics) {
      const auto pubs=node->get_publishers_info_by_topic(topic.first);
      if(pubs.empty())missing=true;
      else if(pubs.size()!=1)
        throw std::runtime_error("duplicate feedback source: "+topic.first);
      else if(pubs.front().node_name().empty() || pubs.front().node_name()=="_NODE_NAME_UNKNOWN_" ||
        pubs.front().node_namespace().empty() || pubs.front().node_namespace()=="_NODE_NAMESPACE_UNKNOWN_")missing=true;
      else if(pubs.front().node_name()!=topic.second || pubs.front().node_namespace()!="/")
        throw std::runtime_error("foreign feedback source: "+topic.first);
    }
    if(!missing)return;
    if(std::chrono::steady_clock::now()>=deadline)throw std::runtime_error("isolated endpoint identity unresolved");
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}
}
#endif
