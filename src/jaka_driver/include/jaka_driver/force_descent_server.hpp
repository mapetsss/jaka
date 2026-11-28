#ifndef JAKA_DRIVER__FORCE_DESCENT_SERVER_HPP_
#define JAKA_DRIVER__FORCE_DESCENT_SERVER_HPP_
#include <atomic>
#include <thread>
#include "jaka_driver/control_ownership.hpp"
#include "jaka_driver/JAKAZuRobot.h"
#include "jaka_driver/native_force_control_server.hpp"
#include <mutex>
#include "massage_msgs/action/descend_to_force.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
namespace jaka_driver
{
struct ForceDescentResources
{
  rclcpp::Node::SharedPtr node;
  JAKAZuRobot &robot;
  std::atomic<bool> &sdk_logged_in;
  std::atomic<ControlOwner> &control_owner;
  std::mutex &session_mutex;
  std::shared_ptr<NativeForceControlServer> native_force_server;
};
class ForceDescentServer
{
public:
  using Action=massage_msgs::action::DescendToForce;
  using Handle=rclcpp_action::ServerGoalHandle<Action>;
  explicit ForceDescentServer(ForceDescentResources);
  ~ForceDescentServer();
  int request_stop();
private:
  void execute(std::shared_ptr<Handle>);
  ForceDescentResources context_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::atomic<bool> active_{false},cancel_{false},closing_{false},blocked_{false};
  std::thread worker_;
  std::mutex recovery_mutex_; // serializes recovery and admission generations
};
}
#endif
