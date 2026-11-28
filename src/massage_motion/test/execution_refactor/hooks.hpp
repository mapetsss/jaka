#pragma once
// Test-only observation/input delivery; included by the reversible header overlay.
#include "measurement.hpp"
#include "rclcpp_action/types.hpp"
#include <cstdint>

namespace a1_bench {
void check_thread();
void before_callback();
void poll();
void callback(const char * name);
void record(const char * name, const rclcpp_action::GoalUUID & uuid = {}, int code = 0);
}
