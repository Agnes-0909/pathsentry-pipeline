#pragma once

#include <rclcpp/qos.hpp>

namespace ps {
inline constexpr auto camera = "camera/frame";
inline constexpr auto perception = "perception/result";
inline constexpr auto location = "location/state";
inline constexpr auto request = "control/request";
inline constexpr auto trial_command = "planning/trial_command";
inline constexpr auto status = "control/status";
inline constexpr auto velocity = "control/velocity";
inline constexpr auto arm = "control/arm";
inline constexpr auto stop = "control/stop";

inline rclcpp::QoS latest() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
}
}  // namespace ps
