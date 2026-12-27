#pragma once
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include "geometry.hpp"

namespace ps {
inline std::string calibration(const std::string& name) {
  return ament_index_cpp::get_package_share_directory("pathsentry") + "/calibration/" + name +
         ".yaml";
}
// The measured R3 mini profile is shared by two isolated, attended tests.
inline std::string vehicle_profile(rclcpp::Node& node) {
  const bool short_run = node.declare_parameter<bool>("return60", false);
  const bool distance = node.declare_parameter<bool>("distance_trial", false);
  if (!short_run && !distance) return calibration("camera_to_base");
  const std::string ns = node.get_namespace();
  if ((short_run && distance) ||
      (distance ? (ns != "/pathsentry/distance" && ns != "/pathsentry/auto")
                : ns != "/pathsentry/return60"))
    throw std::invalid_argument("test profile requires its own namespace");
  return calibration("return60");
}
inline geometry_msgs::msg::Pose message(Pose p) {
  geometry_msgs::msg::Pose m;
  m.position.x = p.x;
  m.position.y = p.y;
  m.orientation.z = sin(p.yaw / 2);
  m.orientation.w = cos(p.yaw / 2);
  return m;
}
inline Pose planar(const geometry_msgs::msg::Pose& m) {
  return {m.position.x, m.position.y, wrap(2 * std::atan2(m.orientation.z, m.orientation.w))};
}
inline geometry_msgs::msg::Point32 point_msg(const cv::Point3f& p) {
  geometry_msgs::msg::Point32 out;
  out.x = p.x;
  out.y = p.y;
  out.z = p.z;
  return out;
}
}  // namespace ps
