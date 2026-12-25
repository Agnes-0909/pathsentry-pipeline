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
