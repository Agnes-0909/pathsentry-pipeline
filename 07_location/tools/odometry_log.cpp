// Read-only ROS 2 telemetry for hand-pushed tests. No serial access or command publishers.
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/visual.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {
using Velocity = geometry_msgs::msg::TwistStamped;
using Odom = nav_msgs::msg::Odometry;
using Location = pathsentry::msg::Location;
using Visual = pathsentry::msg::Visual;
using Header = std_msgs::msg::Header;

void pose(const char* name, const Header& header, const geometry_msgs::msg::Pose& p) {
  std::cout << name << ',' << rclcpp::Time(header.stamp).nanoseconds() << ','
            << p.position.x << ',' << p.position.y << ','
            << 2 * std::atan2(p.orientation.z, p.orientation.w);
}
void odom(const char* name, const Odom& m) {
  if (m.header.frame_id != "odom" || m.child_frame_id != "base_link") return;
  pose(name, m.header, m.pose.pose);
  std::cout << ',' << m.twist.twist.linear.x << ',' << m.twist.twist.angular.z << ",,,,,,,\n";
}
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("odometry_log");
  const auto qos = rclcpp::QoS(64).best_effort();
  std::cout << std::setprecision(12)
            << "source,stamp_ns,x_m,y_m,yaw_rad,v_mps,w_radps,frame,previous,tracking,"
               "wheel_available,vision_rejected,inliers,skew_ns\n";
  auto speed = node->create_subscription<Velocity>("/c10b/velocity", qos, [](const Velocity& m) {
    if (m.header.frame_id != "base_link") return;
    std::cout << "speed," << rclcpp::Time(m.header.stamp).nanoseconds() << ",,,,"
              << m.twist.linear.x << ',' << m.twist.angular.z << ",,,,,,,\n";
  });
  auto wheels = node->create_subscription<Odom>("/pathsentry/location/wheel_odom", qos,
      [](const Odom& m) { odom("wheel", m); });
  auto visual = node->create_subscription<Odom>("/pathsentry/location/visual_odom", qos,
      [](const Odom& m) { odom("visual", m); });
  auto motion = node->create_subscription<Visual>("/pathsentry/location/visual", qos,
      [](const Visual& m) {
        pose("delta", m.source.header, m.delta);
        std::cout << ",,," << m.source.frame_number << ',' << m.previous_frame << ','
                  << m.tracking << ",,," << m.inliers << ',' << m.skew_ns << '\n';
      });
  auto fused = node->create_subscription<Location>("/pathsentry/location/state", qos,
      [](const Location& m) {
        pose("fusion", m.header, m.pose.pose);
        std::cout << ",,," << m.source_frame << ",," << m.tracking << ',' << m.wheel_available
                  << ',' << m.vision_rejected << ",,\n";
      });
  auto flush = node->create_wall_timer(std::chrono::milliseconds(250), [] { std::cout.flush(); });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return std::cout.flush() ? 0 : 1;
}
