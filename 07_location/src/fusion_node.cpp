#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/visual.hpp>
#include <pathsentry/topics.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "ps/odometry.hpp"
#include "ps/ros_util.hpp"

namespace ps {
using namespace pathsentry::msg;
using Odom = nav_msgs::msg::Odometry;
using Path = nav_msgs::msg::Path;
using Tf = tf2_msgs::msg::TFMessage;
using Twist = geometry_msgs::msg::TwistStamped;
class Localization : public rclcpp::Node {
  Vehicle vehicle{calibration("camera_to_base")};
  Wheels wheel;
  Fusion fused{vehicle.radius};
  Pose visual_pose;
  double last = 0;
  uint64_t previous_frame = 0;
  bool continuous = true;
  Path path;
  rclcpp::Subscription<Twist>::SharedPtr speeds;
  rclcpp::Subscription<Visual>::SharedPtr visuals;
  rclcpp::Publisher<Location>::SharedPtr locations;
  rclcpp::Publisher<Odom>::SharedPtr visual_pub, wheel_pub, odom_pub;
  rclcpp::Publisher<Path>::SharedPtr paths;
  rclcpp::Publisher<Tf>::SharedPtr tf;

  Odom odometry(std_msgs::msg::Header h, Pose p, Speed u) {
    Odom m;
    m.header = h;
    m.header.frame_id = "odom";
    m.child_frame_id = "base_link";
    m.pose.pose = message(p);
    m.twist.twist.linear.x = u.v;
    m.twist.twist.angular.z = u.w;
    return m;
  }
  void on_visual(const Visual& v) {
    double t = rclcpp::Time(v.source.header.stamp).seconds();
    if (t <= last) return;
    double dt = t - last;
    bool consecutive = last > 0 && v.previous_frame == previous_frame && dt <= 0.35;
    std::optional<Pose> vision;
    if (v.tracking && consecutive) {
      auto p = planar(v.delta);
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw) &&
          hypot(p.x, p.y) < dt + 0.03 && std::abs(p.yaw) < 2 * dt + 0.02) {
        vision = p;
        visual_pose = compose(visual_pose, p);
        visual_pub->publish(odometry(v.source.header, visual_pose, {p.x / dt, p.yaw / dt}));
      }
    }
    auto delta = wheel.between(last, t);
    auto before = fused.consistency.fault();
    bool valid = fused.update(dt, delta, vision, v.reprojection_px, wheel.stationary(t));
    auto fault = fused.consistency.fault();
    if (fault != before)
      RCLCPP_WARN(get_logger(), "Wheel input excluded until restart: %s. Visual preview only.",
                  fault == WheelConsistency::zero_conflict ? "zero wheel speed during visual motion"
                                                         : "inconsistent Ackermann curvature");
    if (fault != WheelConsistency::none) {
      delta.reset();
      continuous = false;
    }
    if (last > 0 && !valid) continuous = false;
    last = t;
    previous_frame = v.source.frame_number;
    auto m = odometry(v.source.header, fused.pose, fused.speed);
    int index[] = {0, 1, 5};
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        m.pose.covariance[6 * index[i] + index[j]] = fused.covariance(i, j);
    for (int i : {2, 3, 4}) m.pose.covariance[7 * i] = 1.e6;
    Location state;
    state.header = m.header;
    state.source_frame = previous_frame;
    state.hardware_timestamp = v.source.hardware_timestamp;
    state.child_frame_id = m.child_frame_id;
    state.pose = m.pose;
    state.is_mock = vehicle.mock;
    state.tracking = vision.has_value();
    state.wheel_available = delta.has_value();
    state.vision_rejected = fused.rejected;
    state.valid = !vehicle.mock && valid && continuous && vision && delta && !fused.rejected;
    locations->publish(state);
    if (!valid) return;
    odom_pub->publish(m);
    geometry_msgs::msg::TransformStamped transform;
    transform.header = m.header;
    transform.child_frame_id = m.child_frame_id;
    transform.transform.translation.x = fused.pose.x;
    transform.transform.translation.y = fused.pose.y;
    transform.transform.rotation = m.pose.pose.orientation;
    Tf msg;
    msg.transforms.push_back(transform);
    tf->publish(msg);
    geometry_msgs::msg::PoseStamped point;
    point.header = m.header;
    point.pose = m.pose.pose;
    path.header = m.header;
    path.poses.push_back(point);
    if (path.poses.size() > 900) path.poses.erase(path.poses.begin(), path.poses.begin() + 150);
    if (path.poses.size() % 5 == 0) paths->publish(path);
  }

 public:
  Localization() : Node("fusion") {
    locations = create_publisher<Location>(location, latest());
    wheel_pub = create_publisher<Odom>("location/wheel_odom", latest());
    visual_pub = create_publisher<Odom>("location/visual_odom", latest());
    odom_pub = create_publisher<Odom>("location/odom", latest());
    paths = create_publisher<Path>("location/path", 1);
    tf = create_publisher<Tf>("/tf", 10);
    speeds = create_subscription<Twist>(velocity, latest(), [this](const Twist& v) {
      if (v.header.frame_id != "base_link") return;
      Speed u{v.twist.linear.x * vehicle.linear_scale, v.twist.angular.z * vehicle.yaw_scale};
      if (wheel.push(rclcpp::Time(v.header.stamp).seconds(), u))
        wheel_pub->publish(odometry(v.header, wheel.pose(), u));
    });
    visuals = create_subscription<Visual>("location/visual", latest(),
                                          [this](const Visual& v) { on_visual(v); });
  }
};
}  // namespace ps
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ps::Localization>());
  rclcpp::shutdown();
}
