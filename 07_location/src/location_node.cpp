#include <rclcpp/rclcpp.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/perception.hpp>
#include <pathsentry/topics.hpp>

namespace ps {
using pathsentry::msg::Location;
using pathsentry::msg::Perception;

class MockLocation : public rclcpp::Node {
 public:
  MockLocation() : Node("location_mock") {
    output_ = create_publisher<Location>(location, latest());
    input_ = create_subscription<Perception>(
        perception, latest(), [this](const Perception &in) {
          Location out;
          out.header.stamp = in.source.header.stamp;
          out.header.frame_id = "odom";
          out.child_frame_id = "base_link";
          out.source_frame = in.source.frame_number;
          out.hardware_timestamp = in.source.hardware_timestamp;
          out.pose.pose.orientation.w = 1.0;
          out.is_mock = true;
          out.valid = false;
          output_->publish(out);
        });
    RCLCPP_INFO(get_logger(), "Mock localization: identity pose, motion inhibited");
  }

 private:
  rclcpp::Publisher<Location>::SharedPtr output_;
  rclcpp::Subscription<Perception>::SharedPtr input_;
};
}  // namespace ps

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ps::MockLocation>());
  rclcpp::shutdown();
}
