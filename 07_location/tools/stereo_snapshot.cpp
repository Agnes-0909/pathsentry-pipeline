// Passive ROS 2 subscriber for commissioning. Save one fresh pair only.
#include <chrono>
#include <fstream>
#include <iostream>
#include <pathsentry/msg/stereo_pair.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using Pair = pathsentry::msg::StereoPair;

int main(int argc, char** argv) try {
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() != 2) throw std::runtime_error("usage: stereo_snapshot output_prefix");
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("stereo_snapshot");
  Pair::ConstSharedPtr frame;
  const auto start = node->now();
  auto sub = node->create_subscription<Pair>("/pathsentry/camera/stereo",
      rclcpp::QoS(1).best_effort().durability_volatile(), [&](Pair::ConstSharedPtr p) {
        const auto stamp = rclcpp::Time(p->source.header.stamp);
        const auto age = (node->now() - stamp).seconds();
        const auto a = p->source.hardware_timestamp, b = p->right_timestamp;
        if (stamp > start && age >= 0 && age < .25 && a && b &&
            (a > b ? a - b : b - a) <= 1000000 &&
            p->left.size() == 640 * 544 && p->right.size() == p->left.size())
          frame = std::move(p);
      });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  auto deadline = std::chrono::steady_clock::now() + 6s;
  while (!frame && rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    exec.spin_once(50ms);
  if (!frame || sub->get_publisher_count() != 1) throw std::runtime_error("no unique fresh pair");
  std::cout << "frame=" << frame->source.frame_number
            << " stamp_ns=" << rclcpp::Time(frame->source.header.stamp).nanoseconds()
            << " age_ms=" << (node->now() - rclcpp::Time(frame->source.header.stamp)).seconds()*1000
            << " left_ns=" << frame->source.hardware_timestamp
            << " right_ns=" << frame->right_timestamp << '\n';
  rclcpp::shutdown();
  auto write = [&](const char* suffix, const auto& pixels) {
    std::ofstream out(args[1] + suffix, std::ios::binary);
    out << "P5\n640 544\n255\n";
    out.write(reinterpret_cast<const char*>(&pixels.front()), pixels.size());
    out.close();
    if (!out) throw std::runtime_error("write snapshot");
  };
  write("-left.pgm", frame->left);
  write("-right.pgm", frame->right);
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
