// Read-only, no camera images, serial access or command publishers.
// Use steady time for durations and the ROS clock for source age.
#include <algorithm>
#include <chrono>
#include <charconv>
#include <cmath>
#include <fstream>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <iostream>
#include <map>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <pathsentry/msg/perception.hpp>
#include <pathsentry/msg/visual.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <string_view>
#include <vector>

namespace {
using namespace pathsentry::msg;
using Twist = geometry_msgs::msg::TwistStamped;
using Status = std_msgs::msg::String;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
struct Trace {
  std::map<std::string, std::vector<double>> ms;
  std::map<std::string, int> reasons;
  std::map<int64_t, int64_t> frame, location, depth;
  std::vector<std::pair<int64_t, int64_t>> samples;
  int64_t last_stamp = 0;
  Clock::time_point last_received;
  int moving = 0, late = 0, tracking = 0, paired = 0;
  void record(const std::string& stage, int64_t stamp, int64_t received) {
    ms[stage].push_back((received - stamp) * 1.e-6);
    if (stage == "camera") frame[stamp] = received;
    if (stage == "pose") location[stamp] = received;
    if (stage == "cloud") depth[stamp] = received;
  }
  void preview(const Twist& msg, int64_t received, Clock::time_point at) {
    if (msg.twist.linear.x <= 0) return;
    const int64_t stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    samples.emplace_back(stamp, received);
    ++moving;
    record("moving_preview", stamp, received);
    if (last_stamp) {
      ms["output_gap"].push_back(std::chrono::duration<double, std::milli>(at - last_received).count());
      ms["capture_gap"].push_back((stamp - last_stamp) * 1.e-6);
      // Age of the previous source just before the next nonzero preview.
      ms["previous_age"].push_back((received - last_stamp) * 1.e-6);
      if (received - last_stamp > 350000000) ++late;
    }
    last_stamp = stamp;
    last_received = at;
  }
  // Export only uninterrupted preview runs. A stop invalidates a timing
  // trace for continuous-drive replay. No image or pose is written.
  bool save(const char* path) const {
    if (samples.size() < 2 || reasons.size() != 1 ||
        (reasons.count("mock_preview") + reasons.count("preview")) != 1 || late)
      return false;
    std::ofstream out(path);
    out << "capture_ns,arrival_ns\n";
    const auto origin = samples.front().first;
    for (auto [source, arrival] : samples)
      out << source - origin << ',' << arrival - origin << '\n';
    out.close();
    return bool(out);
  }
  void report(int duration) {
    for (const auto& [stamp, t] : depth) {
      if (frame.count(stamp)) ms["camera_to_cloud"].push_back((t - frame.at(stamp)) * 1.e-6);
      if (location.count(stamp)) ms["cloud_minus_pose"].push_back((t - location.at(stamp)) * 1.e-6);
    }
    std::cout << "seconds=" << duration << " moving=" << moving << " late_intervals=" << late
              << " tracking=" << tracking << " paired=" << paired << '\n';
    for (const auto& [name, n] : reasons) std::cout << name << '=' << n << ' ';
    std::cout << "\nstage,count,p50_ms,p95_ms,p99_ms,max_ms\n";
    for (auto& [name, v] : ms) {
      std::sort(v.begin(), v.end());
      auto percentile = [&](double fraction) {
        return v.at(size_t(std::ceil(fraction * v.size())) - 1);
      };
      std::cout << name << ',' << v.size() << ',' << percentile(.50) << ',' << percentile(.95)
                << ',' << percentile(.99) << ',' << v.back() << '\n';
    }
  }
};
}  // namespace

int main(int argc, char** argv) {
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() < 2 || args.size() > 3) {
    std::cerr << "usage: preview_timing SECONDS [continuous_timing.csv]\n";
    return 1;
  }
  int seconds = 0;
  const std::string_view arg(args[1]);
  const auto parsed = std::from_chars(arg.begin(), arg.end(), seconds);
  if (parsed.ec != std::errc{} || parsed.ptr != arg.end() || seconds < 1 || seconds > 600) return 1;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("preview_timing", "/pathsentry");
  Trace trace;
  const auto qos = rclcpp::QoS(32).best_effort();
  auto start = Clock::time_point::max();
  auto deadline = Clock::now() + 25s;
  auto record = [&](const char* stage, const std_msgs::msg::Header& h) {
    if (Clock::now() >= start)
      trace.record(stage, rclcpp::Time(h.stamp).nanoseconds(), node->now().nanoseconds());
  };
  auto cam = node->create_subscription<CameraFrame>("camera/frame", qos,
      [&](const CameraFrame& m) { record("camera", m.header); });
  auto infer = node->create_subscription<Perception>("perception/result", qos,
      [&](const Perception& m) { record("h2", m.source.header); });
  auto visual = node->create_subscription<Visual>("location/visual", qos,
      [&](const Visual& m) { record("visual", m.source.header); });
  auto state = node->create_subscription<Location>("location/state", qos, [&](const Location& m) {
    if (Clock::now() < start) return;
    record("pose", m.header);
    trace.tracking += m.tracking;
    trace.paired += m.wheel_available;
  });
  auto cloud = node->create_subscription<Obstacles>("perception/obstacles", qos,
      [&](const Obstacles& m) { record("cloud", m.header); });
  auto twist = node->create_subscription<Twist>("planning/preview", qos, [&](const Twist& m) {
    auto t = Clock::now();
    if (t >= start) trace.preview(m, node->now().nanoseconds(), t);
  });
  auto status = node->create_subscription<Status>("planning/status", qos, [&](const Status& m) {
    if (start == Clock::time_point::max()) {
      start = Clock::now() + 3s;
      deadline = start + std::chrono::seconds(seconds);
    }
    if (Clock::now() >= start) ++trace.reasons[m.data];
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && Clock::now() < deadline) executor.spin_once(10ms);
  trace.report(seconds);
  bool complete = rclcpp::ok() && Clock::now() >= deadline && !trace.reasons.empty() &&
                  !trace.location.empty() && trace.ms.count("visual") && trace.ms.count("h2") &&
                  !trace.depth.empty() && !trace.frame.empty();
  rclcpp::shutdown();
  if (!complete) return 2;
  if (args.size() == 3 && !trace.save(args[2].c_str())) {
    std::cerr << "Cannot export an uninterrupted preview trace\n";
    return 3;
  }
  return 0;
}
