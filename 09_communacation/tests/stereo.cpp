// All hardware modes are passive with respect to C10B. Never start control_node.
#include "ps/stereo.hpp"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <iostream>
#include <map>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/imgproc.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <pathsentry/msg/perception.hpp>
#include <pathsentry/msg/stereo_pair.hpp>
#include <pathsentry/msg/visual.hpp>
#include <pathsentry/topics.hpp>
#include <set>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "process.hpp"
#include "ps/ros_util.hpp"

namespace {
using namespace pathsentry::msg;
using Twist = geometry_msgs::msg::TwistStamped;
using Path = nav_msgs::msg::Path;
using Status = std_msgs::msg::String;
using Tf = tf2_msgs::msg::TFMessage;
StereoPair texture() {
  // Paint matching features on a virtual, fronto-parallel plane, using the
  // raw sensor locations of rectified pixels to exercise both remaps.
  ps::Vehicle car(ps::calibration("camera_to_base"));
  ps::Stereo s(ps::calibration("gs130w"), car);
  cv::Mat lx, ly, rx, ry;
  cv::convertMaps(s.L1, s.L2, lx, ly, CV_32FC1);
  cv::convertMaps(s.R1, s.R2, rx, ry, CV_32FC1);
  cv::Mat a(544, 640, CV_8U, cv::Scalar(0)), b = a.clone();
  cv::RNG rng(17);
  for (int k = 0; k < 4500; k++) {
    int x = rng.uniform(45, 620), y = rng.uniform(20, 524), c = rng.uniform(30, 255);
    cv::circle(a, cv::Point2f(lx.at<float>(y, x), ly.at<float>(y, x)), 2, c, -1);
    cv::circle(b, cv::Point2f(rx.at<float>(y, x - 16), ry.at<float>(y, x - 16)), 2, c, -1);
  }
  StereoPair pair;
  pair.left.assign(a.datastart, a.dataend);
  pair.right.assign(b.datastart, b.dataend);
  return pair;
}
void preview_test(bool arcs = false, bool correction = false) {
  auto ns = correction ? "/pathsentry/return60" : "/planner_test_" + std::to_string(getpid());
  auto node = std::make_shared<rclcpp::Node>("injector", ns);
  std::vector<std::string> options;
  if (arcs)
    options={"-p","line_trial:=true","-p","goal_x:=3.5","-p","arc_preview:=true"};
  if (correction) options = {"-p","return60:=true"};
  Process process("planner_node", ns, "", options);
  auto pose = node->create_publisher<Location>(ps::location, ps::latest());
  auto cloud = node->create_publisher<Obstacles>("perception/obstacles", ps::latest());
  std::string reason;
  double speed = -1, turn = 0;
  auto ack = node->create_subscription<Status>("planning/status", 10,
                                               [&](const Status& m) { reason = m.data; });
  auto twist = node->create_subscription<Twist>("planning/preview", 10, [&](const Twist& m) {
    speed = m.twist.linear.x;
    turn = m.twist.angular.z;
  });
  int scenario = 0;
  uint64_t id = 0;
  auto next = Clock::now();
  auto tick = [&] {
    if (Clock::now() < next) return;
    next = Clock::now() + 50ms;
    Location l;
    l.is_mock = true;
    l.tracking = true;
    l.source_frame = ++id;
    l.header.frame_id = "odom";
    l.child_frame_id = "base_link";
    l.header.stamp = node->now();
    l.pose.pose.orientation.w = 1;
    Obstacles o;
    o.header = l.header;
    o.header.frame_id = "base_link";
    o.source_frame = id;
    o.is_mock = true;
    o.observed = scenario != 2;
    if (arcs) {
      l.wheel_available = scenario != 7;
      if (scenario == 1 || scenario == 6) {
        l.pose.pose.position.x = 3.35;
        l.pose.pose.position.y = scenario == 1 ? .03 : -.03;
      }
      if (scenario == 8) l.pose.pose.position.x = 3.48;
    } else if (scenario == 1) o.points.push_back(ps::point_msg({1.8f, 0, 0.1f}));
    if (scenario == 3) o.points.push_back(ps::point_msg({.25f, 0, 0.1f}));
    if (scenario == 4 && !correction) l.tracking = false;
    if (scenario == 5)
      l.header.stamp = o.header.stamp = node->now() - rclcpp::Duration::from_seconds(.5);
    if (correction) {
      l.is_mock = o.is_mock = scenario == 1;
      l.valid = scenario != 2;
      l.wheel_available = scenario != 4;
    }
    pose->publish(l);
    cloud->publish(o);
  };
  wait_for(
      node, [&] { return speed > 0 && turn == 0; }, tick, "straight");
  if (correction) {
    wait_for(node, [&] { return reason=="preview"; }, tick, "non-mock preview");
    for (auto why : {"localization_unavailable","localization_unavailable","blocked",
                     "localization_unavailable"}) {
      ++scenario;
      reason.clear();
      wait_for(node, [&] { return reason==why && !speed && !turn; }, tick, why);
    }
    check(!node->count_publishers(ps::request) && !node->count_publishers(ps::trial_command)
          && !node->count_publishers("/cmd_vel"), "return preview published a command");
    process.stop_cleanly();
    std::cout << "PASS return60 profile, interlocks and command isolation\n";
    return;
  }
  scenario = 1;
  wait_for(
      node, [&] { return speed > 0 && std::abs(turn) > 0.001; }, tick, "steer");
  if (arcs) {
    check(turn < -.089 && turn > -.091, "wrong preview right gain or lookahead");
    scenario = 6;
    wait_for(node, [&] { return speed > 0 && turn > .122 && turn < .124; }, tick,
             "preview left gain");
    scenario = 7;
    wait_for(node, [&] { return reason=="localization_unavailable" && !speed && !turn; }, tick,
             "require wheel pairing");
    scenario = 8;
    wait_for(node, [&] { return reason=="goal_reached" && !speed && !turn; }, tick,
             "terminal preview stop");
    check(!node->count_publishers(ps::trial_command) && !node->count_publishers(ps::request),
          "arc preview sent a real command");
    process.stop_cleanly();
    std::cout << "PASS mock steering, paired pose, goal stop and command isolation\n";
    return;
  }
  wait_for(
      node, [&] { return reason == "timeout" && speed == 0; }, [] {}, "timeout stop");
  for (auto why : {"depth_unknown", "blocked", "localization_unavailable", "stale"}) {
    ++scenario;
    wait_for(
        node, [&] { return reason == why && speed == 0; }, tick, why);
  }
  check(node->count_publishers(ps::request) == 0, "preview published real command");
  process.stop_cleanly();
  std::cout << "ROS preview straight, bypass, timeout, unknown, blocked, tracking loss, stale OK"
            << std::endl;
}
void wheel_conflict_test() {
  const auto ns = "/wheel_conflict_" + std::to_string(getpid());
  auto node = std::make_shared<rclcpp::Node>("injector", ns);
  auto speeds = node->create_publisher<Twist>(ps::velocity, ps::latest());
  auto motion = node->create_publisher<Visual>("location/visual", ps::latest());
  bool saw_wheel = false, excluded = false, continued = false;
  auto observer = node->create_subscription<Location>(ps::location, ps::latest(),
      [&](const Location& m) {
        check(m.is_mock && !m.valid, "conflict enabled control");
        if (m.wheel_available) {
          check(!excluded, "excluded wheels re-entered fusion");
          saw_wheel = true;
        } else if (saw_wheel && m.tracking && m.pose.pose.position.x > .04) {
          excluded = true;
          continued = m.pose.pose.position.x > .12;
        }
      });
  Process process("fusion_node", ns, "", {"-r", "/tf:=" + ns + "/tf"});
  uint64_t frame = 0;
  auto next = Clock::now();
  wait_for(node, [&] { return continued; }, [&] {
    if (!speeds->get_subscription_count() || !motion->get_subscription_count() ||
        !observer->get_publisher_count() || Clock::now() < next) return;
    next = Clock::now() + 50ms;
    Twist v;
    v.header.frame_id = "base_link";
    v.header.stamp = node->now();
    speeds->publish(v);
    Visual m;
    m.source.header.stamp = v.header.stamp;
    m.previous_frame = frame;
    m.source.frame_number = ++frame;
    m.delta = ps::message({frame < 8 ? 0. : .006, 0, 0});
    m.tracking = true;
    motion->publish(m);
  }, "visual preview after sustained zero-wheel conflict", 9s);
  check(node->count_publishers(ps::request) == 0, "unexpected command publisher");
  process.stop_cleanly();
}
void test(const std::string& mode) {
  if (mode == "wheel_conflict") return wheel_conflict_test();
  if (mode == "return60") return preview_test(false,true);
  if (mode == "preview") return preview_test();
  if (mode == "arc_preview") return preview_test(true);
  bool sim = mode == "sim", c10b = mode == "c10b";
  check(sim || c10b || mode == "x5", "expected sim, x5 or c10b");
  auto ns = "/stereo_test_" + std::to_string(getpid());
  auto n = std::make_shared<rclcpp::Node>("observer", ns);
  std::vector<std::string> args{"-r", "/tf:=" + ns + "/tf"};
  if (c10b) args.insert(args.end(), {"-r", "control/velocity:=/c10b/velocity"});
  Process vision("visual_node", ns), fusion("fusion_node", ns, "", args), plan("planner_node", ns);
  std::unique_ptr<Process> camera;
  rclcpp::Publisher<StereoPair>::SharedPtr images;
  rclcpp::Publisher<Perception>::SharedPtr boxes;
  rclcpp::Publisher<Twist>::SharedPtr speeds;
  StereoPair pair;
  if (sim) {
    pair = texture();
    images = n->create_publisher<StereoPair>("camera/stereo", ps::latest());
    boxes = n->create_publisher<Perception>(ps::perception, ps::latest());
    speeds = n->create_publisher<Twist>(ps::velocity, ps::latest());
  } else
    camera = std::make_unique<Process>("perception_node", ns, "",
                                       std::vector<std::string>{"-p", "stereo:=true"});
  std::map<uint64_t, CameraFrame> h2;
  std::map<uint64_t, builtin_interfaces::msg::Time> depth;
  std::vector<float> vertical;
  std::vector<double> latency;
  int count = 0, track = 0, wheel = 0, states = 0, tf = 0, paths = 0, plans = 0, observed = 0,
      rejected = 0;
  uint32_t skew = 0;
  double max_drift = 0;
  std::map<std::string, int> reasons;
  auto h = n->create_subscription<Perception>(
      ps::perception, ps::latest(),
      [&](const Perception& m) { h2[m.source.frame_number] = m.source; });
  auto v = n->create_subscription<Visual>("location/visual", ps::latest(), [&](const Visual& m) {
    check(m.skew_ns <= 1000000, "left/right skew");
    skew = std::max(skew, m.skew_ns);
    ++count;
    if (m.median_vertical_px >= 0) vertical.push_back(m.median_vertical_px);
    if (m.tracking) ++track;
    latency.push_back((n->now() - rclcpp::Time(m.source.header.stamp)).seconds() * 1000);
  });
  auto s = n->create_subscription<Location>(ps::location, ps::latest(), [&](const Location& m) {
    check(m.is_mock && !m.valid, "motion interlock");
    ++states;
    wheel += m.wheel_available;
    rejected += m.vision_rejected;
    auto p = ps::planar(m.pose.pose);
    max_drift = std::max(max_drift, hypot(p.x, p.y));
  });
  auto d = n->create_subscription<Obstacles>(
      "perception/obstacles", ps::latest(), [&](const Obstacles& m) {
        depth[m.source_frame] = m.header.stamp;
        observed += m.observed;
        check(m.header.frame_id == "base_link" && m.is_mock, "depth frame");
      });
  auto t = n->create_subscription<Tf>("tf", 10, [&](const Tf& m) {
    if (!m.transforms.empty()) ++tf;
  });
  auto p = n->create_subscription<Path>("location/path", 1, [&](const Path& m) {
    if (!m.poses.empty()) ++paths;
  });
  auto status = n->create_subscription<Status>("planning/status", 10, [&](const Status& m) {
    ++plans;
    reasons[m.data]++;
  });
  uint64_t id = 0;
  auto next = Clock::now();
  auto tick = [&] {
    if (!sim) return;
    Twist u;
    u.header.frame_id = "base_link";
    u.header.stamp = n->now();
    speeds->publish(u);
    if (Clock::now() < next) return;
    pair.source.header.stamp = n->now();
    pair.source.header.frame_id = "left_camera_optical_frame";
    pair.source.frame_number = ++id;
    pair.source.hardware_timestamp = n->now().nanoseconds();
    pair.right_timestamp = pair.source.hardware_timestamp + 30000;
    // A deliberately mismatched H2 stamp must never produce a depth message.
    Perception m;
    m.source = pair.source;
    if (id % 5 == 0) m.source.hardware_timestamp++;
    images->publish(pair);
    boxes->publish(m);
    next = Clock::now() + 160ms;
  };
  wait_for(
      n, [&] { return count >= (sim ? 15 : 120) && h2.size() >= (sim ? 10 : 150); }, tick,
      "stereo data", sim ? 15s : 55s);
  if (camera) camera->stop_cleanly();
  int matched = 0;
  for (const auto& [seq, stamp] : depth) {
    if (sim) check(seq % 5 != 0, "incorrect H2 pair");
    if (h2.count(seq) && h2.at(seq).header.stamp == stamp) ++matched;
  }
  std::sort(vertical.begin(), vertical.end());
  std::sort(latency.begin(), latency.end());
  double dy = vertical.empty() ? -1 : vertical[vertical.size() / 2];
  std::cout << "h2=" << h2.size() << " visual=" << count << " tracked=" << track
            << " vertical_px=" << dy << " max_skew_ns=" << skew
            << " median_age_ms=" << latency[latency.size() / 2] << " states=" << states
            << " wheel=" << wheel << " rejected=" << rejected << " max_xy_m=" << max_drift
            << " tf=" << tf << " paths=" << paths << " depth=" << depth.size()
            << " matched=" << matched << " observed=" << observed << " plans=" << plans;
  for (auto& [key, k] : reasons) std::cout << " " << key << "=" << k;
  std::cout << std::endl;
  check(track > count / 2 && states >= count * 8 / 10 && tf > 0 && paths > 0, "odometry quality");
  check(dy >= 0 && dy < (sim ? 1. : .5), "rectification quality");
  // Sim deliberately corrupts every fifth H2 stamp. Even with those drops,
  // producing depth only on alternate VO frames must fail this check.
  check(3 * matched >= 2 * count && plans > 0, "insufficient synchronized depth coverage");
  check(reasons["stale"] * 2 < plans, "excessive depth latency");
  if (sim || c10b) check(wheel >= count * 7 / 10, "wheel feedback");
  check(n->count_publishers(ps::request) == 0, "unexpected actuator publisher");
  vision.stop_cleanly();
  fusion.stop_cleanly();
  plan.stop_cleanly();
}
}  // namespace
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    test(argc > 1 ? argv[1] : "sim");
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
