// Integration tests run the actual executables, each in its own process.
// No test ever opens a physical C10B port.
#include <c10b/protocol.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <pathsentry/msg/control_status.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/perception.hpp>
#include <pathsentry/topics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <fcntl.h>
#include <pty.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using pathsentry::msg::CameraFrame;
using pathsentry::msg::ControlStatus;
using pathsentry::msg::Location;
using pathsentry::msg::Perception;
using geometry_msgs::msg::TwistStamped;
using Arm = std_srvs::srv::SetBool;
using Stop = std_srvs::srv::Trigger;

void check(bool ok, const std::string &message) {
  if (!ok) throw std::runtime_error(message);
}

class Process {
 public:
  Process(std::string name, const std::string &ns, const std::string &port = "") {
    auto executable = std::filesystem::read_symlink("/proc/self/exe").parent_path() / name;
    std::vector<std::string> args = {executable, "--ros-args", "-r", "__ns:=" + ns};
    if (!port.empty()) args.insert(args.end(), {"-p", "port:=" + port});
    std::vector<char *> argv;
    for (auto &s : args) argv.push_back(s.data());
    argv.push_back(nullptr);
    check(posix_spawn(&pid_, executable.c_str(), nullptr, nullptr, argv.data(), environ) == 0,
          "spawn " + name);
  }
  Process(const Process &) = delete;
  ~Process() {
    if (pid_ > 0) {
      kill(pid_, SIGINT);
      waitpid(pid_, nullptr, 0);
    }
  }
  void stop_cleanly() {
    int code = 0;
    check(kill(pid_, SIGINT) == 0 && waitpid(pid_, &code, 0) == pid_, "stop child");
    pid_ = -1;
    check(WIFEXITED(code) && WEXITSTATUS(code) == 0, "node failed at shutdown");
  }
 private:
  pid_t pid_ = -1;
};

template<typename Done, typename Tick>
void wait_for(const rclcpp::Node::SharedPtr &node, Done done, Tick tick,
              const std::string &what, std::chrono::seconds limit = 5s) {
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto until = Clock::now() + limit;
  while (rclcpp::ok() && !done()) {
    check(Clock::now() < until, "timeout: " + what);
    tick();
    executor.spin_some();
    std::this_thread::sleep_for(4ms);
  }
  check(done(), "interrupted: " + what);
}

void pipeline(const std::string &ns, bool hardware) {
  Process location("location_node", ns), control("control_node", ns);
  auto node = std::make_shared<rclcpp::Node>("observer", ns);
  std::map<uint64_t, CameraFrame> sources;
  std::map<uint64_t, Location> poses;
  std::set<uint64_t> controls;
  std::vector<double> latency;
  size_t detections = 0;
  const size_t count = hardware ? 150 : 15;
  auto results = node->create_subscription<Perception>(
      ps::perception, ps::latest(), [&](const Perception &in) {
        const auto &s = in.source;
        check(s.header.frame_id == "left_camera_optical_frame", "camera frame");
        check(std::all_of(in.mask.begin(), in.mask.end(),
                          [](uint8_t v) { return v == 0 || v == 255; }), "mask values");
        check(in.infer_ms > 0 && std::isfinite(in.infer_ms) &&
              in.post_ms >= 0 && std::isfinite(in.post_ms), "inference timing");
        for (const auto &d : in.detections) {
          check(d.score >= 0.25 && d.score <= 1 && d.x1 >= 0 && d.x1 <= d.x2 &&
                d.y1 >= 0 && d.y1 <= d.y2 && d.x2 <= 960 && d.y2 <= 832, "detection");
        }
        detections += in.detections.size();
        if (!hardware) check(in.mask[17] == 255 && in.detections.size() == 1, "test data");
        sources.emplace(s.frame_number, s);
      });
  auto locations = node->create_subscription<Location>(
      ps::location, ps::latest(), [&](const Location &in) {
        const auto &p = in.pose.pose;
        check(in.header.frame_id == "odom" && in.child_frame_id == "base_link" &&
              p.position.x == 0 && p.position.y == 0 && p.position.z == 0 &&
              p.orientation.w == 1 && in.is_mock && !in.valid, "mock pose");
        poses.emplace(in.source_frame, in);
      });
  auto states = node->create_subscription<ControlStatus>(
      ps::status, 1, [&](const ControlStatus &s) {
        check(!s.armed && !s.serial_active && s.target == geometry_msgs::msg::Twist{},
              "monitor produced motion");
        if (s.location_fresh && controls.insert(s.source_frame).second) {
          check(s.location_mock && !s.location_valid && s.reason == "mock_location",
                "wrong motion interlock");
          auto it = sources.find(s.source_frame);
          if (it != sources.end()) {
            latency.push_back((rclcpp::Time(s.header.stamp) -
                               rclcpp::Time(it->second.header.stamp)).seconds() * 1000.);
          }
        }
      });
  auto arm = node->create_client<Arm>(ps::arm);
  std::unique_ptr<Process> camera;
  rclcpp::Publisher<Perception>::SharedPtr pub;
  if (hardware) camera = std::make_unique<Process>("perception_node", ns);
  else pub = node->create_publisher<Perception>(ps::perception, ps::latest());
  uint64_t seq = 0;
  auto next = Clock::now();
  auto tick = [&] {
    if (!pub || Clock::now() < next) return;
    Perception p;
    p.source.header.frame_id = "left_camera_optical_frame";
    p.source.header.stamp = node->now();
    p.source.frame_number = ++seq;
    p.source.hardware_timestamp = seq * 10;
    p.infer_ms = 1;
    p.detections.resize(1);
    p.detections.front().score = 0.8;
    p.mask[17] = 255;
    pub->publish(p);
    next = Clock::now() + 67ms;
  };
  wait_for(node, [&] { return sources.size() >= count && controls.size() >= count &&
                              poses.size() >= count && arm->service_is_ready(); },
           tick, "perception -> mock -> control", hardware ? 30s : 8s);
  auto req = std::make_shared<Arm::Request>();
  req->data = true;
  auto reply = arm->async_send_request(req);
  wait_for(node, [&] { return reply.wait_for(0s) == std::future_status::ready; },
           tick, "mock arm refusal");
  auto response = reply.get();
  check(!response->success && response->message == "mock_location", "arm allowed with mock");

  size_t matched = 0;
  for (const auto &[id, frame] : sources) {
    if (!poses.count(id) || !controls.count(id)) continue;
    const auto &pose = poses.at(id);
    check(pose.header.stamp == frame.header.stamp &&
          pose.hardware_timestamp == frame.hardware_timestamp, "frame provenance");
    ++matched;
  }
  check(matched >= count * 9 / 10 && !latency.empty(), "too few correlated frames");
  auto seconds = (rclcpp::Time(sources.rbegin()->second.header.stamp) -
                  rclcpp::Time(sources.begin()->second.header.stamp)).seconds();
  check(seconds > 0, "non-increasing capture stamps");
  std::sort(latency.begin(), latency.end());
  std::cout << "perception=" << sources.size() << " location=" << poses.size()
            << " distinct_control=" << controls.size() << " matched=" << matched
            << " detections=" << detections << " hz=" << (sources.size()-1)/seconds
            << " acquire_to_status_ms p50=" << latency[latency.size()/2]
            << " p99=" << latency[(latency.size()-1)*99/100] << std::endl;
  if (camera) camera->stop_cleanly();
  location.stop_cleanly();
  control.stop_cleanly();
}

class SimulatedPort {
 public:
  SimulatedPort() {
    check(openpty(&master_, &slave_, path, nullptr, nullptr) == 0, "openpty");
    check(fcntl(master_, F_SETFL, O_NONBLOCK) == 0 &&
          fcntl(master_, F_SETFD, FD_CLOEXEC) == 0 &&
          fcntl(slave_, F_SETFD, FD_CLOEXEC) == 0, "pty flags");
  }
  ~SimulatedPort() { close(master_); close(slave_); }

  void feedback() {
    // Switch ON, stationary. Same verified frame as the driver regression test.
    constexpr uint8_t bytes[] = {123,0,0,0,0,0,0,0,255,255,0,1,255,255,0,0,
                                 0,0,255,255,236,8,158,125};
    check(write(master_, bytes, sizeof bytes) == sizeof bytes, "send feedback");
  }

  void receive() {
    uint8_t bytes[128];
    ssize_t n;
    while ((n = read(master_, bytes, sizeof bytes)) > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        frame_[used_++] = bytes[i];
        if (used_ == frame_.size()) {
          check(frame_ == zero || frame_ == turn, "unexpected serial command");
          last = frame_;
          if (last == turn) ++motion_frames;
          used_ = 0;
        }
      }
    }
  }
  const c10b::Command zero = c10b::encode({});
  const c10b::Command turn = c10b::encode({0.065, -0.15});
  char path[128]{};
  c10b::Command last{};
  int motion_frames = 0;
 private:
  int master_, slave_;
  c10b::Command frame_{};
  size_t used_ = 0;
};

void serial(const std::string &ns) {
  SimulatedPort port;
  Process control("control_node", ns, port.path);
  auto node = std::make_shared<rclcpp::Node>("simulator", ns);
  ControlStatus state;
  int velocity_count = 0;
  auto status = node->create_subscription<ControlStatus>(
      ps::status, 1, [&](const ControlStatus &s) { state = s; });
  auto velocity = node->create_subscription<TwistStamped>(
      ps::velocity, ps::latest(), [&](const TwistStamped &v) {
        check(v.header.frame_id == "base_link" && v.twist == geometry_msgs::msg::Twist{},
              "serial feedback");
        ++velocity_count;
      });
  auto arm = node->create_client<Arm>(ps::arm);
  auto stop = node->create_client<Stop>(ps::stop);
  auto loc = node->create_publisher<Location>(ps::location, ps::latest());
  auto cmd = node->create_publisher<TwistStamped>(ps::request, ps::latest());
  bool send_pose = true, drive = false, mock = true, expired = false;
  uint64_t seq = 0;
  auto next = Clock::now();
  auto tick = [&] {
    port.receive();
    if (Clock::now() < next) return;
    next = Clock::now() + 20ms;
    // Wait for the driver to put the slave into raw mode, avoiding TTY echo.
    if (port.last == port.zero || port.last == port.turn) port.feedback();
    if (send_pose) {
      Location l;
      l.header.stamp = node->now();
      l.header.frame_id = "odom";
      l.child_frame_id = "base_link";
      l.source_frame = ++seq;
      l.pose.pose.orientation.w = 1;
      l.valid = true;
      l.is_mock = mock;
      loc->publish(l);
    }
    if (drive) {
      TwistStamped t;
      t.header.frame_id = "base_link";
      t.header.stamp = node->now() - rclcpp::Duration(expired ? 1s : 0s);
      t.twist.linear.x = 0.065;
      t.twist.angular.z = -0.15;
      cmd->publish(t);
    }
  };
  auto ready = [&] {
    return state.connected && state.ready && state.stopped && state.location_fresh &&
           state.location_mock == mock && arm->service_is_ready() && stop->service_is_ready() &&
           cmd->get_subscription_count() && velocity_count > 0;
  };
  auto request_arm = [&](bool expected) {
    wait_for(node, ready, tick, "stationary and connected");
    auto req = std::make_shared<Arm::Request>();
    req->data = true;
    auto reply = arm->async_send_request(req);
    wait_for(node, [&] { return reply.wait_for(0s) == std::future_status::ready; },
             tick, "arm response");
    check(reply.get()->success == expected, "unexpected arm result");
  };
  auto start = [&] {
    const auto before = port.motion_frames;
    request_arm(true);
    drive = true;
    wait_for(node, [&] { return port.motion_frames > before && state.armed &&
                                state.target.linear.x == 0.065; }, tick, "motion on PTY");
  };
  auto stopped = [&](const char *reason) {
    wait_for(node, [&] { return state.stopped && !state.armed && port.last == port.zero &&
                                state.reason == reason; }, tick, reason);
    drive = false;
  };

  request_arm(false);  // Even a mock incorrectly marked "valid" must be rejected.
  check(port.motion_frames == 0 && state.reason == "mock_location", "mock interlock");
  mock = false;
  start();
  drive = false;
  stopped("command_timeout");
  start();
  send_pose = false;
  stopped("location_timeout");
  send_pose = true;
  start();
  expired = true;
  stopped("invalid_request");
  expired = false;
  start();
  auto reply = stop->async_send_request(std::make_shared<Stop::Request>());
  stopped("stopped");
  check(reply.wait_for(0s) == std::future_status::ready && reply.get()->success, "stop failed");
  control.stop_cleanly();
  port.receive();
  check(port.last == port.zero, "nonzero on close");
  std::cout << "C10B PTY: feedback, mock inhibit, turn, command/pose timeout, stale request, stop OK\n";
}
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    const std::string ns = "/pathsentry_test_" + std::to_string(getpid());
    const std::string mode = argc == 2 ? argv[1] : "";
    if (mode == "serial") serial(ns);
    else if (mode == "mock" || mode == "x5") pipeline(ns, mode == "x5");
    else throw std::runtime_error("expected mock, serial or x5");
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
