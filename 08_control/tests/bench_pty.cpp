// Exercise the installed bridge on an isolated ROS domain and a new PTY only.
#include <c10b/protocol.hpp>
#include <fcntl.h>
#include <pathsentry/msg/location.hpp>
#include <pty.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <thread>

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace {
struct Child {
  pid_t pid;
  ~Child() {
    if (pid > 0) {
      kill(pid, SIGINT);
      waitpid(pid, nullptr, 0);
    }
  }
};
enum class Case { normal, stationary, slow, stall, lost_preview, blocked, unpaired, stale };

// Only in the PTY domain. The separate child owns all ROS threads.
int preview_source(Case scenario) {
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("pty_preview");
  auto pub = node->create_publisher<std_msgs::msg::String>("/pathsentry/planning/status", 1);
  std_msgs::msg::String status;
  status.data = scenario == Case::blocked ? "blocked" : "mock_preview";
  auto localization = node->create_publisher<pathsentry::msg::Location>(
      "/pathsentry/location/state", rclcpp::QoS(1).best_effort());
  pathsentry::msg::Location state;
  state.tracking = state.is_mock = true;
  state.wheel_available = scenario != Case::unpaired;
  while (rclcpp::ok()) {
    state.header.stamp = node->now() - rclcpp::Duration::from_seconds(
        scenario == Case::stale ? .5 : .09);
    localization->publish(state);
    pub->publish(status);
    std::this_thread::sleep_for(60ms);
  }
  rclcpp::shutdown();
  return 0;
}

bool exercise(const std::string& profile, bool off, Case scenario = Case::normal) {
  const bool continuous = profile == "continuous30";
  const bool inhibit = off || scenario == Case::blocked || scenario == Case::unpaired ||
                       scenario == Case::stale;
  Child previews{-1};
  if (continuous) {
    previews.pid = fork();
    if (!previews.pid) _exit(preview_source(scenario));
    if (previews.pid < 0) return false;
  }
  int master, slave;
  char path[128]{};
  if (openpty(&master, &slave, path, nullptr, nullptr) ||
      fcntl(master, F_SETFL, O_NONBLOCK) || fcntl(master, F_SETFD, FD_CLOEXEC) ||
      fcntl(slave, F_SETFD, FD_CLOEXEC)) return false;
  const auto exe = std::filesystem::read_symlink("/proc/self/exe").parent_path() / "c10b_bench";
  Child bridge{fork()};
  if (!bridge.pid) {
    execl("/opt/c10b_control/lib/c10b_control/c10b_node", "c10b_node", "--ros-args",
          "-p", ("port:=" + std::string(path)).c_str(), nullptr);
    _exit(127);
  }
  if (bridge.pid < 0) return false;
  const auto zero = c10b::encode({});
  const auto expected = profile == "positive" ? c10b::encode({.065, .15}) :
                        profile == "negative" ? c10b::encode({.065, -.15}) :
                                                c10b::encode({.08, 0});
  c10b::Command packet{}, last{};
  size_t used = 0;
  int moves = 0, zeros = 0;
  const auto start = Clock::now();
  auto next = start, first = start, stopped = start;
  Child test{-1};
  bool passed = false, dropped = false;
  while (Clock::now() - start < 15s) {
    auto n = read(master, packet.data() + used, packet.size() - used);
    if (n > 0) used += n;
    if (used == packet.size()) {
      used = 0;
      last = packet;
      if (last == zero) {
        ++zeros;
        if (moves && stopped == start) stopped = Clock::now();
      } else {
        if (inhibit || last != expected || stopped != start) break;
        if (!moves++) first = Clock::now();
      }
    }
    if (zeros && Clock::now() >= next) {
      auto feedback = last;
      if (scenario == Case::stationary) feedback = zero;
      if (scenario == Case::slow && last != zero) feedback = c10b::encode({.04, 0});
      if (moves && Clock::now() - first > 1300ms) {
        if (scenario == Case::stall) feedback = zero;
        if (scenario == Case::lost_preview && !dropped) {
          kill(previews.pid, SIGINT);
          dropped = true;
        }
      }
      unsigned char f[24]{123, static_cast<unsigned char>(off), feedback[3], feedback[4],
                          0, 0, last[7], last[8]};
      for (int i = 0; i < 22; ++i) f[22] ^= f[i];
      f[23] = 125;
      if (write(master, f, sizeof(f)) != sizeof(f)) break;
      next = Clock::now() + 50ms;
    }
    if (test.pid < 0 && zeros >= 12) {
      test.pid = fork();
      if (!test.pid) {
        execl(exe.c_str(), "c10b_bench", "--pty", profile.c_str(), nullptr);
        _exit(127);
      }
      if (test.pid < 0) break;
    }
    int status{};
    if (test.pid > 0 && waitpid(test.pid, &status, WNOHANG) == test.pid) {
      test.pid = -1;
      if (WIFEXITED(status) && last == zero) {
        if (inhibit)
          passed = WEXITSTATUS(status) == 2 && !moves;
        else if (scenario == Case::stationary)
          passed = WEXITSTATUS(status) == 2 && moves > 0 && stopped - first < 1300ms;
        else if (scenario == Case::lost_preview || scenario == Case::stall)
          passed = WEXITSTATUS(status) == 2 && moves > 0 && stopped - first > 1200ms &&
                   stopped - first < 1950ms;
        else if (continuous) {
          const auto elapsed = stopped - first;
          passed = WEXITSTATUS(status) == 0 && moves >= 55 &&
                   (scenario == Case::slow ? elapsed > 3850ms && elapsed < 4150ms
                                            : elapsed > 3200ms && elapsed < 3650ms);
        } else
          passed = WEXITSTATUS(status) == 0 && moves >= 20 && stopped - first > 1s &&
                   stopped - first < (profile == "straight" ? 1550ms : 2100ms);
      }
      break;
    }
    std::this_thread::sleep_for(2ms);
  }
  std::cout << "PTY " << profile << " off=" << off << " case=" << int(scenario)
            << " motion_frames=" << moves
            << " passed=" << passed << std::endl;
  close(master);
  close(slave);
  return passed;
}
}  // namespace

int main() {
  if (setenv("ROS_DOMAIN_ID", "83", 1) || setenv("ROS_LOCALHOST_ONLY", "1", 1)) return 1;
  if (!exercise("continuous30", false, Case::unpaired) ||
      !exercise("continuous30", false, Case::stale) ||
      !exercise("continuous30", true) ||
      !exercise("continuous30", false, Case::blocked)) return 1;
  for (auto c : {Case::normal, Case::slow, Case::stationary, Case::stall, Case::lost_preview})
    if (!exercise("continuous30", false, c)) return 1;
  if (!exercise("straight", true) || !exercise("straight", false, Case::stationary) ||
      !exercise("straight", false) || !exercise("stop", true)) return 1;
  for (auto p : {"stop", "timeout", "positive", "negative"})
    if (!exercise(p, false)) return 1;
}
