// Exercise the installed bridge on an isolated ROS domain and a new PTY only.
#include <c10b/protocol.hpp>
#include <fcntl.h>
#include <pty.h>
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
bool exercise(const std::string& profile, bool off, bool stationary = false) {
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
  bool passed = false;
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
        if (off || last != expected || stopped != start) break;
        if (!moves++) first = Clock::now();
      }
    }
    if (zeros && Clock::now() >= next) {
      auto feedback = stationary ? zero : last;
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
        if (off)
          passed = WEXITSTATUS(status) == 2 && !moves;
        else if (stationary)
          passed = WEXITSTATUS(status) == 2 && moves > 0 && stopped - first < 1300ms;
        else
          passed = WEXITSTATUS(status) == 0 && moves >= 20 && stopped - first > 1s &&
                   stopped - first < (profile == "straight" ? 1550ms : 2100ms);
      }
      break;
    }
    std::this_thread::sleep_for(2ms);
  }
  std::cout << "PTY " << profile << " off=" << off << " stationary=" << stationary
            << " motion_frames=" << moves
            << " passed=" << passed << std::endl;
  close(master);
  close(slave);
  return passed;
}
}  // namespace

int main() {
  if (setenv("ROS_DOMAIN_ID", "83", 1) || setenv("ROS_LOCALHOST_ONLY", "1", 1)) return 1;
  if (!exercise("straight", true) || !exercise("straight", false, true) ||
      !exercise("straight", false) || !exercise("stop", true)) return 1;
  for (auto p : {"stop", "timeout", "positive", "negative"})
    if (!exercise(p, false)) return 1;
}
