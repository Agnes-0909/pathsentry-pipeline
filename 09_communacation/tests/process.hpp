#pragma once
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <vector>
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
void check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

class Process {
 public:
  Process(std::string name, const std::string& ns, const std::string& port = "",
          std::vector<std::string> extra = {}) {
    auto executable = std::filesystem::read_symlink("/proc/self/exe").parent_path() / name;
    std::vector<std::string> args = {executable, "--ros-args", "-r", "__ns:=" + ns};
    if (!port.empty()) args.insert(args.end(), {"-p", "port:=" + port});
    args.insert(args.end(), extra.begin(), extra.end());
    std::vector<char*> argv;
    for (auto& s : args) argv.push_back(s.data());
    argv.push_back(nullptr);
    check(posix_spawn(&pid_, executable.c_str(), nullptr, nullptr, argv.data(), environ) == 0,
          "spawn " + name);
  }
  Process(const Process&) = delete;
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

template <typename Done, typename Tick>
void wait_for(const rclcpp::Node::SharedPtr& node, Done done, Tick tick, const std::string& what,
              std::chrono::seconds limit = 5s) {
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

}  // namespace
