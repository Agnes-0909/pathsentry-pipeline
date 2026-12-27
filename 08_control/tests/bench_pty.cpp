// Exercise the installed bridge on an isolated ROS domain and a new PTY only.
#include <c10b/protocol.hpp>
#include <fcntl.h>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <pty.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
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
enum class Case { normal, stationary, slow, stall, lost_preview, blocked, unpaired, stale,
                  near, wrong_turn, delayed, depth_gap, mock, invalid, mismatch, diverged,
                  wrong_goal, late_wall, depth_unknown, split_start, no_pose };
struct Sample { double x = 0, y = 0, yaw = 0; };

// Only in the PTY domain. The separate child owns all ROS threads.
int preview_source(Case scenario, int telemetry, bool distance, bool automatic) {
  const bool correction = telemetry >= 0;
  if (scenario == Case::delayed) std::this_thread::sleep_for(3s);
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("pty_preview");
  const std::string ns = automatic ? "/pathsentry/auto/" : distance ? "/pathsentry/distance/" : correction ? "/pathsentry/return60/" : "/pathsentry/";
  auto pub = distance ? nullptr : node->create_publisher<std_msgs::msg::String>(ns+"planning/status", 1);
  std_msgs::msg::String status;
  status.data = scenario == Case::blocked ? "blocked" : "mock_preview";
  auto localization = node->create_publisher<pathsentry::msg::Location>(
      ns+"location/state", rclcpp::QoS(1).best_effort());
  auto depth = node->create_publisher<pathsentry::msg::Obstacles>(
      ns+"perception/obstacles", rclcpp::QoS(1).best_effort());
  pathsentry::msg::Obstacles cloud;
  cloud.header.frame_id = "base_link";
  cloud.observed = cloud.is_mock = true;
  if (scenario == Case::near) {
    cloud.points.resize(1);
    cloud.points[0].x = .50f;
    cloud.points[0].y = -.22f;
  }
  pathsentry::msg::Location state;
  state.header.frame_id = "odom";
  state.child_frame_id = "base_link";
  state.pose.pose.orientation.w = 1.;
  state.tracking = state.is_mock = true;
  state.wheel_available = scenario != Case::unpaired;
  if (correction) {
    state.is_mock = cloud.is_mock = scenario == Case::mock;
    state.valid = !state.is_mock && scenario != Case::invalid;
    if (scenario != Case::blocked && !state.is_mock) status.data = "preview";
  }
  Sample p;
  int early_depth=0, warmup_frames=0;
  while (rclcpp::ok()) {
    if (correction) {
      while (read(telemetry, &p, sizeof(p)) == sizeof(p)) {}
      state.pose.pose.position.x = p.x;
      state.pose.pose.position.y = p.y;
      const auto yaw = scenario == Case::diverged && p.x > .05 ? .4 : p.yaw;
      state.pose.pose.orientation.z = std::sin(.5*yaw);
      state.pose.pose.orientation.w = std::cos(.5*yaw);
    }
    // A single gap while stationary must restart the full observation
    // interval. The wall later in this same case must still cause a stop.
    if(automatic && scenario==Case::late_wall && depth->get_subscription_count() &&
       localization->get_subscription_count() && ++warmup_frames==7)
      std::this_thread::sleep_for(220ms);
    state.header.stamp = node->now() - rclcpp::Duration::from_seconds(
        scenario == Case::stale ? .5 : scenario == Case::depth_gap ? .20 : .09);
    cloud.header.stamp = state.header.stamp;
    cloud.source_frame = ++state.source_frame;
    state.hardware_timestamp = state.source_frame * 60000000;
    if (scenario == Case::mismatch) ++cloud.source_frame;
    if (distance) {
      cloud.observed = !(scenario == Case::depth_unknown && p.x > .08);
      cloud.points.clear();
      if (automatic) {
        cloud.ray_origin.x=.2;
        cloud.ray_origin.y=.04;
        cloud.ray_origin.z=.1;
        cloud.rays.clear();
        for(int j=-70;j<=50;++j) {
          geometry_msgs::msg::Point32 r;
          r.x=2.18;
          r.y=.04+j*.015*1.98;
          r.z=.08; // valid low rays, no clearing of previous hits
          cloud.rays.push_back(r);
        }
        if(scenario==Case::blocked)cloud.rays.clear();
        if(scenario==Case::late_wall && p.x>.08) {
          geometry_msgs::msg::Point32 wall;
          wall.x=.42; wall.z=.10;
          cloud.points.push_back(wall);
        }
      }
      auto see = [&](double x, double y) {
        const double dx=x-p.x, dy=y-p.y;
        geometry_msgs::msg::Point32 q;
        q.x=dx*std::cos(p.yaw)+dy*std::sin(p.yaw);
        q.y=dy*std::cos(p.yaw)-dx*std::sin(p.yaw);
        q.z=.10;
        if(q.x>.29 && q.x<2.5 && std::abs(q.y)<q.x-.2) cloud.points.push_back(q);
      };
      for(double x : {1.25,1.65}) for(int i=-2;i<=2;++i) see(x,.05*i);
      if(scenario==Case::near) see(.34,0);
      if(scenario==Case::blocked || ((scenario==Case::late_wall || scenario==Case::split_start) && p.x>.08))
        for(int i=-10;i<=10;++i) see(1.25,.10*i);
    }
    depth->publish(cloud);
    // The field client saw 26 depth samples before joining the other streams.
    // Count only once both the planner and the new bench subscriber are present.
    if (scenario == Case::split_start && early_depth < 26) {
      if (depth->get_subscription_count() >= 2) ++early_depth;
    } else if (scenario != Case::no_pose) {
      localization->publish(state);
    }
    if (pub) pub->publish(status);
    std::this_thread::sleep_for(60ms);
  }
  rclcpp::shutdown();
  return 0;
}

bool exercise(const std::string& profile, bool off, Case scenario = Case::normal) {
  const bool continuous = profile == "continuous30";
  const bool arc = profile == "arc_right" || profile == "arc_left";
  const bool automatic = profile == "auto";
  const bool distance = profile == "distance" || automatic;
  const bool correction = profile == "correction" || distance;
  const bool inhibit = off || scenario == Case::blocked || scenario == Case::unpaired ||
                       scenario == Case::stale || scenario == Case::near ||
                       scenario == Case::depth_gap || scenario == Case::mock ||
                       scenario == Case::invalid || scenario == Case::mismatch || scenario == Case::wrong_goal ||
                       scenario == Case::no_pose;
  int motion[2]{-1,-1};
  if (correction && pipe2(motion, O_NONBLOCK | O_CLOEXEC) != 0) return false;
  struct PipeCleanup {
    int* fd;
    ~PipeCleanup() { if (fd[0]>=0) { close(fd[0]); close(fd[1]); } }
  } cleanup{motion};
  Child planner{-1};
  if (distance && !automatic) {
    const auto path=std::filesystem::read_symlink("/proc/self/exe").parent_path()/"planner_node";
    planner.pid=fork();
    if (!planner.pid) {
      // The wrong endpoint must have a nonempty detour or only the empty-path veto runs.
      execl(path.c_str(),"planner_node","--ros-args","-r","__ns:=/pathsentry/distance",
            "-p","distance_trial:=true","-p",scenario==Case::wrong_goal ?
               "target_distance_m:=3.2":"target_distance_m:=3.0",nullptr);
      _exit(127);
    }
    if (planner.pid<0) return false;
  }
  Child previews{-1};
  if (continuous || arc || correction) {
    previews.pid = fork();
    if (!previews.pid) _exit(preview_source(scenario, motion[0],distance,automatic));
    if (previews.pid < 0) return false;
  }
  int master, slave;
  char path[128]{};
  if (openpty(&master, &slave, path, nullptr, nullptr) ||
      fcntl(master, F_SETFL, O_NONBLOCK) || fcntl(master, F_SETFD, FD_CLOEXEC) ||
      fcntl(slave, F_SETFD, FD_CLOEXEC)) return false;
  const auto exe = std::filesystem::read_symlink("/proc/self/exe").parent_path() / (automatic ? "auto_node" : "c10b_bench");
  Child bridge{fork()};
  if (!bridge.pid) {
    execl("/opt/c10b_control/lib/c10b_control/c10b_node", "c10b_node", "--ros-args",
          "-p", ("port:=" + std::string(path)).c_str(), nullptr);
    _exit(127);
  }
  if (bridge.pid < 0) return false;
  const auto zero = c10b::encode({});
  const auto expected = profile == "arc_right" ? c10b::encode({.08, -.15}) :
                        profile == "arc_left" ? c10b::encode({.08, .15}) :
                        profile == "positive" ? c10b::encode({.065, .15}) :
                        profile == "negative" ? c10b::encode({.065, -.15}) :
                                                c10b::encode({.08, 0});
  c10b::Command packet{}, last{}, previous{};
  size_t used = 0;
  int moves = 0, zeros = 0;
  const auto start = Clock::now();
  auto next = start, first = start, stopped = start;
  Child test{-1};
  Sample pose;
  bool left = false, countersteered = false;
  double peak = 0;
  auto turn = [](const c10b::Command& c) {
    return static_cast<int16_t>(c[7]*256 + c[8]) / 1000.;
  };
  bool passed = false, dropped = false;
  while (Clock::now() - start < (distance ? 66s : 15s)) {
    auto n = read(master, packet.data() + used, packet.size() - used);
    if (n > 0) used += n;
    if (used == packet.size()) {
      used = 0;
      last = packet;
      if (last == zero) {
        ++zeros;
        if (moves && stopped == start) stopped = Clock::now();
      } else {
        if (inhibit || stopped != start) break;
        if (correction) {
          const double w = turn(last);
          if (std::abs(w) > .15 || last != c10b::encode({.08,w})) break;
          if (!distance && !moves && w != .12) break;
          if (distance && moves && std::abs(w-turn(previous))>.061) break;
          previous=last;
          left |= w > .08;
          countersteered |= (distance || left) && w < -.04;
        } else if (last != expected) break;
        if (!moves++) first = Clock::now();
      }
    }
    if (zeros && Clock::now() >= next) {
      auto feedback = last;
      if (scenario == Case::wrong_turn && last != zero) feedback = c10b::encode({.08,.15});
      if (scenario == Case::stationary) feedback = zero;
      if (scenario == Case::slow && last != zero) feedback = c10b::encode({.04, 0});
      if (moves && Clock::now() - first > 1300ms) {
        if (scenario == Case::stall) feedback = zero;
        if (scenario == Case::lost_preview && !dropped) {
          kill(previews.pid, SIGINT);
          dropped = true;
        }
      }
      if (correction) {
        if (feedback != zero) {
          pose.x += .004 * std::cos(pose.yaw);
          pose.y += .004 * std::sin(pose.yaw);
          pose.yaw += .05 * turn(feedback);
          peak = std::max(peak, std::abs(pose.y));
        }
        if (write(motion[1], &pose, sizeof(pose)) != sizeof(pose)) break;
      }
      unsigned char f[24]{123, static_cast<unsigned char>(off), feedback[3], feedback[4],
                          0, 0, feedback[7], feedback[8]};
      for (int i = 0; i < 22; ++i) f[22] ^= f[i];
      f[23] = 125;
      if (write(master, f, sizeof(f)) != sizeof(f)) break;
      next = Clock::now() + 50ms;
    }
    if (test.pid < 0 && zeros >= 12) {
      test.pid = fork();
      if (!test.pid) {
        execl(exe.c_str(), automatic ? "auto_node" : "c10b_bench", "--pty", automatic ? "3." : profile.c_str(), nullptr);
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
        else if (scenario==Case::late_wall || scenario==Case::depth_unknown || scenario==Case::split_start)
          passed=WEXITSTATUS(status)==2 && moves>0 && pose.x>=.08 && pose.x<.13;
        else if (scenario == Case::stationary || scenario == Case::wrong_turn ||
                 scenario == Case::diverged)
          passed = WEXITSTATUS(status) == 2 && moves > 0 && stopped - first < 1300ms;
        else if (scenario == Case::lost_preview || scenario == Case::stall)
          passed = WEXITSTATUS(status) == 2 && moves > 0 && stopped - first > 1200ms &&
                   stopped - first < 1950ms;
        else if (distance) {
          passed = WEXITSTATUS(status)==0 && left && countersteered &&
                   stopped-first<55s && pose.x>2.90 && pose.x<3.07 &&
                   peak>.35 && peak<.70 && std::abs(pose.y)<.05 && std::abs(pose.yaw)<.0873;
          std::cout<<"distance_pose "<<pose.x<<' '<<pose.y<<' '<<pose.yaw<<" peak="<<peak<<std::endl;
        } else if (correction) {
          passed = WEXITSTATUS(status)==0 && left && countersteered &&
                   stopped-first < 8600ms && pose.x > .53 && pose.x < .61 &&
                   peak > .009 && peak < .045 && std::abs(pose.y) < .01 &&
                   std::abs(pose.yaw) < .07;
          std::cout << "pty_pose " << pose.x << ' ' << pose.y << ' ' << pose.yaw
                    << " peak=" << peak << std::endl;
        } else if (arc) {
          const auto elapsed = stopped - first;
          passed = WEXITSTATUS(status) == 0 && moves >= 40 &&
                   (scenario == Case::slow ? elapsed > 2850ms && elapsed < 3150ms
                                            : elapsed > 2050ms && elapsed < 2500ms);
        } else if (continuous) {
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

int main(int argc, char** argv) {
  if (setenv("ROS_DOMAIN_ID", "83", 1) || setenv("ROS_LOCALHOST_ONLY", "1", 1)) return 1;
  if (argc == 2 && std::string(argv[1]) == "--auto") {
    if(!exercise("auto",true))return 1;
    for(auto c:{Case::late_wall, Case::depth_unknown, Case::lost_preview, Case::blocked, Case::depth_gap, Case::normal})
      if(!exercise("auto",false,c))return 1;
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--auto-course")
    return exercise("auto",false) ? 0 : 1;
  if (argc == 2 && std::string(argv[1]) == "--distance-discovery")
    return exercise("distance",false,Case::split_start) &&
           exercise("distance",false,Case::no_pose) ? 0 : 1;
  if (argc == 2 && std::string(argv[1]) == "--distance") {
    if (!exercise("distance",true)) return 1;
    for(auto c:{Case::mock,Case::invalid,Case::wrong_goal,Case::unpaired,Case::mismatch,
                Case::near,Case::blocked,Case::depth_gap,Case::lost_preview,Case::late_wall,Case::depth_unknown,
                Case::split_start,Case::no_pose,Case::normal}) if(!exercise("distance",false,c)) return 1;
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--correction") {
    if (!exercise("correction",true)) return 1;
    for (auto c : {Case::mock, Case::invalid, Case::mismatch, Case::near, Case::unpaired,
                   Case::blocked, Case::depth_gap, Case::diverged, Case::lost_preview,
                   Case::normal})
      if (!exercise("correction",false,c)) return 1;
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--arcs") {
    if (!exercise("arc_right", false) || !exercise("arc_left", false) ||
        !exercise("arc_right", true)) return 1;
    for (auto c : {Case::blocked, Case::near, Case::unpaired, Case::stale, Case::wrong_turn,
                   Case::stationary, Case::slow, Case::lost_preview})
      if (!exercise("arc_right", false, c)) return 1;
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--late-depth")
    return exercise("arc_right", false, Case::delayed) ? 0 : 1;
  // Each cloud arrives younger than 250 ms, but the preceding one
  // expires before its replacement. No motion is permissible.
  if (argc == 2 && std::string(argv[1]) == "--depth-gap")
    return exercise("arc_left", false, Case::depth_gap) ? 0 : 1;
  if (argc != 1) return 1;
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
