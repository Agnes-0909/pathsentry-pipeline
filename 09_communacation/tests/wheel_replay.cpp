// Offline replay of real C10B observations resampled at visual capture times.
// No ROS graph, publishers or hardware. All coordinates are relative to each run.
#include "ps/odometry.hpp"
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {
struct Run {
  std::map<double, ps::Speed> speeds;
  std::map<double, ps::Pose> visual;
  std::map<double, bool> tracking;
};
void require(bool ok, const char* why) {
  if (!ok) throw std::runtime_error(why);
}

void replay(const std::string& id, const Run& r, double radius) {
  ps::Wheels wheels;
  ps::Fusion fused(radius);
  auto next = r.speeds.begin();
  ps::Pose previous{};
  double last = 0;
  bool initialized = false;
  size_t paired = 0;
  for (auto [t, good] : r.tracking) {
    // One bracketing speed sample after the capture, as available in the delayed VO callback.
    while (next != r.speeds.end() &&
           (next == r.speeds.begin() || std::prev(next)->first < t)) {
      const auto [stamp, speed] = *next++;
      require(wheels.push(stamp, speed), "invalid feedback time or speed");
      if (stamp >= t) break;
    }
    std::optional<ps::Pose> step;
    if (good) {
      const auto p = r.visual.at(t);
      if (initialized) step = ps::relative(previous, p);
      previous = p;
      initialized = true;
    }
    if (last) {
      auto diff = wheels.between(last, t);
      if (diff && step) ++paired;
      // Use a fixed 0.1 px noise proxy. The consistency checks do not use reprojection error.
      fused.update(t-last, diff, step, .1, wheels.stationary(t));
    }
    last = t;
  }
  std::cout << id << " paired=" << paired << " x=" << fused.pose.x << " yaw=" << fused.pose.yaw
            << std::endl;
  require(paired > 100, "insufficient real observations");
  auto expected = id == "A" ? ps::WheelConsistency::zero_conflict :
                  id == "B" ? ps::WheelConsistency::impossible_turn : ps::WheelConsistency::none;
  require(fused.consistency.fault()==expected, "wrong wheel consistency classification");
  if (id == "A") require(fused.pose.x > 1.40, "zero feedback suppressed actual motion");
  if (id == "B") require(std::abs(fused.pose.yaw) < .6, "one-sided feedback corrupted yaw");
  if (id == "C" || id == "D")
    require(std::abs(fused.pose.x - (id == "C" ? 1. : -1.)) < .05, "valid run changed");
}

void boundaries(double radius) {
  using namespace ps;
  WheelConsistency idle(radius), turn(radius), lost(radius), reverse(radius);
  for (int i = 0; i < 18; ++i) {
    // One visual jump, zero-mean jitter and a legitimate minimum-radius arc.
    idle.observe(.1, Pose{}, Pose{i == 5 ? .06 : (i%2 ? .001 : -.001), 0, 0});
    auto delta = arc({.12, .12 / radius}, .1);
    turn.observe(.1, delta, delta);
    lost.observe(.1, Pose{}, i%3 ? std::optional<Pose>({.017, 0, 0}) : std::nullopt);
    reverse.observe(.1, Pose{}, Pose{-.01, 0, 0});
  }
  require(idle.fault() == WheelConsistency::none && turn.fault() == WheelConsistency::none &&
              lost.fault() == WheelConsistency::none, "false wheel exclusion");
  require(reverse.fault() == WheelConsistency::zero_conflict, "missed reverse conflict");
  reverse.observe(.5, {}, {});
  require(reverse.fault() != WheelConsistency::none, "stale data cleared fault");
  Fusion broken(radius);
  for (int i=0; i<10; ++i)
    broken.update(.1, Pose{.004, 0, .06}, Pose{.01, 0, 0}, .1);
  require(!broken.update(.1, Pose{.01,0,0}, {}, .1), "bad wheels used without vision");
}
}

int main(int argc, char** argv) try {
  require(argc==3, "expected CSV and vehicle calibration");
  std::ifstream file(argv[1]);
  std::string row;
  std::getline(file, row);
  std::map<std::string, Run> runs;
  while (std::getline(file, row)) {
    std::istringstream line(row);
    std::vector<std::string> f;
    std::string s;
    while (std::getline(line, s, ',')) f.push_back(s);
    auto& r = runs[f.at(0)];
    double t = std::stoll(f.at(2)) * 1e-9;
    if (f.at(1)=="speed" || f.at(1)=="serial")
      r.speeds.emplace(t, ps::Speed{std::stod(f.at(4)), std::stod(f.at(5))});
    else if (f.at(1)=="visual")
      r.visual.emplace(t, ps::Pose{std::stod(f.at(10)), std::stod(f.at(11)), std::stod(f.at(12))});
    else if (f.at(1)=="fusion")
      r.tracking.emplace(t, std::stoi(f.at(13))!=0);
  }
  ps::Vehicle vehicle(argv[2]);
  boundaries(vehicle.radius);
  for (auto id : {"A","B","C","D"}) replay(id, runs.at(id), vehicle.radius);
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
