// Replay only X5 timing. The poses, obstacle map and actuation below are ideal.
// No ROS graph, serial device, or live motor command is involved.
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string_view>

#include "ps/planning.hpp"

namespace {
using namespace ps;
struct Timing {
  int64_t capture, arrival;
};
using Trace = std::vector<Timing>;

void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

Trace load(const char* path) {
  std::ifstream in(path);
  std::string line;
  std::getline(in, line);
  require(line == "capture_ns,arrival_ns", "unexpected timing header");
  Trace frames;
  while (std::getline(in, line)) {
    Timing t{};
    char comma, extra;
    std::istringstream row(line);
    require((row >> t.capture >> comma >> t.arrival) && comma == ',' && !(row >> extra),
            "bad timing row");
    require(t.arrival >= t.capture && t.arrival - t.capture < 350000000, "stale preview");
    if (frames.empty()) {
      require(t.capture == 0, "missing timing origin");
    } else {
      const auto& last = frames.back();
      require(t.capture > last.capture && t.arrival > last.arrival, "out of order preview");
      require(t.arrival - last.capture <= 350000000, "expired previous preview");
    }
    frames.push_back(t);
  }
  require(!frames.empty(), "empty timing trace");
  return frames;
}

void simulate(const Vehicle& car, const Trace& frames, const char* name, Pose p,
              const Route& obstacles) {
  Planner planner(car);
  const double goal = obstacles.empty() ? 1.5 : 4.5;
  const double initial = p.y;
  std::vector<Pose> captured;
  int64_t now = 0;
  Speed u;
  double peak = std::abs(initial);
  bool passed_short = false, passed_metre = false;
  auto advance = [&](int64_t t) {
    require(t >= now, "time reversal");
    p = compose(p, arc(u, (t - now) * 1.e-9));
    now = t;
    peak = std::max(peak, std::abs(p.y));
    require(planner.clear(p, obstacles), "collision at sampled pose");
    if (!passed_short && p.x >= .30) {
      passed_short = true;
      std::cout << name << " at_30cm_y_mm=" << p.y * 1000 << " yaw_deg=" << p.yaw / rad << '\n';
    }
    if (!passed_metre && p.x >= 1.) {
      passed_metre = true;
      std::cout << name << " at_1m_y_mm=" << p.y * 1000 << " yaw_deg=" << p.yaw / rad << '\n';
    }
  };
  // Several exposures may precede one arrival. Hold the last command until
  // delivery, then compute the next command using the pose at that exposure.
  for (size_t i = 0; i < frames.size() && p.x < goal; ++i) {
    while (captured.size() < frames.size() && frames[captured.size()].capture <= frames[i].arrival) {
      advance(frames[captured.size()].capture);
      captured.push_back(p);
    }
    advance(frames[i].arrival);
    auto obs = captured.at(i);
    u = pursuit(car, obs, planner.plan(obs, obstacles));
    require(u.v > 0 && u.v <= .08 && std::abs(u.w) <= u.v / car.radius + 1.e-6,
            "invalid simulated command");
    if (!i && initial) {
      require(u.w * initial < 0, "first correction has wrong sign");
      std::cout << name << " first_radps=" << u.w << '\n';
    }
  }
  std::cout << name << " x=" << p.x << " y_mm=" << p.y * 1000 << " yaw_deg=" << p.yaw / rad
            << " peak_mm=" << peak * 1000 << '\n';
  require(p.x >= goal && std::abs(p.y) < .01 && std::abs(p.yaw) < rad, "failed to rejoin");
  if (!obstacles.empty()) require(peak > .29, "insufficient bypass");
  else if (!initial) require(peak < 1.e-8, "straight path drift");
  else require(peak < .05, "excessive correction overshoot");
}
}  // namespace

int main(int argc, char** argv) try {
  const bool line = argc == 4 && std::string_view(argv[3]) == "--line";
  require(argc == 3 || line, "expected preview timing CSV and vehicle YAML [--line]");
  const auto frames = load(argv[1]);
  Vehicle car(argv[2]);
  simulate(car, frames, "straight", {}, {});
  simulate(car, frames, "left", {0, .03, 3 * rad}, {});
  simulate(car, frames, "right", {0, -.03, -3 * rad}, {});
  if (line) {
    // Seed with the estimated final error after the four fixed pulses. Only
    // this initial error and the preview timing come from real observations.
    simulate(car, frames, "pulse_error", {0, -.00474, -1.08 * rad}, {});
    return 0;
  }
  simulate(car, frames, "bypass", {},
           {{1.8, 0}, {1.8, .06}, {1.8, -.06}, {2, 0}, {2, .06}, {2, -.06}});
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
