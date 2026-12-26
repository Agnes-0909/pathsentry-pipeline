#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include "arc_depth_window.hpp"
#include "../include/ps/steering_fit.hpp"

// Rear axle, x forward along the original heading, y positive left.
// This state is private to a single, attended, obstacle-free measurement.
struct ReturnWindow {
  struct Pose { double x, y, yaw; };
  struct Pair {
    uint64_t frame = 0;
    bool depth = false, pose = false;
    Pose p{};
  };
  std::map<int64_t,Pair> pending;
  ArcDepthWindow paired;
  Pose current{};
  uint64_t hardware = 0, frame = 0;
  int count = 0;
  bool returning = false, failed = false;

  bool reject() { failed=true; return false; }
  bool observe(int64_t stamp, int64_t now, uint64_t seq, const Pose* pose) {
    if (failed || !seq || seq <= frame || stamp <= paired.last) return reject();
    auto& item = pending[stamp];
    if ((item.frame && item.frame!=seq) || (pose ? item.pose : item.depth))
      return reject();
    item.frame=seq;
    if (pose) {
      item.p=*pose;
      item.pose=true;
    } else item.depth=true;
    if (item.pose && item.depth) {
      if (!paired.observe(stamp,now)) return reject();
      current=item.p;
      frame=seq;
      ++count;
      pending.erase(pending.begin(),pending.upper_bound(stamp));
    }
    if (pending.size()>4) failed=true;
    return !failed;
  }
  bool ready(int64_t now) const {
    return !failed && count>=5 && paired.ready(now);
  }
  bool centred() const {
    return std::hypot(current.x,current.y)<.010 && std::abs(current.yaw)<.025;
  }
  // One small heading perturbation, then pure pursuit of the original y=0
  // with a 20 cm forward target. Never start the perturbation a second time.
  double command(double raw_travel, double previous) {
    if (raw_travel>=.09 || current.x>=.09 || current.yaw>=.14) returning=true;
    if (!returning) return .12;
    constexpr double lookahead=.20;
    const double lateral=-lookahead*std::sin(current.yaw)-current.y*std::cos(current.yaw);
    const double yaw_rate=.08*2*lateral/(lookahead*lookahead+current.y*current.y);
    const double fit=ps::fitted_turn(yaw_rate);
    return std::round(std::clamp(fit,previous-.06,previous+.06)*1000.)*.001;
  }
};
