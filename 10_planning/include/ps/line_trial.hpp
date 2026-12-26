#pragma once
#include "ps/planning.hpp"

namespace ps {
// One fixed outbound task. Odom stays at the original rear axle, including
// while the box moves out of view. Never restart after the terminal stop.
class LineTrial {
 public:
  const double goal;
  explicit LineTrial(const Vehicle& car, double end = 5.5) : goal(end), planner(car, goal, .05) {
    if (!std::isfinite(end) || end < 1. || end > 5.5) throw std::invalid_argument("invalid goal");
  }
  bool finished() const { return reached; }
  Route plan(Pose p, const Route& world) {
    if (terminal) return {};
    if (!(p.x >= -.05 && p.x <= goal + .10 && std::abs(p.y) <= .95 &&
          std::abs(p.yaw) < 1.1) || !planner.clear(p, world))
      return {};
    // At 0.08 m/s budget 250 ms of pose age and 100 ms of virtual
    // chassis lag (2.8 cm). Keep the goal fixed in the start frame.
    constexpr double stop_lead = .030;
    if (p.x >= goal - stop_lead) {
      terminal = true;
      reached = std::abs(p.y) <= .05 && std::abs(p.yaw) <= 5 * rad &&
                planner.clear({goal, 0, 0}, world);
      return {};
    }
    // A single view only exposes the near face. Reserve the estimated depth
    // of a stationary carton and the unobserved edges before committing to a
    // short return. Retain this footprint when it leaves the field of view.
    if (carton.empty()) {
      double face = goal;
      for (auto q : world)
        if (q.x > p.x && std::abs(q.y) < .20) face = std::min(face, q.x);
      if (face < goal) {
        double lo = .20, hi = -.20;
        for (auto q : world)
          if (q.x >= face && q.x <= face+.12 && std::abs(q.y)<.28) {
            lo = std::min(lo,q.y);
            hi = std::max(hi,q.y);
          }
        lo = std::min(-.15,lo-.04);
        hi = std::max(.15,hi+.04);
        for (int i=0; i<=8; ++i) {
          const double x = face+.04*i;
          carton.push_back({x,lo,0});
          carton.push_back({x,hi,0});
          carton.push_back({x,(lo+hi)/2,0});
        }
      }
    }
    Route merged = world;
    merged.insert(merged.end(),carton.begin(),carton.end());
    return planner.plan(p, merged);
  }
 private:
  Planner planner;
  Route carton;
  bool terminal = false, reached = false;
};
}  // namespace ps
