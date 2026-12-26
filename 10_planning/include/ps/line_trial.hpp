#pragma once
#include "ps/planning.hpp"

namespace ps {
// One fixed outbound task. Odom stays at the original rear axle, including
// while the box moves out of view. Never restart after the terminal stop.
class LineTrial {
 public:
  const double goal;
  explicit LineTrial(const Vehicle& car, double end = 5.5, bool arc_preview = false)
      : goal(end), vehicle(car), preview(arc_preview), planner(car, goal, .05) {
    if (!std::isfinite(end) || end < 1. || end > 5.5) throw std::invalid_argument("invalid goal");
    if (preview && (!vehicle.mock || goal != 3.5))
      throw std::invalid_argument("arc_preview requires mock geometry and a 3.5 m goal");
  }
  Speed track(Pose p, const Route& path) const {
    if (path.empty()) return {};
    // Extend the tangent only for steering. The plan and stop stay at goal.
    // Keep the full lookahead on approach, then shorten it smoothly on
    // the return so the controller has time to settle back on y=0.
    const double remaining = goal-p.x;
    const double ahead = preview ? .20+.08*std::clamp((remaining-.80)/.50,0.,1.) : .28;
    auto u = remaining < ahead
                 ? pursuit(vehicle,p,{p,{p.x+ahead,0,0}},ahead)
                 : pursuit(vehicle,p,path,ahead);
    if (!preview || !u.w) return u;
    // Single-speed fit, restricted to preview. Blend the nominal curvature
    // gain with the observed ratio to avoid extrapolating the full correction.
    constexpr double nominal_radius = .08/.15;
    const double observed_radius = u.w < 0 ? .3329 : .5847;
    const double gain = .5 + .5 * nominal_radius/observed_radius;
    const double limit = std::min(.15,u.v/vehicle.radius);
    return {u.v,std::clamp(u.w/gain,-limit,limit)};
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
  const Vehicle& vehicle;
  const bool preview;
  Planner planner;
  Route carton;
  bool terminal = false, reached = false;
};
}  // namespace ps
