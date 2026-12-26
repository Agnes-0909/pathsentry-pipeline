#pragma once
#include "ps/tracker.hpp"
#include <limits>

namespace ps {
// All points in odom, x is the heading at startup. y=0 is immutable.
class Planner {
  const Vehicle& car;
  Route route;
  double margin, goal;
  static constexpr double spacing = 0.025;
  bool blocked(const Route& path, size_t start, const Route& obstacles) const {
    for (size_t i = start; i < path.size(); i++) {
      if (i > 0) {
        const Pose d = relative(path[i - 1], path[i]);
        if (std::abs(d.yaw) * car.radius > hypot(d.x, d.y) + 1e-7) return true;
      }
      if (!clear(path[i], obstacles)) return true;
    }
    return false;
  }
  // Quintic Hermite lateral displacement. Ends parallel to the original
  // line with zero second derivative at both ends.
  static void bend(Route& path, double x, double y) {
    Pose a = path.back();
    double length = x - a.x;
    if (length <= 0) return;
    double slope = tan(a.yaw);
    int n = int(ceil(length / spacing));
    for (int i = 1; i <= n; i++) {
      double s = double(i) / n, u = 1 - s;
      double f = s * s * s * (10 - 15 * s + 6 * s * s), g = s * u * u * u * (1 + 3 * s);
      double df = 30 * s * s * u * u, dg = u * u * (1 + 2 * s - 15 * s * s);
      path.push_back({a.x + length * s, a.y + (y - a.y) * f + length * slope * g,
                      atan((y - a.y) * df / length + slope * dg)});
    }
  }

 public:
  explicit Planner(const Vehicle& v, double goal_x = std::numeric_limits<double>::infinity(),
                   double extra_margin = 0)
      : car(v), margin(.12 + extra_margin), goal(goal_x) {
    if (!(goal > 0 && extra_margin >= 0 && std::isfinite(margin)))
      throw std::invalid_argument("invalid planning limits");
  }
  bool clear(Pose p, const Route& obstacles) const {
    for (auto b : obstacles) {
      if (std::abs(b.x - p.x) > car.front + car.rear + car.width + 2 * margin) continue;
      auto q = relative(p, b);
      if (q.x >= -car.rear - margin && q.x <= car.front + margin &&
          std::abs(q.y) <= car.width / 2 + margin)
        return false;
    }
    return true;
  }
  Route plan(Pose p, const Route& obstacles) {
    if (!(std::abs(p.yaw) < 1.1 && std::abs(p.y) < 1.5 && std::isfinite(p.x) && p.x < goal) ||
        !clear(p, obstacles))
      return route = {};
    if (!route.empty()) {
      size_t i = nearest(route, p);
      auto error = relative(p, route[i]);
      if (hypot(error.x, error.y) < 0.06 && std::abs(error.yaw) < 0.2 &&
          (route.back().x - p.x > 0.7 || std::abs(route.back().x - goal) < 1.e-8) &&
          !blocked(route, i, obstacles))
        return Route(route.begin() + i, route.end());
    }
    route.clear();
    const double horizon = std::min(goal, p.x + 4);
    // Stop the path at the goal, not the obstacle list. The car's nose and
    // safety margin extend beyond the final rear-axle pose.
    if (horizon == goal && !clear({goal, 0, 0}, obstacles)) return {};
    for (double span : {1.25, 1.7, 2.2}) {
      Route straight{p};
      bend(straight, std::min(p.x + span, horizon), 0);
      bend(straight, horizon, 0);
      if (!blocked(straight, 0, obstacles)) return route = std::move(straight);
    }
    double first = horizon, last = p.x;
    for (auto q : obstacles) {
      if (q.x < p.x - car.rear - margin || q.x > horizon || std::abs(q.y) > car.width / 2 + margin)
        continue;
      first = std::min(first, q.x);
      last = std::max(last, q.x);
    }
    const double end = first - car.front - margin;
    if (end <= p.x + 0.1) return {};
    for (double offset : {0.34, 0.46, 0.60, 0.75, 0.90})
      for (double sign : {1., -1.}) {
        Route detour{p};
        const double y = offset * sign;
        bend(detour, end, y);
        bend(detour, last + car.rear + margin, y);
        bend(detour, detour.back().x + 1.2 + offset, 0);
        if (detour.back().x > goal) continue;
        bend(detour, std::min(goal, std::max(horizon, detour.back().x + 0.8)), 0);
        if (!blocked(detour, 0, obstacles)) return route = std::move(detour);
      }
    // A long straight section alongside the object can leave too little
    // space to rejoin. Search earlier, smooth returns checked against the
    // whole swept body, including the far corner of the box.
    if (std::isfinite(goal) && goal == horizon && end > p.x + .5) {
      const double settle = goal - .32;
      for (double offset : {.54, .58, .62, .66, .70, .76})
        for (double span : {1.08, 1.04, 1.12, 1.16, 1.20, 1.24})
          for (double sign : {1., -1.}) {
            if (settle - span < end) continue;
            Route path{p};
            if (p.x < .30 && std::abs(p.y) < .01 && std::abs(p.yaw) < .02)
              bend(path,.30,0);
            bend(path,end,sign*offset);
            bend(path,settle-span,sign*offset);
            bend(path,settle,0);
            bend(path,goal,0);
            if (!blocked(path,0,obstacles)) return route = std::move(path);
          }
    }
    return {};
  }
};
}  // namespace ps
