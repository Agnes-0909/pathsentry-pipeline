#pragma once
#include "ps/tracker.hpp"

namespace ps {
// All points in odom, x is the heading at startup. y=0 is immutable.
class Planner {
  const Vehicle& car;
  Route route;
  static constexpr double margin = 0.12;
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
  explicit Planner(const Vehicle& v) : car(v) {}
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
    if (!(std::abs(p.yaw) < 1.1 && std::abs(p.y) < 1.5 && std::isfinite(p.x)) ||
        !clear(p, obstacles))
      return route = {};
    if (!route.empty()) {
      size_t i = nearest(route, p);
      auto error = relative(p, route[i]);
      if (hypot(error.x, error.y) < 0.06 && std::abs(error.yaw) < 0.2 &&
          route.back().x - p.x > 0.7 && !blocked(route, i, obstacles))
        return Route(route.begin() + i, route.end());
    }
    route.clear();
    for (double span : {1.25, 1.7, 2.2}) {
      Route straight{p};
      bend(straight, p.x + span, 0);
      bend(straight, p.x + 4, 0);
      if (!blocked(straight, 0, obstacles)) return route = std::move(straight);
    }
    double first = p.x + 4, last = p.x;
    for (auto q : obstacles) {
      if (q.x < p.x - car.rear - margin || q.x > p.x + 4 || std::abs(q.y) > car.width / 2 + margin)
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
        bend(detour, std::max(p.x + 4, detour.back().x + 0.8), 0);
        if (!blocked(detour, 0, obstacles)) return route = std::move(detour);
      }
    return {};
  }
};
}  // namespace ps
