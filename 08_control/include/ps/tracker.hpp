#pragma once
#include <vector>

#include "ps/odometry.hpp"

namespace ps {
using Route = std::vector<Pose>;
inline size_t nearest(const Route& path, Pose p) {
  double best = 1.e9;
  size_t k = 0;
  for (size_t i = 0; i < path.size(); i++) {
    const double d = hypot(p.x - path[i].x, p.y - path[i].y);
    if (d < best) {
      k = i;
      best = d;
    }
  }
  return k;
}

// Pure pursuit at the rear axle. C10B consumes body speed and yaw rate.
inline Speed pursuit(const Vehicle& car, Pose p, const Route& path, double lookahead = .28) {
  if (path.empty()) return {};
  size_t i = nearest(path, p);
  Pose target;
  do {
    target = relative(p, path[i++]);
  } while (i < path.size() && hypot(target.x, target.y) < lookahead);
  if (target.x < 0.05) return {};
  double k = 2 * target.y / (target.x * target.x + target.y * target.y);
  k = std::clamp(k, -1 / car.radius, 1 / car.radius);
  const double v = std::min(0.08, 0.30 / (std::abs(k) + 1.e-6));
  return {v, v * k};
}
}  // namespace ps
