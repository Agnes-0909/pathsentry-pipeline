#pragma once
#include "ps/planning.hpp"

namespace ps {
// Diagnostic only. Points are in base_link at one exposure. "no_hit" describes
// the supplied cloud, never the completeness of the sensor or permission to move.
enum class Window { unknown, hit, no_hit };
inline Window straight_window(const Planner& planner, const Route& points, bool observed) {
  if (!observed) return Window::unknown;
  for (auto p : points)
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return Window::unknown;
  // Swept footprint for a fixed heading, including start and end. Reuse the
  // same body margins as the full planner. No route is selected or cached.
  for (int i = 0; i <= 12; ++i)
    if (!planner.clear({i * .025, 0, 0}, points)) return Window::hit;
  return Window::no_hit;
}
}  // namespace ps
