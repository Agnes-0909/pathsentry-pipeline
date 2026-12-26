#pragma once
#include <algorithm>

namespace ps {
// Two single-speed arc fits (GS130W VO, nominal 0.08 m/s). Blend with unit
// gain to avoid full extrapolation. Only the bounded trial and preview opt in.
inline double fitted_turn(double request, double limit = .15) {
  constexpr double nominal_radius = .08/.15;
  const double observed_radius = request < 0 ? .3329 : .5847;
  const double gain = .5 + .5 * nominal_radius/observed_radius;
  return std::clamp(request/gain,-limit,limit);
}
}  // namespace ps
