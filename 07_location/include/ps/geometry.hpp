#pragma once
#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>

namespace ps {
constexpr double rad = CV_PI / 180;
inline double wrap(double a) { return std::remainder(a, 2 * CV_PI); }
struct Pose {
  double x = 0, y = 0, yaw = 0;
};
inline Pose compose(Pose a, Pose b) {
  double c = cos(a.yaw), s = sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw)};
}
inline Pose relative(Pose a, Pose b) {
  double c = cos(a.yaw), s = sin(a.yaw);
  return {c * (b.x - a.x) + s * (b.y - a.y), -s * (b.x - a.x) + c * (b.y - a.y),
          wrap(b.yaw - a.yaw)};
}
struct Vehicle {
  bool mock;
  double forward, left, height, pitch, yaw, roll;
  double base, track, diameter, width, front, rear, radius;
  double linear_scale, yaw_scale;
  explicit Vehicle(const std::string& filename) {
    cv::FileStorage f(filename, cv::FileStorage::READ);
    auto get = [&](const char* key) {
      auto n = f[key];
      if (!(n.isReal() || n.isInt()) || !std::isfinite(n.real()))
        throw std::runtime_error(std::string("bad vehicle parameter: ") + key);
      return n.real();
    };
    mock = get("mock") != 0;
    forward = get("forward");
    left = get("left");
    height = get("height");
    pitch = get("pitch_down_deg") * rad;
    yaw = get("yaw_left_deg") * rad;
    roll = get("roll_deg") * rad;
    base = get("wheelbase");
    track = get("wheel_track");
    diameter = get("wheel_diameter");
    const double min_angle = get("right_wheel_min_rad");
    const double max_angle = get("right_wheel_max_rad");
    width = get("width");
    front = get("front");
    rear = get("rear");
    radius = get("min_radius");
    linear_scale = get("wheel_linear_scale");
    yaw_scale = get("wheel_yaw_scale");
    if (height <= 0 || base <= 0 || track <= 0 || diameter <= 0 || width < track ||
        front < base + diameter / 2 || rear < diameter / 2 || radius <= track / 2 ||
        min_angle <= -CV_PI / 2 || min_angle >= 0 || max_angle <= 0 || max_angle >= CV_PI / 2 ||
        linear_scale <= 0 || yaw_scale == 0)
      throw std::runtime_error("invalid vehicle geometry");

    // L150 maps signed rear-axle radius R to the right wheel via
    // tan(angle) = wheelbase / (R + track/2). Use one feasible bound for both turns.
    radius = std::max({radius, base / std::tan(max_angle) - track / 2,
                       base / std::tan(-min_angle) + track / 2});
  }
};
}  // namespace ps
