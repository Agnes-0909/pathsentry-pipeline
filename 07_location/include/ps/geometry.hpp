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
  double forward, left, height, pitch, yaw, roll, base, width, front, rear, radius, linear_scale,
      yaw_scale;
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
    width = get("width");
    front = get("front");
    rear = get("rear");
    radius = get("min_radius");
    linear_scale = get("wheel_linear_scale");
    yaw_scale = get("wheel_yaw_scale");
    if (height <= 0 || base <= 0 || width <= 0 || front < base || rear < 0 || radius <= 0 ||
        linear_scale <= 0 || yaw_scale == 0)
      throw std::runtime_error("invalid vehicle geometry");
  }
};
}  // namespace ps
