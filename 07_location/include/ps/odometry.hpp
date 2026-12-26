#pragma once
#include <deque>
#include <optional>

#include "geometry.hpp"

namespace ps {
struct Speed {
  double v = 0, w = 0;
};
inline Pose arc(Speed u, double dt) {
  const double a = u.w * dt / 2;
  double d = u.v * dt * (std::abs(a) < 1e-8 ? 1 : sin(a) / a);
  return {d * cos(a), d * sin(a), 2 * a};
}

// Integrate by feedback timestamps, never by the nominal ROS timer period.
// Retain a short trajectory so vision latency does not introduce a phase error.
class Wheels {
  struct Sample {
    double t;
    Pose pose;
    Speed speed;
  };
  std::deque<Sample> history;
  Pose current;

 public:
  Pose pose() const { return current; }
  bool push(double t, Speed u) {
    if (!std::isfinite(t) || t <= 0 || !(std::abs(u.v) < 1 && std::abs(u.w) < 2)) return false;
    if (!history.empty()) {
      auto last = history.back();
      double dt = t - last.t;
      if (dt <= 0) return false;
      if (dt > 0.25)
        history.clear();
      else
        current = compose(current, arc({(u.v + last.speed.v) / 2, (u.w + last.speed.w) / 2}, dt));
    }
    history.push_back({t, current, u});
    while (t - history.front().t > 2.0) history.pop_front();
    return true;
  }
  std::optional<Pose> at(double t) const {
    if (history.empty() || t < history.front().t || t - history.back().t > 0.10) return {};
    auto b = std::upper_bound(history.begin(), history.end(), t,
                              [](double time, const Sample& s) { return time < s.t; });
    const auto& a = *(b - 1);
    if (b == history.end()) return compose(a.pose, arc(a.speed, t - a.t));
    const double s = (t - a.t) / (b->t - a.t);
    return compose(a.pose, arc({a.speed.v + (b->speed.v - a.speed.v) * s / 2,
                                a.speed.w + (b->speed.w - a.speed.w) * s / 2},
                               t - a.t));
  }
  bool stationary(double t) const {
    // A single extrapolated zero sample cannot establish a stop.
    if (history.empty() || t - history.back().t > 0.08) return false;
    int samples = 0;
    for (auto i = history.rbegin(); i != history.rend(); ++i) {
      if (i->t > t) continue;
      if (i->speed.v != 0 || i->speed.w != 0) return false;
      if (++samples >= 4 && t - i->t >= 0.15) return true;
    }
    return false;
  }
  std::optional<Pose> between(double from, double to) const {
    auto a = at(from), b = at(to);
    if (!a || !b || to <= from) return {};
    return relative(*a, *b);
  }
};

using Matrix = cv::Matx33d;
inline Matrix diag(double x, double y, double z) { return Matrix(x, 0, 0, 0, y, 0, 0, 0, z); }

// A healthy serial stream alone does not establish that the wheels are observable.
// Latch contradictions for this trajectory. Reacquiring a sensor cannot repair
// displacement already missed. Continue to expose raw wheel odometry separately.
class WheelConsistency {
 public:
  enum Fault { none, zero_conflict, impossible_turn };

  explicit WheelConsistency(double min_radius) : radius(min_radius) {
    if (!(radius > 0 && std::isfinite(radius))) throw std::invalid_argument("invalid turn radius");
  }
  Fault fault() const { return problem; }
  void observe(double dt, std::optional<Pose> wheel, std::optional<Pose> vision) {
    if (problem != none) return;
    if (!wheel || !(dt > 0 && dt <= .35)) {
      samples.clear();
      span = 0;
      return;
    }
    samples.push_back({dt, *wheel, vision});
    span += dt;
    while (span > .60 || samples.size() > 64) {
      span -= samples.front().dt;
      samples.pop_front();
    }
    if (span < .35 || samples.size() < 3) return;
    double travel = 0, turn = 0, rotation = 0, visual_x = 0;
    size_t forward = 0, backward = 0, turning = 0;
    bool continuous = true;
    for (const auto& s : samples) {
      travel += std::hypot(s.wheel.x, s.wheel.y);
      turn += s.wheel.yaw;
      rotation += std::abs(s.wheel.yaw);
      turning += std::abs(s.wheel.yaw) > .008;
      if (!s.vision) {
        continuous = false;
        continue;
      }
      visual_x += s.vision->x;
      forward += s.vision->x > .002;
      backward += s.vision->x < -.002;
    }
    // The physical curvature bound has an angular allowance for encoder
    // quantisation. Do not diagnose a single noisy speed or VO sample.
    if (turning >= 3 && std::abs(turn) > travel / radius + .10)
      problem = impossible_turn;
    else if (continuous && travel < .001 && rotation < .008 &&
             ((forward >= 3 && visual_x > .025) || (backward >= 3 && visual_x < -.025)))
      problem = zero_conflict;
  }

 private:
  struct Sample { double dt; Pose wheel; std::optional<Pose> vision; };
  std::deque<Sample> samples;
  double radius, span = 0;
  Fault problem = none;
};

// Relative-motion EKF: wheel increment is the prior. Condition on independent
// visual motion in the same interval, then propagate global SE(2) uncertainty.
// A relative observation cannot remove uncertainty accumulated before that interval.
struct Fusion {
  explicit Fusion(double radius = .35) : consistency(radius) {}
  WheelConsistency consistency;
  Pose pose;
  Speed speed;
  Matrix covariance = Matrix::zeros();
  bool rejected = false;
  bool update(double dt, std::optional<Pose> wheel, std::optional<Pose> vision, double error,
              bool stationary = false) {
    rejected = false;
    speed = {};
    consistency.observe(dt, wheel, vision);
    if (consistency.fault() != WheelConsistency::none) wheel.reset();
    if (!(dt > 0 && dt <= 0.35) || (!wheel && !vision)) return false;
    Pose step = wheel ? *wheel : *vision;
    double ds = hypot(step.x, step.y);
    Matrix Q = diag(pow(0.001 + ds * 0.10, 2), pow(0.001 + ds * 0.08, 2),
                    pow(0.004 + std::abs(step.yaw) * 0.20, 2));
    double sigma = 0.0015 + std::clamp(error, 0., 2.) * 0.008;
    Matrix V = diag(sigma * sigma, sigma * sigma, 0.5 * sigma * sigma);
    if (!wheel)
      Q = V;
    else if (vision) {
      cv::Vec3d diff(vision->x - step.x, vision->y - step.y, wrap(vision->yaw - step.yaw));
      const auto inv = (Q + V).inv();
      if (diff.dot(inv * diff) < 16.27) {
        if (stationary && ds == 0 && step.yaw == 0) return true;
        auto G = Q * inv;
        auto change = G * diff;
        step.x += change[0];
        step.y += change[1];
        step.yaw += change[2];
        Q = (Matrix::eye() - G) * Q;
      } else {
        rejected = true;
        Q *= 4;
      }
    }
    double c = cos(pose.yaw), s = sin(pose.yaw);
    Matrix F(1, 0, -s * step.x - c * step.y, 0, 1, c * step.x - s * step.y, 0, 0, 1);
    Matrix B(c, -s, 0, s, c, 0, 0, 0, 1);
    covariance = F * covariance * F.t() + B * Q * B.t();
    pose = compose(pose, step);
    speed = {step.x / dt, step.yaw / dt};
    return true;
  }
};
}  // namespace ps
