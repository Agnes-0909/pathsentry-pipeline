#pragma once
#include <array>
#include <fstream>
#include <sstream>
#include <opencv2/imgproc.hpp>
#include "ps/depth.hpp"
#include "ps/planning.hpp"

namespace course {
using namespace ps;
struct Solid {
  double x0, x1, half_width, height;
};
constexpr Solid box{2.08, 2.38, .15, .16};
constexpr Solid wall{4.0, 4.05, 1.20, .40};
constexpr double goal = 3.50;

// Actual static background sampled by the X5. Replay the measured front
// before the vehicle moves. Further views use the estimated solid above.
class Room {
  std::array<Route,42> scans;
 public:
  explicit Room(const std::string& path) {
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in,line) || line!="frame,observed,x_m,y_m,z_m")
      throw std::runtime_error("course cells header");
    while (std::getline(in,line)) {
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream row(line);
      int id,observed;
      double x,y,z;
      if (!(row>>id>>observed>>x>>y>>z) || !observed || !std::isfinite(x+y+z))
        throw std::runtime_error("invalid course cell");
      scans.at(id-1).push_back({x,y,0});
    }
    for (const auto& scan : scans)
      if (scan.empty()) throw std::runtime_error("missing room scan");
  }
  const Route& scan(size_t i) const { return scans[i%scans.size()]; }
  void add_background(Scene& scene, Pose p, size_t i) const {
    if (p.x < .01) scene.obstacles.clear();
    for (auto cell : scan(i)) {
      auto q = relative(p,cell);
      if (p.x >= .01 && (std::abs(cell.y)<.28 || q.x<.25 || q.x>=2.5 ||
                          std::abs(q.y)>1.09*(q.x-.20))) continue;
      scene.obstacles.emplace_back(q.x,q.y,.10);
    }
  }
};

// The only scene information provided to depth projection is ideal disparity.
// No object coordinates, turn sign or precomputed trajectory go to the planner.
class RangeCamera {
  Stereo stereo;
  Depth depth;
  cv::Mat rays = cv::Mat(272, 320, CV_32FC3);
 public:
  RangeCamera(const Vehicle& v, const std::string& intrinsics)
      : stereo(intrinsics, v), depth(stereo) {
    for (int y = 0; y < rays.rows; ++y)
      for (int x = 0; x < rays.cols; ++x) {
        cv::Vec3d a = stereo.to_base * cv::Vec3d(2*x-319., 2*y-271., stereo.focal) / stereo.focal;
        rays.at<cv::Vec3f>(y,x) = a;
      }
  }
  Scene observe(Pose p) {
    const auto o = compose(p, {stereo.origin[0], stereo.origin[1], 0});
    const double h = stereo.origin[2], c = cos(p.yaw), s = sin(p.yaw);
    cv::Mat d(rays.size(), CV_32F, cv::Scalar(-2));
    // Match the projection lattice in Depth::project. Rendering unused rays
    // in this same loop would delay both sensor delivery and PTY feedback.
    for (int y = 1; y < d.rows - 1; y += 2) {
      const auto* ray = rays.ptr<cv::Vec3f>(y);
      auto* out = d.ptr<float>(y);
      for (int x = 65; x < d.cols - 1; x += 2) {
        auto a = ray[x];
        const double dx = c*a[0] - s*a[1], dy = s*a[0] + c*a[1], dz = a[2];
        double t = dz < 0 ? -h/dz : 10.;  // ground
        for (auto b : {box, wall}) {
          // Enter an axis-aligned solid through its first visible face.
          double entry = 0., exit = t;
          auto slab = [&](double origin, double direction, double lo, double hi) {
            if (std::abs(direction) < 1.e-9) return origin >= lo && origin <= hi;
            double u = (lo-origin)/direction, v = (hi-origin)/direction;
            entry = std::max(entry, std::min(u,v));
            exit = std::min(exit, std::max(u,v));
            return exit >= entry;
          };
          if (slab(o.x,dx,b.x0,b.x1) && slab(o.y,dy,-b.half_width,b.half_width) &&
              slab(h,dz,0,b.height)) t = entry;
        }
        if (t > 0) out[x] = static_cast<float>(stereo.focal*stereo.baseline/t);
      }
    }
    return depth.project(d, {});
  }
};

// Independent score using the full solid and oriented body, not the sparse
// visible points or a rear-axle-to-centre distance.
inline double gap(const Vehicle& v, Pose p, Solid b) {
  using P = cv::Point2f;
  std::vector<P> body, object;
  for (auto corner : {Pose{-v.rear,-v.width/2}, Pose{v.front,-v.width/2},
                      Pose{v.front,v.width/2}, Pose{-v.rear,v.width/2}}) {
    auto q = compose(p, corner);
    body.emplace_back(q.x, q.y);
  }
  object = {P(b.x0,-b.half_width), P(b.x1,-b.half_width),
            P(b.x1,b.half_width), P(b.x0,b.half_width)};
  std::vector<P> overlap;
  if (cv::intersectConvexConvex(body, object, overlap) > 0) return 0;
  double result = 10;
  for (auto q : body) result = std::min(result, -cv::pointPolygonTest(object,q,true));
  for (auto q : object) result = std::min(result, -cv::pointPolygonTest(body,q,true));
  return result;
}
}  // namespace course
