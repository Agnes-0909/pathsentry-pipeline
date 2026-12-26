#include "ps/stereo.hpp"

#include <future>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ps {
using namespace cv;
namespace {
Mat rotation(Vec3d r) {
  Mat out;
  Rodrigues(r, out);
  return out;
}
Mat values(FileNode node, int n) {
  std::vector<double> a;
  node >> a;
  if (int(a.size()) != n || !checkRange(Mat(a)))
    throw std::runtime_error("bad calibration field " + node.name());
  return Mat(a, true);
}
Mat intrinsic(FileNode node) {
  Mat v = values(node, 4);
  return (Mat_<double>(3, 3) << v.at<double>(0), 0, v.at<double>(2), 0, v.at<double>(1),
          v.at<double>(3), 0, 0, 1);
}
float median(std::vector<float>& data) {
  if (data.empty()) return -1;
  auto mid = data.begin() + data.size() / 2;
  std::nth_element(data.begin(), mid, data.end());
  return *mid;
}
}  // namespace
Stereo::Stereo(const std::string& file, const Vehicle& v) {
  FileStorage f(file, FileStorage::READ);
  if (!f.isOpened()) throw std::runtime_error("missing stereo calibration " + file);
  Mat k1, d1, k2, d2, R, T;
  bool fish = false;
  if (!f["K1"].empty()) {
    if ((int)f["width"] != 1280 || (int)f["height"] != 1088 || (int)f["rotation"] != 90)
      throw std::runtime_error("expected 1280x1088 clockwise 90 calibration");
    fish = (int)f["fisheye"] != 0;
    k1 = intrinsic(f["K1"]);
    k2 = intrinsic(f["K2"]);
    int n = f["D1"].size();
    if (fish ? n != 4 : (n != 4 && n != 5 && n != 8)) throw std::runtime_error("distortion model");
    d1 = values(f["D1"], n);
    d2 = values(f["D2"], n);
    R = values(f["R"], 9).reshape(1, 3);
    T = values(f["T"], 3);
  } else
    throw std::runtime_error("missing GS130W EEPROM parameters");
  baseline = norm(T);
  if (!(baseline > 0.07 && baseline < 0.09 && T.at<double>(0) < -0.07 &&
        norm(R * R.t() - Mat::eye(3, 3, CV_64F)) < 0.001 && determinant(R) > 0.999))
    throw std::runtime_error("invalid R/T or incorrect baseline unit");
  const Size full(1280, 1088), half(640, 544);
  Mat r1, r2, p1, p2, Q;
  if (fish)
    fisheye::stereoRectify(k1, d1, k2, d2, full, R, T, r1, r2, p1, p2, Q, CALIB_ZERO_DISPARITY);
  else
    stereoRectify(k1, d1, k2, d2, full, R, T, r1, r2, p1, p2, Q, CALIB_ZERO_DISPARITY);
  // Fixed virtual pinhole within both FOVs. All downstream geometry uses this K.
  focal = 285.;
  K = (Mat_<double>(3, 3) << focal, 0, 319.5, 0, focal, 271.5, 0, 0, 1);
  auto maps = [&](Mat k, Mat d, Mat r, Mat& x, Mat& y, bool left) {
    k.rowRange(0, 2) *= 0.5;
    k.at<double>(0, 2) -= 0.25;
    k.at<double>(1, 2) -= 0.25;
    Mat a, b;
    if (fish)
      fisheye::initUndistortRectifyMap(k, d, r, K, half, CV_32FC1, a, b);
    else
      initUndistortRectifyMap(k, d, r, K, half, CV_32FC1, a, b);
    if (left) {
      raw_x = a;
      raw_y = b;
    }
    convertMaps(a, b, x, y, CV_16SC2);
  };
  maps(k1, d1, r1, L1, L2, true);
  maps(k2, d2, r2, R1, R2, false);
  Mat axis = (Mat_<double>(3, 3) << 0, 0, 1, -1, 0, 0, 0, -1, 0);
  Mat mount = rotation({0, 0, v.yaw}) * rotation({0, v.pitch, 0}) * rotation({v.roll, 0, 0}) * axis;
  Mat extr = mount * r1.t();
  to_base = Matx33d(extr);
  // Right centre in the original left frame is -R^T T.
  Mat offset = mount * R.t() * T * 0.5;
  origin = Vec3d(v.forward, v.left, v.height) + Vec3d(offset);
}
void Stereo::rectify(const Mat& a, const Mat& b, Mat& l, Mat& r) const {
  if (a.size() != L1.size() || b.size() != a.size() || a.type() != CV_8U || b.type() != CV_8U)
    throw std::invalid_argument("expected 2x640x544 mono8");
  remap(a, l, L1, L2, INTER_LINEAR);
  remap(b, r, R1, R2, INTER_LINEAR);
}
Point3f Stereo::point(float x, float y, float d) const {
  Vec3d p = to_base * (Vec3d(x - 319.5, y - 271.5, focal) * (baseline / d)) + origin;
  return Point3f(p[0], p[1], p[2]);
}
Point2f Stereo::network(int x, int y) const {
  float u = raw_x.at<float>(y, x), v = raw_y.at<float>(y, x);
  return {(2 * v + 1) * 960 / 1088, (1280 - (2 * u + 1) - 169) * 832 / 942};
}

Observation Odometry::estimate(const std::vector<Point3f>& prior, const std::vector<Point2f>& next,
                               double dt) const {
  Observation o;
  if (prior.size() < 16 || prior.size() != next.size() || dt <= 0 || dt > 0.35) return o;
  Mat rv, tv, idx;
  if (!solvePnPRansac(prior, next, st.K, noArray(), rv, tv, false, 80, 1.8, 0.995, idx,
                      SOLVEPNP_EPNP))
    return o;
  o.inliers = idx.rows;
  if (o.inliers < 14 || o.inliers < int(0.50 * prior.size())) return o;
  std::vector<Point3f> good;
  std::vector<Point2f> img, reprojected;
  for (int i = 0; i < idx.rows; i++) {
    int j = idx.at<int>(i);
    good.push_back(prior[j]);
    img.push_back(next[j]);
  }
  auto box = boundingRect(img);
  if (box.width < 110 || box.height < 70) return o;
  solvePnPRefineLM(good, img, st.K, noArray(), rv, tv);
  projectPoints(good, rv, tv, st.K, noArray(), reprojected);
  std::vector<float> residual;
  for (size_t i = 0; i < img.size(); ++i) residual.push_back(norm(img[i] - reprojected[i]));
  o.reprojection = median(residual);
  // PnP describes scene motion. Invert it and change the pivot to the rear axle.
  Matx33d inv = Matx33d(rotation(Vec3d(rv))).t();
  auto A = st.to_base * inv * st.to_base.t();
  auto t = st.origin - A * st.origin - st.to_base * inv * Vec3d(tv);
  double yaw = atan2(A(1, 0), A(0, 0));
  if (!checkRange(tv) || !checkRange(rv) || !(o.reprojection < 1.2) || norm(t) > 0.65 * dt + 0.02 ||
      norm(rv) > 1.5 * dt + 0.02 || std::abs(t[2]) > 0.04)
    return o;
  // For a rolling rear axle, a constant-curvature chord is parallel to the
  // midpoint heading, including on reverse arcs. A moving foreground can
  // dominate PnP despite a small reprojection residual. Report tracking loss
  // on implausible lateral motion; never replace it with a zero increment.
  constexpr double max_lateral_m = .008;  // provisional low-speed X5 calibration
  const double lateral = t[1] * std::cos(yaw / 2) - t[0] * std::sin(yaw / 2);
  if (std::abs(lateral) > max_lateral_m) return o;
  o.step = {t[0], t[1], yaw};
  o.tracking = true;
  return o;
}

// Rectified images can have tens of pixels of parallax at desk distances.
// Seed each corner with a zero-mean normalized correlation search along its
// scanline. LK subsequently refines both x and y without an epipolar constraint.
static int disparitySeed(const Mat& l, const Mat& r, int x, int y) {
  constexpr int half = 4, size = 2 * half + 1, area = size * size;
  constexpr int maxDisp = 100, minDisp = 3;
  if (x < half + minDisp || x >= l.cols - half || y < half || y >= l.rows - half) return 0;
  const int end = std::min(maxDisp, x - half);
  int sum = 0, squares = 0;
  for (int j = -half; j <= half; ++j) {
    const auto* a = l.ptr<uchar>(y + j) + x - half;
    for (int k = 0; k < size; ++k) {
      sum += a[k];
      squares += a[k] * a[k];
    }
  }
  const int variance = area * squares - sum * sum;
  if (variance < 9 * area * area) return 0;
  float scores[maxDisp + 1]{};
  int best = 0;
  for (int d = minDisp; d <= end; ++d) {
    int acc = 0, sq = 0, cross = 0;
    for (int j = -half; j <= half; ++j) {
      const auto* a = l.ptr<uchar>(y + j) + x - half;
      const auto* b = r.ptr<uchar>(y + j) + x - half - d;
      for (int k = 0; k < size; ++k) {
        acc += b[k];
        sq += b[k] * b[k];
        cross += a[k] * b[k];
      }
    }
    const int v = area * sq - acc * acc;
    if (v < 9 * area * area) continue;
    scores[d] = (area * cross - sum * acc) / std::sqrt(float(variance) * v);
    if (scores[d] > scores[best]) best = d;
  }
  if (scores[best] < 0.85f) return 0;
  for (int d = minDisp; d <= end; ++d)
    if (std::abs(d - best) > 2 && scores[d] > scores[best] - 0.03f) return 0;
  return best;
}

Observation Odometry::update(const Mat& l, const Mat& r, double stamp) {
  Observation o;
  double dt = stamp - last;
  std::vector<Point2f> p, q, back;
  std::vector<uchar> ok, rev;
  std::vector<float> error;
  const Size win(17, 17);
  TermCriteria term(TermCriteria::COUNT | TermCriteria::EPS, 16, 0.02);
  std::vector<Mat> left;
  // Seeding the next frame only reads l, independent of temporal tracking.
  auto seeds = std::async(std::launch::async, [l] {
    std::vector<Point2f> corners;
    goodFeaturesToTrack(l, corners, 420, 0.008, 12);
    return corners;
  });
  buildOpticalFlowPyramid(l, left, win, 2);
  if (!pixels.empty() && dt > 0 && dt <= 0.35) {
    calcOpticalFlowPyrLK(previous, left, pixels, q, ok, error, win, 2, term);
    calcOpticalFlowPyrLK(left, previous, q, back, rev, error, win, 2, term);
    std::vector<Point3f> xyz;
    for (size_t i = 0; i < q.size(); ++i)
      if (ok[i] && rev[i] && norm(back[i] - pixels[i]) < 0.85) {
        xyz.push_back(landmarks[i]);
        p.push_back(q[i]);
      }
    o = estimate(xyz, p, dt);
  }
  last = stamp;
  pixels.clear();
  landmarks.clear();
  auto corners = seeds.get();
  p.clear();
  q.clear();
  for (auto pt : corners) {
    int d = disparitySeed(l, r, cvRound(pt.x), cvRound(pt.y));
    if (d == 0) continue;
    p.push_back(pt);
    q.emplace_back(pt.x - d, pt.y);
  }
  if (!p.empty()) {
    back = p;
    const Size stereo_window(11, 11);
    calcOpticalFlowPyrLK(l, r, p, q, ok, error, stereo_window, 0, term, OPTFLOW_USE_INITIAL_FLOW);
    calcOpticalFlowPyrLK(r, l, q, back, rev, error, stereo_window, 0, term, OPTFLOW_USE_INITIAL_FLOW);
    std::vector<float> vertical;
    for (size_t i = 0; i < p.size(); ++i) {
      double d = p[i].x - q[i].x;
      if (!ok[i] || !rev[i] || d < 3 || d > 100 || norm(back[i] - p[i]) > 0.8) continue;
      float dy = std::abs(q[i].y - p[i].y);
      vertical.push_back(dy);
      if (dy > 1.5) continue;
      pixels.push_back(p[i]);
      double z = st.focal * st.baseline / d;
      landmarks.emplace_back((p[i].x - 319.5) * z / st.focal, (p[i].y - 271.5) * z / st.focal, z);
    }
    o.vertical = median(vertical);
  }
  o.matches = pixels.size();
  if (o.matches < 16 || o.vertical < 0 || o.vertical > 1.0) o.tracking = false;
  previous = std::move(left);
  return o;
}
}  // namespace ps
