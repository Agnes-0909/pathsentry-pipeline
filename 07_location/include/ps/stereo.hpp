#pragma once
#include <opencv2/calib3d.hpp>
#include <vector>

#include "geometry.hpp"

namespace ps {
struct Observation {
  bool tracking = false;
  int inliers = 0, matches = 0;
  float vertical = -1, reprojection = -1;
  Pose step;
};
struct Stereo {
  explicit Stereo(const std::string& file, const Vehicle& vehicle);
  cv::Mat K, L1, L2, R1, R2;
  cv::Matx33d to_base;
  cv::Vec3d origin;
  double focal, baseline;
  void rectify(const cv::Mat& left, const cv::Mat& right, cv::Mat& l, cv::Mat& r) const;
  // Unproject a rectified pixel and disparity into the rear axle coordinates.
  cv::Point3f point(float x, float y, float disparity) const;
  // Map rectified pixel to the H2 left input, accounting for CW rotation and crop.
  cv::Point2f network(int x, int y) const;

 private:
  cv::Mat raw_x, raw_y;
};
class Odometry {
 public:
  explicit Odometry(const Stereo& s) : st(s) {}
  Observation update(const cv::Mat& left, const cv::Mat& right, double stamp);
  Observation estimate(const std::vector<cv::Point3f>& prior, const std::vector<cv::Point2f>& next,
                       double dt) const;

 private:
  const Stereo& st;
  double last = -1;
  std::vector<cv::Mat> previous;
  std::vector<cv::Point3f> landmarks;
  std::vector<cv::Point2f> pixels;
};
}  // namespace ps
