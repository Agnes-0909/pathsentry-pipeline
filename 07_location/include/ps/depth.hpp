#pragma once
#include "stereo.hpp"
namespace ps {
struct Box {
  int id;
  float x1, y1, x2, y2;
};
struct Scene {
  bool observed = false;
  // Valid disparity samples in the projection volume and central strip,
  // plus the number of detections without enough depth for ranging.
  int supported = 0, centre = 0, unranged = 0;
  std::vector<cv::Point3f> obstacles;
  // Low stereo returns only. A missing ray gives no evidence of free space.
  std::vector<cv::Point3f> rays;
  std::vector<std::pair<int, cv::Point3f>> detections;
};
class Depth {
 public:
  // Projection leaves all pixels not consumed by project() invalid.
  enum class Sampling { Dense, Projection };
  explicit Depth(const Stereo& s);
  cv::Mat compute(const cv::Mat& l, const cv::Mat& r, Sampling sampling = Sampling::Dense);
  Scene project(const cv::Mat& disparity, const std::vector<Box>& boxes) const;

 private:
  const Stereo& st;
  cv::Ptr<cv::StereoSGBM> matcher;
};
}  // namespace ps
