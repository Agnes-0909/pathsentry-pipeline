#pragma once
#include "stereo.hpp"
namespace ps {
struct Box {
  int id;
  float x1, y1, x2, y2;
};
struct Scene {
  bool observed = false;
  std::vector<cv::Point3f> obstacles;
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
