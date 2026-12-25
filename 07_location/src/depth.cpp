#include "ps/depth.hpp"

#include <map>
#include <opencv2/imgproc.hpp>
namespace ps {
Depth::Depth(const Stereo& s)
    : st(s),
      matcher(cv::StereoSGBM::create(0, 64, 5, 200, 800, 1, 31, 12, 60, 2,
                                     cv::StereoSGBM::MODE_SGBM_3WAY)) {}
cv::Mat Depth::compute(const cv::Mat& l, const cv::Mat& r) {
  cv::Mat a, b, d;
  cv::resize(l, a, {320, 272}, 0, 0, cv::INTER_AREA);
  cv::resize(r, b, {320, 272}, 0, 0, cv::INTER_AREA);
  matcher->compute(a, b, d);
  d.convertTo(d, CV_32F, 2. / 16);  // full-resolution pixel disparity
  return d;
}
Scene Depth::project(const cv::Mat& disparity, const std::vector<Box>& boxes) const {
  CV_Assert(disparity.type() == CV_32F && disparity.size() == cv::Size(320, 272));
  Scene result;
  struct Cell {
    int count = 0;
    cv::Point3f sum{};
  };
  std::map<std::pair<int, int>, Cell> cells;
  std::vector<std::vector<cv::Point3f>> hits(boxes.size());
  int supported = 0, centre = 0;
  for (int j = 1; j < 271; j += 2)
    for (int i = 65; i < 319; i += 2) {
      float d = disparity.at<float>(j, i);
      if (!(d >= 6 && d < 126)) continue;
      auto p = st.point(2 * i + .5f, 2 * j + .5f, d);
      if (!(p.x > 0 && p.x < 4 && std::abs(p.y) < 2)) continue;
      ++supported;
      if (std::abs(p.y) < 0.28 && p.z < 0.4 && p.z > -.1) ++centre;
      if (p.z > 0.045 && p.z < 0.50 && p.x < 2.5) {
        auto& cell = cells[{int(p.x / 0.075), int(std::floor(p.y / 0.075))}];
        cell.sum += p;
        ++cell.count;
      }
      cv::Point2f uv = st.network(i * 2, j * 2);
      for (size_t k = 0; k < boxes.size(); k++) {
        const auto& b = boxes[k];
        const float dx = (b.x2 - b.x1) * 0.2f, dy = (b.y2 - b.y1) * 0.2f;
        if (uv.x >= b.x1 + dx && uv.x < b.x2 - dx && uv.y >= b.y1 + dy && uv.y < b.y2 - dy)
          hits[k].push_back(p);
      }
    }
  for (auto& [key, c] : cells)
    if (c.count >= 5) result.obstacles.push_back(c.sum * (1.f / c.count));
  result.observed = supported >= 300 && centre >= 35;
  for (size_t k = 0; k < hits.size(); ++k) {
    auto& h = hits[k];
    if (h.size() < 6) {
      result.observed = false;
      continue;
    }
    auto mid = h.begin() + h.size() / 2;
    std::nth_element(h.begin(), mid, h.end(), [](auto& a, auto& b) { return a.x < b.x; });
    result.detections.emplace_back(boxes[k].id, *mid);
  }
  return result;
}
}  // namespace ps
