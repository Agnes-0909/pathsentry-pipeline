#include "ps/depth.hpp"

#include <cstdint>
#include <map>
#include <opencv2/imgproc.hpp>
namespace ps {
namespace {
constexpr int disparities = 64;
constexpr int half = 4;
constexpr int first_x = disparities + 1, first_y = 1, stride = 2;

// Compare local brightness order instead of absolute exposure in the two ISPs.
uint64_t census(const cv::Mat& image, int x, int y) {
  uint64_t bits = 0;
  const auto centre = image.at<uint8_t>(y, x);
  for (int j = -3; j <= 3; ++j) {
    const auto* row = image.ptr<uint8_t>(y + j) + x;
    for (int i = -3; i <= 3; ++i) bits = (bits << 1) | (row[i] > centre);
  }
  return bits;
}

// A smooth patch can yield a large, internally consistent disparity even
// when SGBM finds the same false match in both directions. Check 9x9 ZNCC.
bool correlated(const cv::Mat& left, const cv::Mat& right, int x, int xr, int y) {
  constexpr int area = (2 * half + 1) * (2 * half + 1);
  int l = 0, r = 0, ll = 0, rr = 0, lr = 0;
  for (int j = -half; j <= half; ++j) {
    const auto* a = left.ptr<uint8_t>(y + j) + x;
    const auto* b = right.ptr<uint8_t>(y + j) + xr;
    for (int i = -half; i <= half; ++i) {
      l += a[i];
      r += b[i];
      ll += a[i] * a[i];
      rr += b[i] * b[i];
      lr += a[i] * b[i];
    }
  }
  const int vl = area * ll - l * l, vr = area * rr - r * r, cov = area * lr - l * r;
  // Require a standard deviation of 2 grey levels and correlation >= 0.6.
  return std::min(vl, vr) >= 4 * area * area && cov > 0 &&
         double(cov) * cov >= .36 * double(vl) * vr;
}

void check_matches(const cv::Mat& left, const cv::Mat& right, cv::Mat& d, Depth::Sampling sampling) {
  const bool sparse = sampling == Depth::Sampling::Projection;
  cv::parallel_for_(cv::Range(0, d.rows), [&](const cv::Range& rows) {
    std::vector<uint64_t> codes(d.cols);
    for (int y = rows.start; y < rows.end; ++y) {
      auto* row = d.ptr<float>(y);
      if (y < half || y >= d.rows - half || (sparse && (y - first_y) % stride != 0)) {
        std::fill_n(row, d.cols, -2.f);
        continue;
      }
      // Reverse matching still needs every candidate on this scanline.
      for (int x = half; x < d.cols - half; ++x) codes[x] = census(left, x, y);
      for (int x = 0; x < d.cols; ++x) {
        const float disp = row[x];
        row[x] = -2.f;  // Unknown, never a depth sample or free-space support.
        if (sparse && (x < first_x || (x - first_x) % stride != 0)) continue;
        if (disp < 6 || disp >= 126 || x >= d.cols - half) continue;
        const int xr = x - cvRound(disp * .5f);
        if (xr < half || !correlated(left, right, x, xr, y)) continue;
        // Search back along the epipolar line. Allow rounding by one pixel
        // but reject equally good or better matches outside the local peak.
        const auto code = census(right, xr, y);
        auto cost = [&](int u) { return __builtin_popcountll(code ^ codes[u]); };
        int best = cost(x);
        if (x > half) best = std::min(best, cost(x - 1));
        if (x + 1 < d.cols - half) best = std::min(best, cost(x + 1));
        bool unique = true;
        const int end = std::min(d.cols - half, xr + disparities);
        for (int u = xr; u < end; ++u) {
          if (std::abs(u - x) > 2 && cost(u) <= best) {
            unique = false;
            break;
          }
        }
        if (unique) row[x] = disp;
      }
    }
  });
}
}  // namespace

Depth::Depth(const Stereo& s)
    : st(s),
      matcher(cv::StereoSGBM::create(0, disparities, 5, 200, 800, 1, 31, 12, 60, 2,
                                     cv::StereoSGBM::MODE_SGBM_3WAY)) {}
cv::Mat Depth::compute(const cv::Mat& l, const cv::Mat& r, Sampling sampling) {
  cv::Mat a, b, d;
  cv::resize(l, a, {320, 272}, 0, 0, cv::INTER_AREA);
  cv::resize(r, b, {320, 272}, 0, 0, cv::INTER_AREA);
  matcher->compute(a, b, d);
  d.convertTo(d, CV_32F, 2. / 16);  // full-resolution pixel disparity
  check_matches(a, b, d, sampling);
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
  // Use the second longest validated return per sampled column. Low
  // rays provide additional evidence for clearing old hits.
  cv::Point3f rays[160][2]{};
  std::vector<std::vector<cv::Point3f>> hits(boxes.size());
  for (int j = first_y; j < disparity.rows - 1; j += stride)
    for (int i = first_x; i < disparity.cols - 1; i += stride) {
      float d = disparity.at<float>(j, i);
      if (!(d >= 6 && d < 126)) continue;
      auto p = st.point(2 * i + .5f, 2 * j + .5f, d);
      if (!(p.x > 0 && p.x < 4 && std::abs(p.y) < 2)) continue;
      ++result.supported;
      if (p.z >= -.045 && p.z <= .17) {
        auto& r = rays[i / 2];
        if (p.x > r[0].x) {
          r[1] = r[0];
          r[0] = p;
        } else if (p.x > r[1].x) r[1] = p;
      }
      if (std::abs(p.y) < 0.28 && p.z < 0.4 && p.z > -.1) ++result.centre;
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
  for (const auto& r : rays)
    if (r[1].x > 0) result.rays.push_back(r[1]);
  result.observed = result.supported >= 300 && result.centre >= 35;
  for (size_t k = 0; k < hits.size(); ++k) {
    auto& h = hits[k];
    if (h.size() < 6) {
      ++result.unranged;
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
