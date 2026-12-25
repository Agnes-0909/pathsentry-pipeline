#include <filesystem>
#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>

#include "ps/stereo.hpp"

namespace fs = std::filesystem;
struct Record {
  int64_t time;
  int64_t skew;
  fs::path left, right;
};
std::vector<Record> load(const fs::path& dir) {
  std::ifstream f(dir / "index.csv");
  std::vector<Record> rows;
  std::string s;
  std::getline(f, s);
  while (std::getline(f, s)) {
    auto end = s.find_first_of(std::string("\r\0", 2));
    std::istringstream line(s.substr(0, end));
    std::string a[8];
    for (auto& v : a) std::getline(line, v, ',');
    if (a[7].empty()) continue;
    int64_t l = std::stoll(a[3]), r = std::stoll(a[4]);
    if (l <= 0 || r <= 0 || std::abs(l - r) > 1000000) continue;
    rows.push_back({l, std::abs(l - r), dir / "left" / fs::path(a[6]).filename(),
                    dir / "right" / fs::path(a[7]).filename()});
  }
  std::sort(rows.begin(), rows.end(), [](auto& a, auto& b) { return a.time < b.time; });
  return rows;
}
cv::Mat read(const fs::path& path) {
  cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
  if (image.size() != cv::Size(1280, 1088)) return {};
  cv::resize(image, image, {640, 544}, 0, 0, cv::INTER_AREA);
  return image;
}
int main(int argc, char** argv) try {
  if (argc < 5 || argc > 8)
    throw std::runtime_error(
        "stereo_replay stereo.yml vehicle.yml dataset out.csv [start] [count] [swap]");
  cv::setNumThreads(2);
  ps::Vehicle v(argv[2]);
  ps::Stereo st(argv[1], v);
  ps::Odometry vo(st);
  auto rows = load(argv[3]);
  std::ofstream csv(argv[4]);
  if (!csv) throw std::runtime_error("cannot write output");
  csv << "timestamp_ns,segment,x,y,yaw,tracking,stereo_matches,median_vertical_px,inliers,"
         "reprojection_px\n";
  int start = argc >= 6 ? std::stoi(argv[5]) : 0,
      n = argc >= 7 ? std::stoi(argv[6]) : int(rows.size());
  int corrupt = 0, good = 0, attempts = 0, gaps = 0, segments = 0;
  int64_t skew = 0;
  std::vector<float> errors;
  ps::Pose pose;
  for (int i = start; i < std::min(int(rows.size()), start + n); ++i) {
    auto& r = rows.at(i);
    cv::Mat a = read(r.left), b = read(r.right), l, right;
    if (a.empty() || b.empty()) {
      ++corrupt;
      continue;
    }
    if (argc == 8 && std::string(argv[7]) == "swap") std::swap(a, b);
    st.rectify(a, b, l, right);
    auto obs = vo.update(l, right, r.time * 1e-9);
    if (obs.vertical >= 0) errors.push_back(obs.vertical);
    if (obs.tracking) {
      pose = compose(pose, obs.step);
      ++good;
    } else {
      pose = {};
      ++segments;
    }
    if (i > start && r.time - rows[i - 1].time > 350000000) ++gaps;
    skew = std::max(skew, r.skew);
    ++attempts;
    csv << r.time << ',' << segments << ',' << pose.x << ',' << pose.y << ',' << pose.yaw << ','
        << obs.tracking << ',' << obs.matches << ',' << obs.vertical << ',' << obs.inliers << ','
        << obs.reprojection << '\n';
  }
  std::sort(errors.begin(), errors.end());
  double dy = errors.empty() ? -1 : errors[errors.size() / 2];
  std::cout << "baseline_m=" << st.baseline << " pairs=" << attempts << " max_skew_ns=" << skew
            << " corrupt=" << corrupt << " tracked=" << good << " gaps=" << gaps
            << " segments=" << segments << " median_vertical_px=" << dy << std::endl;
  return attempts > 1 && good > 0 && dy >= 0 && dy < 0.5 ? 0 : 2;
} catch (const std::exception& e) {
  std::cerr << e.what() << std::endl;
  return 1;
}
