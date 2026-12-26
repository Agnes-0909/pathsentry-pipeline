// Reproduce the commissioning failure with the rosbag subscriber's clock.
#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include "arc_depth_window.hpp"

namespace {
void check(bool ok) {
  if (!ok) throw std::runtime_error("depth readiness regression");
}
}
int main(int argc, char** argv) try {
  check(argc == 2);
  constexpr int64_t t = 1798277822780271471LL;
  std::ifstream file(argv[1]);
  std::string line;
  std::getline(file, line);
  check(line == "capture_ns,arrival_ns,frame,observed");
  ArcDepthWindow field;
  int count = 0;
  int64_t first_gap = 0;
  while (std::getline(file, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    int64_t capture, arrival, frame;
    int seen;
    check(bool(row >> capture >> arrival >> frame >> seen) && seen == 1);
    if (arrival < t-1300000000 || arrival > t) continue;
    check(arrival >= capture && arrival-capture < 250000000);
    ++count;
    if (!field.observe(capture, arrival) && !first_gap) first_gap = frame;
    check(!field.ready(arrival));
  }
  check(count >= 12 && first_gap == 11546 && !field.ready(t));

  ArcDepthWindow clean;
  for (int i=0; i<=15; ++i) {
    const auto stamp = t + i*66666667LL;
    check(clean.observe(stamp, stamp+95000000));
    check(clean.ready(stamp+95000000) == (i==15));
  }
  check(!clean.ready(clean.last+250000000));
  check(!clean.observe(clean.last+150000000, clean.last+250000000));
  check(!clean.ready(clean.last+100000000));
  ArcDepthWindow future, replay, late;
  check(!future.observe(t+1,t));
  check(!late.observe(t,t+250000000));
  check(replay.observe(t,t) && !replay.observe(t,t+1));
  std::cout << "PASS first expired predecessor at " << first_gap << " before motion\n";
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
