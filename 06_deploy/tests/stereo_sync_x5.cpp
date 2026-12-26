// Hardware-only regression. Use a stationary high-contrast scene with uneven light.
#include "vio_pipeline.hpp"
#include "vin_clock.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>

int main() {
  deploy::LeftVioPipeline camera(2, nullptr, true);
  if (!camera.initialize()) {
    std::cerr << camera.lastError() << '\n';
    return 1;
  }
  // Let the ISPs settle. The first frames can agree even with independent AE.
  for (int i = 0; i < 30; ++i) {
    deploy::VseFrame net, left, right;
    camera.acquireStereo(200, net, left, right);
  }
  uint64_t previous = 0, max_skew = 0;
  // Reproduce the ROS timer consuming a 30 Hz sensor at 15 Hz.
  std::array<int64_t, 90> ages{};
  const auto period = std::chrono::nanoseconds(1000000000 / 15);
  auto tick = std::chrono::steady_clock::now();
  for (size_t i = 0; i < ages.size(); ++i) {
    tick += period;
    std::this_thread::sleep_until(tick);
    deploy::VseFrame net, left, right;
    if (!camera.acquireStereo(100, net, left, right)) {
      std::cerr << "pair " << i << ": " << camera.lastError() << '\n';
      return 1;
    }
    const auto a = left.hardwareTimestamp(), b = right.hardwareTimestamp();
    const auto skew = a > b ? a - b : b - a;
    if (a <= previous || !b || skew > 1000000 || net.hardwareTimestamp() != a ||
        net.frameId() != left.frameId()) {
      std::cerr << "invalid stereo pair " << i << " skew_ns=" << skew << '\n';
      return 1;
    }
    previous = a;
    ages[i] = deploy::vinAgeNs(a);
    max_skew = std::max(max_skew, skew);
  }
  std::sort(ages.begin(), ages.end());
  auto median = ages[ages.size() / 2];
  std::cout << "90 synchronized pairs, max_skew_ns=" << max_skew
            << " age_ms min/median/max=" << ages.front() / 1e6 << "/"
            << median / 1e6 << "/" << ages.back() / 1e6 << '\n';
  if (median > period.count()) {
    std::cerr << "median capture age exceeds a full ROS publication period\n";
    return 1;
  }
}
