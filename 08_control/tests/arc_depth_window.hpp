#pragma once
#include <cstdint>

// Only for the attended arc measurement. A newly delivered cloud must
// not hide expiry of the previous cloud while an executor was busy.
struct ArcDepthWindow {
  static constexpr int64_t max_age = 250000000;
  int64_t last = 0, first_arrival = 0, worst_age = 0, last_arrival = 0;
  bool failed = false;

  bool observe(int64_t stamp, int64_t now) {
    if (failed || stamp <= last || stamp > now || now < last_arrival) {
      failed = true;
      return false;
    }
    const int64_t age = now - (last ? last : stamp);
    if (age > worst_age) worst_age = age;
    if (age >= max_age) {
      failed = true;
      return false;
    }
    if (!last) first_arrival = now;
    last = stamp;
    last_arrival = now;
    return true;
  }
  bool ready(int64_t now) const {
    return !failed && last && last_arrival - first_arrival >= 1000000000 &&
           now >= last_arrival && now - last < max_age;
  }
};
