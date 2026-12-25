#pragma once

#include <time.h>

#include <cstdint>
#include <stdexcept>
#include <string>

namespace deploy {
// On the X5 with VIN ts_src=0 the frame timestamp advances with the raw hardware
// counter. CLOCK_MONOTONIC (std::chrono::steady_clock) can be slewed by NTP.
inline std::int64_t vinAgeNs(std::uint64_t frame_ns) {
  timespec raw{};
  if (clock_gettime(CLOCK_MONOTONIC_RAW, &raw) != 0)
    throw std::runtime_error("cannot read VIN reference clock");
  const std::uint64_t now_ns = std::uint64_t(raw.tv_sec) * 1000000000ULL + raw.tv_nsec;
  if (frame_ns == 0 || now_ns < frame_ns || now_ns - frame_ns > 1000000000ULL)
    throw std::runtime_error("unexpected VIN clock or backlog, raw_ns=" + std::to_string(now_ns) +
                             " frame_ns=" + std::to_string(frame_ns));
  return static_cast<std::int64_t>(now_ns - frame_ns);
}
}  // namespace deploy
