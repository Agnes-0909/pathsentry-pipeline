#pragma once
#include <cstdint>
#include "ps/rolling_planner.hpp"

namespace ps {
// One local datagram per exposure. No viewer, slow viewer or a full receive
// queue just drops that sample. Never wait for a web client on this thread.
class MapFeed {
 public:
  MapFeed(bool simulation, bool inspect, double target) noexcept;
  ~MapFeed();
  MapFeed(const MapFeed&)=delete;
  MapFeed& operator=(const MapFeed&)=delete;
  void frame(int64_t stamp, const Vehicle& car, const LocalMap& map, Pose pose,
             const LocalPlan& plan, double speed, bool active, bool stopping) const noexcept;
  void finish(bool success) const noexcept;

 private:
  int fd=-1;
  uint64_t run;
  const char* mode;
  double goal;
  void packet(const char* phase, const char* data="") const noexcept;
};
} // namespace ps
