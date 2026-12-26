#pragma once
#include "ps/distance_task.hpp"
#include <iomanip>
#include <sstream>
#include <string>

namespace ps {
// One self-contained record per transition to blocked. Each column contains
// 47 lateral bits (-23..23). Integer masks preserve cells without including
// raw images or depending on the driver's decimated point log.
inline constexpr char distance_marker[]="distance_block_v1 ";
inline std::string distance_snapshot(const DistanceTask& job, Pose p, int64_t stamp, uint64_t frame) {
  std::ostringstream out;
  out << distance_marker << stamp << ' ' << frame << ' ' << std::setprecision(17)
      << job.goal << ' ' << p.x << ' ' << p.y << ' ' << p.yaw << ' ' << job.occupied();
  const auto& cells=job.occupiedCells();
  for(auto it=cells.begin();it!=cells.end();) {
    int x=it->first;
    uint64_t mask=0;
    do {
      mask|=uint64_t{1}<<(it->second+23);
      ++it;
    } while(it!=cells.end() && it->first==x);
    out << ' ' << x << ' ' << std::hex << mask << std::dec;
  }
  return out.str();
}

struct DistanceSnapshot {
  int64_t stamp;
  uint64_t frame;
  double goal;
  Pose pose;
  Route points;
};

inline DistanceSnapshot read_distance_snapshot(const std::string& line) {
  auto pos=line.find(distance_marker);
  if(pos==std::string::npos)throw std::runtime_error("missing distance snapshot");
  std::istringstream in(line.substr(pos+sizeof(distance_marker)-1));
  DistanceSnapshot result{};
  auto& p=result.pose;
  size_t count;
  if(!(in>>result.stamp>>result.frame>>result.goal>>p.x>>p.y>>p.yaw>>count) ||
     !(result.goal>=1 && result.goal<=5.5) || count>132*47)
    throw std::runtime_error("invalid distance snapshot header");
  int last=-11;
  while(result.points.size()<count) {
    int x;
    uint64_t mask;
    if(!(in>>x>>std::hex>>mask>>std::dec) || !mask || (mask>>47) || x<=last || x>121)
      throw std::runtime_error("invalid or truncated distance snapshot");
    last=x;
    for(int j=0;j<47;j++)if(mask&(uint64_t{1}<<j))
      result.points.push_back({x*DistanceTask::cell,(j-23)*DistanceTask::cell,0});
  }
  // Decimal products at the outer boundary must not round out of the map.
  for(auto& q:result.points) {
    q.x=std::min(q.x,result.goal+.55);
    q.y=std::clamp(q.y,-1.15,1.15);
  }
  if(result.points.size()!=count)throw std::runtime_error("distance snapshot count mismatch");
  return result;
}
} // namespace ps
