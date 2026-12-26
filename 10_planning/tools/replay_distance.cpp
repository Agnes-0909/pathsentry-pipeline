// Read planner logs only. No ROS, serial port or command publisher.
#include "ps/distance_snapshot.hpp"
#include <fstream>
#include <iostream>

int main(int argc,char** argv) try {
  if(argc!=3)throw std::runtime_error("usage: replay_distance vehicle.yaml preview.log");
  ps::Vehicle car(argv[1]);
  std::ifstream input(argv[2]);
  std::string line;
  size_t count=0;
  while(std::getline(input,line)) {
    if(line.find(ps::distance_marker)==std::string::npos)continue;
    auto sample=ps::read_distance_snapshot(line);
    ps::DistanceTask job(car,sample.goal);
    auto path=job.plan(sample.pose,sample.points);
    if(job.occupied()!=sample.points.size())throw std::runtime_error("map size mismatch");
    std::cout<<"frame="<<sample.frame<<" stamp_ns="<<sample.stamp<<" cells="<<job.occupied()
             <<" path="<<path.size()<<" status="
             <<(job.finished()?"goal_reached":path.empty()?"blocked":"preview")<<'\n';
    ++count;
  }
  if(!count)throw std::runtime_error("no complete distance snapshots");
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
