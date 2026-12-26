// Inspect measured grids without ROS or actuator access. Every trial starts
// from a new private copy. The operating planner never removes an observation.
#include "ps/distance_snapshot.hpp"
#include <iostream>
#include <fstream>
#include <sstream>

using namespace ps;
Route scans(const char* name) {
  std::ifstream in(name);
  std::string row;
  Route points;
  while(std::getline(in,row)) if(row.rfind("scan ",0)==0) {
    std::istringstream s(row);
    std::string tag; int64_t stamp; int frame,valid;
    if(!(s>>tag>>stamp>>frame>>valid) || !valid)throw std::runtime_error("invalid measurement");
    Pose q;
    while(s>>q.x) {
      if(!(s>>q.y))throw std::runtime_error("truncated measurement");
      points.push_back(q);
    }
  }
  if(points.empty())throw std::runtime_error("no data");
  return points;
}

int main(int argc,char** argv) try {
  if(argc!=2)throw std::runtime_error("expected vehicle calibration");
  Vehicle car(argv[1]);
  std::ifstream log("planner.txt");
  std::string row;
  while(std::getline(log,row)&&row.find(distance_marker)==std::string::npos){}
  auto sample=read_distance_snapshot(row);
  if(sample.frame!=2395 || sample.points.size()!=125)throw std::runtime_error("wrong block");
  auto plan=[&](const Route& points,const char* label=nullptr) {
    DistanceTask job(car,sample.goal);
    auto route=job.plan(sample.pose,points);
    double peak=0;
    for(auto p:route)if(std::abs(p.y)>std::abs(peak))peak=p.y;
    if(label)std::cout<<label<<" cells="<<job.occupied()<<" path="<<route.size()<<" peak_y="<<peak<<'\n';
    return !route.empty();
  };
  auto before=scans("real.txt");
  auto after=scans("later.txt");
  plan(before,"precheck_subset");
  if(plan(sample.points,"blocked_snapshot"))return 2;
  plan(after,"later_subset");
  int effective=0,alone=0;
  for(size_t i=0;i<sample.points.size();++i) {
    auto subset=sample.points;
    auto p=subset[i];
    subset.erase(subset.begin()+i);
    if(plan(subset)) {
      std::cout<<"recovered_without x="<<p.x<<" y="<<p.y<<'\n';
      ++effective;
    }
    before.push_back(p);
    if(!plan(before)) {
      std::cout<<"precheck_blocked_with x="<<p.x<<" y="<<p.y<<'\n';
      ++alone;
    }
    before.pop_back();
  }
  std::cout<<"single_removals_restoring="<<effective<<" single_additions_blocking="<<alone<<'\n';
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
