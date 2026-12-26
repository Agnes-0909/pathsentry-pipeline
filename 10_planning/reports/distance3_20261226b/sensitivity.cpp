#include "ps/distance_task.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <map>
#include <string>
using namespace ps;

// Offline sensitivity analysis only. A neighbouring occupied cell is a
// hypothetical observation, never a replacement for an unrecorded frame.
int main(int argc,char**argv) try {
  if(argc!=4) throw std::runtime_error("vehicle.yaml segment.csv run.txt");
  const Vehicle car(argv[1]);
  std::ifstream csv(argv[2]), log(argv[3]);
  std::string s;
  std::map<int64_t,std::pair<int,Pose>> states;
  while(std::getline(csv,s)) if(s.rfind("fusion,",0)==0) {
    std::replace(s.begin(),s.end(),',',' ');
    std::istringstream row(s);
    int64_t t; int frame; Pose p; std::string key;
    if(!(row>>key>>t>>p.x>>p.y>>p.yaw>>frame))throw std::runtime_error("pose");
    states[t]={frame,p};
  }
  DistanceTask job(car,3.);
  Route world;
  int n=0;
  int64_t rejection=0;
  while(std::getline(log,s)) {
    if(s.rfind("distance_fault ",0)==0) {
      const std::string field="rejected_ns=";
      rejection=std::stoll(s.substr(s.find(field)+field.size()));
    }
    if(s.rfind("scan ",0))continue;
    std::istringstream row(s);
    std::string key;
    int64_t t; int frame,valid;
    if(!(row>>key>>t>>frame>>valid) || !valid || states.at(t).first!=frame)
      throw std::runtime_error("unmatched scan");
    Pose p=states.at(t).second,q{};
    Route points;
    while(row>>q.x>>q.y) points.push_back(compose(p,q));
    world.insert(world.end(),points.begin(),points.end());
    if(job.plan(p,points).empty())throw std::runtime_error("stored sample blocked");
    ++n;
  }
  auto pose=states.at(rejection).second;
  const auto path=job.plan(pose,{});
  std::cout<<"stored="<<n<<" cells="<<job.occupied()<<" frame="<<states.at(rejection).first
           <<" kept_path="<<path.size()<<"\n";
  DistanceTask fresh(car,3.);
  std::cout<<"new_search_same_data="<<fresh.plan(pose,world).size()<<"\n";
  std::set<std::pair<int,int>> have,adjacent;
  for(auto q:world)if(std::abs(q.y)<=1.15)have.emplace(std::lround(20*q.x),std::lround(20*q.y));
  for(auto [i,j]:have)for(int k:{-1,1}) {
    adjacent.emplace(i+k,j);
    adjacent.emplace(i,j+k);
  }
  int total=0,blocked=0;
  for(auto ij:adjacent)if(!have.count(ij)&&std::abs(ij.second)<=23) {
    Pose cell{.05*ij.first,.05*ij.second,0};
    DistanceTask test=job;
    if(test.plan(pose,{cell}).empty()) {
      std::cout<<"hypothetical_blocked "<<cell.x<<" "<<cell.y<<"\n";
      ++blocked;
    }
    ++total;
  }
  std::cout<<"adjacent_cells="<<total<<" blocked="<<blocked<<"\n";
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
