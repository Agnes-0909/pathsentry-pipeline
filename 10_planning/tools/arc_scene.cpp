// Offline attribution only. Re-run the same three poses through LineTrial.
// No serial transport, ROS outputs, or changes to the live obstacle set.
#include "ps/line_trial.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
struct Frame {
  int id;
  ps::Pose pose;
  ps::Route points;
};

int main(int argc,char** argv) try {
  if (argc!=3) throw std::runtime_error("usage: arc_scene camera_to_base.yaml scene.csv");
  ps::Vehicle car(argv[1]);
  std::ifstream input(argv[2]);
  std::string line;
  std::getline(input,line);
  std::vector<Frame> frames;
  while(std::getline(input,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream in(line);
    Frame f{};
    if (!(in>>f.id>>f.pose.x>>f.pose.y>>f.pose.yaw)) throw std::runtime_error("bad pose");
    ps::Pose q;
    while(in>>q.x) {
      if (!(in>>q.y)) throw std::runtime_error("missing y");
      f.points.push_back(ps::compose(f.pose,q));
    }
    if (!in.eof() || f.points.empty()) throw std::runtime_error("bad points");
    frames.push_back(f);
  }
  if (frames.size()!=3 || frames[0].id!=12 || frames[1].id!=5322 || frames[2].id!=5324)
    throw std::runtime_error("unexpected frames");
  const auto& last=frames.back();
  const auto n=last.points.size();
  auto replay=[&](size_t omitted) {
    ps::LineTrial trial(car,3.5);
    for (size_t i=0;i<2;++i)
      if (trial.plan(frames[i].pose,frames[i].points).empty())
        throw std::runtime_error("approach unavailable");
    auto scene=last.points;
    if (omitted<n) scene.erase(scene.begin()+omitted);
    return trial.plan(last.pose,scene);
  };
  auto actual=replay(n);
  std::cout<<"frame="<<last.id<<" points="<<n<<" full_path_samples="<<actual.size()<<'\n';
  if (!actual.empty()) return 0;
  for (size_t i=0;i<n;++i) {
    auto route=replay(i);
    if (route.empty()) continue;
    const auto point=last.points[i];
    ps::Planner planner(car,3.5,.05);
    auto conflict=std::count_if(route.begin(),route.end(),[&](auto p){
      return !planner.clear(p,{point});
    });
    std::cout<<"omitted_index="<<i<<" world_x="<<point.x<<" world_y="<<point.y
             <<" path_samples="<<route.size()<<" conflicting_samples="<<conflict<<'\n';
  }
} catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
