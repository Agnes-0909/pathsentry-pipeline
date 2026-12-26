// Reproduce the sampled 3 m field mission, including the measured heading
// at the first blocked frame. Never feed these fixtures to a running car.
#include "ps/distance_task.hpp"
#include "ps/distance_snapshot.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

namespace {
using namespace ps;
void check(bool ok, const char* what) {
  if (!ok) throw std::runtime_error(what);
}
using Cell = std::pair<int, int>;

// Independent vertex-to-edge distances. Check both rectangles, not just
// centreline distance or the planner's own clearance predicate.
double gap(const Vehicle& car, Pose p, Pose q) {
  double d = 10.;
  for (double x : {-car.rear, car.front}) for (double y : {-car.width/2, car.width/2}) {
    auto v = compose(p, {x,y,0});
    d = std::min(d, std::hypot(std::max({0., q.x-.05-v.x, v.x-q.x-.30}),
                               std::max(0., std::abs(v.y-q.y)-.08)));
  }
  for (double x : {q.x-.05,q.x+.30}) for (double y : {q.y-.08,q.y+.08}) {
    auto v = relative(p, {x,y,0});
    d = std::min(d, std::hypot(std::max({0., -car.rear-v.x, v.x-car.front}),
                               std::max(0., std::abs(v.y)-car.width/2)));
  }
  return d;
}

double inspect(const Vehicle& car, const Route& path, const std::set<Cell>& map) {
  check(!path.empty() && std::abs(path.back().x-3)<1.e-6 &&
        std::abs(path.back().y)<1.e-6 && std::abs(path.back().yaw)<1.e-6,"bad terminal pose");
  double minimum = 10.;
  for (size_t i=1; i<path.size(); i++) {
    const auto a=path[i-1], b=path[i];
    const double chord=std::hypot(a.x-b.x,a.y-b.y);
    check(chord>0 && chord<=.025001 && b.x>=a.x &&
          2*std::abs(std::sin(.5*(b.yaw-a.yaw))) <= 1.56001*chord,"invalid arc");
    for (int j=0;j<=8;j++) {
      const double t=j/8.;
      Pose p{a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.yaw+t*(b.yaw-a.yaw)};
      check(std::abs(p.yaw)<=.87001 && std::abs(p.y)+car.front*std::abs(std::sin(p.yaw))+
            car.width/2*std::abs(std::cos(p.yaw))<=.850001,"lane");
      for (auto [x,y]:map) {
        Pose q{.05*x,.05*y,0};
        if (std::abs(q.x-p.x)<.85 && std::abs(q.y-p.y)<.75)
          minimum=std::min(minimum,gap(car,p,q));
      }
    }
  }
  check(minimum>=.15-1.e-6,"less than 15 cm to an expanded obstacle");
  return minimum;
}

void drive(DistanceTask task, Pose p, const Vehicle& car, const std::set<Cell>& map) {
  std::deque<Pose> lag(3,p);
  Speed speed{}, cmd{};
  double min_gap=10.;
  for(int step=0; step<1700; ++step) {
    const auto z=lag.front();
    lag.pop_front();
    lag.push_back(p);
    auto route=task.plan(z,{});
    if(route.empty()) {
      check(task.finished() && std::abs(p.x-task.goal)<.045 && std::abs(p.y)<.05 &&
            std::abs(p.yaw)<5*rad,"failed to rejoin");
      check(min_gap>=.15,"tracking cut too close");
      std::cout<<"    simulated stop "<<p.x<<" "<<p.y<<" "<<p.yaw/rad
               <<" deg min_gap_m="<<min_gap<<'\n';
      return;
    }
    auto u=task.track(z,route);
    check(u.v==.08 && std::abs(u.w)<=.15,"unsafe demand");
    cmd={u.v,std::clamp(u.w,cmd.w-.06,cmd.w+.06)};
    speed.v+=.38*(cmd.v*.925-speed.v);
    speed.w+=.38*(cmd.w*.925*(cmd.w>=0?.88:1.56)-speed.w);
    p=compose(p,arc(speed,.05));
    for(auto [x,y]:map) {
      if(std::abs(x*.05-p.x)<.85 && std::abs(y*.05-p.y)<.75)
        min_gap=std::min(min_gap,gap(car,p,{x*.05,y*.05,0}));
    }
  }
  throw std::runtime_error("motion timeout");
}

void field(const Vehicle& car, const std::string& dir, int sign) {
  std::ifstream csv(dir+"/segment.csv"), events(dir+"/run.txt");
  std::map<int64_t,std::pair<int,Pose>> poses;
  std::string s;
  while(std::getline(csv,s)) if(s.rfind("fusion,",0)==0) {
    std::replace(s.begin(),s.end(),',',' ');
    std::istringstream r(s);
    std::string source; int frame; int64_t t; Pose p;
    check(bool(r>>source>>t>>p.x>>p.y>>p.yaw>>frame),"bad pose");
    poses[t]={frame,{p.x,sign*p.y,sign*p.yaw}};
  }
  DistanceTask job(car,3);
  check(job.plan({},{{.9,0,0},{NAN,0,0}}).empty() && job.occupied()==0,
        "invalid frame partially updated the map");
  std::set<Cell> cells;
  int scans=0;
  while(std::getline(events,s)) if(s.rfind("scan ",0)==0) {
    std::istringstream row(s);
    std::string key; int64_t t; int seq,valid;
    check((row>>key>>t>>seq>>valid) && valid && poses.at(t).first==seq,"sample pairing");
    Pose p=poses.at(t).second, q;
    Route world;
    while(row>>q.x>>q.y) {
      auto w=compose(p,{q.x,sign*q.y,0});
      world.push_back(w);
      if(std::abs(w.y)<=1.15) cells.emplace(std::lround(20*w.x),std::lround(20*w.y));
    }
    check(!job.plan(p,world).empty(),"baseline unexpectedly blocked");
    ++scans;
  }
  check(scans==20 && cells.size()==98 && job.occupiedCells()==cells,"incomplete history");
  const auto p=poses.at(1798288220490914083LL).second;
  std::set<Cell> adjacent;
  for(auto [x,y]:cells) for(int step:{-1,1}) {
    adjacent.emplace(x+step,y);
    adjacent.emplace(x,y+step);
  }
  int tried=0;
  for(auto [x,y]:adjacent) if(std::abs(y)<=23 && !cells.count({x,y})) {
    auto task=job;
    check(!task.plan(p,{{.05*x,.05*y,0}}).empty(),"new single-cell regression");
    ++tried;
  }
  check(tried==116,"changed neighbourhood");
  int misses=0;
  for(Cell c : {Cell{21,-18},Cell{26,-5},Cell{27,-5}}) {
    c.second*=sign;
    auto task=job;
    auto history=cells;
    history.insert(c);
    const auto start=std::chrono::steady_clock::now();
    auto path=task.plan(p,{{.05*c.first,.05*c.second,0}});
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    std::cout<<"cell "<<c.first<<","<<c.second<<" nodes="<<path.size()<<" ms="<<ms;
    if(path.empty()){ ++misses; std::cout<<" blocked\n"; continue; }
    std::cout<<" plan_gap_m="<<inspect(car,path,history)<<'\n';
    drive(task,p,car,history);
  }
  check(!misses,"missed feasible detour");
  Route wall;
  for(int j=-11;j<=11;j++)wall.push_back({1.4,j*.1,0});
  check(job.plan(p,wall).empty() && job.plan(p,{}).empty() && !job.finished(),"crossed wall");
  const auto log=distance_snapshot(job,p,101,42);
  const auto saved=read_distance_snapshot(log);
  check(saved.frame==42 && saved.stamp==101 && saved.goal==3. &&
        saved.pose.y==p.y && saved.pose.x==p.x && saved.pose.yaw==p.yaw,"lost snapshot metadata");
  DistanceTask copy(car,saved.goal);
  check(copy.plan(saved.pose,saved.points).empty() &&
        copy.occupiedCells()==job.occupiedCells(),"lost blocked map");
  bool truncated=false;
  try { read_distance_snapshot(log.substr(0,log.find_last_of(' '))); }
  catch(const std::runtime_error&) { truncated=true; }
  check(truncated,"accepted truncated snapshot");
}
} // namespace

int main(int argc, char** argv) try {
  check(argc==3,"expected calibration and report");
  Vehicle car(argv[1]);
  using Clock=std::chrono::steady_clock;
  DistanceTask limited(car,3.);
  check(limited.plan({}, {}, Clock::time_point::min()).empty() && limited.timedOut(),
        "published after deadline");
  check(!limited.plan({},{}).empty() && !limited.timedOut(),"timeout disabled later planning");
  Route blocked;
  for(int i=-16;i<=16;i++)blocked.push_back({2.75,i*.06,0});
  for(double x=.4;x<5.5;x+=.05)for(double y:{-.85,.85})blocked.push_back({x,y,0});
  DistanceTask wall(car,5.5);
  check(wall.plan({},blocked,Clock::now()+std::chrono::milliseconds(50)).empty() &&
        !wall.timedOut(),"dense wall missed planning budget");
  // Alternating barriers rule out every constant lateral offset.
  for(double goal:{4.8,5.5}) for(double offset:{.10,.15,.20}) {
    DistanceTask slalom(car,goal);
    Route obstacles;
    for(int i=0;i<=10;++i) {
      obstacles.push_back({1.3,-offset-.1*i,0});
      obstacles.push_back({goal-1.6,offset+.1*i,0});
    }
    const auto start=Clock::now();
    auto route=slalom.plan({},obstacles,start+std::chrono::milliseconds(50));
    double ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    std::cout<<"switch goal="<<goal<<" offset="<<offset<<" ms="<<ms<<'\n';
    check(!slalom.timedOut() && !route.empty() && route[nearest(route,{1.35,0,0})].y>.1 &&
          route[nearest(route,{goal-1.55,0,0})].y<-.1 &&
          std::abs(route.back().x-goal)<1.e-6,"failed to switch sides in budget");
    drive(slalom,{},car,slalom.occupiedCells());
  }
  field(car,argv[2],1);
  field(car,argv[2],-1);
  std::cout<<"PASS replanning on field samples and mirror\n";
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
