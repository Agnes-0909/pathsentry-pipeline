// Real planner, simulated static surfaces and independent swept-body score.
// Positions and counts are fixtures here, never inputs to the driver.
#include "ps/distance_task.hpp"
#include <iostream>
#include <chrono>
using namespace ps;
static void check(bool ok, const char *text) { if (!ok) throw std::runtime_error(text); }
struct Box { double x,y,w=.2,d=.18; };
using Scene=std::vector<Box>;
static Route faces(const Scene& boxes) {
  Route out;
  for(auto b:boxes) for(int j=-3;j<=3;++j) out.push_back({b.x,b.y+b.w*j/6.,0});
  return out;
}
static void simulate(const Vehicle& v, Scene boxes, double gain_l=1, double gain_r=1,
                     bool reveal=false, double goal=3) {
  DistanceTask mission(v,goal);
  Pose p{};
  std::deque<Pose> delayed(3);
  Speed speed{},request{};
  double gap=9,peak=0,turn=0,compute=0;
  int stop=-1;
  for(int i=0;i<1400;++i) {
    auto z=delayed.front();
    delayed.pop_front();
    delayed.push_back(p);
    if(stop<0) {
      Route sensed;
      // Once the camera has passed a face its back is no longer visible.
      for (auto b:boxes) {
        if (reveal && b.x>1.5 && z.x<.35) continue;
        for(auto q:faces({b})) {
          auto a=relative(z,q);
          if (a.x>.36 && a.x<2.5 && std::abs(a.y)<(a.x-.20)*.95)
            sensed.push_back(q);
        }
      }
      auto t=std::chrono::steady_clock::now();
      auto path=mission.plan(z,sensed);
      compute=std::max(compute,std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-t).count());
      if(path.empty()) {
        if (!mission.finished()) std::cerr<<"blocked x="<<p.x<<" y="<<p.y<<" a="<<p.yaw<<"\n";
        check(mission.finished(),"unexpected stop");
        request={};
        stop=i;
      } else {
        check(std::abs(path.back().x-goal)<1e-6 && std::abs(path.back().y)<1.e-6,"wrong goal");
        auto u=mission.track(z,path);
        check(u.v==.08 && std::abs(u.w)<=.15001,"demand bounds");
        request={u.v,std::clamp(u.w,request.w-.06,request.w+.06)};
      }
    }
    speed.v+=.38*(request.v*.925-speed.v);
    speed.w+=.38*(request.w*.925*(request.w>=0?gain_l:gain_r)-speed.w);
    p=compose(p,arc(speed,.05));
    for(auto b:boxes) for(int j=0;j<=12;j++) for(int k=-6;k<=6;k++) {
      Pose q=relative(p,{b.x+b.d*j/12.,b.y+b.w*k/12.,0});
      double d=std::hypot(std::max({0.,q.x-v.front,-v.rear-q.x}),
                          std::max(0.,std::abs(q.y)-v.width/2));
      gap=std::min(gap,d);
    }
    peak=std::max(peak,std::abs(p.y));
    turn=std::max(turn,std::abs(p.yaw));
    if(stop>=0 && i>stop+12)break;
  }
  std::cout<<"n="<<boxes.size()<<" x="<<p.x<<" y="<<p.y<<" yaw_deg="<<p.yaw/rad
           <<" peak="<<peak<<" max_yaw="<<turn<<" gap="<<gap<<" compute_ms="<<compute<<'\n';
  check(stop>0 && std::abs(p.x-goal)<.045 && std::abs(p.y)<.05 && std::abs(p.yaw)<5*rad,
        "failed return");
  check(gap>=.12 && peak<.72 && turn<.94,"clearance or motion bounds");
  check(mission.plan({},{}).empty(),"terminal restart");
}
int main(int argc,char**argv) try {
  check(argc==2,"vehicle file");
  Vehicle v(argv[1]);
  for(double bad : {0., .75, 5.51, double(NAN)}) {
    bool reject=false;
    try { DistanceTask t(v,bad); } catch(const std::invalid_argument&) { reject=true; }
    check(reject,"bad goal accepted");
  }
  for(auto scene : {Scene{{.3,0}}, Scene{{3.18,0}}, Scene{{1.5,0,2.0}}}) {
    DistanceTask stop(v,3);
    check(stop.plan({},faces(scene)).empty() && !stop.finished(),"blocked path accepted");
  }
  DistanceTask memory(v,3);
  auto route=memory.plan({},faces({{1.25,0},{1.65,0}}));
  check(!route.empty(),"no detour around two separated front faces");
  const auto sign=route.at(nearest(route,{1.55,0,0})).y>0?1.:-1.;
  auto second=memory.plan({},faces({{1.5,.53*sign,.48}}));
  check(!second.empty() && sign*second.at(nearest(second,{1.5,0,0})).y<-.3,"new obstacle did not switch sides");
  auto hidden=memory.plan({}, {});
  check(!hidden.empty() && hidden.at(nearest(hidden,{1.5,0,0})).y*sign<-.3,"forgot hidden obstacles");
  check(memory.plan({},faces({{1.5,-.53*sign,.48}})).empty(),"restarted through remembered wall");
  simulate(v,{});
  simulate(v,{{1.35,.03}});
  simulate(v,{{1.25,0},{1.65,0}});
  simulate(v,{{1.32,-.05},{1.66,.02}},.88,1.56,true);
  simulate(v,{{1.42,.09},{1.64,.08},{1.8,.48}},.88,1.56);
  simulate(v,{{1.45,-.08},{1.8,-.48}},.91,1.60);
  simulate(v,{{1.3,-.04},{3.3,.05}},.88,1.56,false,4.8);
  std::cout<<"PASS distance-only static scenes\n";
} catch (const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
