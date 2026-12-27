#include "ps/rolling_planner.hpp"
#include <iostream>
#include <string>
using namespace ps;
using Points=std::vector<cv::Point3f>;
static void check(bool ok,const char* reason) { if(!ok)throw std::runtime_error(reason); }
static const Pose eye{.2,.04,0};
static Points fan(double depth) {
  Points rays;
  for(int i=-70;i<=50;++i)
    rays.emplace_back(.2+depth,.04+i*.015*depth,0);
  return rays;
}
static void simulate(const Vehicle& v,Points boxes,double goal,double left=1.,double right=1.) {
  LocalMap map;
  RollingPlanner plan(v,goal);
  Pose p{};
  std::deque<Pose> delay(2);
  Speed request{},speed{};
  double peak=0,gap=10,ms=0,sum=0;
  int i=0;
  bool done=false;
  for(;i<1800;++i) {
    auto z=delay.front();
    delay.pop_front();
    delay.push_back(p);
    Points scan;
    for(auto box:boxes)for(int j=-2;j<=2;++j) {
      const Pose rel=relative(z,{box.x,box.y+j*.05,0});
      if(rel.x>.38 && rel.x<2.2 && std::abs(rel.y-.04)<.85*(rel.x-.2))
        scan.emplace_back(rel.x,rel.y,.1);
    }
    auto start=std::chrono::steady_clock::now();
    Points rays=fan(1.98);
    // Clip ground rays at every visible box, including occluded portions.
    for(auto& r:rays) {
      auto o=compose(z,eye);
      auto e=compose(z,{r.x,r.y,0});
      for(auto box:boxes) {
        double lo=0.,hi=1.;
        for(int a=0;a<2;++a) {
          double d=a?e.y-o.y:e.x-o.x;
          const double x=a?box.y-.10-o.y:box.x-o.x;
          if(std::abs(d)<1e-10)d=1.e-10;
          const double u=x/d,w=(x+.20)/d;
          lo=std::max(lo,std::min(u,w)); hi=std::min(hi,std::max(u,w));
        }
        if(lo<hi) {
          r.x=eye.x+(r.x-eye.x)*lo; r.y=eye.y+(r.y-eye.y)*lo; r.z=.1;
          e=compose(z,{r.x,r.y,0});
        }
      }
    }
    check(map.update(v,z,eye,scan,rays),"scan");
    auto result=plan.plan(map,z,speed.v,request.w);
    const auto dt=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    ms=std::max(ms,dt);
    sum+=dt;
    if(result.terminal) {done=result.reached;break;}
    if(!result.command.v) {
      std::cerr<<"blocked at "<<p.x<<" "<<p.y<<" "<<p.yaw<<" prefix="<<result.covered<<"\n";
      break;
    }
    check(result.covered>=result.required && std::abs(result.command.w-request.w)<.061,"unsafe prefix");
    if(std::getenv("TRACE_ROLL") && i%20==0)
      std::cerr<<i<<" x="<<z.x<<" y="<<z.y<<" a="<<z.yaw<<" w="<<result.command.w<<" len="<<result.covered<<" end="<<result.path.back().y<<","<<result.path.back().yaw<<"\n";
    request=result.command;
    speed.v+=.38*(request.v-speed.v);
    speed.w+=.38*(request.w*(request.w>=0?left:right)-speed.w);
    p=compose(p,arc(speed,.06667));
    peak=std::max(peak,std::abs(p.y));
    for(auto b:boxes)for(int dx=0;dx<=4;dx++)for(int dy=-2;dy<=2;dy++){
      Pose t=relative(p,{b.x+.05*dx,b.y+.05*dy,0});
      gap=std::min(gap,std::hypot(std::max({0.,t.x-v.front,-v.rear-t.x}),std::max(0.,std::abs(t.y)-v.width/2)));
    }
  }
  std::cout<<"boxes="<<boxes.size()<<" goal="<<goal<<" pose="<<p.x<<","<<p.y<<","<<p.yaw
    <<" peak="<<peak<<" gap="<<gap<<" frames="<<i<<" mean_ms="<<sum/(i+1)<<" max_ms="<<ms<<std::endl;
  check(done && plan.atGoal(p) && gap>=.12,"return to line");
  check(!plan.plan(map,{},0,0).command.v,"terminal restart");
}
int main(int argc,char** argv) try {
  check(argc==2,"calibration");
  Vehicle v(argv[1]);
  LocalMap m;
  Points hits{{1,0,.1}},nothing;
  check(!m.update(v,{},eye,nothing,nothing),"missing rays");
  check(m.at(-1,0)==LocalMap::Unknown && m.at(.6,0)==LocalMap::Unknown,"blind space");
  RollingPlanner planner(v,3);
  check(!planner.plan(m,{},0,0).command.v,"blind start");
  check(m.update(v,{},eye,hits,fan(1.95)),"scan");
  check(m.at(1,0)==LocalMap::Occupied && m.at(-1,0)==LocalMap::Unknown &&
        m.at(.3,.8)==LocalMap::Unknown && m.at(.5,0)==LocalMap::Free,"mapping");
  char cells[LocalMap::width*LocalMap::height+1];
  m.encode(cells);
  const auto values=m.values();
  for(size_t j=0;j<values.size();++j)
    check(cells[j]==(values[j]<0?'?':values[j]==0?'.':'#'),"live map differs from ROS grid");
  check(cells[values.size()]=='\0' && cells[20*80+60]=='#',"map origin or length");
  auto a=planner.plan(m,{},0,0);
  check(a.command.v && a.path.back().x<2,"full path required");
  check(Braking::required(.12)>Braking::required(.08) &&
        std::abs(Braking::required(.08)-.059)<1e-7,"braking");
  a.covered=.06;
  check(!planner.usable(m,{},a,.12),"speed increase");
  m.update(v,{.4,0,.55},eye,nothing,fan(.30));
  check(m.at(1,0)==LocalMap::Occupied && m.at(.5,0)==LocalMap::Free,"occlusion memory");
  for(int i=1;i<=4;i++) {
    m.update(v,{},eye,nothing,fan(1.3));
    check(m.at(1,0)==(i==4?LocalMap::Free:LocalMap::Occupied),"clearing evidence");
  }
  m.update(v,{3.5,0,0},eye,nothing,fan(.6));
  check(m.at(.5,0)==LocalMap::Unknown && m.at(4,0)==LocalMap::Free,"window shift");
  check(m.values().size()==3200,"window dimensions");
  LocalMap short_map;
  short_map.update(v,{},eye,nothing,fan(.10));
  check(!planner.plan(short_map,{},.13,0).command.v,"insufficient clearance");
  short_map.update(v,{},eye,nothing,fan(.65));
  check(planner.plan(short_map,{},.08,0).command.v>0,"partial corridor");
  short_map.update(v,{},eye,Points{{.4,0,.1}},fan(.65));
  check(!planner.plan(short_map,{},.08,0).command.v,"new near obstacle ignored");
  check(planner.plan(m,{},.08,0,std::chrono::steady_clock::now()).timeout,"deadline");
  simulate(v,{},1.);
  simulate(v,{{1.25,0,0},{1.65,0,0}},3.);
  simulate(v,{{1.25,0,0},{1.65,0,0}},3.,.91,1.55);
  simulate(v,{{1.4,.04,0}},3.,.91,1.55);
  simulate(v,{{1.4,-.04,0},{3.5,.02,0}},5.5);
  std::cout<<"PASS rolling window and local control\n";
} catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
