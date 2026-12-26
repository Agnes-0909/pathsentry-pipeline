#pragma once
#include "ps/tracker.hpp"
#include "ps/steering_fit.hpp"
#include <limits>
#include <set>

namespace ps {
// Single forward mission in the starting odom frame, for stationary props.
// Occupancy is conservative: unseen space behind a surface is reserved, and
// a return to the line cannot erase objects which have left the camera FOV.
class DistanceTask {
  const Vehicle& car;
  struct Region { double x, y, hx, hy; };
  std::set<std::pair<int,int>> cells;
  std::vector<Region> regions;
  Route route;
  bool terminal=false, reached=false;
  static constexpr double cell=.05, margin=.15, lane=1., max_angle=.87;
  static constexpr double tail=.10;
  bool remember(const Route& points) {
    bool changed=false;
    for(auto q:points) {
      if (!std::isfinite(q.x) || !std::isfinite(q.y)) return false;
      if (q.x<-.5 || q.x>goal+.55 || std::abs(q.y)>1.15) continue;
      changed |= cells.emplace(int(std::lround(q.x/cell)),int(std::lround(q.y/cell))).second;
    }
    if(!changed) return true;
    regions.clear();
    // Run-length compression within each x slice. Never merge a distant
    // column into one global carton. Each observed surface reserves its own
    // unseen trailing space; side observations can extend this further.
    for(auto it=cells.begin();it!=cells.end();) {
      const int x=it->first, lo=it->second;
      int hi=lo;
      do {hi=it->second; ++it;}
      while(it!=cells.end() && it->first==x && it->second<=hi+3);
      regions.push_back({cell*x+.125,cell*(lo+hi)/2,.175,cell*(hi-lo)/2+.08});
    }
    return true;
  }
  // SAT against expanded oriented body, including nose swing. Keep the
  // body and a margin within the supervised corridor, not just the axle.
  bool clear(Pose p, double extra=margin) const {
    const double c=std::cos(p.yaw),s=std::sin(p.yaw);
    const double ac=std::abs(c),as=std::abs(s);
    const double r=(car.front-car.rear)*.5;
    const double x=p.x+c*r,y=p.y+s*r;
    const double a=(car.front+car.rear)*.5+extra,b=car.width*.5+extra;
    const double hx=ac*a+as*b,hy=as*a+ac*b;
    if(std::abs(y)+hy>lane || std::abs(p.yaw)>max_angle) return false;
    for(auto q:regions) {
      const double dx=q.x-x,dy=q.y-y;
      if(dx>hx+q.hx) break;
      if(dx < -hx-q.hx || std::abs(dy)>hy+q.hy) continue;
      if(std::abs(dx*c+dy*s)<=a+q.hx*ac+q.hy*as &&
         std::abs(dy*c-dx*s)<=b+q.hx*as+q.hy*ac) return false;
    }
    return true;
  }
  // Two tangent arcs with opposite curvature. For a nonzero incoming
  // heading solve the common radius from the required chord and end yaw.
  // Integrate by arc length at <= 2.5 cm spacing.
  bool link(Pose a, Pose b, Route* out=nullptr) const {
    const double dx=b.x-a.x,dy=b.y-a.y;
    if(dx<1.e-5) return false;
    const double beta=std::atan2(dy,dx);
    const double delta=std::acos(std::clamp(.5*(std::cos(beta)+std::cos(a.yaw-beta)),-1.,1.));
    const double mid=beta+(beta>=a.yaw*.5?delta:-delta);
    if(std::abs(mid)>max_angle) return false;
    const double k=(2*std::sin(mid)-std::sin(a.yaw))/dx;
    if(std::abs(k)>std::min(1.56,1./car.radius)) return false;
    if(std::abs(k)<1.e-7) {
      if(std::abs(dy)>1.e-6 || std::abs(a.yaw)>1.e-6) return false;
      int n=int(std::ceil(dx/.025));
      for(int i=1;i<=n;i++){
        Pose q{a.x+dx*i/n,b.y,0};
        if(!clear(q))return false;
        if(out)out->push_back(q);
      }
      return true;
    }
    for(int leg=0;leg<2;leg++) {
      const double end=leg?0.:mid, curvature=leg?-k:k;
      const double length=(end-a.yaw)/curvature;
      if(length < -1.e-6)return false;
      const int n=std::max(1,int(std::ceil(length/.025)));
      for(int i=0;i<n;i++){
        a=compose(a,arc({1.,curvature},length/n));
        if(!clear(a))return false;
        if(out)out->push_back(a);
      }
    }
    return std::hypot(a.x-b.x,a.y-b.y)<1.e-5;
  }
  Route search(Pose p) const {
    const Pose end{goal-tail,0,0};
    if(!clear(end) || !clear({goal,0,0}))return {};
    if(p.x>=end.x-.04) {
      if(std::abs(p.y)>.05 || std::abs(p.yaw)>.12)return {};
      return {p,{goal,0,0}};
    }
    Route path{p};
    if(!link(p,end,&path)) {
      // Shortest path on a forward lattice. Edges may span several layers,
      // so two separated obstacles can be passed together or on different sides.
      struct Node { Pose p; double cost; int parent; };
      std::vector<Node> graph{{p,0,-1}};
      const int steps=int(std::ceil((end.x-p.x)/.15));
      for(int i=1;i<=steps;++i) {
        const int sides=i==steps?0:13;
        const double x=p.x+(end.x-p.x)*i/steps;
        const int prev=int(graph.size());
        for(int j=-sides;j<=sides;j++) {
          Pose q{x,.05*j,0};
          if(!clear(q))continue;
          double best=std::numeric_limits<double>::infinity();
          int parent=-1;
          for(int a=prev-1;a>=0;--a){
            const auto& n=graph[a];
            const double dx=x-n.p.x,dy=q.y-n.p.y;
            if(std::abs(dy)>.47*dx && a!=0)continue;
            const double cost=n.cost+std::hypot(dx,dy)+
                .08*dx*(std::abs(q.y)+std::abs(n.p.y))+.02*dy*dy/(dx*dx*dx)+.003;
            if(cost>=best || !link(n.p,q))continue;
            best=cost;
            parent=a;
          }
          if(parent>=0)graph.push_back({q,best,parent});
        }
      }
      if(graph.back().p.x<end.x-1.e-6)return {};
      Route knots;
      for(int i=int(graph.size())-1;i>0;i=graph[i].parent)knots.push_back(graph[i].p);
      path.resize(1);
      for(auto i=knots.rbegin();i!=knots.rend();++i)
        if(!link(path.back(),*i,&path))return {};
    }
    if(!link(end,{goal,0,0},&path))return {};
    return path;
  }

 public:
  const double goal;
  DistanceTask(const Vehicle& v,double distance):car(v),goal(distance){
    if(!std::isfinite(goal) || goal<1. || goal>5.5) throw std::invalid_argument("invalid target_distance_m");
  }
  bool finished() const {return reached;}
  size_t occupied() const {return cells.size();}
  Route plan(Pose p,const Route& world) {
    if(terminal || !(p.x>=-.03 && p.x<goal+.07 && std::abs(p.y)<.75 &&
         std::abs(p.yaw)<.94) || !remember(world) || !clear(p,.12))return {};
    if(p.x>=goal-.030){
      terminal=true;
      reached=std::abs(p.y)<=.05 && std::abs(p.yaw)<=5*rad && clear({goal,0,0});
      return {};
    }
    if(!route.empty()){
      size_t i=nearest(route,p);
      auto e=relative(route[i],p);
      if(std::hypot(e.x,e.y)<.065 && std::abs(e.yaw)<.20 &&
          std::all_of(route.begin()+i,route.end(),[&](Pose q){return clear(q);}))
        return Route(route.begin()+i,route.end());
    }
    return route=search(p);
  }
  Speed track(Pose p,const Route& path) const {
    if(path.empty())return {};
    constexpr double ahead=.22;
    const auto u=goal-p.x<ahead ? pursuit(car,p,{p,{p.x+ahead,0.,0.}},ahead) :
                                  pursuit(car,p,path,ahead);
    if(u.v<=0)return {};
    return {u.v,fitted_turn(u.w,std::min(.15,u.v/car.radius))};
  }
};
} // namespace ps
