#pragma once
#include "ps/tracker.hpp"
#include "ps/steering_fit.hpp"
#include <chrono>
#include <limits>
#include <set>

namespace ps {
// Single forward mission in the starting odom frame, for stationary props.
// Occupancy is conservative: unseen space behind a surface is reserved, and
// a return to the line cannot erase objects which have left the camera FOV.
class DistanceTask {
 public:
  using Clock=std::chrono::steady_clock;
  static constexpr double cell=.05;

 private:
  Clock::time_point deadline=Clock::time_point::max();
  bool timeout=false;
  bool expired() {
    if(deadline!=Clock::time_point::max() && Clock::now()>=deadline) timeout=true;
    return timeout;
  }
  const Vehicle& car;
  struct Region { double x, y, hx, hy; };
  std::set<std::pair<int,int>> cells;
  std::vector<Region> regions;
  Route route;
  bool terminal=false, reached=false;
  static constexpr double margin=.15, lane=1., max_angle=.87, max_k=1.56;
  static constexpr double tail=.10;
  bool remember(const Route& points) {
    bool changed=false;
    for(const auto& q:points)
      if (!std::isfinite(q.x) || !std::isfinite(q.y)) return false;
    for(const auto& q:points) {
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
  // A disk centred on the rear axle lies inside every orientation of the
  // padded car. If a single x column excludes every possible disk centre,
  // no forward path can cross it. Partial barriers still need a search.
  bool closedColumn(double from) const {
    const double r=margin+std::min({car.front,car.rear,car.width*.5});
    double column=-10., through=0.;
    for(const auto& q:regions) {
      if(q.x+q.hx<from || q.x-q.hx>goal)continue;
      if(q.x!=column) {
        column=q.x;
        through=-lane+r;
      }
      if(q.y-q.hy-r>through)continue;
      through=std::max(through,q.y+q.hy+r);
      if(through>=lane-r)return true;
    }
    return false;
  }
  // Project both ends of a short constant-curvature segment onto the SAME
  // axis. A gap >= margin on that axis implies at least that much Euclidean
  // clearance. Missing a separating axis can only reject a candidate.
  struct Body {
    double x, y, c, s, hx, hy;
  };
  Body body(Pose p) const {
    const double c=std::cos(p.yaw), s=std::sin(p.yaw);
    const double r=.5*(car.front-car.rear);
    const double a=.5*(car.front+car.rear), b=.5*car.width;
    return {p.x+r*c,p.y+r*s,c,s,a*std::abs(c)+b*std::abs(s),a*std::abs(s)+b*std::abs(c)};
  }
  bool separated(const Body& a, const Body& b, const Region& q, double pad) const {
    auto axis = [&](double u, double v) {
      const double extent=q.hx*std::abs(u)+q.hy*std::abs(v)+pad;
      auto radius = [&](const Body& t) {
        return .5*(car.front+car.rear)*std::abs(u*t.c+v*t.s)+
               .5*car.width*std::abs(u*t.s-v*t.c);
      };
      const double da=(a.x-q.x)*u+(a.y-q.y)*v;
      if(std::abs(da)<=extent+radius(a))return false;
      const double db=(b.x-q.x)*u+(b.y-q.y)*v;
      return (da<0 ? -db : db)>extent+radius(b);
    };
    if(axis(a.c,a.s) || axis(-a.s,a.c))return true;
    // Additional supporting planes around the corners. A square extension
    // along both body axes previously demanded up to sqrt(2)*margin.
    constexpr double c=.9238795325112867, s=.3826834323650898, h=.7071067811865475;
    for(auto [u,v]:{std::pair{h,h},{-h,h},{c,s},{-c,s},{s,c},{-s,c}})
      if(axis(a.c*u-a.s*v,a.s*u+a.c*v))return true;
    return false;
  }
  bool swept(const Body& a, const Body& b, double pad) const {
    const double left=std::min(a.x-a.hx,b.x-b.hx)-pad;
    const double right=std::max(a.x+a.hx,b.x+b.hx)+pad;
    const double lo=std::min(a.y-a.hy,b.y-b.hy)-pad;
    const double hi=std::max(a.y+a.hy,b.y+b.hy)+pad;
    if(lo< -lane || hi>lane)return false;
    for(const auto& q:regions) {
      if(q.x-q.hx>right)break;
      if(q.x+q.hx<left || q.y-q.hy>hi || q.y+q.hy<lo)continue;
      if(!separated(a,b,q,pad))return false;
    }
    return true;
  }
  bool clear(Pose p, double extra=margin) const {
    const auto a=body(p);
    return std::abs(p.yaw)<=max_angle && swept(a,a,extra);
  }
  // For any body point along an arc, the deviation from its endpoint
  // chord is bounded by max|d²position/ds²| * ds² / 8.
  double arcPad() const {
    const double radius=std::hypot(std::max(car.front,car.rear),car.width*.5);
    return margin+max_k*(1.+radius*max_k)*.025*.025/8.;
  }
  bool remainderClear(size_t first) const {
    auto a=body(route[first]);
    if(!swept(a,a,margin))return false;
    for(size_t i=first+1;i<route.size();++i) {
      const auto b=body(route[i]);
      if(!swept(a,b,arcPad()))return false;
      a=b;
    }
    return true;
  }
  // Two tangent arcs with opposite curvature. For a nonzero incoming
  // heading solve the common radius from the required chord and end yaw.
  // Integrate by arc length at <= 2.5 cm spacing.
  bool link(Pose a, Pose b, Route* out=nullptr, double reserve=0.) const {
    const double dx=b.x-a.x,dy=b.y-a.y;
    if(dx<1.e-5) return false;
    const double beta=std::atan2(dy,dx);
    const double delta=std::acos(std::clamp(.5*(std::cos(beta)+std::cos(a.yaw-beta)),-1.,1.));
    const double mid=beta+(beta>=a.yaw*.5?delta:-delta);
    if(std::abs(a.yaw)>max_angle || std::abs(mid)>max_angle) return false;
    const double k=(2*std::sin(mid)-std::sin(a.yaw))/dx;
    if(std::abs(k)>std::min(max_k,1./car.radius)) return false;
    auto prev=body(a);
    if(std::abs(k)<1.e-7) {
      if(std::abs(dy)>1.e-6 || std::abs(a.yaw)>1.e-6) return false;
      if(!swept(prev,body(b),margin+reserve))return false;
      if(!out)return true;
      int n=int(std::ceil(dx/.025));
      for(int i=1;i<=n;i++){
        Pose q{a.x+dx*i/n,b.y,0};
        out->push_back(q);
      }
      return true;
    }
    for(int leg=0;leg<2;leg++) {
      const double end=leg?0.:mid, curvature=leg?-k:k;
      const double length=(end-a.yaw)/curvature;
      if(length < -1.e-6)return false;
      const int n=std::max(1,int(std::ceil(length/.025)));
      const Pose step=arc({1.,curvature},length/n);
      const double pad=arcPad()+reserve;
      for(int i=0;i<n;i++){
        a=compose(a,step);
        const auto next=body(a);
        if(!swept(prev,next,pad))return false;
        prev=next;
        if(out)out->push_back(a);
      }
    }
    return std::hypot(a.x-b.x,a.y-b.y)<1.e-5;
  }
  // Try a single lateral offset for the corridor before using the general
  // graph. Independent entry and exit positions permit a short straight leg
  // between bends. The room to start turning back depends on the rear axle.
  bool detour(Pose p, Pose end, Route& path, double reserve) {
    const double span=end.x-p.x;
    const int steps=int(std::ceil(span/.04));
    const double dx=span/steps;
    for(int band=1;band<=13;band++) {
      if(expired())return false;
      // Prefer a full cell of lateral displacement and then refine within
      // that band. Each arc still uses the original footprint and limits.
      for(double sub:{0.,.0125,.025,.0375}) for(double sign:{1.,-1.}) {
        const double y=sign*(band*cell-sub);
        if(std::abs(y)>.65+1.e-8)continue;
        // This is a fast path only. If a constant offset would itself
        // cross an obstacle, leave alternating turns to the graph search.
        const auto obstructs=[&](const Region& q) {
          return q.x+q.hx>=p.x && q.x-q.hx<=end.x &&
                 std::abs(y-q.y)<=q.hy+car.width*.5+margin+reserve;
        };
        if(std::any_of(regions.begin(),regions.end(),obstructs))continue;
        const double d=std::abs(y);
        const double home=std::max(d/std::tan(.5*max_angle),
                                   std::sqrt(std::max(0.,4*d/max_k-d*d)));
        int entry=0;
        for(int i=1;i<steps;i++) {
          if((i%16)==0 && expired())return false;
          const double x=p.x+i*dx;
          if(end.x-x<home)break;
          const Pose q{x,y,0};
          if(link(p,q,nullptr,reserve))entry=i;
          if(!entry || !link(q,end,nullptr,reserve))continue;
          const Pose a{p.x+entry*dx,y,0};
          path.resize(1);
          if(link(p,a,&path,reserve) && (i==entry || link(a,q,&path,reserve)) &&
             link(q,end,&path,reserve))
            return true;
        }
      }
    }
    return false;
  }
  // First try one layer opposite each group blocking the centreline. Align
  // the body centre with the obstacle, accounting for the rear axle offset.
  // These layers only guide the search. Every edge checks all regions.
  std::vector<double> obstacleLayers(Pose p, Pose end) const {
    std::vector<double> layers;
    double first=0., last=0.;
    bool active=false;
    auto flush=[&] {
      const double x=.5*(first+last-car.front+car.rear);
      if(x>p.x && x<end.x)layers.push_back(x);
    };
    for(const auto& q:regions) {
      if(q.x+q.hx<p.x || q.x-q.hx>end.x ||
         std::abs(q.y)>q.hy+car.width*.5+margin+.005)continue;
      if(!active || q.x-q.hx>last+1.e-7) {
        if(active)flush();
        first=q.x-q.hx;
        active=true;
      }
      last=q.x+q.hx;
    }
    if(active)flush();
    layers.push_back(end.x);
    return layers;
  }
  bool lattice(Pose p, Pose end, Route& path, const std::vector<double>& layers, double reserve) {
    // Shortest path on a forward lattice. Edges may span several layers,
    // so two separated obstacles can be passed together or on different sides.
    struct Node { Pose p; double cost; int parent; };
    std::vector<Node> graph{{p,0,-1}};
    for(double x:layers) {
      const int sides=x==end.x?0:13;
      const int prev=int(graph.size());
      for(int j=-sides;j<=sides;j++) {
        Pose q{x,.05*j,0};
        if(!clear(q))continue;
        double best=std::numeric_limits<double>::infinity();
        int parent=-1;
        for(int a=prev-1;a>=0;--a){
          if(a%32==0 && expired())return false;
          const auto& n=graph[a];
          const double dx=x-n.p.x,dy=q.y-n.p.y;
          if(std::abs(dy)>.47*dx && a!=0)continue;
          const double cost=n.cost+std::hypot(dx,dy)+
              .08*dx*(std::abs(q.y)+std::abs(n.p.y))+.02*dy*dy/(dx*dx*dx)+.003;
          if(cost>=best || !link(n.p,q,nullptr,reserve))continue;
          best=cost;
          parent=a;
        }
        if(parent>=0)graph.push_back({q,best,parent});
      }
    }
    if(graph.back().p.x!=end.x)return false;
    Route knots;
    for(int i=int(graph.size())-1;i>0;i=graph[i].parent)knots.push_back(graph[i].p);
    path.resize(1);
    for(auto i=knots.rbegin();i!=knots.rend();++i)
      if(!link(path.back(),*i,&path,reserve))return false;
    return true;
  }
  Route search(Pose p) {
    const Pose end{goal-tail,0,0};
    if(!clear(end) || !clear({goal,0,0}) || closedColumn(p.x))return {};
    if(p.x>=end.x-.04) {
      if(std::abs(p.y)>.05 || std::abs(p.yaw)>.12)return {};
      if(!swept(body(p),body({goal,0,0}),margin))return {};
      return {p,{goal,0,0}};
    }
    Route path{p};
    // Prefer an extra 5 mm on bends to absorb small tracking errors.
    if(!link(p,end,&path) && !detour(p,end,path,.005) && !detour(p,end,path,0.)) {
      const auto sparse=obstacleLayers(p,end);
      const bool guided=sparse.size()>=3 && (lattice(p,end,path,sparse,.005) ||
                                             lattice(p,end,path,sparse,0.));
      if(!guided) {
        if(expired())return {};
        const int steps=int(std::ceil((end.x-p.x)/.15));
        std::vector<double> full;
        for(int i=1;i<steps;i++)full.push_back(p.x+(end.x-p.x)*i/steps);
        full.push_back(end.x);
        if(!lattice(p,end,path,full,0.))return {};
      }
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
  const auto& occupiedCells() const {return cells;}
  bool timedOut() const {return timeout;}
  Route plan(Pose p,const Route& world, Clock::time_point until=Clock::time_point::max()) {
    deadline=until;
    timeout=false;
    if(terminal || !(p.x>=-.03 && p.x<goal+.07 && std::abs(p.y)<.75 &&
         std::abs(p.yaw)<.94) || !remember(world) || expired() || !clear(p,.12))return {};
    if(p.x>=goal-.030){
      terminal=true;
      reached=std::abs(p.y)<=.05 && std::abs(p.yaw)<=5*rad && clear({goal,0,0});
      return {};
    }
    if(!route.empty()){
      size_t i=nearest(route,p);
      auto e=relative(route[i],p);
      if(std::hypot(e.x,e.y)<.065 && std::abs(e.yaw)<.20 &&
          remainderClear(i) && !expired())
        return Route(route.begin()+i,route.end());
    }
    route=search(p);
    if(expired())route.clear();
    return route;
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
