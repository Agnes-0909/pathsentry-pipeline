#pragma once
#include "ps/local_map.hpp"
#include "ps/tracker.hpp"
#include "ps/steering_fit.hpp"
#include <chrono>

namespace ps {
// The stopping model is a low-speed estimate, not a measured vehicle limit.
// Reserve the full freshness interval separately from braking. A stationary
// start must already have room to stop at the requested speed.
struct Braking {
  static constexpr double cruise=.08, latency=.25, reaction=.225, deceleration=.4;
  static double distance(double v) {
    return reaction*std::abs(v)+v*v/(2*deceleration);
  }
  static double required(double measured) {
    const double v=std::max(std::abs(measured),cruise);
    return latency*v+1.5*distance(v);
  }
};

struct LocalPlan {
  Route path;
  double covered=0, required=0;
  Speed command{};
  bool terminal=false, reached=false, timeout=false;
};

// Receding-horizon forward search. Every retained prefix can be used on
// its own, including when no branch can yet see the task endpoint.
class RollingPlanner {
  const Vehicle& car;
  const double goal;
  static constexpr double ds=.025, max_k=1.56;
  static constexpr int steps=8, layers=8;
  const double limit;
  bool done=false;
  double preference=0;
  struct Node {
    Pose p;
    double k=0, cost=0, length=0;
    int parent=-1;
  };
  using Clock=std::chrono::steady_clock;
  bool step(const LocalMap& map,Pose& p,LocalMap::Body& body,Pose delta,double k,double d) const {
    const Pose q=compose(p,delta);
    if(std::abs(q.yaw)>.87 || std::abs(q.y)>.72)return false;
    auto next=map.body(car,q);
    // Bound the sagitta of every body point over this arc.
    const double r=std::hypot(car.front,car.width*.5);
    const double pad=std::abs(k)*(1+r*std::abs(k))*d*d/8.;
    if(!map.clear(car,body,next,pad))return false;
    p=q; body=next;
    return true;
  }

 public:
  RollingPlanner(const Vehicle& v,double target)
    :car(v),goal(target),limit(std::min(max_k,1./v.radius)) {
    if(!(goal>=1 && goal<=5.5))throw std::invalid_argument("target_dis_m outside [1, 5.5]");
  }
  bool atGoal(Pose p) const {
    return p.x>=goal-.03 && p.x<=goal+.05 && std::abs(p.y)<=.05 && std::abs(p.yaw)<=5*rad;
  }
  // Check the actual, slew-limited control too, including the extra travel
  // needed if the wheel speed has increased since the last camera frame.
  bool usable(const LocalMap& map,Pose p,const LocalPlan& plan,double speed) const {
    if(!(std::abs(speed)<.15 && plan.command.v==Braking::cruise &&
         std::abs(plan.command.w)<=.150001 && plan.covered>=Braking::required(speed)))return false;
    auto body=map.body(car,p);
    const double k=plan.command.w/plan.command.v;
    for(double left=Braking::required(speed);left>1.e-8;left-=ds) {
      const double d=std::min(ds,left);
      if(!step(map,p,body,arc({1,k},d),k,d))return false;
    }
    return true;
  }

  LocalPlan plan(const LocalMap& map,Pose p,double speed,double last_w,
                 Clock::time_point deadline=Clock::time_point::max()) {
    LocalPlan out;
    if(done || !(p.x>=-.012 && p.x<=goal+.07 && std::abs(p.y)<.72 &&
        std::abs(p.yaw)<.92 && std::abs(speed)<.15 && std::abs(last_w)<=.150001))return out;
    out.required=Braking::required(speed);
    if(p.x>=goal-.03) {
      done=out.terminal=true;
      out.reached=atGoal(p);
      return out;
    }
    // Plan slightly beyond the stopping point when close to the goal.
    // This tests braking clearance without pretending the car can stop
    // instantaneously at the last known point.
    const double horizon=std::min(steps*layers*ds,std::max(std::hypot(goal-p.x,p.y),out.required));
    std::vector<Node> tree{{p}};
    tree.reserve(1+layers*64);
    std::vector<int> active{0};
    std::vector<Node> candidates;
    candidates.reserve(320);
    Node best{p};
    double score=-1e9;
    const std::array<double,5> bends={0.,limit*.5,-limit*.5,limit,-limit};
    std::array<Pose,5> deltas;
    for(size_t i=0;i<bends.size();++i)deltas[i]=arc({1,bends[i]},ds);
    for(int depth=0;depth<layers && !active.empty();++depth) {
      candidates.clear();
      for(int parent:active) {
        if(Clock::now()>=deadline) {out.timeout=true; return out;}
        const Node& from=tree[parent];
        for(size_t i=0;i<bends.size();++i) {
          Node n=from;
          n.k=bends[i]; n.parent=parent;
          auto body=map.body(car,n.p);
          const double dk=n.k-(depth?from.k:preference);
          n.cost+=.00015*dk*dk;
          for(int j=0;j<steps && n.length+1e-8<horizon;++j) {
            if(!step(map,n.p,body,deltas[i],n.k,ds))break;
            n.length+=ds;
            n.cost+=ds*(.50*n.p.y*n.p.y+.03*n.p.yaw*n.p.yaw+.002*n.k*n.k);
          }
          if(n.length<=from.length)continue;
          // Prefer a long traversable corridor; penalize lateral offset,
          // residual heading and unnecessary changes of curvature.
          const double home=n.p.y+.015*std::sin(n.p.yaw);
          const bool final_segment=goal-p.x<1.6 && n.length+.001>=horizon;
          const double merit=3*n.length+(final_segment?1.:0.)+.15*(n.p.x-p.x)-n.cost-
              (final_segment?10.:.5)*home*home-(final_segment?1.25:.055)*n.p.yaw*n.p.yaw;
          if(merit>score && n.length+1.e-9>=out.required) {best=n;score=merit;}
          if(n.length-from.length>steps*ds-.001 && n.length+1.e-8<horizon)
            candidates.push_back(n);
        }
      }
      // Keep different offsets and headings, not 64 variants of straight.
      std::stable_sort(candidates.begin(),candidates.end(),
          [](const Node& a,const Node& b){return a.cost<b.cost;});
      bool used[33][25]{};
      active.clear();
      for(const auto& n:candidates) {
        auto& seen=used[16+int(std::lround(n.p.y/.05))][12+int(std::lround(n.p.yaw/.08))];
        if(seen)continue;
        seen=true;
        active.push_back(int(tree.size()));
        tree.push_back(n);
        if(active.size()==64)break;
      }
    }
    if(best.parent<0)return out;
    std::vector<Node> chain;
    for(Node n=best;n.parent>=0;n=tree[n.parent])chain.push_back(n);
    out.path.push_back(p);
    for(auto i=chain.rbegin();i!=chain.rend();++i) {
      const Pose delta=arc({1,i->k},ds);
      while(out.covered<i->length-1.e-8) {
        out.path.push_back(compose(out.path.back(),delta));
        out.covered+=ds;
      }
    }
    const auto u=pursuit(car,p,out.path,.18);
    if(u.v<=0)return out;
    const double w=std::clamp(fitted_turn(u.w),last_w-.06,last_w+.06);
    out.command={Braking::cruise,std::round(w*1000.)/1000.};
    if(!usable(map,p,out,speed))out.command={};
    else preference=chain.back().k;
    return out;
  }
};
} // namespace ps
