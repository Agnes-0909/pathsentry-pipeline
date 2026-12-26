// Offline sensitivity study only. No ROS, actuator or production gain setting.
#include "ps/line_trial.hpp"
#include "trial_course.hpp"
#include <iomanip>
#include <iostream>
#include <string_view>

namespace {
using namespace ps;
void check(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}
struct Response {
  const char* name;
  double right, left;
  double gain(double yaw) const { return yaw < 0 ? right : left; }
};

// At nominal 0.08 m/s the two fixed test commands were +/-0.15 rad/s.
// Values are alternative hypotheses from the same arcs, not independent
// ground truth. The earlier left run only has ten steady visual samples.
constexpr double nominal_radius = .08/.15;
constexpr Response vision{"visual",nominal_radius/.3329,nominal_radius/.5594};
constexpr Response models[] = {
    {"ideal",1,1}, vision, {"fusion",nominal_radius/.3419,nominal_radius/.6096},
    {"wheel",nominal_radius/.3900,nominal_radius/.9138}};

// Keep the interrupted-run replay above reproducible. The second set uses
// the complete left arc in 07_location/reports/left_after_update_20261226.
constexpr Response completed[] = {
    {"ideal",1,1}, {"visual",nominal_radius/.3329,nominal_radius/.5847},
    {"fusion",nominal_radius/.3419,nominal_radius/.6073},
    {"wheel",nominal_radius/.3900,nominal_radius/.9557}};

Speed candidate(const Vehicle& car, Speed request) {
  const double limit=std::min(.30,request.v/car.radius);
  return {request.v,std::clamp(request.w/vision.gain(request.w),-limit,limit)};
}

struct Result {
  double first=0, peak=0, clearance=10, tail=0, max_w=0;
  Pose p;
  bool reached=false, bypass=false;
  bool accepted() const {
    return reached && bypass && clearance>=.12 && first<=.05 && tail<=.05 &&
        std::abs(p.x-course::goal)<=.10 && std::abs(p.yaw)<=5*rad;
  }
};

Result simulate(const Vehicle& car, const course::Room& room, course::RangeCamera& camera,
                Response plant, bool compensate, bool updated) {
  LineTrial trial(car,course::goal,updated && compensate);
  Result r;
  std::deque<Pose> history;
  Speed demand, actual, pending;
  // 60 Hz truth, 15 Hz camera, 100 ms delivery delay and 100 ms first-order
  // dynamics. Each observation uses the exposure pose, not the arrival pose.
  std::deque<Speed> queue;
  int stopped=-1;
  constexpr double dt=1./60;
  for (int tick=0; tick<60*75; ++tick) {
    if (tick%4==0 && stopped<0) {
      auto scene=camera.observe(r.p);
      room.add_background(scene,r.p,tick/4);
      Route world;
      for (const auto& q:scene.obstacles) world.push_back(compose(r.p,{q.x,q.y,0}));
      const auto path=scene.observed ? trial.plan(r.p,world) : Route{};
      pending=trial.track(r.p,path);
      if (!pending.v) stopped=tick;
      if (compensate && !updated) pending=candidate(car,pending);
      if (updated && compensate) check(std::abs(pending.w)<=.15,"arc preview limit");
      check(pending.v>=0 && pending.v<=.08 && std::abs(pending.w)<=pending.v/car.radius+1e-9,
            "command limit");
      r.max_w=std::max(r.max_w,std::abs(pending.w));
    }
    queue.push_back(pending);
    if (queue.size()>6) {
      demand=queue.front();
      queue.pop_front();
    }
    const double a=1-std::exp(-dt/.1);
    const double speed=demand.v*(.074/.08);
    const double yaw=demand.w*(.074/.08)*plant.gain(demand.w);
    actual.v+=a*(speed-actual.v);
    actual.w+=a*(yaw-actual.w);
    r.p=compose(r.p,arc(actual,dt));
    history.push_back(r.p);
    while (history.front().x<r.p.x-.50) history.pop_front();
    r.clearance=std::min(r.clearance,course::gap(car,r.p,course::box));
    r.peak=std::max(r.peak,std::abs(r.p.y));
    if (r.p.x<=.50) r.first=std::max(r.first,std::abs(r.p.y));
    if (r.p.x>=2.23 && r.p.x<2.24 && r.p.y<-.30) r.bypass=true;
    if (stopped>=0 && tick-stopped>=66) {
      r.reached=trial.finished() && demand.v==0 && demand.w==0 &&
                std::abs(actual.v)+std::abs(actual.w)<.0001;
      break;
    }
  }
  for (const auto& p:history) r.tail=std::max(r.tail,std::abs(p.y));
  return r;
}
}  // namespace

int main(int argc, char** argv) try {
  const bool updated=argc==5 && std::string_view(argv[4])=="--completed-arcs";
  check(argc==4 || updated,"vehicle YAML, stereo YAML and obstacle CSV [--completed-arcs]");
  Vehicle car(argv[1]);
  course::RangeCamera camera(car,argv[2]);
  course::Room room(argv[3]);
  check(candidate(car,{}).w==0 && candidate(car,{.08,0}).w==0, "stop/straight changed");
  check(candidate(car,{.08,-.15}).w>-.15 && candidate(car,{.08,.15}).w>.15,
        "asymmetric correction direction");
  std::cout<<"plant,compensated,reached,passed,first_m,peak_m,gap_m,tail_m,x_m,y_m,yaw_deg,max_w\n";
  const auto& responses=updated ? completed : models;
  for (auto plant:responses) for (bool compensate:{false,true}) {
    auto r=simulate(car,room,camera,plant,compensate,updated);
    std::cout<<std::fixed<<std::setprecision(6)<<plant.name<<','<<compensate<<','
             <<r.reached<<','<<r.accepted()<<','<<r.first<<','<<r.peak<<','
             <<r.clearance<<','<<r.tail<<','<<r.p.x<<','<<r.p.y<<','<<r.p.yaw/rad<<','
             <<r.max_w<<std::endl;
    if (plant.right==1 && !compensate) check(r.accepted(),"nominal baseline failed");
    if (plant.right==vision.right && compensate) check(r.accepted(),"matched plant failed");
    if (updated && compensate) check(r.accepted(),"completed arc preview outside limits");
  }
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
