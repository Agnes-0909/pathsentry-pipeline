#include "ps/line_trial.hpp"
#include "trial_course.hpp"
#include <iostream>

namespace {
using namespace ps;
void require(bool ok, const char* what) {
  if (!ok) throw std::runtime_error(what);
}

void verify(const Vehicle& car) {
  Vehicle real=car;
  real.mock=false;
  bool rejected=false;
  try { LineTrial invalid(real,3.5,true); }
  catch (const std::invalid_argument&) { rejected=true; }
  require(rejected,"arc preview cannot drive a non-mock vehicle");
  LineTrial calibrated(car,3.5,true);
  require(!calibrated.track({},{}).v && !calibrated.track({},{}).w,"preview stop");
  require(calibrated.track({},{{.3,0,0}}).w==0,"preview straight");
  auto turn_right=calibrated.track({},{{.3,-.05,0}});
  auto turn_left=calibrated.track({},{{.3,.05,0}});
  require(turn_right.w<0 && turn_left.w>0 && -turn_right.w<turn_left.w &&
          turn_left.v==turn_right.v && turn_left.v==.08,
          "directional preview");
  require(calibrated.track({},{{.2,.18,0}}).w==.15 &&
          calibrated.track({},{{.2,-.18,0}}).w==-.15,"measured command envelope");
  // Short calibration preview ends well before the reference target.
  // It must still reject objects in the stopping envelope or the route.
  LineTrial calibration(car, 1.);
  Route marker{{1.60, .10, 0}, {1.60, .20, 0}, {1.60, .30, 0}};
  for (int step=0; step<=20; ++step) {
    Pose p = arc({.074, .133}, step * .125);
    auto path = calibration.plan(p, marker);
    require(!path.empty() && std::abs(path.back().x-1.) < 1e-6, "short calibration preview");
  }
  require(calibration.plan({}, {{.45,0,0}}).empty(), "short route obstacle");
  require(calibration.plan({}, {{1.17,0,0}}).empty(), "short route nose margin");
  LineTrial t(car);
  Route backstop;
  for (int i = -15; i <= 15; ++i) backstop.push_back({6.5, .08 * i, 0});
  auto path = t.plan({3.4, 0, 0}, backstop);
  require(!path.empty() && std::abs(path.back().x - 5.5) < 1e-6 &&
          pursuit(car, {3.4, 0, 0}, path).w == 0, "wall beyond goal affected approach");
  require(t.plan({5.1, 0, 0}, {{5.7, 0, 0}}).empty() && !t.finished(),
          "missed obstacle past rear axle goal but inside nose margin");
  LineTrial stop(car);
  require(!stop.plan({5.36, 0, 0}, {}).empty(), "stopped too early");
  require(!stop.plan({5.46, 0, 0}, {}).empty(), "stopped outside braking distance");
  require(stop.plan({5.48, 0, 0}, {}).empty() && stop.finished(), "missed goal");
  require(stop.plan({5.32, 0, 0}, {}).empty() && stop.finished(), "resumed after stop");
  LineTrial error(car);
  require(error.plan({5.48, .11, 0}, {}).empty() && !error.finished(), "false completion");
  LineTrial pass(car);
  Route box{{2.90, -.08, 0}, {2.90, 0, 0}, {2.90, .08, 0}};
  path = pass.plan({.6, 0, 0}, box);
  require(!path.empty() && pursuit(car, {.6, 0, 0}, path).w > .001, "no detour");
  // A brief loss of points must not cause replanning through the obstacle.
  auto held = pass.plan({.7, 0, 0}, {});
  require(!held.empty() && held[nearest(held, {3, 0, 0})].y > .33, "lost detour");
  LineTrial right(car);
  for (int i = 1; i <= 11; ++i) box.push_back({2.9, .10 * i, 0});
  path = right.plan({.6, 0, 0}, box);
  require(!path.empty() && pursuit(car, {.6, 0, 0}, path).w < -.001, "ignored occupied left");
  std::cout << "PASS finite path, nose margin, goal latch and both sides\n";
}
}

int main(int argc, char** argv) try {
  require(argc == 3, "expected vehicle geometry and X5 points");
  Vehicle car(argv[1]);
  verify(car);
  course::Room room(argv[2]);
  for (int i = 0; i < 42; ++i) {
    LineTrial t(car,course::goal);
    const auto path = t.plan({},room.scan(i));
    require(!path.empty() && path.back().x <= 3.50001, "no short course route");
    require(path.at(nearest(path,{2.2,0,0})).y < -.35, "expected clear right side");
    for (auto p : path) {
      require(course::gap(car,p,course::box) >= .12, "clipped box corner");
      if (p.x <= .5 || p.x >= 3.) require(std::abs(p.y) <= .05, "line tolerance");
    }
  }
  std::cout << "PASS 42 X5 point sets, right clearance and return\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
