// Read-only comparison of a 30 cm straight segment and the default 4 m route.
#include "ps/straight_window.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace ps;
void require(bool ok, const char* why) {
  if (!ok) throw std::runtime_error(why);
}

void boundaries(const Vehicle& car) {
  Planner planner(car);
  Route limit{{1.42, 0, 0}};
  auto route = planner.plan({}, limit);
  require(pursuit(car, {}, route).w > 0, "expected long-route detour");
  require(straight_window(planner, limit, true) == Window::no_hit,
          "distant limit incorrectly counted in the 30 cm sweep");
  require(straight_window(planner, {{.65, -.21, 0}}, true) == Window::hit,
          "missed front corner near endpoint");
  require(straight_window(planner, {{.2, .2, 0}}, true) == Window::hit,
          "missed near side at start");
  require(straight_window(planner, {{.4, -.22, 0}}, true) == Window::no_hit,
          "point outside lateral margin");
  require(straight_window(planner, {}, false) == Window::unknown,
          "missing depth must stay unknown");
  require(straight_window(planner, {{NAN, 0, 0}}, true) == Window::unknown,
          "invalid depth must stay unknown");
}

// Compare with and without route reuse. Fusion stayed at the origin throughout
// the stationary capture. A fresh planner does not inherit the earlier detour.
void replay(const Vehicle& car, const char* clouds, const char* timing) {
  std::ifstream input(clouds), times(timing);
  std::string line;
  require(bool(std::getline(input, line)) &&
          line == "scene,stamp_ns,frame,observed,preview_w_radps,base_xy_m", "cloud header");
  require(bool(std::getline(times, line)) && line == "capture_ns,arrival_ns", "timing header");
  Planner retained(car);
  int near = 0, far = 0, direct = 0, reused_turn = 0, fresh_turn = 0;
  int64_t origin = 0, last = 0, last_frame = 0;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    std::string scene, stamp, frame, observed, turn;
    require(std::getline(row, scene, ',') && std::getline(row, stamp, ',') &&
            std::getline(row, frame, ',') && std::getline(row, observed, ',') &&
            std::getline(row, turn, ',') && observed == "1", "invalid observation");
    auto t = std::stoll(stamp), id = std::stoll(frame);
    require(t > last && id > last_frame, "unordered observation");
    last = t;
    last_frame = id;
    Route points;
    while (row >> std::ws && !row.eof()) {
      Pose point;
      require(bool(row >> point.x >> point.y), "incomplete xy pair");
      points.push_back(point);
    }
    require(!points.empty(), "missing cells");
    auto window = straight_window(retained, points, true);
    if (scene == "near") {
      require(window == Window::hit, "missed close box");
      ++near;
      continue;
    }
    require(scene == "far" && window == Window::no_hit, "unexpected short-segment hit");
    if (!origin) origin = t;
    require(bool(std::getline(times, line)) && t - origin == std::stoll(line),
            "cloud and timing mismatch");
    const auto current = pursuit(car, {}, retained.plan({}, points));
    Planner reset(car);
    const auto fresh = pursuit(car, {}, reset.plan({}, points));
    require(current.v > 0 && fresh.v > 0 && std::stod(turn) > 0, "missing long-route preview");
    if (std::abs(current.w) > .001) ++reused_turn;
    if (std::abs(fresh.w) > .001) ++fresh_turn;
    if (std::abs(fresh.w) <= .001 && std::abs(current.w) > .001) ++direct;
    ++far;
  }
  std::cout << "near_hits=" << near << " far_no_hits=" << far
            << " retained_turns=" << reused_turn << " fresh_turns=" << fresh_turn
            << " straight_only_after_reset=" << direct << '\n';
  require(far == 480 && near == 37 && !std::getline(times, line), "incomplete fixture");
  require(direct > 0 && fresh_turn > 0, "did not exercise both route cases");
}

int main(int argc, char** argv) try {
  require(argc == 4, "expected vehicle YAML, obstacle CSV and timing CSV");
  Vehicle car(argv[1]);
  boundaries(car);
  replay(car, argv[2], argv[3]);
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
