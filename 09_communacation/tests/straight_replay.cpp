// Passive playback of supervised drives and the motor-off push.
// Never starts ROS, opens a serial port or drives motors.
#include "ps/planning.hpp"
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace {
using namespace ps;
using Fields = std::vector<std::string>;
struct Sample {
  double t;
  Pose p;
};
using Track = std::vector<Sample>;

void check(bool ok, const char* error) {
  if (!ok) throw std::runtime_error(error);
}

template <typename Fn>
void read(const char* path, Fn consume) {
  std::ifstream stream(path);
  std::string line;
  check(bool(std::getline(stream, line)), "missing CSV header");
  while (std::getline(stream, line)) {
    std::istringstream row(line);
    Fields fields;
    std::string value;
    while (std::getline(row, value, ',')) fields.push_back(value);
    consume(fields);
  }
}

Pose mean(const Track& track, double start) {
  Pose sum;
  int count = 0;
  for (auto [t, p] : track) {
    if (t < start || t >= start + 1) continue;
    sum.x += p.x;
    sum.y += p.y;
    sum.yaw += p.yaw;  // This short test stays close to zero.
    ++count;
  }
  check(count >= 5, "incomplete stationary window");
  return {sum.x/count, sum.y/count, sum.yaw/count};
}

// Rebase each pulse independently. During the pause between pulses 1 and 2
// localization restarted. Only join pulses when the chassis has not been moved.
void series(const char* observations, const char* feedback) {
  struct Feedback { double t, v, w; bool armed; };
  struct Segment {
    std::map<std::string, Track> poses;
    double first = 0, last = 0, stop = 0;
    std::vector<Feedback> status;
  };
  std::map<int, Segment> runs;
  read(observations, [&](const Fields& f) {
    auto& run = runs[std::stoi(f.at(0))];
    const auto& src = f.at(1);
    const double t = std::stoll(f.at(2)) * 1.e-9;
    if (src == "speed") {
      if (std::stod(f.at(6)) || std::stod(f.at(7))) {
        if (!run.first) run.first = t;
        run.last = t;
      }
      return;
    }
    if (src == "delta") {
      check(f.at(10) == "1" && std::stoll(f.at(14)) <= 1000000, "stereo discontinuity");
      return;
    }
    if (src == "fusion")
      check(f.at(10) == "1" && f.at(11) == "1" && f.at(12) == "0", "unpaired motion");
    auto& poses = run.poses[src];
    if (!poses.empty()) check(t > poses.back().t && t - poses.back().t < .35, "pose gap");
    poses.push_back({t, {std::stod(f.at(3)), std::stod(f.at(4)), std::stod(f.at(5))}});
  });
  read(feedback, [&](const Fields& f) {
    auto& run = runs.at(std::stoi(f.at(0)));
    const double t = std::stod(f.at(2));
    if (f.at(1) == "stop_request") run.stop = t;
    else run.status.push_back({t, std::stod(f.at(4)), std::stod(f.at(5)), f.at(6) == "1"});
  });
  std::map<std::string, Pose> total;
  std::map<std::string, double> peak;
  check(runs.size() == 4, "expected four segments");
  for (auto& [index, run] : runs) {
    check(run.first && run.last > run.first && run.stop > 0 && run.stop < 1.62, "bad segment");
    for (auto name : {"visual", "wheel", "fusion"}) {
      auto& poses = run.poses.at(name);
      Pose base = mean(poses, run.first - 1.85);
      Pose step = relative(base, mean(poses, run.last + .85));
      for (auto s : poses) {
        Pose p = compose(total[name], relative(base, s.p));
        peak[name] = std::max(peak[name], std::abs(p.y));
      }
      auto end = total[name] = compose(total[name], step);
      std::cout << index << ' ' << name << " frames=" << poses.size() << " dx=" << step.x
                << " x=" << end.x << " y=" << end.y << " yaw_deg=" << end.yaw/rad
                << " peak_y=" << peak[name] << '\n';
    }
    double prev_t = 0, prev_v = 0, extra = 0, zero = 0, start = 0;
    bool disarmed = false;
    int zeros = 0;
    for (auto [t, v, w, armed] : run.status) {
      check(t > prev_t && t - prev_t < .16, "status gap");
      if (!start && v > 0) start = t;
      if (t > run.stop) {
        const double dt = t - std::max(prev_t, run.stop);
        extra += .5 * dt * (2*v + (prev_v-v)*dt/(t-prev_t));
      }
      if (!armed) disarmed = true;
      check(!disarmed || !armed, "unexpected rearm");
      if (!disarmed || v || w) zeros = 0;
      else if (++zeros == 1) zero = t;
      prev_v = v;
      prev_t = t;
    }
    check(start && zeros >= 12 && zero > run.stop && extra > 0, "unconfirmed motion or stop");
    std::cout << index << " start=" << start << " zero_delay=" << zero - run.stop
              << " raw_after_stop=" << extra << " zeros=" << zeros << '\n';
  }
  check(std::abs(total.at("fusion").x - .472) < .001 &&
        std::abs(total.at("fusion").y + .0047) < .001, "incorrect SE(2) composition");
}

// Compare only matching source frames. Nearest occupied cells may switch
// between surfaces, so this range difference must not calibrate wheel speed.
void push_preview(const char* preview, const std::map<int64_t, int64_t>& frames,
                  double first, double last) {
  Track range;
  double previous = 0, worst = 0, peak_turn = 0;
  size_t turning = 0;
  read(preview, [&](const Fields& f) {
    const auto stamp = std::stoll(f.at(0));
    const auto t = stamp * 1.e-9;
    const double age = std::stod(f.at(6)) * .001;
    check(frames.at(stamp) == std::stoll(f.at(1)) && f.at(2) == "1", "unpaired depth");
    check(t > previous && age >= 0 && age < .35 && (!previous || t - previous + age < .35),
          "expired preview");
    previous = t;
    worst = std::max(worst, age);
    const double distance = std::stod(f.at(3));
    check(distance > 0 && distance < 4 && std::stod(f.at(4)) == .08, "invalid preview");
    const double turn = std::abs(std::stod(f.at(5)));
    if (turn > .001) ++turning;
    peak_turn = std::max(peak_turn, turn);
    range.push_back({t, {distance, 0, 0}});
  });
  check(range.size() == frames.size(), "missing preview");
  const double from = mean(range, first - 1.85).x, to = mean(range, last + .85).x;
  check(from > 1.15 && from < 1.35 && to > .80 && to < .95, "marker range changed");
  std::cout << "preview frames=" << range.size() << " worst_age_ms=" << worst * 1000
            << " turning=" << turning << " max_abs_w=" << peak_turn << " range_m=" << from
            << " to=" << to << " difference=" << from - to << '\n';
}

// Reuse the measured camera sampling intervals, with ideal actuation, known
// pose and no obstacles. The injected offsets are not measured deviations.
void correction(const Vehicle& car, const Track& states, double sign) {
  Planner planner(car);
  Pose p{0, sign * .03, sign * 3 * rad};
  double peak = 0;
  for (size_t i = 0; p.x < 1.5 && i < 1000; ++i) {
    const size_t n = i % (states.size() - 1);
    const double dt = states[n+1].t - states[n].t;
    const Speed u = pursuit(car, p, planner.plan(p, {}));
    check(dt > 0 && dt < .35 && u.v > 0 && u.v <= .08 &&
          std::abs(u.w) <= u.v/car.radius + 1.e-6, "invalid simulation step");
    if (!i) check(sign * u.w < 0, "steering away from reference");
    p = compose(p, arc(u, dt));
    peak = std::max(peak, std::abs(p.y));
  }
  std::cout << "sim sign=" << sign << " x=" << p.x << " y=" << p.y
            << " yaw_deg=" << p.yaw/rad << " peak_abs_y=" << peak << '\n';
  check(p.x >= 1.5 && std::abs(p.y) < .01 && std::abs(p.yaw) < rad,
        "simulated correction did not settle");
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc == 4 && std::string(argv[1]) == "--series") {
    series(argv[2], argv[3]);
    return 0;
  }
  const bool push = argc == 4 && std::string(argv[1]) == "--push";
  check(argc == 4, "expected odometry CSV, status CSV and vehicle calibration");
  std::map<std::string, Track> tracks;
  std::map<int64_t, int64_t> frames;
  int64_t previous_frame = 0;
  Wheels wheels;
  double first = 0, last = 0;
  int tracked = 0;
  read(argv[push ? 2 : 1], [&](const Fields& f) {
    const auto& source = f.at(0);
    const double t = std::stoll(f.at(1)) * 1e-9;
    if (source == "speed") {
      if (std::stod(f.at(5)) || std::stod(f.at(6))) {
        if (!first) first = t;
        last = t;
      }
      return;
    }
    if (source == "delta") {
      check(f.at(9) == "1" && std::stoll(f.at(13)) <= 1000000, "bad stereo sample");
      if (push) {
        check(!previous_frame || std::stoll(f.at(8)) == previous_frame, "broken VO chain");
        previous_frame = std::stoll(f.at(7));
        check(frames.emplace(std::stoll(f.at(1)), previous_frame).second, "duplicate source");
      }
      ++tracked;
      return;
    }
    Pose p{std::stod(f.at(2)), std::stod(f.at(3)), std::stod(f.at(4))};
    if (source == "wheel") {
      check(wheels.push(t, {std::stod(f.at(5)), std::stod(f.at(6))}), "bad wheel sample");
      auto diff = relative(wheels.pose(), p);
      check(std::hypot(diff.x, diff.y) < 1e-5 && std::abs(diff.yaw) < 1e-5,
            "wheel integration mismatch");
    }
    if (source == "fusion")
      check(f.at(9) == "1" && f.at(10) == "1" && f.at(11) == "0", "unpaired measurements");
    tracks[source].push_back({t, p});
  });
  const auto& states = tracks.at("fusion");
  const int expected = push ? 128 : 52;
  check(first && last > first && tracked == expected && states.size() == size_t(expected),
        "missing motion or tracking sample");
  for (auto source : {"visual", "wheel", "fusion"}) {
    const auto& track = tracks.at(source);
    const Pose base = mean(track, first - 1.85);
    const Pose end = relative(base, mean(track, last + .85));
    double peak = 0;
    for (auto s : track) peak = std::max(peak, std::abs(relative(base, s.p).y));
    std::cout << source << " x=" << end.x << " y=" << end.y << " yaw_deg=" << end.yaw/rad
              << " peak_abs_y=" << peak << '\n';
    if (push)
      check(end.x > .28 && end.x < .34 && peak < .02 && std::abs(end.yaw) < 3 * rad,
            "unexpected push trajectory");
    else
      check(end.x > .08 && end.x < .13 && peak < .01, "unexpected straight pulse");
  }
  if (push) {
    push_preview(argv[3], frames, first, last);
    return 0;
  }

  // Status timestamps are relative to the client's monotonic command clock.
  constexpr double stop_request = 1.6004;
  double after = 0, prev_t = 0, prev_v = 0, zero_since = 0;
  int zeros = 0;
  bool disarmed = false;
  read(argv[2], [&](const Fields& f) {
    const double t = std::stod(f.at(0)), v = std::stod(f.at(2)), w = std::stod(f.at(3));
    check(t > prev_t && t - prev_t < .16, "bad status timing");
    if (f.at(4) == "0") disarmed = true;
    if (disarmed) check(f.at(4) == "0", "rearmed after stop");
    if (t > stop_request) {
      const double dt = t - std::max(prev_t, stop_request);
      after += .5 * dt * (2*v + (prev_v-v)*dt/(t-prev_t));
    }
    if (!disarmed || v || w) zeros = 0;
    else if (++zeros == 1) zero_since = t;
    prev_t = t;
    prev_v = v;
  });
  check(zeros >= 12 && zero_since > stop_request && after > 0, "unconfirmed stop");
  std::cout << "raw_travel_after_stop_m=" << after << " zero_start_s="
            << zero_since-stop_request << " consecutive_zeros=" << zeros << '\n';
  const Vehicle car(argv[3]);
  for (double side : {-1., 1.}) correction(car, states, side);
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
