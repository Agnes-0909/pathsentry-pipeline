#include <fstream>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <sstream>

#include "plot.hpp"
#include "ps/depth.hpp"
#include "ps/planning.hpp"
using namespace ps;

void require(bool b, const char* why) {
  if (!b) throw std::runtime_error(why);
}
// Generate reprojection correspondences for a given rear-axle increment.
// The motion samples are real; the image correspondences are synthetic.
Observation project_step(const Stereo& s, Pose step, double dt) {
  cv::Matx33d rot;
  cv::Rodrigues(cv::Vec3d(0, 0, step.yaw), rot);
  std::vector<cv::Point3f> prior;
  std::vector<cv::Point2f> next;
  for (int i = 0; i < 80; ++i) {
    cv::Vec3d q((i % 10 - 4.5) * .08, (i / 10 - 3.5) * .07, 1. + (i % 7) * .13);
    prior.emplace_back(q[0], q[1], q[2]);
    auto body = s.to_base * q + s.origin - cv::Vec3d(step.x, step.y, 0);
    auto uv = cv::Matx33d(s.K) * (s.to_base.t() * (rot.t() * body - s.origin));
    next.emplace_back(uv[0] / uv[2], uv[1] / uv[2]);
  }
  return Odometry(s).estimate(prior, next, dt);
}

void stationary_replay(const Stereo& s, const std::string& csv) {
  std::ifstream input(csv);
  std::string line;
  std::getline(input, line);
  int run = 0, count = 0, rejected = 0;
  double previous = 0;
  Fusion raw, filtered;
  auto finish = [&] {
    require(count > 30 && raw.consistency.fault() == WheelConsistency::zero_conflict,
            "stationary conflict not reproduced");
    require(rejected >= 3 && filtered.consistency.fault() == WheelConsistency::none &&
                std::hypot(filtered.pose.x, filtered.pose.y) < 1.e-8,
            "lateral visual motion falsely excluded stationary wheels");
    std::cout << "stationary run=" << run << " frames=" << count
              << " rejected=" << rejected << std::endl;
  };
  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    int id, tracked, inliers;
    double stamp;
    Pose p;
    require(bool(row >> id >> stamp >> p.x >> p.y >> p.yaw >> tracked >> inliers) &&
                tracked == 1 && inliers >= 14, "bad stationary sample");
    if (id != run) {
      if (run) finish();
      require(id == run + 1, "run order");
      run = id;
      raw = Fusion();
      filtered = Fusion();
      count = rejected = 0;
      previous = 0;
    }
    stamp *= 1.e-9;
    const double dt = previous ? stamp - previous : 1. / 15;
    previous = stamp;
    auto observed = project_step(s, p, dt);
    ++count;
    raw.update(dt, Pose{}, p, .1, true);
    std::optional<Pose> accepted;
    if (observed.tracking) accepted = observed.step;
    else ++rejected;
    filtered.update(dt, Pose{}, accepted, .1, true);
  }
  require(run == 2, "missing stationary recording");
  finish();
  // Longitudinal motion against zero wheel speed must still trigger a fault.
  for (double sign : {-1., 1.}) {
    const auto bend = arc({.30 * sign, .85}, .32);
    require(std::abs(bend.y) > .008 && project_step(s, bend, .32).tracking, "valid arc rejected");
    auto straight = project_step(s, {.01 * sign, 0, 0}, .1);
    require(straight.tracking, "lost straight step");
    Fusion moving;
    for (int i = 0; i < 8; ++i) moving.update(.1, Pose{}, straight.step, .1, true);
    require(moving.consistency.fault() == WheelConsistency::zero_conflict, "missed wheel fault");
  }
}
void stereo(const Stereo& s, const Vehicle& car) {
  require(std::abs(s.baseline - 0.079969) < 0.0001, "baseline units");
  // Generate a known SE(2) step with camera lever arm and 20% outliers.
  cv::Matx33d rot;
  cv::Rodrigues(cv::Vec3d(0, 0, 0.035), rot);
  std::vector<cv::Point3f> old;
  std::vector<cv::Point2f> now;
  for (int i = 0; i < 100; i++) {
    cv::Vec3d q((i % 10 - 4.5) * 0.08, (i / 10 - 4.5) * 0.07, 1. + (i % 7) * .13);
    old.emplace_back(q[0], q[1], q[2]);
    auto p =
        s.to_base.t() * (rot.t() * (s.to_base * q + s.origin - cv::Vec3d(.024, 0, 0)) - s.origin);
    auto v = cv::Matx33d(s.K) * p;
    now.emplace_back(v[0] / v[2] + (i % 5 == 0 ? 31 : 0), v[1] / v[2]);
  }
  Odometry vo(s);
  auto res = vo.estimate(old, now, .1);
  require(res.tracking && res.inliers >= 78 && std::abs(res.step.x - .024) < .0001 &&
              std::abs(res.step.y) < .0001 && std::abs(res.step.yaw - .035) < .0001,
          "PnP motion and pivot");
  require(!vo.estimate(old, now, .55).tracking, "time gap");
  cv::Mat left(544, 640, CV_8U), right = cv::Mat::zeros(left.size(), left.type());
  cv::RNG rng(1);
  rng.fill(left, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(left, left, {5, 5}, 1.5);
  left.colRange(24, 640).copyTo(right.colRange(0, 616));
  Depth depth(s);
  auto check_projection = [&](const cv::Mat& a, const cv::Mat& b, const cv::Mat& full) {
    auto sparse = depth.compute(a, b, Depth::Sampling::Projection);
    for (int y = 0; y < full.rows; ++y)
      for (int x = 0; x < full.cols; ++x) {
        const bool used = y % 2 && x % 2 && x >= 65 && x < 319 && y < 271;
        require(sparse.at<float>(y, x) == (used ? full.at<float>(y, x) : -2.f),
                "projection disparity or invalid marker changed");
      }
    const std::vector<Box> boxes{{7, 400, 340, 560, 490}};
    auto expected = depth.project(full, boxes);
    auto actual = depth.project(sparse, boxes);
    require(expected.observed == actual.observed && expected.obstacles == actual.obstacles &&
                expected.rays == actual.rays && expected.detections == actual.detections,
            "projection changed obstacle cells or detection positions");
  };
  auto d = depth.compute(left, right);
  check_projection(left, right, d);
  auto patch = d(cv::Rect(120, 70, 100, 100));
  require(cv::countNonZero(patch > 0) > 9000 &&
          std::abs(cv::mean(patch, patch > 0)[0] - 24.) < .1, "disparity scale or coverage");
  const auto point = s.point(319.5, 271.5, 24);
  require(std::abs(cv::norm(cv::Vec3d(point.x, point.y, point.z) - s.origin) -
                   s.baseline * s.focal / 24) < 1e-5,
          "metric depth");
  auto cloud = depth.project(d, {{7, 400, 340, 560, 490}});
  require(cloud.observed && cloud.detections.size() == 1 && cloud.detections[0].first == 7 &&
              std::abs(cloud.detections[0].second.x - point.x) < 0.05 && !cloud.obstacles.empty(),
          "box to base_link");
  auto missed = depth.project(d, {{3, -80, -80, -60, -60}});
  require(!missed.observed && missed.supported == cloud.supported &&
              missed.centre == cloud.centre && missed.unranged == 1 &&
              !cloud.rays.empty() && missed.rays == cloud.rays && cloud.rays.size() <= 160,
          "box without depth");
  d.setTo(-2);
  auto blind = depth.project(d, {});
  require(!blind.observed && blind.rays.empty() && !blind.supported && !blind.centre && !blind.unranged, "blind camera");
  // Textured side walls do not establish free space on a featureless floor.
  d.colRange(240, 319).setTo(24);
  auto sides = depth.project(d, {});
  require(sides.supported > 300 && !sides.centre && !sides.observed, "missing central support");
  for (int i = 0; i < 35; ++i) {
    d.at<float>(135 + 2 * (i / 7), 155 + 2 * (i % 7)) = 24;
    auto centre = depth.project(d, {});
    require(centre.centre == i + 1 && centre.observed == (i == 34), "central support threshold");
  }
  // A repeated patch beside a floor marking can create a plausible near
  // surface in one direction, while the right image still sees the background.
  cv::Mat repeated = left.clone();
  const cv::Rect background(348, 298, 64, 60), foreground(444, 298, 64, 60);
  const cv::Rect core(228, 156, 20, 16);
  left(background).copyTo(repeated(foreground));
  auto single = depth.compute(repeated, right);
  check_projection(repeated, right, single);
  require(cv::countNonZero(single(core) > 90) < core.area() / 10,
          "one-way floor match hallucinated a near obstacle");
  // The same large disparity is valid if that surface is present in both views.
  repeated(foreground).copyTo(right(cv::Rect(324, 298, 64, 60)));
  rng.fill(repeated(background), cv::RNG::UNIFORM, 0, 255);
  auto paired = depth.compute(repeated, right);
  check_projection(repeated, right, paired);
  require(cv::countNonZero(cv::abs(paired(core) - 120) < 2) > core.area() * .9,
          "lost valid near surface");
  auto near_scene = depth.project(paired, {});
  Route nearby;
  for (auto p : near_scene.obstacles) nearby.push_back({p.x, p.y, 0});
  require(near_scene.observed && Planner(car).plan({}, nearby).empty(),
          "near obstacle did not block path");
  // A close surface with a deliberately imperfect vertical registration.
  // The scanline seed must not hide vertical residuals during 2D refinement.
  cv::Mat near = cv::Mat::zeros(left.size(), left.type());
  left(cv::Rect(64, 0, 576, 543)).copyTo(near(cv::Rect(0, 1, 576, 543)));
  auto close = vo.update(left, near, .5);
  require(close.matches > 50 && std::abs(close.vertical - 1.) < .1,
          "large disparity or vertical residual lost");
  std::cout << "near matches=" << close.matches << " vertical=" << close.vertical << std::endl;
  left.setTo(0);
  require(!vo.update(left, left, 1).tracking && !vo.update(left, left, 1.1).tracking,
          "texture loss");
  std::cout << "PnP inliers=" << res.inliers << " depth_m=" << s.baseline * s.focal / 24 << "\n";
}
void geometry(const Vehicle& car, const std::string& calibration) {
  std::cout << "mount x=" << car.forward << " z=" << car.height << " pitch=" << car.pitch
            << " wheelbase=" << car.base << " track=" << car.track
            << " effective_radius=" << car.radius << std::endl;

  // Check both steering directions against the reference right wheel limits.
  for (double sign : {-1., 1.}) {
    auto u = pursuit(car, {}, {{0, 0}, {0.1, sign * .3}});
    require(u.v > 0 && u.w * sign > 0, "turn direction");
    const double r = u.v / u.w;
    const double angle = std::atan(car.base / (r + car.track / 2));
    require(std::abs(r) >= .350 - 1e-8 && angle >= -.49 - 1e-8 && angle <= .32 + 1e-8,
            "Ackermann right wheel saturation");
  }

  // A level optical axis should see the floor at v = cy + fy * h / Z.
  // Use the measured ground height directly, without adding the wheel radius.
  Vehicle level = car;
  level.pitch = level.yaw = level.roll = 0;
  Stereo st(calibration, level);
  auto ground = st.point(319.5, 271.5 + st.focal * level.height, st.focal * st.baseline);
  require(std::abs(ground.x - (level.forward + 1.)) < .005 &&
              std::abs(ground.y - (level.left + st.baseline / 2)) < .006 &&
              std::abs(ground.z) < .005,
          "left lens position or ground projection");
  cv::Mat floor(272, 320, CV_32F);
  for (int row = 0; row < floor.rows; ++row)
    floor.row(row).setTo((2 * row + .5 - 271.5) * st.baseline / level.height);
  Depth depth(st);
  auto scene = depth.project(floor, {});
  require(scene.observed && scene.obstacles.empty(), "flat ground mistaken for obstacle");
  floor(cv::Rect(140, 139, 40, 5)).setTo(st.focal * st.baseline);
  scene = depth.project(floor, {});
  require(scene.observed && !scene.obstacles.empty(), "raised object missed");
  std::cout << "1m ground projection x=" << ground.x << " y=" << ground.y << " z=" << ground.z
            << " obstacle_cells=" << scene.obstacles.size() << std::endl;
}

void odometry() {
  Wheels w;
  for (int i = 0; i <= 100; ++i) require(w.push(1 + i * 0.01, {.2, .3}), "wheel");
  auto p = arc({.2, .3}, 1);
  require(std::abs(p.x - w.pose().x) < 1e-9 && std::abs(p.y - w.pose().y) < 1e-9, "arc");
  auto d = w.between(1.005, 1.505);
  require(d && std::abs(d->yaw - .15) < 1e-8, "time align");
  require(!w.push(1.9, {}) && !w.at(2.12) && w.push(2.5, {}) && !w.between(2, 2.5),
          "stale feedback");
  Fusion stop;
  Wheels still;
  for (int i = 0; i < 10; i++) still.push(1.0 + i * .02, {});
  require(still.stationary(1.18) && !still.stationary(1.4) &&
              stop.update(.1, Pose{}, Pose{.002, .001, 0}, .1, true) && stop.pose.x == 0,
          "stationary drift");
  Fusion f;
  require(f.update(.1, Pose{.01, 0, 0}, Pose{.012, 0, 0}, .1) && f.pose.x > .01 &&
              f.pose.x < .012 && !f.rejected,
          "fuse");
  require(f.update(.1, Pose{.01, 0, 0}, Pose{.2, 0, 0}, .1) && f.rejected && f.pose.x < .022,
          "outlier");
  require(f.update(.1, {}, Pose{.01, 0, 0}, .2) && f.covariance(0, 0) > 0 &&
              !f.update(.2, {}, {}, .1) && !f.update(.5, Pose{}, Pose{}, .1),
          "degraded modes");
}
void simulation(const Vehicle& car, Pose p, const Route& obstacles, const std::string& name) {
  Planner planner(car);
  auto route = planner.plan(p, obstacles);
  require(!route.empty(), "no route");
  std::ofstream log(name + ".csv");
  log << "x,y,yaw,v,w\n";
  Route samples{p};
  double peak = 0;
  for (int i = 0; i < 1200 && p.x < 4.5; i++) {
    auto u = pursuit(car, p, planner.plan(p, obstacles));
    require(u.v > 0 && u.v <= .08 && std::abs(u.w) <= u.v / car.radius + 1.e-6,
            "invalid tracking command");
    log << p.x << ',' << p.y << ',' << p.yaw << ',' << u.v << ',' << u.w << '\n';
    p = compose(p, arc(u, 0.1));
    require(planner.clear(p, obstacles), "envelope collision");
    samples.push_back(p);
    peak = std::max(peak, std::abs(p.y));
  }
  std::cout << name << " x=" << p.x << " y=" << p.y << " yaw=" << p.yaw << " peak=" << peak
            << std::endl;
  require(p.x >= 4.5 && std::abs(p.y) < .01 && std::abs(p.yaw) < .01, "failed to rejoin");
  if (!obstacles.empty()) plot(samples, route, obstacles, car);
  if (!obstacles.empty()) require(peak > .29, "insufficient clearance");
}
int main(int argc, char** argv) try {
  if (argc == 4) {
    stationary_replay(Stereo(argv[2], Vehicle(argv[1])), argv[3]);
    return 0;
  }
  require(argc == 3, "expected vehicle and stereo YAML");
  Vehicle v(argv[1]);
  geometry(v, argv[2]);
  stereo(Stereo(argv[2], v), v);
  odometry();
  simulation(v, {}, {}, "straight");
  simulation(v, {0, .12, .05}, {}, "offset");
  simulation(v, {}, {{1.8, 0}, {1.8, .06}, {1.8, -.06}, {2, 0}, {2, .06}, {2, -.06}}, "bypass");
  Route wall;
  for (int i = -14; i <= 14; i++) wall.push_back({1.8, i * .10});
  require(Planner(v).plan({}, wall).empty() && Planner(v).plan({}, {{.4, 0}}).empty() &&
              pursuit(v, {}, {}).v == 0,
          "blocked");
  std::cout << "blocked and near-field cases stopped\n";
} catch (const std::exception& e) {
  std::cerr << e.what() << std::endl;
  return 1;
}
