#include "ps/distance_task.hpp"

#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

using namespace ps;
// Replay only stored clouds and their exact paired rear-axle poses.
// This cannot reproduce unrecorded frames, transport order or the live guard.
int main(int argc, char** argv) try {
  if (argc != 5) throw std::runtime_error("expected vehicle.yaml, segment.csv, run.txt, path.csv");
  const Vehicle v(argv[1]);
  DistanceTask task(v, 3.);
  std::ifstream odom(argv[2]), events(argv[3]);
  std::ofstream out(argv[4]);
  if (!odom || !events || !out) throw std::runtime_error("file open failed");
  std::map<int64_t, std::pair<uint64_t, Pose>> poses;
  std::string line;
  while (std::getline(odom, line)) {
    if (line.rfind("fusion,", 0)) continue;
    std::istringstream row(line);
    std::string c;
    std::vector<std::string> fields;
    while (std::getline(row, c, ',')) fields.push_back(c);
    if (fields.at(9) != "1" || fields.at(10) != "1" || fields.at(11) != "0")
      throw std::runtime_error("invalid fusion sample");
    poses.emplace(std::stoll(fields[1]), std::make_pair(std::stoull(fields[7]),
        Pose{std::stod(fields[2]), std::stod(fields[3]), std::stod(fields[4])}));
  }
  int scans = 0, holds = 0;
  int64_t last = 0;
  Route route;
  Pose p;
  out << "stamp_ns,frame,x_m,y_m,yaw_rad,points,cells,path_samples,peak_y_m,w_rad_s\n";
  while (std::getline(events, line)) {
    if (line.rfind("scan ", 0)) continue;
    std::istringstream row(line);
    std::string key;
    int64_t t;
    uint64_t frame;
    bool valid;
    if (!(row >> key >> t >> frame >> valid) || t <= last || poses.at(t).first != frame)
      throw std::runtime_error("unmatched scan");
    p = poses.at(t).second;
    Route points;
    Pose q;
    while (row >> q.x) {
      if (!(row >> q.y)) throw std::runtime_error("truncated scan");
      points.push_back(compose(p, q));
    }
    route = valid ? task.plan(p, points) : Route{};
    const auto u = task.track(p, route);
    double peak = 0.;
    for (auto r : route) if (std::abs(r.y) > std::abs(peak)) peak = r.y;
    out << t << ',' << frame << ',' << p.x << ',' << p.y << ',' << p.yaw << ','
        << points.size() << ',' << task.occupied() << ',' << route.size() << ',' << peak
        << ',' << u.w << '\n';
    last = t;
    ++scans;
    if (route.empty() || u.v == 0.) ++holds;
  }
  std::cout << "stored_scans=" << scans << " holds=" << holds << " last_ns=" << last
            << " cells=" << task.occupied() << " remaining_samples=" << route.size() << '\n';
  if (!scans || !out) throw std::runtime_error("no output");
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
