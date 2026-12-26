// Inspect a recorded virtual trajectory against stationary stereo samples.
// Units are metres and radians. No ROS publishers or serial interfaces.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

struct Pose { double x,y,yaw; };
using Point=std::pair<double,double>;

int main() try {
  std::ifstream scans("scene.txt"), poses("simulated.csv");
  std::string line;
  std::vector<Point> points;
  std::set<std::pair<int,int>> cells;
  while(std::getline(scans,line)) {
    std::istringstream row(line);
    std::string key;
    long long t;
    int frame,observed;
    if(!(row>>key>>t>>frame>>observed) || key!="scan" || !observed)
      throw std::runtime_error("bad scan");
    double x,y;
    while(row>>x) {
      if(!(row>>y))throw std::runtime_error("truncated scan");
      points.emplace_back(x,y);
      if(std::abs(y)<=1.15 && x>=-.50 && x<=3.55)
        cells.emplace(std::lround(x/.05),std::lround(y/.05));
    }
  }
  if(points.size()!=364 || cells.size()!=38)throw std::runtime_error("wrong input");
  std::getline(poses,line);
  Pose p{};
  double before=0., peak=0., left=0., right=0., raw=10., expanded=10.;
  int count=0;
  while(std::getline(poses,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    if(!(row>>p.x>>p.y>>p.yaw) || !(p.x>before && p.x-before<=.0041))
      throw std::runtime_error("bad trajectory");
    ++count;
    before=p.x;
    if(std::abs(p.y)>std::abs(peak))peak=p.y;
    left=std::max(left,p.yaw);
    right=std::min(right,p.yaw);
    const double c=std::cos(p.yaw),s=std::sin(p.yaw);
    // Exterior distance to the 24 cm front / 3.4 cm rear / 19 cm wide body.
    auto gap=[&](double x,double y) {
      double dx=(x-p.x)*c+(y-p.y)*s, dy=-(x-p.x)*s+(y-p.y)*c;
      return std::hypot(std::max({0.,-.034-dx,dx-.24}),std::max(0.,std::abs(dy)-.095));
    };
    for(auto [x,y]:points)raw=std::min(raw,gap(x,y));
    for(auto [i,j]:cells) {
      const double x=i*.05,y=j*.05;
      // Check each expanded cell independently. First reject intersecting
      // rectangles with separating axes, then check both vertex-to-edge sets.
      double u=x+.125-(p.x+.103*c),v=y-(p.y+.103*s);
      if(std::abs(u)<=.175+.137*std::abs(c)+.095*std::abs(s) &&
         std::abs(v)<=.08+.137*std::abs(s)+.095*std::abs(c) &&
         std::abs(u*c+v*s)<=.137+.175*std::abs(c)+.08*std::abs(s) &&
         std::abs(-u*s+v*c)<=.095+.175*std::abs(s)+.08*std::abs(c))expanded=0.;
      for(double a:{-.05,.30})for(double b:{-.08,.08})
        expanded=std::min(expanded,gap(x+a,y+b));
      for(double a:{-.034,.24})for(double b:{-.095,.095}) {
        const double xx=p.x+a*c-b*s, yy=p.y+a*s+b*c;
        expanded=std::min(expanded,std::hypot(std::max({0.,x-.05-xx,xx-x-.30}),
                                             std::max(0.,std::abs(yy-y)-.08)));
      }
    }
  }
  std::cout<<"samples="<<count<<" peak_y="<<peak<<" yaw_min="<<right<<" yaw_max="<<left
           <<" point_gap="<<raw<<" expanded_cell_gap="<<expanded
           <<" stop_x="<<p.x<<" stop_y="<<p.y<<" stop_deg="<<p.yaw*180/std::acos(-1.)<<'\n';
  return count==758 && expanded>=.15 && p.x>=2.97 && p.x<=3.05 &&
         std::abs(p.y)<=.05 && std::abs(p.yaw)<=.0872665 ? 0 : 1;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 2;
}
