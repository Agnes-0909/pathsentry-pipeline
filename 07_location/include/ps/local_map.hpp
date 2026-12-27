#pragma once
#include "ps/geometry.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace ps {
// World-aligned rolling window. Integer coordinates are cell CENTRES in
// the start frame. Shifting the window never rotates or resamples evidence.
class LocalMap {
 public:
  static constexpr double cell=.05;
  static constexpr int width=80, height=40;
  enum Value : int8_t { Unknown=-1, Free=0, Occupied=100 };

 private:
  struct Cell { Value value=Unknown; unsigned clears=0; };
  std::array<Cell,width*height> grid{};
  // A column mask accelerates swept footprint queries.
  std::array<uint64_t,width> blocked{};
  int x0=-width/2, y0=-height/2;
  static int index(double x) { return int(std::lround(x/cell)); }
  int id(int x,int y) const {
    x-=x0; y-=y0;
    return x<0 || y<0 || x>=width || y>=height ? -1 : y*width+x;
  }
  void shift(Pose p) {
    const int nx=index(p.x)-width/2, ny=index(p.y)-height/2;
    if(nx==x0 && ny==y0)return;
    decltype(grid) next{};
    for(int y=0;y<height;++y) for(int x=0;x<width;++x) {
      const int i=id(nx+x,ny+y);
      if(i>=0)next[y*width+x]=grid[i];
    }
    grid=next;
    x0=nx; y0=ny;
  }
  void obstacles(const Vehicle& car) {
    blocked.fill(0);
    for(int x=0;x<width;++x) for(int y=0;y<height;++y) {
      const auto v=grid[y*width+x].value;
      if(v==Free)continue;
      if(v==Unknown) {
        // Cells occupied by the stationary chassis at initialization are
        // self, not evidence that any surrounding blind space is clear.
        const double wx=(x+x0)*cell, wy=(y+y0)*cell;
        if(wx>=-car.rear-cell/2 && wx<=car.front+cell/2 &&
           std::abs(wy)<=car.width/2+cell/2)continue;
        blocked[x]|=uint64_t(1)<<y;
      } else {
        // 15 cm clearance around an observed face, plus 30 cm behind it
        // for the unobserved depth of the static boxes in this course.
        for(int dx=-3;dx<=9;++dx) {
          if(x+dx<0 || x+dx>=width)continue;
          for(int dy=-3;dy<=3;++dy)
            if(y+dy>=0 && y+dy<height)
              blocked[x+dx]|=uint64_t(1)<<(y+dy);
        }
      }
    }
  }

 public:
  LocalMap() { blocked.fill(~uint64_t(0)); }
  double left() const { return (x0-.5)*cell; }
  double bottom() const { return (y0-.5)*cell; }
  Value at(double x,double y) const {
    const int i=id(index(x),index(y));
    return i<0 ? Unknown : grid[i].value;
  }
  void encode(char (&out)[width*height+1]) const noexcept {
    for(size_t i=0;i<grid.size();++i)
      out[i]=grid[i].value==Unknown?'?':grid[i].value==Free?'.':'#';
    out[grid.size()]='\0';
  }
  std::vector<int8_t> values() const {
    std::vector<int8_t> out;
    out.reserve(grid.size());
    for(const auto& c:grid)out.push_back(c.value);
    return out;
  }
  // All inputs are from a single validated exposure. An endpoint behind
  // a hit in the same scan must never carve a hole through its shadow.
  template<class Points,class Rays>
  bool update(const Vehicle& car,Pose pose,Pose origin,const Points& points,const Rays& rays) {
    auto valid=[](const auto& q) {
      return std::abs(q.x)<5 && std::abs(q.y)<3 && std::isfinite(q.z);
    };
    if(!(std::abs(pose.x)<100 && std::abs(pose.y)<2 && std::abs(pose.yaw)<1 &&
         std::abs(origin.x-car.forward)<.01 && std::abs(origin.y-car.left)<.06) ||
       !std::all_of(points.begin(),points.end(),valid) ||
       !std::all_of(rays.begin(),rays.end(),[&](const auto& q) {
          return valid(q) && q.x>origin.x && q.z>=-.046 && q.z<=.171;
       }))return false;
    shift(pose);
    enum Evidence : uint8_t { None, Sight, Ground, Hit };
    std::array<uint8_t,width*height> scan{};
    for(const auto& q:points) {
      const Pose end=compose(pose,{q.x,q.y,0});
      const int i=id(index(end.x),index(end.y));
      if(i>=0)scan[i]=Hit;
    }
    const auto eye=compose(pose,origin);
    for(const auto& q:rays) {
      const auto end=compose(pose,{q.x,q.y,0});
      const double dx=end.x-eye.x,dy=end.y-eye.y;
      const int n=std::max(1,int(std::ceil(std::hypot(dx,dy)/(.35*cell))));
      for(int j=1;j<=n;++j) {
        const int i=id(index(eye.x+dx*j/n),index(eye.y+dy*j/n));
        if(i<0 || scan[i]==Hit)break;
        // A historical hit stops carving too. Only repeated, low rays
        // in this cell can remove it. Absence of a detection never can.
        const bool low=std::abs(q.z)<.04 && j*2>=n;
        if(low)scan[i]=Ground;
        else if(!scan[i])scan[i]=Sight;
        if(grid[i].value==Occupied)break;
      }
    }
    for(size_t i=0;i<grid.size();++i) {
      auto& c=grid[i];
      if(scan[i]==Hit)c={Occupied,0};
      else if(c.value==Occupied) {
        if(scan[i]!=Ground)c.clears=0;
        else if(++c.clears>=4)c={Free,0};
      } else if(scan[i]!=None)c={Free,0};
    }
    obstacles(car);
    return !rays.empty();
  }

  // Conservative continuous sweep: enclose the chord of every point on
  // the body in the convex hull of both endpoint rectangles. Arc sagitta
  // is supplied by the planner. Reject intersections on all candidate axes.
  struct Body { double x,y,c,s,hx,hy; };
  static Body body(const Vehicle& car,Pose p) {
    const double c=std::cos(p.yaw),s=std::sin(p.yaw),r=(car.front-car.rear)*.5;
    const double a=(car.front+car.rear)*.5,b=car.width*.5;
    return {p.x+r*c,p.y+r*s,c,s,a*std::abs(c)+b*std::abs(s),a*std::abs(s)+b*std::abs(c)};
  }
  bool clear(const Vehicle& car,const Body& a,const Body& b,double pad) const {
    const int xl=index(std::min(a.x-a.hx,b.x-b.hx)-pad)-x0;
    const int xh=index(std::max(a.x+a.hx,b.x+b.hx)+pad)-x0;
    const int yl=index(std::min(a.y-a.hy,b.y-b.hy)-pad)-y0;
    const int yh=index(std::max(a.y+a.hy,b.y+b.hy)+pad)-y0;
    if(xl<0 || xh>=width || yl<0 || yh>=height)return false;
    const uint64_t mask=((uint64_t(1)<<(yh-yl+1))-1)<<yl;
    for(int i=xl;i<=xh;++i) {
      auto bits=blocked[i]&mask;
      while(bits) {
        const int j=__builtin_ctzll(bits);
        bits&=bits-1;
        const double x=(x0+i)*cell,y=(y0+j)*cell;
        auto separates=[&](double u,double v) {
          const double half=cell*.5*(std::abs(u)+std::abs(v))+pad;
          auto radius=[&](const Body& t) {
            return half+.5*(car.front+car.rear)*std::abs(u*t.c+v*t.s)+
                        .5*car.width*std::abs(u*t.s-v*t.c);
          };
          const double da=(a.x-x)*u+(a.y-y)*v;
          if(std::abs(da)<=radius(a))return false;
          const double db=(b.x-x)*u+(b.y-y)*v;
          return (da<0?-db:db)>radius(b);
        };
        if(!separates(a.c,a.s) && !separates(-a.s,a.c) &&
           !separates(b.c,b.s) && !separates(-b.s,b.c))return false;
      }
    }
    return true;
  }
};
} // namespace ps
