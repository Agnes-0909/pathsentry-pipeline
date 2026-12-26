// Offline only. Read odometry_log CSV and the time markers of a single arc.
// No serial interface or ROS outputs. The estimates are relative to each sensor.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
struct Sample { double t,x,y,yaw; };
using Series=std::vector<Sample>;
void check(bool ok,const char* why) { if (!ok) throw std::runtime_error(why); }
Sample mean(const Series& data,double begin,double end) {
  int n=0;
  Sample m{};
  for (auto p:data) if (begin<=p.t && p.t<=end) {
    ++n;
    m.x+=p.x; m.y+=p.y; m.yaw+=p.yaw;
  }
  check(n>=5,"missing stationary poses");
  return {0,m.x/n,m.y/n,m.yaw/n};
}
void report(const std::string& name,const Series& data,double stop) {
  const auto a=mean(data,-.65,-.05), b=mean(data,stop+.65,stop+1.25);
  const double c=std::cos(a.yaw), s=std::sin(a.yaw);
  const double x=c*(b.x-a.x)+s*(b.y-a.y), y=c*(b.y-a.y)-s*(b.x-a.x);
  const double yaw=b.yaw-a.yaw;
  int n=0;
  double t=0,tt=0,tx=0,ty=0,tw=0,sx=0,sy=0,sw=0,gap=0,prev=data.front().t;
  for(auto p:data) {
    gap=std::max(gap,p.t-prev);
    prev=p.t;
    if (p.t<1.0 || p.t>stop-.1) continue;
    ++n;
    t+=p.t; tt+=p.t*p.t;
    sx+=p.x; sy+=p.y; sw+=p.yaw;
    tx+=p.x*p.t; ty+=p.y*p.t; tw+=p.yaw*p.t;
  }
  const double den=n*tt-t*t;
  std::printf("%s dx=%.5f dy=%.5f yaw_deg=%.3f gap_ms=%.1f ",name.c_str(),
              x,y,yaw*180/std::acos(-1.),gap*1000);
  if (n>=8 && den>0 && gap<.16) {
    // Least squares over the steady portion. Correct mean chord velocity
    // for curvature by fitting travelled distance on the sampled arc.
    double speed=std::hypot(n*tx-t*sx,n*ty-t*sy)/den;
    double omega=(n*tw-t*sw)/den;
    std::printf("samples=%d slope_mps=%.5f yaw_rate=%.5f",n,speed,omega);
    if (std::abs(omega)>.04 && std::abs(yaw)>.08) {
      double length=0,st=0,total=0;
      const Sample* last=nullptr;
      for (const auto& p:data) if (p.t>=1.0 && p.t<=stop-.1) {
        if (last) length+=std::hypot(p.x-last->x,p.y-last->y);
        st+=p.t*length; total+=length;
        last=&p;
      }
      const double v=(n*st-t*total)/den;
      std::printf(" arc_mps=%.5f radius_m=%.4f chord_radius_m=%.4f",v,v/std::abs(omega),
                  std::hypot(x,y)/std::abs(2*std::sin(yaw/2)));
    }
  } else std::printf("insufficient steady data");
  std::puts("");
}
}
int main(int argc,char** argv) try {
  check(argc==3,"usage: arc_report odom.csv arc.log");
  std::ifstream csv(argv[1]),log(argv[2]);
  std::string line;
  long long first=0,end=0;
  double last_armed=-1;
  bool failed=false;
  while (std::getline(log,line)) {
    std::istringstream in(line);
    std::string key; in>>key;
    if (key=="first_command_ns") in>>first;
    if (key=="stop_request_ns") in>>end;
    if (key=="FAIL") failed=true;
    if (key=="sample") {
      double t,v,w; int frame,armed;
      if (in>>t>>frame>>v>>w>>armed && armed) last_armed=t;
    }
  }
  // The early abort path in the first field log only recorded the last
  // armed status. Use it as a window boundary, never a measured stop time.
  const bool partial=!end && failed && last_armed>0;
  if (partial) end=first+std::llround(last_armed*1e9);
  check(first>0 && end>first && end-first<3100000000LL,"absent or invalid command markers");
  const double stop=(end-first)*1e-9;
  std::map<std::string,Series> data;
  int paired=0,rejected=0,missing=0;
  double start_motion=-1,last_motion=-1;
  std::getline(csv,line);
  while (std::getline(csv,line)) {
    std::istringstream in(line);
    std::vector<std::string> v;
    std::string col;
    while (std::getline(in,col,',')) v.push_back(col);
    check(v.size()>=12,"short row");
    const double t=(std::stoll(v[1])-first)*1e-9;
    if (t<-.7 || t>stop+1.3) continue;
    if (v[0]=="speed") {
      if (std::stod(v[5]) || std::stod(v[6])) {
        if (start_motion<0) start_motion=t;
        last_motion=t;
      }
      continue;
    }
    if (v[0]=="delta") continue;
    if (v[0]=="fusion") {
      if (v[9]=="1" && v[10]=="1" && v[11]=="0") ++paired;
      else if (v[11]=="1") ++rejected;
      else ++missing;
    }
    auto& a=data[v[0]];
    Sample p{t,std::stod(v[2]),std::stod(v[3]),std::stod(v[4])};
    check(std::isfinite(p.x+p.y+p.yaw) &&
          (a.empty() || (t>a.back().t && std::abs(p.yaw-a.back().yaw)<.5)),"invalid pose");
    a.push_back(p);
  }
  std::printf("%s=%.4f paired=%d rejected=%d missing=%d first_wheel=%.4f last_wheel_after_marker=%.4f\n",
              partial?"interrupted_last_armed":"request",stop,paired,rejected,missing,start_motion,last_motion-stop);
  for (auto key:{"visual","wheel","fusion"}) report(key,data.at(key),stop);
  check(!rejected && !missing && paired>25 && start_motion>=0 && last_motion<stop+.65,
        "incomplete observations, diagnostic use only");
  if (partial || failed) {
    std::fprintf(stderr,"PARTIAL interrupted run, diagnostic use only\n");
    return 2;
  }
} catch(const std::exception& e) { std::fprintf(stderr,"FAIL %s\n",e.what()); return 1; }
