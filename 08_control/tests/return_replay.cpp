// Test the exact short-course controller without a ROS graph, serial or motor.
#include "return_window.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace {
using Pose = ReturnWindow::Pose;
void check(bool ok, const char* what) {
  if (!ok) throw std::runtime_error(what);
}
void interlocks() {
  Pose zero{};
  ReturnWindow a;
  for (int i=1; i<=17; ++i) {
    int64_t t=i*66666667LL;
    check(a.observe(t,t+90000000,i,&zero) && a.observe(t,t+91000000,i,nullptr),"pair");
    if (i<16) check(!a.ready(t+91000000),"short warm-up");
  }
  check(a.ready(a.paired.last+100000000) && a.centred(),"valid start");
  check(!a.ready(a.paired.last+250000000),"stale pair");
  check(!a.observe(a.paired.last,a.paired.last+120000000,17,&zero),"repeat");
  check(!a.ready(a.paired.last+130000000),"error must latch");
  ReturnWindow b;
  check(b.observe(1,2,10,nullptr) && !b.observe(1,3,11,&zero),"frame mismatch");
  ReturnWindow c;
  c.current={0,.025,0};
  check(!c.centred() && c.command(.10,0)<0,"offset left");
  c.current.y=-.025;
  check(c.command(.08,0)>0 && c.command(.08,0)<=.06,"offset right and slew");
  c.current={};
  check(!c.command(.08,0),"do not repeat initial turn");
}
struct Exposure { int64_t capture, arrival; Pose p{}; };
struct Model { const char* name; double left, right; };
void replay(std::vector<Exposure> frames, Model model) {
  ReturnWindow line;
  Pose p{};
  double distance=0, peak=0, previous=0, v=0, w=0;
  size_t taken=0, delivered=0;
  bool stopped=false, counter=false;
  int64_t stop_ms=0;
  // 0.5 s initial lag, 100 ms response, 50 ms controller, 5 ms integration.
  for (int64_t ms=0; ms<=11000; ms+=5) {
    const auto now=ms*1000000;
    while (taken<frames.size() && frames[taken].capture<=now) frames[taken++].p=p;
    while (delivered<taken && frames[delivered].arrival<=now) {
      auto frame=frames[delivered++];
      check(line.observe(frame.capture+1,frame.arrival+1,delivered,nullptr) &&
            line.observe(frame.capture+1,frame.arrival+1,delivered,&frame.p),"pair delivery");
    }
    if (ms<1500) continue;
    if (!stopped) {
      check(line.ready(now+1),"paired age");
      check(std::abs(p.y)<.075 && std::abs(p.yaw)<.25,"pose bound");
      if (distance>=.56 || line.current.x>=.57 || ms>=10000) {
        stopped=true;
        stop_ms=ms;
        previous=0;
      } else if (ms%50==0) {
        auto turn=line.command(distance,previous);
        check(std::abs(turn)<=.15 && (ms==1500 || std::abs(turn-previous)<=.060001),"turn bound");
        previous=turn;
        counter |= turn<-.025;
      }
    }
    if (ms<2000) continue;
    double response=previous<0 ? model.right : model.left;
    v+=.05*((stopped ? 0. : .074)-v);
    w+=.05*(previous*response*.074/.08-w);
    p.x+=v*std::cos(p.yaw)*.005;
    p.y+=v*std::sin(p.yaw)*.005;
    p.yaw+=w*.005;
    distance+=v*.005;
    peak=std::max(peak,std::abs(p.y));
  }
  std::cout<<model.name<<" stop_ms="<<stop_ms-1500<<" x_m="<<p.x<<" peak_mm="<<peak*1000
           <<" end_mm="<<p.y*1000<<" yaw_deg="<<p.yaw*180/3.14159265<<'\n';
  check(stopped && counter && peak>.006 && p.x>.54 && p.x<.62 &&
        std::abs(p.y)<.012 && std::abs(p.yaw)<.07,"failed to recover");
}
}
int main(int argc, char** argv) try {
  interlocks();
  check(argc==2,"timing.csv");
  std::ifstream input(argv[1]);
  std::string row;
  std::getline(input,row);
  check(row=="capture_ns,arrival_ns","unexpected header");
  std::vector<Exposure> samples;
  while (std::getline(input,row)) {
    std::istringstream in(row);
    Exposure frame{};
    char comma;
    check((in>>frame.capture>>comma>>frame.arrival) && comma==',',"bad timing");
    samples.push_back(frame);
  }
  constexpr double r=.08/.15;
  for (auto m : {Model{"ideal",1,1},Model{"vision",r/.5847,r/.3329},
                 Model{"fusion",r/.6073,r/.3419},Model{"wheel",r/.9557,r/.3900}})
    replay(samples,m);
} catch (const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
