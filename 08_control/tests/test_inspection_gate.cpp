#include "inspection_gate.hpp"
#include <iostream>
#include <stdexcept>
#include <string>

struct Status {
  bool enabled=false, ready=false, armed=false, stopped=true;
  double v=0, w=0, lateral=0, target=0, turn=0;
  std::string owner="idle";
  bool zero() const { return v==0 && w==0 && lateral==0; }
};

int main() {
  for(bool power:{false,true}) {
    Status ok;
    ok.enabled=ok.ready=power;
    InspectionGate gate;
    if(!gate.observe(ok) || !gate.observe(ok)) throw std::runtime_error("stationary");
    auto reject=[&](auto change) {
      auto bad=ok;
      change(bad);
      auto g=gate;
      if(g.observe(bad) || g.observe(ok)) throw std::runtime_error("veto must latch");
    };
    reject([](auto& v){ v.enabled=v.ready=!v.enabled; });
    reject([](auto& v){ v.armed=true; });
    reject([](auto& v){ v.stopped=false; });
    reject([](auto& v){ v.owner="ros"; });
    reject([](auto& v){ v.target=.08; });
    reject([](auto& v){ v.turn=-.15; });
    reject([](auto& v){ v.v=.01; });
    reject([](auto& v){ v.w=-.01; });
    reject([](auto& v){ v.lateral=.01; });
    if(power) reject([](auto& v){ v.ready=false; });
  }
  std::cout<<"PASS inspection gate: stationary ON/OFF and 19 latched vetoes\n";
}
