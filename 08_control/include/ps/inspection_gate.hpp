#pragma once

// A stationary preflight may begin with either switch position. Any transition
// or non-idle sample invalidates this probe, even during DDS discovery.
class InspectionGate {
  bool first=true, power=false, veto=false;

 public:
  template<class Status>
  bool observe(const Status& s) {
    if(first) {
      first=false;
      power=s.enabled;
    }
    if(s.enabled!=power || (power && !s.ready) || s.armed || !s.stopped ||
       s.owner!="idle" || !s.zero() || s.target!=0 || s.turn!=0)
      veto=true;
    return !veto;
  }
};
