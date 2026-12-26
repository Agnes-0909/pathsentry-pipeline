#pragma once
#include <algorithm>
#include <chrono>
#include <ostream>
#include <streambuf>
#include <vector>

// Single executor thread. Allocate and touch the entire buffer before subscribing.
// Exhaustion sets the stream error flag. Never fall back to synchronous I/O.
class TrialTrace : private std::streambuf {
  std::vector<char> bytes_;
  std::ostream memory_;
  std::ostream& sink_;
  bool drained_=false;

 public:
  TrialTrace(std::ostream& sink, bool defer, size_t capacity=4*1024*1024)
      : bytes_(defer ? std::max<size_t>(1,capacity) : 0), memory_(this), sink_(sink) {
    if(!bytes_.empty()) setp(bytes_.data(),bytes_.data()+bytes_.size());
  }
  std::ostream& out() { return bytes_.empty() ? sink_ : memory_; }
  bool good() const { return memory_.good(); }
  void finish() noexcept {
    if(drained_ || bytes_.empty()) return;
    drained_=true;
    try {
      sink_.write(pbase(),pptr()-pbase());
      if(!good()) sink_<<"\ntrace_truncated\n";
      sink_.flush();
    } catch(...) {}  // Do not mask a stop failure during exception unwinding.
  }
  ~TrialTrace() override { finish(); }
};

// Measure gaps without printing or allocating in the command loop.
struct LoopTimes {
  using Clock=std::chrono::steady_clock;
  Clock::time_point previous{};
  double gap=0, spin=0, status=0, preview=0, publish=0;
  static void record(double& maximum,Clock::time_point begin,Clock::time_point end=Clock::now()) {
    maximum=std::max(maximum,std::chrono::duration<double,std::milli>(end-begin).count());
  }
  void tick(Clock::time_point now) {
    if(previous!=Clock::time_point{}) record(gap,previous,now);
    previous=now;
  }
  void report(std::ostream& out) const {
    out<<"loop_max_ms gap="<<gap<<" spin="<<spin<<" status="<<status
       <<" preview="<<preview<<" publish="<<publish<<'\n';
  }
};
