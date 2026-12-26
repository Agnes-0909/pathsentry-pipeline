// No ROS, serial port, or command publisher. Optional input is a recorded trial.
#include "trial_trace.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

struct Sink : std::stringbuf {
  int writes=0;
  std::streamsize xsputn(const char* s, std::streamsize n) override {
    ++writes;
    if(writes==1) std::this_thread::sleep_for(std::chrono::milliseconds(900));
    return std::stringbuf::xsputn(s,n);
  }
};
void check(bool ok) { if(!ok) throw std::runtime_error("trace check failed"); }
int main(int argc,char** argv) {
  std::string data(24576,'a');
  if(argc==2) {
    std::ifstream log(argv[1]);
    check(bool(log));
    std::getline(log,data); // Date from shell, outside the control client.
    data.assign(std::istreambuf_iterator<char>(log),{});
    check(data.size()>24576);
  }
  Sink sink;
  std::ostream dest(&sink);
  TrialTrace log(dest,true);
  auto t=std::chrono::steady_clock::now();
  for(int i=0;i<12;++i) log.out()<<data<<'\n'<<std::flush;
  auto captured=std::chrono::steady_clock::now();
  check(!sink.writes && log.good());
  log.finish();
  log.finish();
  check(sink.writes==1 && sink.str().size()==12*(data.size()+1));
  check(sink.str().substr(0,data.size())==data);
  const auto end=std::chrono::steady_clock::now();
  std::ostringstream out;
  {
    TrialTrace tiny(out,true,4);
    tiny.out()<<"ABCDE";
    check(!tiny.good() && out.str().empty());
  }
  check(out.str().find("ABCD") == 0 && out.str().find("trace_truncated")!=std::string::npos);
  {
    TrialTrace direct(out,false);
    direct.out()<<"visible";
    check(out.str().find("visible")!=std::string::npos);
  }
  std::cout<<"PASS bytes="<<sink.str().size()<<" capture_ms="
           <<std::chrono::duration<double,std::milli>(captured-t).count()
           <<" writes_during_capture=0 drain_ms="
           <<std::chrono::duration<double,std::milli>(end-captured).count()<<'\n';
}
