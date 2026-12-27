#pragma once
#include <chrono>
#include <filesystem>
#include <spawn.h>
#include <stdexcept>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

// Only manage processes started by this run. A pre-existing distance
// preview may supply camera frames, never its old pose or occupancy.
class AutoSensors {
  std::vector<pid_t> children;
  void start(std::vector<std::string> args) {
    const auto path=std::filesystem::canonical("/proc/self/exe").parent_path()/args.front();
    std::vector<char*> argv;
    for(auto& s:args)argv.push_back(s.data());
    argv.push_back(nullptr);
    pid_t pid;
    if(posix_spawn(&pid,path.c_str(),nullptr,nullptr,argv.data(),environ)!=0)
      throw std::runtime_error("cannot start "+args.front());
    children.push_back(pid);
  }
 public:
  void launch(bool reuse) {
    start({"fusion_node","--ros-args","-r","__ns:=/pathsentry/auto","-p","distance_trial:=true",
           "-r","control/velocity:=/c10b/velocity","-r","/tf:=/pathsentry/auto/tf"});
    std::vector<std::string> vision={"visual_node","--ros-args","-r","__ns:=/pathsentry/auto",
                                     "-p","distance_trial:=true"};
    if(reuse)vision.insert(vision.end(),{"-r","camera/stereo:=/pathsentry/distance/camera/stereo",
                                       "-r","perception/result:=/pathsentry/distance/perception/result"});
    start(vision);
    if(!reuse)
      start({"perception_node","--ros-args","-r","__ns:=/pathsentry/auto",
             "-p","stereo:=true","-p","stereo_hz:=15"});
  }
  bool healthy() {
    for(auto& pid:children) {
      if(pid<=0)return false;
      if(waitpid(pid,nullptr,WNOHANG)==pid){pid=-1;return false;}
    }
    return true;
  }
  ~AutoSensors() {
    for(auto pid:children)if(pid>0)kill(pid,SIGINT);
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(4);
    for(auto pid:children)if(pid>0) {
      while(waitpid(pid,nullptr,WNOHANG)==0) {
        if(std::chrono::steady_clock::now()>=end) {
          kill(pid,SIGKILL);
          waitpid(pid,nullptr,0);
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
  }
};
