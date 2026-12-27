#include "map_feed.hpp"
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace ps {
MapFeed::MapFeed(bool simulation,bool inspect,double target) noexcept
    : run(std::chrono::steady_clock::now().time_since_epoch().count()),
      mode(simulation?"simulation":inspect?"inspect":"drive"),goal(target) {
  fd=socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
  if(fd<0)return;
  // Linux abstract sockets. PTY tests cannot overwrite a real vehicle session.
  sockaddr_un address{};
  address.sun_family=AF_UNIX;
  const char* name=simulation?"pathsentry-map-test-v1":"pathsentry-map-v1";
  std::memcpy(address.sun_path+1,name,std::strlen(name));
  if(connect(fd,reinterpret_cast<sockaddr*>(&address),
             offsetof(sockaddr_un,sun_path)+1+std::strlen(name))<0) {
    close(fd);
    fd=-1;
    if(!simulation)std::fputs("Map viewer unavailable. Continuing without telemetry.\n",stderr);
    return;
  }
  packet("starting");
}

MapFeed::~MapFeed() { if(fd>=0)close(fd); }

void MapFeed::packet(const char* phase,const char* data) const noexcept {
  if(fd<0)return;
  char message[8192];
  const int n=std::snprintf(message,sizeof(message),
    R"({"run":"%llu","mode":"%s","goal":%.5f,"phase":"%s"%s})",
    static_cast<unsigned long long>(run),mode,goal,phase,data);
  if(n>0 && size_t(n)<sizeof(message))
    (void)send(fd,message,n,MSG_DONTWAIT|MSG_NOSIGNAL);
}

void MapFeed::frame(int64_t stamp,const Vehicle& car,const LocalMap& map,Pose pose,
                    const LocalPlan& plan,double speed,bool active,bool stopping) const noexcept {
  if(fd<0)return;
  const bool route=!stopping && plan.command.v>0;
  // Grid string in OccupancyGrid order, from bottom left, X varying first.
  // Keep serialization bounded and separate from ROS publisher queues.
  char cells[LocalMap::width*LocalMap::height+1];
  map.encode(cells);
  char data[7800];
  int n=std::snprintf(data,sizeof(data),
    R"(,"t":%lld,"x":%.5f,"y":%.5f,"yaw":%.5f,"v":%.4f,"body":[%.4f,%.4f,%.4f],"grid":[%.4f,%.4f,%.4f,%d,%d],"cells":"%s","covered":%.4f,"required":%.4f,"path":[)",
    static_cast<long long>(stamp/1000000),pose.x,pose.y,pose.yaw,speed,
    car.front,car.rear,car.width,map.left(),map.bottom(),LocalMap::cell,
    LocalMap::width,LocalMap::height,cells,route?plan.covered:0.,plan.required);
  if(n<0 || size_t(n)>=sizeof(data)-2)return;
  if(route)for(const auto& p:plan.path) {
    const int k=std::snprintf(data+n,sizeof(data)-n,"%s[%.4f,%.4f]",data[n-1]=='['?"":",",p.x,p.y);
    if(k<0 || size_t(k)>=sizeof(data)-n-2)return;
    n+=k;
  }
  data[n++]=']'; data[n]='\0';
  packet(stopping || plan.terminal ? "stopping" : active ? "driving" : "mapping",data);
}
void MapFeed::finish(bool success) const noexcept {
  packet(success ? (std::strcmp(mode,"inspect")==0 ? "checked" : "arrived") : "aborted");
}
} // namespace ps
