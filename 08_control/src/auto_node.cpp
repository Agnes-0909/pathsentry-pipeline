#include <fcntl.h>
#include <c10b/bridge_status.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <sys/file.h>
#include <csignal>
#include <iostream>
#include <map>
#include "auto_sensors.hpp"
#include "map_feed.hpp"
#include "ps/rolling_planner.hpp"
#include "ps/ros_util.hpp"
#include "ps/arc_depth_window.hpp"
#include "ps/inspection_gate.hpp"

namespace {
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
using Location=pathsentry::msg::Location;
using Cloud=pathsentry::msg::Obstacles;
using Grid=nav_msgs::msg::OccupancyGrid;
using Path=nav_msgs::msg::Path;
using Twist=geometry_msgs::msg::Twist;
using Status=std_msgs::msg::String;
using Arm=std_srvs::srv::SetBool;
using Stop=std_srvs::srv::Trigger;
volatile std::sig_atomic_t interrupted=0;
void interrupt(int) { interrupted=1; }
void require(bool ok,const char* why) {if(!ok)throw std::runtime_error(why);}
double seconds() {return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}

class Drive {
  ps::MapFeed& viewer;
  const bool inspect,sim;
  const double goal;
  const ps::Vehicle car{ps::calibration("return60")};
  ps::RollingPlanner planner{car,goal};
  ps::LocalMap map;
  ps::Pose pose{};
  ps::LocalPlan plan;
  AutoSensors sensors;
  rclcpp::Node::SharedPtr node=rclcpp::Node::make_shared("auto_driving","/pathsentry/auto");
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::Subscription<Status>::SharedPtr status;
  rclcpp::Subscription<Location>::SharedPtr location;
  rclcpp::Subscription<Cloud>::SharedPtr cloud;
  rclcpp::Publisher<Grid>::SharedPtr grid;
  rclcpp::Publisher<Path>::SharedPtr path;
  rclcpp::Publisher<Twist>::SharedPtr cmd;
  rclcpp::Client<Arm>::SharedPtr arm;
  rclcpp::Client<Stop>::SharedPtr stop;
  c10b::State s{};
  InspectionGate idle;
  ArcDepthWindow window;
  bool active=false, stopping=false;
  uint64_t last_frame=0, hardware=0;
  int matched=0, warmup_resets=0;
  double last_w=0,travel=0,yaw=0,max_plan_ms=0,last_motion=0;
  std::deque<std::pair<double,double>> sent;
  struct Pair { Location::ConstSharedPtr pose; Cloud::ConstSharedPtr scan; };
  std::map<int64_t,Pair> pending;
  double speed() const { return s.v*car.linear_scale; }
  void feedback(const Status& msg) {
    auto next=c10b::read_state(msg.data,sim);
    require(!s.frame || (next.generation==s.generation && next.frame>=s.frame &&
            next.rejected==s.rejected),"feedback reset or frame error");
    require(next.age>=0 && next.age<140 && std::abs(next.v)<.135 && next.lateral==0 &&
            std::abs(next.w)<=.85,"abnormal feedback");
    if(!active && !stopping)require(idle.observe(next),"not stationary and idle");
    if(!inspect)require(next.enabled,"motor switch not ON");
    if(active && !stopping && next.frame>s.frame) {
      const double dt=next.stamp-s.stamp;
      require(dt>=0 && dt<.16 && next.v>=0,"wheel feedback gap or reversal");
      travel+=.5*(s.v+next.v)*dt;
      yaw+=.5*(s.w+next.w)*dt;
      if(next.v>.02)last_motion=next.stamp;
    }
    s=next;
  }
  void publish(std_msgs::msg::Header h) {
    Grid g;
    g.header=h;
    g.info.resolution=ps::LocalMap::cell;
    g.info.width=ps::LocalMap::width;
    g.info.height=ps::LocalMap::height;
    g.info.origin=ps::message({map.left(),map.bottom(),0});
    g.data=map.values();
    grid->publish(g);
    Path line;
    line.header=h;
    if(plan.command.v>0)for(auto p:plan.path) {
      geometry_msgs::msg::PoseStamped point;
      point.header=h;
      point.pose=ps::message(p);
      line.poses.push_back(point);
    }
    path->publish(line);
  }
  // Camera/BPU initialization can briefly interrupt delivery. Only while
  // idle, discard the entire readiness interval and require a fresh one.
  // No reset is possible after the arm request, even during stopping.
  void resetWarmup() {
    require(!active && !stopping,"warmup during motion");
    if(window.last)++warmup_resets;
    window={};
    matched=0;
    plan={};
  }
  void pair(int64_t stamp) {
    require(pending.size()<=6,"sensor backlog");
    const auto& item=pending.at(stamp);
    if(!item.pose || !item.scan)return;
    const auto& m=*item.pose;
    const auto& c=*item.scan;
    const auto& q=m.pose.pose.orientation;
    const auto p=ps::planar(m.pose.pose);
    const auto now=node->now().nanoseconds();
    require(m.source_frame==c.source_frame && m.source_frame>last_frame &&
            m.hardware_timestamp>hardware,"sensor frame mismatch or reset");
    last_frame=m.source_frame;
    hardware=m.hardware_timestamp;
    const bool valid=stamp<=now && now-stamp<ArcDepthWindow::max_age &&
       m.valid && m.tracking && !m.vision_rejected && m.wheel_available && !m.is_mock &&
       !c.is_mock && c.observed && !c.rays.empty() && m.header.frame_id=="odom" &&
       c.header.frame_id=="base_link" && m.child_frame_id=="base_link" &&
       q.x==0 && q.y==0 && std::abs(std::hypot(q.z,q.w)-1.)<.001 && m.pose.pose.position.z==0 &&
       p.x>-.012 && p.x<goal+.07 && std::abs(p.y)<.72 && std::abs(p.yaw)<.92;
    if(!valid && !active && !stopping) {
      // First stereo frames have no preceding visual increment.
      resetWarmup();
      pending.erase(pending.begin(),pending.upper_bound(stamp));
      return;
    }
    require(valid,"invalid pose, depth or stale exposure");
    if(!active && !stopping && window.last && now-window.last>=ArcDepthWindow::max_age)
      resetWarmup();
    require(window.observe(stamp,now),"exposure gap");
    pose=p;
    const auto start=Clock::now();
    require(map.update(car,pose,{c.ray_origin.x,c.ray_origin.y,0},c.points,c.rays),"invalid map data");
    if(!stopping) {
      plan=planner.plan(map,pose,speed(),last_w,start+35ms);
      max_plan_ms=std::max(max_plan_ms,std::chrono::duration<double,std::milli>(Clock::now()-start).count());
      require(!plan.timeout && Clock::now()-start<35ms,"planning timeout");
      viewer.frame(stamp,car,map,pose,plan,speed(),active,false);
      if(!plan.command.v && !plan.terminal) {
        require(!active,"insufficient observed braking corridor");
        matched=0;
      } else ++matched;
      publish(m.header);
    } else {
      // Include coast-down and the final measured pose, without a stale plan.
      viewer.frame(stamp,car,map,pose,plan,speed(),active,true);
    }
    pending.erase(pending.begin(),pending.upper_bound(stamp));
  }
  void connect() {
    status=node->create_subscription<Status>("/c10b/status",4,[this](const Status& m){feedback(m);});
    grid=node->create_publisher<Grid>("location/local_map",1);
    path=node->create_publisher<Path>("planning/path",1);
    location=node->create_subscription<Location>("location/state",rclcpp::QoS(4).best_effort(),
      [this](Location::ConstSharedPtr m) {
        const auto t=rclcpp::Time(m->header.stamp).nanoseconds();
        require(t>window.last && !pending[t].pose,"out-of-order pose");
        if(active && !stopping)
          require(m->valid && m->tracking && !m->vision_rejected && m->wheel_available &&
                  !m->is_mock,"lost localization");
        pending[t].pose=m;
        pair(t);
      });
    cloud=node->create_subscription<Cloud>("perception/obstacles",rclcpp::QoS(4).best_effort(),
      [this](Cloud::ConstSharedPtr m) {
        const auto t=rclcpp::Time(m->header.stamp).nanoseconds();
        require(t>window.last && !pending[t].scan,"out-of-order depth");
        if(active && !stopping) {
          require(m->observed && !m->is_mock && !m->rays.empty(),"missing depth");
          for(const auto& p:m->points)
            require(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
                    !(p.x>=-.16 && p.x<=.39 && std::abs(p.y)<=.23),"near obstacle");
        }
        pending[t].scan=m;
        pair(t);
      });
    if(!inspect) {
      arm=node->create_client<Arm>("/c10b/arm");
      stop=node->create_client<Stop>("/c10b/stop");
      cmd=node->create_publisher<Twist>("/cmd_vel",rclcpp::QoS(1).best_effort());
    }
    exec.add_node(node);
  }
  bool endpoints() {
    return status->get_publisher_count()==1 && node->count_publishers("/cmd_vel")==size_t(!inspect) &&
           (inspect || (cmd->get_subscription_count()==1 && arm->service_is_ready() &&
                        stop->service_is_ready()));
  }
  void pump(bool warming=false) {
    exec.spin_some();
    require(!interrupted && rclcpp::ok(),"interrupted");
    require(sensors.healthy(),"sensor process exited");
    const double age=seconds()-s.stamp;
    require(s.frame && age>=0,"invalid status clock");
    if(age*1000+s.age>=160) {
      require(warming && !active && !stopping,"stale status");
      resetWarmup();
    }
    require(endpoints(),"conflicting or missing C10B endpoint");
    std::this_thread::sleep_for(2ms);
  }
  void check() {
    require(location->get_publisher_count()==1 && cloud->get_publisher_count()==1 &&
            node->count_publishers("/c10b/velocity")==1,"missing or conflicting source");
    require(window.ready(node->now().nanoseconds()),"stale pose or map");
    require(planner.usable(map,pose,plan,speed()),"braking distance exceeds available path");
  }
  void prepare() {
    connect();
    auto begin=Clock::now();
    while(!interrupted && Clock::now()-begin<4s) {
      exec.spin_once(20ms);
      if(s.frame && endpoints() && Clock::now()-begin>1s)break;
    }
    pump();
    require(std::abs(pose.x)<.01 && std::abs(pose.y)<.01,"start shifted");
    if(!sim) {
      const auto a=node->count_publishers("/pathsentry/distance/camera/stereo");
      const auto b=node->count_publishers("/pathsentry/distance/perception/result");
      require(a==b && a<=1 && node->count_publishers("/pathsentry/camera/stereo")==0 &&
              node->count_publishers("/pathsentry/auto/camera/stereo")==0 &&
              location->get_publisher_count()==0 && cloud->get_publisher_count()==0,
              "camera or automatic pipeline already in use");
      std::cout<<"camera="<<(a?"distance stereo feed":"dedicated stereo")<<std::endl;
      sensors.launch(a==1);
    }
    const auto until=Clock::now()+12s;
    const auto frame=s.frame;
    do {
      pump(true);
      require(Clock::now()<until,"no stable observed route at start");
    } while(matched<5 || !window.ready(node->now().nanoseconds()) || s.frame<frame+10);
    require(std::hypot(pose.x,pose.y)<.01 && std::abs(pose.yaw)<.025,"origin shifted");
    check();
    auto data=map.values();
    std::cout<<"ready target="<<goal<<" switch="<<(s.enabled?"ON":"OFF")
             <<" free="<<std::count(data.begin(),data.end(),0)
             <<" occupied="<<std::count(data.begin(),data.end(),100)
             <<" known_path_m="<<plan.covered<<" required_m="<<plan.required
             <<" plan_max_ms="<<max_plan_ms<<" turn="<<plan.command.w
             <<" warmup_resets="<<warmup_resets<<std::endl;
  }

  void drive() {
    require(!interrupted,"interrupted before arming");
    auto req=std::make_shared<Arm::Request>();
    req->data=true;
    active=true;
    auto f=arm->async_send_request(req);
    require(exec.spin_until_future_complete(f,300ms)==rclcpp::FutureReturnCode::SUCCESS &&
            f.get()->success,"arm request failed");
    const auto deadline=Clock::now()+180ms;
    while(!s.armed && Clock::now()<deadline)pump();
    require(s.armed && s.zero() && s.owner=="ros","arm not confirmed");
    const auto start=seconds();
    double last=0;
    for(;;) {
      pump();
      require(s.armed && s.owner=="ros","control lost");
      checkTime(start);
      if(plan.terminal)break;
      check();
      const auto now=seconds();
      require(!last || now-last<.12,"scheduler stall");
      if(now-start>1.)require(last_motion && now-last_motion<.3,"missing wheel response");
      if(s.stamp>start+.15) {
        while(!sent.empty() && sent.front().first<s.stamp-.16)sent.pop_front();
        require(s.target==ps::Braking::cruise && std::any_of(sent.begin(),sent.end(),[&](const auto& e) {
          return e.first<=s.stamp && std::abs(e.second-s.turn)<1.e-6;
        }),"unexpected command echo");
      }
      if(!last || now-last>=.05) {
        Twist u;
        u.linear.x=plan.command.v;
        u.angular.z=plan.command.w;
        require(std::abs(u.angular.z-last_w)<=.06001 && !interrupted,"turn rate or interrupt");
        cmd->publish(u);
        sent.emplace_back(now,u.angular.z);
        last_w=u.angular.z;
        last=now;
      }
    }
  }
  void checkTime(double start) const {
    require(seconds()-start<goal*15.+10. && travel<goal+.70,"time or odometry limit");
    require(std::abs(yaw)<1.20 && std::abs(yaw-pose.yaw)<.5 &&
            pose.x-travel<.16 && travel-pose.x<.76,"wheel disagreement");
  }
  bool requestStop() {
    stopping=true;
    try {cmd->publish(Twist{});} catch(...) {}
    auto f=stop->async_send_request(std::make_shared<Stop::Request>());
    return exec.spin_until_future_complete(f,300ms)==rclcpp::FutureReturnCode::SUCCESS && f.get()->success;
  }
  void confirm() {
    const auto start=seconds();
    int zeros=0;
    auto frame=s.frame;
    while(seconds()-start<2.7) {
      pump();
      if(s.frame==frame)continue;
      frame=s.frame;
      if(!s.armed && s.owner=="idle" && !s.target && !s.turn && s.zero())++zeros;
      else zeros=0;
      if(zeros>=12 && s.stopped && seconds()-start>=1.4) {
        std::cout<<"stopped x="<<pose.x<<" y="<<pose.y<<" yaw_deg="<<pose.yaw/ps::rad
                 <<" raw_m="<<travel<<" frames="<<matched<<" plan_max_ms="<<max_plan_ms<<'\n';
        require(last_motion && window.ready(node->now().nanoseconds()) && planner.atGoal(pose),
                "stopped outside target or measurement lost");
        return;
      }
    }
    throw std::runtime_error("stop not confirmed");
  }
 public:
  Drive(double target,bool readonly,bool virtual_chassis,ps::MapFeed& feed)
    :viewer(feed),inspect(readonly),sim(virtual_chassis),goal(target) {}
  void run() {
    require(!car.mock,"mock calibration");
    prepare();
    if(inspect) {std::cout<<"PASS INSPECT (no command publisher)\n";return;}
    try {
      drive();
      require(requestStop(),"stop not acknowledged");
      confirm();
      std::cout<<"PASS automatic distance\n";
    } catch(...) {
      bool ack=false;
      if(active)try {ack=requestStop();} catch(...) {}
      std::cerr<<"abort stop_ack="<<ack<<" x="<<pose.x<<" y="<<pose.y
               <<" prefix_m="<<plan.covered<<" required_m="<<plan.required<<'\n';
      throw;
    }
  }
};
} // namespace

int main(int argc,char** argv) {
  if(argc!=3)return 1;
  const std::string mode=argv[1],value=argv[2];
  const bool sim=mode=="--pty", inspect=mode=="--inspect";
  auto env=[](const char* key){auto p=std::getenv(key);return std::string(p?p:"");};
  char* end=nullptr;
  const double target=std::strtod(value.c_str(),&end);
  if((!sim && !inspect && mode!="--drive") || value.find_first_not_of("0123456789.")!=std::string::npos ||
     *end || !(target>=1. && target<=5.5) ||
     env("ROS_LOCALHOST_ONLY")!="1" || env("ROS_DOMAIN_ID")!=(sim?"83":"0")) {
    std::cerr<<"Expected --target_dis_m in [1, 5.5] and isolated local ROS settings\n";
    return 1;
  }
  int guard=open(sim?"/tmp/pathsentry-pty.lock":"/run/lock/pathsentry-auto.lock",
                 O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
  if(guard<0 || flock(guard,LOCK_EX|LOCK_NB)!=0) {std::cerr<<"Auto drive lock unavailable\n";return 1;}
  for(auto signum:{SIGINT,SIGTERM,SIGHUP})std::signal(signum,interrupt);
  rclcpp::init(0,nullptr,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
  int code=2;
  ps::MapFeed viewer(sim,inspect,target);
  try {
    Drive mission(target,inspect,sim,viewer);
    mission.run();
    code=0;
  }
  catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';}
  viewer.finish(code==0);
  rclcpp::shutdown();
  close(guard);
  return code;
}
