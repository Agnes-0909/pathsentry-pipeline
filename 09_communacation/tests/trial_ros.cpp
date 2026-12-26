// Isolated ROS 2 + PTY course. Never accepts a port, namespace, arm target or
// external command. The only arm client is for the private child control_node.
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <c10b/protocol.hpp>
#include <fcntl.h>
#include <pty.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <nav_msgs/msg/path.hpp>
#include <pathsentry/msg/control_status.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <pathsentry/msg/visual.hpp>
#include <pathsentry/topics.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "process.hpp"
#include "ps/ros_util.hpp"
#include "trial_course.hpp"

namespace {
using namespace pathsentry::msg;
using namespace ps;
using Arm = std_srvs::srv::SetBool;
using Twist = geometry_msgs::msg::TwistStamped;
using Path = nav_msgs::msg::Path;

// Only the simulated vehicle has known calibration. Private prefix inherited
// by this test's children, never written to install or sourced by the shell.
class VirtualVehicle {
  std::filesystem::path root;
 public:
  VirtualVehicle() {
    char name[] = "/tmp/pathsentry-course-XXXXXX";
    check(mkdtemp(name) != nullptr, "create private profile");
    root = name;
    auto index = root/"share/ament_index/resource_index/packages";
    auto dir = root/"share/pathsentry/calibration";
    std::filesystem::create_directories(index);
    std::filesystem::create_directories(dir);
    std::ofstream(index/"pathsentry").close();
    // Values are measurements of the virtual world, not overrides to real
    // vehicle calibration. Velocity feedback from the PTY is in true SI units.
    std::ofstream yaml(dir/"camera_to_base.yaml");
    yaml << "%YAML:1.0\n---\nmock: 0\nforward: 0.20\nleft: 0.\nheight: 0.10\n"
            "pitch_down_deg: 0.\nyaw_left_deg: 0.\nroll_deg: 0.\n"
            "wheelbase: 0.144\nwheel_track: 0.162\nwheel_diameter: 0.067\n"
            "min_radius: 0.35\nright_wheel_min_rad: -0.49\nright_wheel_max_rad: 0.32\n"
            "width: 0.190\nfront: 0.239\nrear: 0.034\nwheel_linear_scale: 1.\nwheel_yaw_scale: 1.\n";
    yaml.close();
    check(bool(yaml), "write virtual geometry");
    check(!setenv("AMENT_PREFIX_PATH", root.c_str(), 1), "virtual prefix");
  }
  ~VirtualVehicle() {
    std::error_code ec;
    std::filesystem::remove_all(root,ec);
  }
};

class Chassis {
  int master, slave;
  c10b::Command frame{};
  size_t used = 0;
  Clock::time_point previous = Clock::now(), next_feedback{};
 public:
  char port[128]{};
  int frames = 0, nonzero = 0, zeros = 0;
  Pose pose;
  Speed u, measured;
  Chassis() {
    check(!openpty(&master,&slave,port,nullptr,nullptr), "openpty");
    check(std::string(port).rfind("/dev/pts/",0) == 0 && isatty(slave) &&
          fcntl(master,F_SETFL,O_NONBLOCK) == 0 && fcntl(slave,F_SETFD,FD_CLOEXEC) == 0 &&
          fcntl(master,F_SETFD,FD_CLOEXEC) == 0, "private PTY required");
  }
  ~Chassis() { close(master); close(slave); }

  void step() {
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now-previous).count();
    previous = now;
    // Smooth the serial target. Integrate independent truth on every step.
    const double alpha = 1-std::exp(-dt/.10);
    auto update = [&](double& m, double target) {
      m += alpha*(target-m);
      if (target == 0 && std::abs(m) < .0005) m = 0;
    };
    update(measured.v, u.v);
    update(measured.w, u.w);
    pose = compose(pose, arc(measured,dt));
    uint8_t bytes[256];
    ssize_t n;
    while ((n = read(master, bytes, sizeof bytes)) > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        frame[used++] = bytes[i];
        if (used != frame.size()) continue;
        used = 0;
        auto value = [&](int k) {
          int x = frame[k]*256 + frame[k+1];
          return (x >= 32768 ? x-65536 : x)*.001;
        };
        u = {value(3),value(7)};
        check(frame == c10b::encode({u.v,u.w}) && u.v >= 0 && u.v <= .08 &&
              std::abs(u.w) <= .30, "invalid PTY output");
        ++frames;
        if (u.v || u.w) { ++nonzero; zeros=0; } else ++zeros;
      }
    }
    if (frames && now >= next_feedback) {
      auto cmd = c10b::encode({measured.v, measured.w});
      std::array<uint8_t,24> response{0x7b,0,cmd[3],cmd[4],0,0,cmd[7],cmd[8]};
      response[20] = 0x2e;
      response[21] = 0xe0;
      for (int i=0;i<22;i++) response[22] ^= response[i];
      response[23] = 0x7d;
      check(write(master,response.data(),response.size()) == ssize_t(response.size()), "PTY feedback");
      next_feedback = now + 50ms;
    }
  }
};

struct Sample {
  Visual visual;
  Obstacles cloud;
  Clock::time_point due;
};

void run(const std::string& directory, const course::Room& room, bool fault) {
  const auto intrinsics = calibration("gs130w");
  Chassis base;
  VirtualVehicle synthetic;
  Vehicle car(calibration("camera_to_base"));
  check(!car.mock && car.linear_scale == 1., "virtual profile");
  course::RangeCamera camera(car, intrinsics);
  const std::string ns = "/course_" + std::to_string(getpid());
  const std::vector<std::string> trial{"-p","line_trial:=true","-p","goal_x:=3.5"};
  auto node = rclcpp::Node::make_shared("course", ns);
  Process fusion("fusion_node",ns,"",{"-r","/tf:="+ns+"/tf"});
  Process plan("planner_node",ns,"",trial);
  Process driver("control_node",ns,base.port,trial);
  auto motion = node->create_publisher<Visual>("location/visual", latest());
  auto depth = node->create_publisher<Obstacles>("perception/obstacles", latest());
  ControlStatus state;
  Location loc;
  Twist preview;
  Path route;
  std::string reason;
  auto a = node->create_subscription<ControlStatus>(status, 5, [&](const ControlStatus& m){
    if (m.reason != state.reason)
      std::cout << "control frame=" << m.source_frame << " " << m.reason << std::endl;
    state=m;
  });
  auto b = node->create_subscription<Location>(location, latest(), [&](const Location& m){loc=m;});
  auto c = node->create_subscription<Twist>("planning/preview", 5, [&](const Twist& m){preview=m;});
  auto d = node->create_subscription<Path>("planning/path", 5, [&](const Path& m){route=m;});
  auto e = node->create_subscription<std_msgs::msg::String>("planning/status", 10,
      [&](const std_msgs::msg::String& m){reason=m.data;});
  auto client = node->create_client<Arm>(arm);
  std::ofstream log(directory + "/trajectory.csv"), paths(directory + "/paths.csv");
  check(log && paths,"output files");
  log << "time_s,truth_x,truth_y,truth_yaw,odom_x,odom_y,odom_yaw,command_mps,command_radps,"
         "feedback_mps,feedback_radps,gap_m,box_cells,wall_cells,plan_frame,reason,armed\n";
  paths << "time_s,x,y,yaw\n";
  std::deque<Sample> queue;
  Pose last;
  uint64_t frame = 0;
  int box_cells = 0, wall_cells = 0;
  bool drop_depth = false;
  auto next_camera = Clock::now();
  auto tick = [&] {
    base.step();
    auto now = Clock::now();
    if (now >= next_camera && motion->get_subscription_count() && depth->get_subscription_count() &&
        state.connected && state.feedback_frames > 5) {
      Sample x;
      auto& v = x.visual;
      v.previous_frame = frame;
      v.source.header.stamp = node->now();
      v.source.header.frame_id = "left_camera_optical_frame";
      v.source.frame_number = ++frame;
      v.source.hardware_timestamp = rclcpp::Time(v.source.header.stamp).nanoseconds();
      v.tracking = frame > 1;
      v.delta = message(relative(last,base.pose));
      last = base.pose;
      auto scene = camera.observe(last);
      room.add_background(scene,last,frame-1);
      x.cloud.header = v.source.header;
      x.cloud.header.frame_id = "base_link";
      x.cloud.source_frame = frame;
      x.cloud.observed = !drop_depth && scene.observed && scene.obstacles.size() <= 1024;
      box_cells = wall_cells = 0;
      for (auto q : scene.obstacles) {
        x.cloud.points.push_back(point_msg(q));
        auto global = compose(last,{q.x,q.y,0});
        if (std::abs(global.y)<.28 && global.x < 3.) ++box_cells; else if (global.x > 3.8) ++wall_cells;
      }
      x.due = now + 95ms;
      queue.push_back(std::move(x));
      next_camera += 66667us;
      if (next_camera < now) next_camera = now + 66667us;
    }
    if (!queue.empty() && queue.front().due <= Clock::now()) {
      motion->publish(queue.front().visual);
      depth->publish(queue.front().cloud);
      queue.pop_front();
    }
  };
  wait_for(node, [&] {
    return state.ready && state.stopped && state.location_valid && loc.valid &&
           reason == "preview" && state.reason == "trial_ready" && client->service_is_ready();
  }, tick, "initial paired preview", 10s);
  check(!base.nonzero && node->count_publishers(request)==0, "unexpected request");
  check(node->count_publishers("planning/trial_command")==1 &&
        node->count_subscribers("planning/trial_command")==1, "missing trial connection");
  auto req = std::make_shared<Arm::Request>();
  req->data = true;
  auto reply = client->async_send_request(req);
  wait_for(node,[&]{return reply.wait_for(0s)==std::future_status::ready;},tick,"arm PTY");
  auto response = reply.get();
  check(response->success, "PTY arm: " + response->message);
  if (fault) {
    wait_for(node,[&]{return state.armed && base.nonzero>6;},tick,"moving on PTY");
    drop_depth = true;
    wait_for(node,[&]{return reason=="depth_unknown" && !state.armed && state.stopped &&
                           base.zeros>=12;},tick,"halt after unknown depth");
    const int count = base.nonzero;
    drop_depth = false;
    wait_for(node,[&]{return reason=="preview" && base.zeros>=25;},tick,"preview recovery");
    auto retry = client->async_send_request(req);
    wait_for(node,[&]{return retry.wait_for(0s)==std::future_status::ready;},tick,"retry");
    check(!retry.get()->success && base.nonzero==count && !state.armed,"unintended restart");
    std::cout << "PASS simulated depth loss, stop, no rearm" << std::endl;
    return;
  }
  auto start = Clock::now();
  auto next = start;
  bool seen_armed=false, saw_box=false, saw_wall=false, passed=false, stopped=false;
  double clearance=10, lateral=0, first=0, tail=0, yaw=0, at_box=0, t=0;
  std::deque<Pose> ending;
  auto drive = [&] {
    tick();
    t = std::chrono::duration<double>(Clock::now()-start).count();
    auto p = base.pose;
    double gap = course::gap(car,p,course::box);
    clearance = std::min(clearance,gap);
    lateral = std::max(lateral,std::abs(p.y));
    if (p.x <= .5) first = std::max(first,std::abs(p.y));
    ending.push_back(p);
    while (ending.front().x < p.x-.5) ending.pop_front();
    if (p.x >= 2.23 && !passed) {passed=true; at_box=p.y;}
    saw_box |= box_cells > 0;
    saw_wall |= wall_cells > 0;
    seen_armed |= state.armed;
    if (Clock::now() >= next) {
      auto o = planar(loc.pose.pose);
      log << std::setprecision(9) << t << ',' << p.x << ',' << p.y << ',' << p.yaw << ','
          << o.x << ',' << o.y << ',' << o.yaw << ',' << base.u.v << ',' << base.u.w << ','
          << base.measured.v << ',' << base.measured.w << ',' << gap << ',' << box_cells << ','
          << wall_cells << ',' << loc.source_frame << ',' << reason << ',' << state.armed << '\n';
      if (int(t*20)%10==0) for (auto& point : route.poses) {
        auto q = planar(point.pose);
        paths << t << ',' << q.x << ',' << q.y << ',' << q.yaw << '\n';
      }
      next += 50ms;
      if (int(t*20)%100==0) {
        log.flush();
        std::cout << "sim t=" << t << " x=" << p.x << " y=" << p.y << " status=" << reason
                  << " controller=" << state.reason << std::endl;
      }
    }
    check(gap>=.12 && std::abs(p.y)<1.0 && p.x<=course::goal+.10, "clearance or track bounds");
    if (seen_armed && !state.armed) {
      check(p.x>=course::goal-.10, "premature stop at " + std::to_string(p.x) + " " + state.reason + " " + reason);
      stopped=true;
    }
    check(!stopped || !state.armed,"unplanned restart");
  };
  wait_for(node,[&]{return stopped && state.stopped && base.zeros>=18;},drive,"terminal stop",95s);
  check(saw_box && saw_wall && passed && std::abs(at_box)>.3 && base.nonzero>0,"missing avoidance");
  check(reason=="goal_reached" && base.measured.v==0 && base.measured.w==0 &&
        state.rejected_frames==0 && !state.armed && !preview.twist.linear.x &&
        !preview.twist.angular.z && route.poses.empty(),"terminal state");
  for (auto p : ending) {
    tail = std::max(tail,std::abs(p.y));
    yaw = std::max(yaw,std::abs(p.yaw)/rad);
  }
  std::cout << "first_y=" << first << " last_50cm_y=" << tail << " last_50cm_peak_yaw=" << yaw
            << " end_yaw=" << base.pose.yaw/rad << " clearance=" << clearance << std::endl;
  check(first<=.05 && tail<=.05 && std::abs(base.pose.yaw)<=5*rad &&
        std::abs(base.pose.x-course::goal)<=.10,"acceptance bounds");
  log.close();
  paths.close();
  check(log && paths, "write trace");
  driver.stop_cleanly();
  plan.stop_cleanly();
  fusion.stop_cleanly();
  std::cout << "PASS simulated course seconds=" << t << " x=" << base.pose.x
            << " y=" << base.pose.y << " yaw_deg=" << base.pose.yaw/rad
            << " first_y=" << first << " peak_y=" << lateral << " at_box_y=" << at_box
            << " clearance=" << clearance << " last_y=" << tail << " last_yaw_deg=" << yaw
            << " serial=" << base.frames << " zero_tail=" << base.zeros << std::endl;
}
}

int main(int argc,char** argv) {
  const bool fault = argc==4 && std::string(argv[3])=="--depth-loss";
  if ((!fault && argc!=3) || !getenv("ROS_DOMAIN_ID") || std::string(getenv("ROS_DOMAIN_ID"))!="86" ||
      !getenv("ROS_LOCALHOST_ONLY") || std::string(getenv("ROS_LOCALHOST_ONLY"))!="1") return 1;
  rclcpp::init(0,nullptr);
  int rc=0;
  try { run(argv[1],course::Room(argv[2]),fault); }
  catch (const std::exception& e) { std::cerr << e.what() << std::endl; rc=2; }
  rclcpp::shutdown();
  return rc;
}
