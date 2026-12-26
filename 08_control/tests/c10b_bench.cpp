// Attended trials only. No serial access. Only distance mode takes matched planning input.
// Floor mode requires physical containment and an operator at the power cutoff.
#include <geometry_msgs/msg/twist.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <rapidjson/document.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <stdexcept>
#include <thread>
#include "arc_depth_window.hpp"
#include "return_window.hpp"
#include "distance_guard.hpp"
#include "inspection_gate.hpp"
#include "trial_trace.hpp"

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Arm = std_srvs::srv::SetBool;
using Stop = std_srvs::srv::Trigger;
using Twist = geometry_msgs::msg::Twist;
using Status = std_msgs::msg::String;

void require(bool ok, const char* why) {
  if (!ok) throw std::runtime_error(why);
}
double seconds() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
std::string env(const char* name) { auto p = std::getenv(name); return p ? p : ""; }

struct State {
  double stamp, age, v, w, lateral, target, turn;
  int64_t frame, generation, rejected;
  bool armed, ready, stopped, enabled;
  std::string owner, reason;
  bool zero() const { return v == 0 && w == 0 && lateral == 0; }
};

State read_state(const std::string& text, bool sim) {
  rapidjson::Document d;
  d.Parse(text.c_str(), text.size());
  require(d.IsObject(), "malformed state");
  auto bit = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsBool(), k);
    return d[k].GetBool();
  };
  auto number = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsNumber() && std::isfinite(d[k].GetDouble()), k);
    return d[k].GetDouble();
  };
  auto integer = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsInt64(), k);
    return d[k].GetInt64();
  };
  auto str = [&](const char* k) {
    require(d.HasMember(k) && d[k].IsString(), k);
    return std::string(d[k].GetString());
  };
  require(bit("connected"), "disconnected");
  auto port = str("port");
  require(sim ? port.rfind("/dev/pts/", 0) == 0 : port == "/dev/ttyACM0", "unexpected port");
  return {number("stamp"), number("age_ms"), number("linear"), number("angular"),
          number("lateral"), number("target_linear"), number("target_angular"),
          integer("frames"), integer("generation"), integer("rejected"), bit("armed"),
          bit("ready"), bit("stopped"), bit("enabled"), str("owner"), str("reason")};
}

bool inspection_profile(const std::string& name) {
  return name=="idle" || name=="route" || name=="watch";
}

int run(bool sim, const std::string& profile, bool inspect) {
  require(!inspect || (!sim && inspection_profile(profile)), "invalid inspection");
  const bool watch = inspect && profile == "watch";
  const bool distance = profile == "distance" || profile == "distance_check" ||
                        (inspect && profile == "route") || watch;
  const bool correction = distance || profile == "correction" || profile == "correction_check";
  const bool passive = inspect || profile == "distance_check" || profile == "off" || profile == "arc_check" || profile == "correction_check";
  const std::string ns = distance ? "/pathsentry/distance/" : correction ? "/pathsentry/return60/" : "/pathsentry/";
  const bool continuous = profile == "continuous30";
  const int direction = profile == "arc_left" ? 1 : profile == "arc_right" ? -1 : 0;
  const bool monitor_arc = correction || direction || profile == "arc_check";
  const bool bounded = correction || profile == "straight" || continuous || direction;
  const double duration = distance ? 55.0 : correction ? 8.5 : direction ? 3.0 : continuous ? 4.0 : 1.60;
  const double stop_distance = distance ? 3.70 : correction ? .56 : direction ? .18 : continuous ? .27 : .10;
  TrialTrace trace(std::cout,distance);
  auto& log=trace.out();
  LoopTimes times;
  auto node = rclcpp::Node::make_shared(inspect ? "distance_inspect" : "c10b_bench");
  InspectionGate inspection;
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  State s{};
  double start = 0;
  // A status can veto this test, never select a speed or turn the wheels.
  // Latch any interruption, even if the planner recovers on the next frame.
  int clear_frames = 0, paired_frames = 0;
  bool veto = false;
  double last_clear = 0;
  int64_t last_source = 0;
  using Location = pathsentry::msg::Location;
  using Cloud = pathsentry::msg::Obstacles;
  rclcpp::Subscription<Location>::SharedPtr location;
  rclcpp::Subscription<Status>::SharedPtr preview;
  rclcpp::Subscription<Cloud>::SharedPtr cloud;
  int clouds = 0;
  ArcDepthWindow depth_window;
  ReturnWindow line;
  DistanceGuard guard;
  if(distance) guard.subscribe(*node,ns);
  int64_t unknown_depth=0;
  uint64_t unknown_frame=0;
  auto distance_fault = [&](int64_t now) {
    std::cerr << "distance_fault now_ns=" << now
              << " reason=" << (unknown_depth ? "unknown_depth" : guard.reason ? guard.reason : "see_failure")
              << " invalid_depth_frame=" << unknown_frame << " invalid_depth_ns=" << unknown_depth
              << " route_reason=" << (guard.reason ? guard.reason : "none")
              << " rejected_ns=" << guard.rejected_stamp << " valid_ns=" << guard.valid.last
              << " paired_ns=" << line.paired.last << " depth_ns=" << depth_window.last
              << " pending=" << guard.pending.size() << '\n';
  };
  double x0 = 0, y0 = 0, yaw0 = 0;
  if (monitor_arc) {
    // A clear planner preview might propose a different path. Veto the
    // entire short-arc corridor directly in the current rear-axle frame.
    cloud = node->create_subscription<Cloud>(
        ns+"perception/obstacles", rclcpp::QoS(2).best_effort(), [&](const Cloud& m) {
          auto stamp = rclcpp::Time(m.header.stamp).nanoseconds();
          if (!depth_window.observe(stamp, node->now().nanoseconds()) ||
              !m.observed || m.is_mock == correction || m.header.frame_id != "base_link") veto = true;
          if(distance) guard.have_depth=true;
          if (correction && (!distance || guard.joining()) &&
              !line.observe(stamp,node->now().nanoseconds(),m.source_frame,nullptr))
            veto = true;
          if(distance)guard.paired(line,stamp,node->now().nanoseconds());
          for (auto p : m.points)
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                (p.x >= (distance ? -.16 : -.08) && p.x <= (distance ? .39 : .72) &&
                 std::abs(p.y) <= (distance ? .23 : .43))) veto = true;
          if(distance && !m.observed && !unknown_depth) {
            unknown_depth=stamp;
            unknown_frame=m.source_frame;
          }
          if(distance && (clouds%3==0 || !m.observed)) {
            log<<"scan "<<stamp<<' '<<m.source_frame<<' '<<m.observed;
            for(const auto& q:m.points)log<<' '<<q.x<<' '<<q.y;
            log<<'\n';
          }
          ++clouds;
        });
  }
  if (continuous || monitor_arc) {
    // Visual-only preview remains possible when fusion excludes the wheels.
    // Require fresh paired observations separately for this attended test.
    location = node->create_subscription<Location>(
        ns+"location/state", rclcpp::QoS(1).best_effort(), [&](const Location& m) {
          auto stamp = rclcpp::Time(m.header.stamp).nanoseconds();
          auto age = node->now().nanoseconds() - stamp;
          if (m.is_mock == correction || (correction && !m.valid) || !m.tracking || !m.wheel_available || m.vision_rejected ||
              stamp <= last_source || age < 0 || age >= 350000000)
            veto = true;
          if (correction) {
            const auto& p = m.pose.pose;
            const auto& q = p.orientation;
            const ReturnWindow::Pose z{p.position.x,p.position.y,2*std::atan2(q.z,q.w)};
            if(distance) guard.have_pose=true;
            if (m.header.frame_id!="odom" || m.child_frame_id!="base_link" ||
                m.hardware_timestamp<=line.hardware || age>=ArcDepthWindow::max_age ||
                !(std::abs(std::hypot(q.z,q.w)-1.)<.001 && q.x==0 && q.y==0 && p.position.z==0 &&
                  z.x>-.012 && z.x<(distance ? 3.07 : .66) &&
                  std::abs(z.y)<(distance ? .72 : .075) && std::abs(z.yaw)<(distance ? .92 : .25)) ||
                ((!distance || guard.joining()) &&
                 !line.observe(stamp,node->now().nanoseconds(),m.source_frame,&z))) veto=true;
            line.hardware=m.hardware_timestamp;
            if(distance)guard.paired(line,stamp,node->now().nanoseconds());
          } else if (monitor_arc) {
            const auto& p = m.pose.pose;
            const double yaw = 2 * std::atan2(p.orientation.z,p.orientation.w);
            if (!paired_frames) {
              x0 = p.position.x;
              y0 = p.position.y;
              yaw0 = yaw;
            }
            const auto angle = (yaw-yaw0)*direction;
            if (m.header.frame_id != "odom" || m.child_frame_id != "base_link" ||
                !(std::abs(std::hypot(p.orientation.z,p.orientation.w)-1.) < .001 &&
                  std::hypot(p.position.x-x0,p.position.y-y0) < .25 &&
                  angle > -.08 && angle < .55)) veto = true;
          }
          last_source = stamp;
          ++paired_frames;
        });
    preview = node->create_subscription<Status>(ns+"planning/status", 8,
        [&](const Status& m) {
          const auto now = seconds();
          if (m.data != (correction ? "preview" : "mock_preview") || (last_clear && now - last_clear > .25)) veto = true;
          if(distance) guard.have_status=true;
          last_clear = now;
          ++clear_frames;
        });
  }
  auto check_preview = [&] {
    if (!continuous && !monitor_arc) return;
    if (monitor_arc) {
      require(!depth_window.failed, "arc depth continuity lost");
      require(cloud->get_publisher_count() == 1, "arc depth source count");
      require(clouds >= 5, "arc depth sample count");
      require(depth_window.ready(node->now().nanoseconds()), "arc depth stale or not steady");
    }
    if (correction) {
      require(line.ready(node->now().nanoseconds()),"missing or stale paired depth and location");
      require(start || line.centred(),"start pose shifted");
      if(distance)require(guard.ready(node->now().nanoseconds()),"invalid path, command or pairing");
      require(node->count_publishers(ns+"planning/trial_command")==0 &&
              node->count_publishers(ns+"control/request")==0, "other command input");
    }
    auto age = node->now().nanoseconds() - last_source;
    require(paired_frames >= 5 && age >= 0 && age < 350000000 &&
            location->get_publisher_count() == 1, "continuous localization unavailable");
    require(clear_frames >= 5 && !veto && seconds() - last_clear < .25 &&
            preview->get_publisher_count() == 1, "continuous preview unavailable");
  };
  auto sub = node->create_subscription<Status>("/c10b/status", 1, [&](const Status& msg) {
    auto next = read_state(msg.data, sim);
    if (inspect) require(inspection.observe(next), "not stationary, switch changed or not idle");
    require(!s.frame || (next.generation == s.generation && next.frame >= s.frame &&
                         next.rejected == s.rejected), "feedback reset or bad frame");
    require(next.age >= 0 && next.age < 140 && std::abs(next.v) <= .18 &&
            std::abs(next.w) <= 1.5 && next.lateral == 0, "abnormal feedback");
    if (start && next.frame > s.frame)
      log << "sample " << (next.stamp - start) << ' ' << next.frame << ' ' << next.v
                << ' ' << next.w << ' ' << next.armed << ' ' << next.stopped << ' '
                << next.reason << ' ' << next.age << '\n';
    s = next;
  });
  // Inspection owns only subscriptions. It cannot send service requests or motion commands.
  auto arm = inspect ? nullptr : node->create_client<Arm>("/c10b/arm");
  auto stop = inspect ? nullptr : node->create_client<Stop>("/c10b/stop");
  auto services_ready = [&] {
    return inspect || (arm->service_is_ready() && stop->service_is_ready());
  };
  auto pub = passive ? nullptr : node->create_publisher<Twist>("/cmd_vel", rclcpp::QoS(1).best_effort());
  auto check = [&] {
    require(rclcpp::ok() && s.frame && seconds() >= s.stamp &&
            (seconds() - s.stamp) * 1000 + s.age < 160, "stale status");
    require(sub->get_publisher_count() == 1 && node->count_publishers("/cmd_vel") ==
            (passive ? 0u : 1u) && (!pub || pub->get_subscription_count() == 1),
            "unexpected ROS endpoints");
    if (!inspect) require(s.enabled != passive, "motor switch");
  };
  auto pump = [&] {
    const auto begin=Clock::now();
    times.tick(begin);
    exec.spin_some();
    const auto after_spin=Clock::now();
    LoopTimes::record(times.spin,begin,after_spin);
    check();
    LoopTimes::record(times.status,after_spin);
    std::this_thread::sleep_for(2ms);
  };
  auto until = Clock::now() + 4s;
  while (Clock::now() < until && (!s.frame || !services_ready() ||
          (pub && !pub->get_subscription_count())))
    exec.spin_once(20ms);
  require(services_ready(), "services unavailable");
  const auto first = s.frame;
  until = Clock::now() + 1500ms;
  do {
    pump();
    require(!s.armed && s.owner == "idle" && s.stopped && s.zero() &&
            !s.target && !s.turn && (passive || s.ready), "not stationary and idle");
    require(Clock::now() < until, "no fresh frames");
  } while (s.frame < first + 10);
  if (monitor_arc) {
    // C10B may be discovered before the camera participants. Only wait
    // while disarmed, with zero target, stationary and an unchanged switch.
    auto diagnostic = [&](const char* phase) {
      log << phase << " depth_frames=" << clouds << " depth_sources="
                << cloud->get_publisher_count() << " pose_frames=" << paired_frames
                << " preview_frames=" << clear_frames << " veto=" << veto
                << " depth_window_ms=" << (depth_window.last_arrival-depth_window.first_arrival)*1e-6
                << " peak_depth_age_ms=" << depth_window.worst_age*1e-6 << '\n';
    };
    diagnostic("idle_check");
    const auto deadline = Clock::now() + 3500ms;
    while (!veto && !guard.fault && (clouds < 5 || paired_frames < 5 || clear_frames < 5 ||
                     !depth_window.ready(node->now().nanoseconds()) ||
                     (correction && !line.ready(node->now().nanoseconds())) ||
                     (distance && !guard.ready(node->now().nanoseconds()))) &&
           Clock::now() < deadline) {
      pump();
      require(!s.armed && s.owner=="idle" && !s.target && !s.turn && s.zero() &&
              s.stopped && (passive || s.ready), "idle state changed during discovery");
    }
    diagnostic(distance ? "distance_check" : correction ? "correction_check" : "arc_check");
    if(distance)log<<"route_frames="<<guard.count<<" route_fault="<<guard.fault
                         <<" route_peak_ms="<<guard.valid.worst_age*1.e-6
                         <<" depth_pose_status_path_command="<<guard.have_depth<<guard.have_pose
                         <<guard.have_status<<guard.have_path<<guard.have_command<<'\n';
    if (correction)
      log << "matched=" << line.count << " peak_ms=" << line.paired.worst_age*1.e-6
                << " origin=" << line.current.x << ',' << line.current.y << ',' << line.current.yaw
                << '\n';
  }
  if(distance && (veto || !guard.ready(node->now().nanoseconds()))) {
    trace.finish();
    distance_fault(node->now().nanoseconds());
  }
  check_preview();
  if (passive) {
    if (watch) {
      // Same continuous gate as the drive client, without endpoints that send commands.
      times={};
      const auto deadline=Clock::now()+55s;
      try {
        while (Clock::now()<deadline) {
          pump();
          const auto t=Clock::now();
          check_preview();
          LoopTimes::record(times.preview,t);
        }
      } catch (...) {
        times.report(log);
        trace.finish();
        distance_fault(node->now().nanoseconds());
        throw;
      }
      times.report(log);
      log << "watch seconds=55 matched=" << line.count << " route_frames=" << guard.count
          << " route_peak_ms=" << guard.valid.worst_age*1.e-6 << '\n';
    }
    if (inspect)
      log << "PASS INSPECT " << profile << " switch=" << (s.enabled ? "ON" : "OFF");
    else
      log << "PASS OFF";
    log << " frames=" << first << ".." << s.frame << " rejected=" << s.rejected << '\n';
    return 0;
  }
  Twist cmd;
  cmd.angular.z = direction ? direction*.15 :
                  profile == "positive" ? .15 : profile == "negative" ? -.15 : 0.;
  cmd.linear.x = !direction && cmd.angular.z ? .065 : .08;
  auto request_stop = [&] {
    auto f = stop->async_send_request(std::make_shared<Stop::Request>());
    require(exec.spin_until_future_complete(f, 300ms) == rclcpp::FutureReturnCode::SUCCESS &&
            f.get()->success, "stop not acknowledged");
  };
  try {
    auto req = std::make_shared<Arm::Request>();
    req->data = true;
    auto reply = arm->async_send_request(req);
    require(exec.spin_until_future_complete(reply, 300ms) == rclcpp::FutureReturnCode::SUCCESS &&
            reply.get()->success, "arm failed");
    until = Clock::now() + 180ms;
    while (!s.armed && Clock::now() < until) pump();
    require(s.armed && s.owner == "ros" && s.zero(), "arm not confirmed");
    if (monitor_arc) check_preview();
    times={};
    start = seconds();
    auto next = start;
    double last = 0, travel = 0;
    double observed_at = start, previous_speed = 0, previous_yaw_rate = 0, yaw = 0;
    double last_roll = 0;
    int moving = 0;
    std::deque<std::pair<double,double>> sent;
    int64_t seen = s.frame;
    // One fixed run. No retry or automatic re-arm.
    while (seconds() < start + duration) {
      pump();
      // Stop immediately on the matching terminal pose even if the zero
      // preview has already arrived. Only a settled pose can confirm success.
      if(distance && line.current.x>=DistanceGuard::target-.030)break;
      const auto before_preview=Clock::now();
      check_preview();
      LoopTimes::record(times.preview,before_preview);
      require(s.armed && s.owner == "ros" && s.v >= -.02, "motion interrupted");
      if (s.stamp > start + .15) {
        while (!sent.empty() && sent.front().first < s.stamp-.16) sent.pop_front();
        const bool echoed = correction ? std::any_of(sent.begin(),sent.end(),[&](const auto& e) {
          return e.first<=s.stamp && std::abs(e.second-s.turn)<1.e-6;
        }) : s.turn == cmd.angular.z;
        require(s.target == cmd.linear.x && echoed, "unexpected target");
      }
      if (s.frame > seen && s.v > .02) ++moving;
      if (bounded && s.frame > seen) {
        require(s.stamp >= observed_at && s.stamp - observed_at < .16 &&
                s.v >= 0 && s.v <= .15 && std::abs(s.w) <= .85, "floor feedback bounds");
        const double dt = s.stamp - observed_at;
        travel += .5 * (s.v + previous_speed) * dt;
        if (continuous || direction || correction) {
          if (s.v > .02) last_roll = s.stamp;
          yaw += .5 * (s.w + previous_yaw_rate) * dt;
          previous_yaw_rate = s.w;
          const bool turn_ok = distance ? std::abs(yaw)<1.20 : correction ? std::abs(yaw)<.32 :
                               direction ? (direction*yaw > -.085 && direction*yaw < .55) :
                                           (std::abs(yaw) < .14 && std::abs(s.w) < .50);
          require(turn_ok && s.v < .135,
                  "continuous feedback deviation");
          require(!last_roll || s.stamp - last_roll < .30, "wheel response lost");
        }
        observed_at = s.stamp;
        previous_speed = s.v;
        // An additional early stop, never a substitute for the timed limit or manual cutoff.
        if (travel >= stop_distance || (!distance && correction && line.current.x>=.57)) break;
        if (distance) {
          require(line.current.x-travel<.16 && travel-line.current.x<.76 &&
                  std::abs(yaw-line.current.yaw)<.50,"distance wheel disagreement");
        } else if (correction)
          require(std::abs(travel-line.current.x)<.07 && std::abs(yaw-line.current.yaw)<.15,
                  "pose and wheel disagreement");
      }
      seen = s.frame;
      const auto now = seconds();
      if (bounded && now - start > 1.) require(moving >= 2, "no wheel response");
      require(!last || now - last < .12, "scheduler stall");
      if (now >= next && now < start + duration) {
        if (correction) {
          const auto p=line.current;
          cmd.angular.z=distance ? guard.command(cmd.angular.z) : line.command(travel,cmd.angular.z);
          require(std::isfinite(cmd.angular.z) && std::abs(cmd.angular.z)<=.15,"turn bound");
          sent.emplace_back(now,cmd.angular.z);
          log << "steer " << now-start << ' ' << line.paired.last << ' '
                    << p.x << ' ' << p.y << ' ' << p.yaw << ' ' << cmd.angular.z
                    << ' ' << (distance ? guard.valid.last : int64_t(line.returning)) << '\n';
        }
        if ((direction || correction) && !last)
          log << "first_command_ns " << node->now().nanoseconds() << '\n';
        const auto before_send=Clock::now();
        pub->publish(cmd);
        LoopTimes::record(times.publish,before_send);
        last = now;
        next = now + .05;
      }
    }
    if(distance) times.report(log);
    const bool moved = moving >= 3 && s.v > .02;
    const bool timeout = profile == "timeout";
    const double event = timeout ? last : seconds();
    if (direction || correction) log << "stop_request_ns " << node->now().nanoseconds() << '\n';
    if (!timeout) request_stop();
    while (s.armed && seconds() < event + .45) pump();
    require(!s.armed && s.owner == "idle" && !s.target && !s.turn &&
            s.reason == (timeout ? "command_timeout" : "stopped"), "disarm not confirmed");
    const double disarm = s.stamp - event;
    require(disarm >= (timeout ? .24 : 0.) && disarm < .45, "unexpected disarm time");
    double zero_since = 0;
    int zeros = 0;
    seen = s.frame;
    while (seconds() < event + 2.7) {
      pump();
      require(!s.armed && s.owner == "idle" && !s.target && !s.turn, "unexpected re-arm");
      if (s.frame == seen) continue;
      seen = s.frame;
      if (!s.zero()) zeros = 0;
      else if (++zeros == 1) zero_since = s.stamp;
      if (s.stopped && zeros >= 12 && s.stamp - event >= 1.4) {
        require(moved, "no sustained motion");
        if(distance){
          const auto& p=line.current;
          log<<"terminal x="<<p.x<<" y="<<p.y<<" yaw="<<p.yaw<<" route_frames="
                   <<guard.count<<" peak_ms="<<guard.valid.worst_age*1.e-6<<'\n';
          require(DistanceGuard::at_goal(p) && travel<stop_distance && event-start<duration &&
                  line.ready(node->now().nanoseconds()) && !depth_window.failed,
                  "stopped outside target or measurement lost");
        }
        if (bounded)
          log << profile << " request_s=" << event - start << " raw_m_at_stop=" << travel
                    << " cause=" << (travel >= stop_distance ? "distance" :
                                      distance ? "goal" : correction && line.current.x>=.57 ? "pose" : "time") << '\n';
        log << "PASS " << profile << " disarm_ms=" << 1000 * disarm
                  << " stable_zero_start_ms=" << 1000 * (zero_since - event)
                  << " zero_samples=" << zeros << " rejected=" << s.rejected << '\n';
        return 0;
      }
    }
    throw std::runtime_error("stop unconfirmed");
  } catch (...) {
    const auto aborted = Clock::now();
    const auto abort_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    try { pub->publish(Twist{}); } catch (...) {}
    bool acknowledged = false;
    try { request_stop(); acknowledged = true; } catch (...) {}
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        Clock::now() - aborted).count();
    if (distance) {
      times.report(log);
      trace.finish();  // Only after the zero command and stop service attempt.
      std::cerr << "abort_request_ns " << abort_ns << '\n';
      distance_fault(abort_ns);
    }
    if (monitor_arc) {
      std::cerr << "abort stop_ack=" << acknowledged << " elapsed_ms=" << elapsed
                << " depth_peak_ms=" << depth_window.worst_age*1e-6 << '\n';
    }
    throw;
  }
}
}  // namespace

int main(int argc, char** argv) {
  const std::string mode = argc == 3 ? argv[1] : "", profile = argc == 3 ? argv[2] : "";
  const bool sim = mode == "--pty";
  const bool stand = profile == "off" || profile == "stop" || profile == "timeout" ||
                     profile == "positive" || profile == "negative";
  const bool inspect = mode == "--inspect-distance" && inspection_profile(profile);
  const bool allowed = inspect || (stand && (sim || mode == "--attended-stand")) ||
                       ((profile == "distance" || profile == "distance_check") &&
                        (sim || mode == "--attended-distance")) ||
                       ((profile == "correction" || profile == "correction_check") &&
                        (sim || mode == "--attended-return60")) ||
                       ((profile == "straight" || profile == "continuous30" || profile == "arc_check" ||
                         profile == "arc_right" || profile == "arc_left") &&
                        (sim || mode == "--attended-contained"));
  if (!allowed || env("ROS_LOCALHOST_ONLY") != "1" ||
      env("ROS_DOMAIN_ID") != (sim ? "83" : "0")) return 1;
  rclcpp::init(0, nullptr);
  int code = 2;
  try { code = run(sim, profile, inspect); }
  catch (const std::exception& e) { std::cerr << "FAIL " << e.what() << '\n'; }
  rclcpp::shutdown();
  return code;
}
