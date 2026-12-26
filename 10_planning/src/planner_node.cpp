#include <geometry_msgs/msg/twist_stamped.hpp>
#include <map>
#include <nav_msgs/msg/path.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/msg/obstacles.hpp>
#include <pathsentry/topics.hpp>
#include <std_msgs/msg/string.hpp>

#include "ps/line_trial.hpp"
#include "ps/distance_snapshot.hpp"
#include "ps/ros_util.hpp"

namespace ps {
using namespace pathsentry::msg;
using Path = nav_msgs::msg::Path;
using Twist = geometry_msgs::msg::TwistStamped;
using Status = std_msgs::msg::String;
class Preview : public rclcpp::Node {
  Vehicle car{vehicle_profile(*this)};
  const bool correction = get_parameter("return60").as_bool();
  Planner planner{car, correction ? .70 : std::numeric_limits<double>::infinity(),
                  correction ? .05 : 0.};
  std::optional<LineTrial> trial;
  std::optional<DistanceTask> distance;
  std::deque<Location> states;
  std::deque<Obstacles::ConstSharedPtr> clouds;
  int64_t processed = 0;
  bool moving = false;
  bool blocked_logged = false;
  using Clock = std::chrono::steady_clock;
  Clock::time_point last;
  rclcpp::Subscription<Location>::SharedPtr poses;
  rclcpp::Subscription<Obstacles>::SharedPtr points;
  rclcpp::Publisher<Path>::SharedPtr paths;
  rclcpp::Publisher<Twist>::SharedPtr preview;
  rclcpp::Publisher<Twist>::SharedPtr commands;
  rclcpp::Publisher<Status>::SharedPtr status_pub;
  rclcpp::TimerBase::SharedPtr watchdog;

  void output(std_msgs::msg::Header header, const char* reason, Pose pose = {},
              const Route& route = {}) {
    Path path;
    path.header = header;
    path.header.frame_id = "odom";
    for (auto p : route) {
      geometry_msgs::msg::PoseStamped m;
      m.header = path.header;
      m.pose = message(p);
      path.poses.push_back(m);
    }
    paths->publish(path);
    auto u = distance ? distance->track(pose,route) : trial ? trial->track(pose,route) : pursuit(car,pose,route);
    Twist m;
    m.header = header;
    m.header.frame_id = "base_link";
    m.twist.linear.x = u.v;
    m.twist.angular.z = u.w;
    preview->publish(m);
    if (commands) commands->publish(m);
    Status s;
    s.data = reason;
    status_pub->publish(s);
    const bool interrupted = distance && moving && u.v == 0 && !distance->finished();
    moving = u.v > 0;
    last = Clock::now();
    if(interrupted)
      RCLCPP_WARN(get_logger(), "distance_hold stamp_ns=%lld reason=%s",
                  static_cast<long long>(rclcpp::Time(header.stamp).nanoseconds()), reason);
  }
  void plan(const Location& state, const Obstacles& cloud) {
    auto h = state.header;
    double age = (now() - rclcpp::Time(h.stamp)).seconds();
    if (!(age >= 0 && age < (distance ? .25 : .35))) return output(h, "stale");
    if (state.is_mock != car.mock || cloud.is_mock != car.mock || h.frame_id != "odom" ||
        state.child_frame_id != "base_link" || cloud.header.frame_id != "base_link" ||
        !state.tracking || state.vision_rejected || ((trial || correction || distance) && !state.wheel_available) ||
        (!car.mock && !state.valid))
      return output(h, "localization_unavailable");
    if (!cloud.observed) return output(h, "depth_unknown");
    auto p = planar(state.pose.pose);
    Route world;
    for (auto q : cloud.points) {
      if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) return output(h, "invalid_obstacle");
      world.push_back(compose(p, {q.x, q.y, 0}));
    }
    if (distance) {
      // Leave time for publishing and the next observation at 15 Hz.
      const auto budget=std::chrono::duration<double>(std::min(.050,.25-age));
      const auto until=Clock::now()+std::chrono::duration_cast<Clock::duration>(budget);
      auto route = distance->plan(p,world,until);
      if (distance->timedOut()) return output(h,"planning_timeout");
      if ((now()-rclcpp::Time(h.stamp)).seconds() >= .25) return output(h,"stale");
      if (distance->finished()) return output(h,"goal_reached");
      double peak=0.;
      for (const auto& point:route) if (std::abs(point.y)>std::abs(peak)) peak=point.y;
      RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,
          "distance goal=%.2f pose=%.3f,%.3f,%.3f seen=%zu occupied=%zu path=%zu peak_y=%.3f",
          distance->goal,p.x,p.y,p.yaw,world.size(),distance->occupied(),route.size(),peak);
      output(h,route.empty() ? "blocked" : "preview",p,route);
      // Publish the stop before formatting diagnostics. Log initial blocks
      // as well as loss of a previously valid route, once per episode.
      if (route.empty() && !blocked_logged) {
        const auto record=distance_snapshot(*distance,p,rclcpp::Time(h.stamp).nanoseconds(),
                                            state.source_frame);
        RCLCPP_WARN(get_logger(),"%s",record.c_str());
      }
      blocked_logged=route.empty();
      return;
    }
    auto route = trial ? trial->plan(p, world) : planner.plan(p, world);
    if (trial && trial->finished()) return output(h, "goal_reached");
    output(h, route.empty() ? "blocked" : (car.mock ? "mock_preview" : "preview"), p, route);
  }
  void join() {
    for (auto it = clouds.begin(); it != clouds.end();) {
      const auto& cloud = **it;
      auto t = rclcpp::Time(cloud.header.stamp).nanoseconds();
      if (t <= processed) {
        it = clouds.erase(it);
        continue;
      }
      auto i = std::find_if(states.begin(), states.end(), [&](const auto& s) {
        return s.header.stamp == cloud.header.stamp && s.source_frame == cloud.source_frame;
      });
      if (i == states.end()) {
        ++it;
        continue;
      }
      processed = t;
      plan(*i, cloud);
      it = clouds.erase(it);
    }
  }

 public:
  Preview() : Node("planning_preview") {
    const bool arc_preview = declare_parameter<bool>("arc_preview",false);
    if (get_parameter("distance_trial").as_bool()) {
      if (car.mock || correction || arc_preview) throw std::invalid_argument("incompatible distance profile");
      distance.emplace(car,declare_parameter<double>("target_distance_m",3.0));
    }
    if (declare_parameter<bool>("line_trial",false)) {
      if (distance) throw std::invalid_argument("distance and line_trial are mutually exclusive");
      if (correction) throw std::invalid_argument("return60 is preview only");
      trial.emplace(car,declare_parameter<double>("goal_x",5.5),arc_preview);
      if (!car.mock) commands = create_publisher<Twist>(trial_command,4);
    } else if (arc_preview) {
      throw std::invalid_argument("arc_preview requires line_trial");
    }
    paths = create_publisher<Path>("planning/path", 1);
    preview = create_publisher<Twist>("planning/preview", 1);
    status_pub = create_publisher<Status>("planning/status", 1);
    poses = create_subscription<Location>(location, latest(), [this](const Location& m) {
      states.push_back(m);
      if (states.size() > 12) states.pop_front();
      if (moving && (!m.tracking || m.vision_rejected)) output(m.header, "tracking_lost");
      join();
    });
    points = create_subscription<Obstacles>("perception/obstacles", latest(),
                                            [this](Obstacles::ConstSharedPtr m) {
                                              clouds.push_back(m);
                                              if (clouds.size() > 4) clouds.pop_front();
                                              join();
                                            });
    watchdog = create_wall_timer(std::chrono::milliseconds(40), [this] {
      if (moving && (Clock::now() - last > std::chrono::milliseconds(distance ? 250 : 350) ||
                     now().nanoseconds() - processed > (distance ? 250000000 : 350000000))) {
        std_msgs::msg::Header h;
        h.stamp = now();
        output(h, "timeout");
      }
    });
  }
};
}  // namespace ps
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ps::Preview>());
  rclcpp::shutdown();
}
