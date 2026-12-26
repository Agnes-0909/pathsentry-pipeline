#include <c10b/controller.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <pathsentry/msg/control_status.hpp>
#include <pathsentry/msg/location.hpp>
#include <pathsentry/topics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

namespace ps {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using pathsentry::msg::ControlStatus;
using pathsentry::msg::Location;
using geometry_msgs::msg::TwistStamped;
using Arm = std_srvs::srv::SetBool;
using Stop = std_srvs::srv::Trigger;

constexpr auto max_age = 250ms;
constexpr auto max_age_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(max_age).count();

int64_t timestamp(const std_msgs::msg::Header &header) {
  const auto &t = header.stamp;
  if (t.sec < 0 || t.nanosec >= 1000000000u) return 0;
  return int64_t(t.sec) * 1000000000 + t.nanosec;
}

bool valid_pose(const Location &loc) {
  const auto &p = loc.pose.pose.position;
  const auto &q = loc.pose.pose.orientation;
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return loc.valid && !loc.is_mock && loc.header.frame_id == "odom" &&
         loc.child_frame_id == "base_link" && std::isfinite(p.x) &&
         std::isfinite(p.y) && std::isfinite(p.z) && std::abs(norm - 1.) < 1e-3;
}

class Control : public rclcpp::Node {
 public:
  Control() : Node("c10b_control") {
    trial_ = declare_parameter<bool>("line_trial", false);
    c10b::Options options;
    options.port = declare_parameter<std::string>("port", "");
    if (!options.port.empty()) {
      car_ = std::make_unique<c10b::Controller>(options);
      RCLCPP_INFO(get_logger(), "Serial %s, disarmed", options.port.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Monitor mode, no serial access");
    }
    status_ = create_publisher<ControlStatus>(status, 1);
    velocity_ = create_publisher<TwistStamped>(velocity, latest());
    location_ = create_subscription<Location>(
        location, latest(), [this](const Location &in) { on_location(in); });
    request_ = create_subscription<TwistStamped>(
        trial_ ? trial_command : request, trial_ ? rclcpp::QoS(4) : latest(),
        [this](const TwistStamped &in) { command(in); });
    arm_ = create_service<Arm>(arm, [this](Arm::Request::SharedPtr req,
                                           Arm::Response::SharedPtr res) {
      if (!req->data) {
        halt("stopped");
        res->success = true;
        res->message = "disarmed";
        return;
      }
      supervise();
      if (const char *why = blocked()) {
        res->message = why;
        return;
      }
      try {
        if (trial_) {
          if (const char *why = trial_blocked()) {
            res->message = why;
            return;
          }
        }
        if (!car_->status().armed) {
          car_->arm();
          armed_at_ = now().nanoseconds();
          last_command_ = armed_at_;
          refreshed_ = Clock::now();
          if (trial_) {
            started_ = true;
            deadline_ = refreshed_ + 95s;
          }
          reason_ = "armed";
        }
        res->success = true;
        res->message = "armed";
      } catch (const std::exception &e) {
        res->message = e.what();
      }
    });
    stop_ = create_service<Stop>(stop, [this](Stop::Request::SharedPtr,
                                              Stop::Response::SharedPtr res) {
      halt("stopped");
      res->success = car_ && car_->status().connected;
      res->message = res->success ? "stop requested, verify stopped" : "no feedback";
    });
    if (car_) feedback_timer_ = create_wall_timer(5ms, [this] { feedback(); });
    timer_ = create_wall_timer(50ms, [this] { report(); });
  }

 private:
  bool fresh(int64_t stamp) {
    const auto age = now().nanoseconds() - stamp;
    return stamp > 0 && age >= 0 && age < max_age_ns;
  }

  bool location_fresh() {
    return fresh(timestamp(loc_.header)) && Clock::now() - received_ < max_age;
  }

  const char *trial_blocked() {
    if (started_) return "trial_consumed";
    if (consecutive_ < 5) return "waiting_for_trial_commands";
    if (!fresh(candidate_stamp_)) return "stale_trial_command";
    const auto& p = loc_.pose.pose;
    if (std::hypot(p.position.x,p.position.y) > .05 || std::abs(p.orientation.z) > .044)
      return "outside_trial_start";
    if (!car_ || !car_->status().stopped) return "waiting_for_stop";
    return nullptr;
  }

  const char *blocked() {
    if (!location_fresh()) return "location_timeout";
    if (loc_.is_mock) return "mock_location";
    if (!valid_pose(loc_)) return "invalid_location";
    if (trial_ && (!loc_.tracking || !loc_.wheel_available || loc_.vision_rejected))
      return "unpaired_trial_pose";
    if (trial_ && (request_->get_publisher_count()!=1 || location_->get_publisher_count()!=1))
      return "trial_sources";
    if (!car_) return "monitor_only";
    return nullptr;
  }

  void halt(const std::string &why) {
    if (car_) car_->stop();
    armed_at_ = 0;
    target_ = geometry_msgs::msg::Twist();
    reason_ = why;
  }

  void supervise() {
    if (!armed_at_) return;
    if (trial_ && Clock::now() >= deadline_) return halt("trial_timeout");
    if (const char *why = blocked()) return halt(why);
    const auto s = car_->status();
    if (!s.armed) return halt(s.reason);
    if (!fresh(last_command_) || Clock::now() - refreshed_ >= max_age)
      halt("command_timeout");
  }

  void on_location(const Location &in) {
    supervise();  // A late sample must not silently bridge a dropout.
    if (armed_at_ && timestamp(in.header) <= timestamp(loc_.header))
      halt("out_of_order_location");
    loc_ = in;
    received_ = Clock::now();
    supervise();
  }

  void command(const TwistStamped &in) {
    supervise();
    const auto &v = in.twist;
    const auto stamp = timestamp(in.header);
    if (trial_) {
      // Retain capture time through planning. A stop or fault consumes the
      // one run, even if the next sensor pair happens to recover.
      const bool valid = fresh(stamp) && stamp > candidate_stamp_ &&
          in.header.frame_id == "base_link" && v.linear.x > 0 && v.linear.x <= .08 &&
          std::abs(v.angular.z) <= .30 && v.linear.y == 0 && v.linear.z == 0 &&
          v.angular.x == 0 && v.angular.y == 0;
      if (!valid) {
        consecutive_ = 0;
        if (armed_at_) halt("trial_stop");
        return;
      }
      if (!fresh(candidate_stamp_)) consecutive_ = 0;
      candidate_stamp_ = stamp;
      if (consecutive_ < 5) ++consecutive_;
      if (stamp <= armed_at_) return;  // in flight at arm time
    }
    if (!armed_at_) return;
    if (!fresh(stamp) || stamp <= last_command_ || in.header.frame_id != "base_link" ||
        v.linear.y != 0 || v.linear.z != 0 || v.angular.x != 0 || v.angular.y != 0) {
      halt("invalid_request");
      return;
    }
    try {
      car_->set_velocity(v.linear.x, v.angular.z);
      target_ = v;
      last_command_ = stamp;
      refreshed_ = Clock::now();
      reason_ = "active";
    } catch (const std::exception &e) {
      halt(e.what());
    }
  }

  void report() {
    supervise();
    c10b::Status s;
    if (car_) s = car_->status();
    ControlStatus out;
    out.header.stamp = now();
    out.header.frame_id = "base_link";
    out.source_frame = loc_.source_frame;
    out.location_fresh = location_fresh();
    out.location_mock = loc_.is_mock;
    out.location_valid = valid_pose(loc_);
    out.serial_active = bool(car_);
    out.connected = s.connected;
    out.enabled = s.connected && s.feedback.enabled;
    out.ready = s.ready;
    out.armed = s.armed;
    out.stopped = s.stopped;
    out.feedback_frames = s.frames;
    out.rejected_frames = s.rejected;
    out.feedback_age_ms = s.age_ms;
    if (s.armed) out.target = target_;
    const auto *why = blocked();
    out.reason = why ? why : reason_;
    if (trial_ && !started_ && !why) {
      const auto* pending = trial_blocked();
      out.reason = pending ? pending : "trial_ready";
    }
    out.driver_reason = car_ ? s.reason : "serial_disabled";
    status_->publish(out);

  }

  void feedback() {
    const auto s = car_->status();
    if (s.connected && s.frames != feedback_frame_ && s.age_ms >= 0 && s.age_ms < 250) {
      feedback_frame_ = s.frames;
      TwistStamped msg;
      msg.header.frame_id = "base_link";
      msg.header.stamp = now() - rclcpp::Duration::from_nanoseconds(s.age_ms * 1000000LL);
      msg.twist.linear.x = s.feedback.velocity.linear;
      msg.twist.linear.y = s.feedback.lateral;
      msg.twist.angular.z = s.feedback.velocity.angular;
      velocity_->publish(msg);
    }
  }

  std::unique_ptr<c10b::Controller> car_;
  bool trial_ = false, started_ = false;
  int consecutive_ = 0;
  int64_t candidate_stamp_ = 0;
  Clock::time_point deadline_{};
  Location loc_;
  Clock::time_point received_{}, refreshed_{};
  int64_t armed_at_ = 0, last_command_ = 0;
  uint64_t feedback_frame_ = 0;
  geometry_msgs::msg::Twist target_;
  std::string reason_ = "disarmed";
  rclcpp::Publisher<ControlStatus>::SharedPtr status_;
  rclcpp::Publisher<TwistStamped>::SharedPtr velocity_;
  rclcpp::Subscription<Location>::SharedPtr location_;
  rclcpp::Subscription<TwistStamped>::SharedPtr request_;
  rclcpp::Service<Arm>::SharedPtr arm_;
  rclcpp::Service<Stop>::SharedPtr stop_;
  rclcpp::TimerBase::SharedPtr timer_, feedback_timer_;
};
}  // namespace ps

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ps::Control>());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("control"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
