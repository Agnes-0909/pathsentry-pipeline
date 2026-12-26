#pragma once
#include "return_window.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

// The generic planner takes a distance. Only this specific supervised run is
// permitted by the real client. An unexpected endpoint must inhibit arming.
struct DistanceGuard {
  static constexpr double target = 3.0;
  using Path=nav_msgs::msg::Path;
  using Request=geometry_msgs::msg::TwistStamped;
  using Pose=ReturnWindow::Pose;
  struct Packet {
    bool matched=false, path=false, command=false;
    Pose pose{}, first{};
    double w=0;
  };
  // DDS subscriptions may match seconds apart. Validate individual messages
  // from the first callback, but only start joining after every stream has
  // delivered data. This latch never resets during the lifetime of the client.
  bool have_depth=false, have_pose=false, have_status=false;
  bool have_path=false, have_command=false;
  bool joining() const {
    return have_depth && have_pose && have_status && have_path && have_command;
  }
  std::map<int64_t,Packet> pending;
  rclcpp::Subscription<Path>::SharedPtr paths;
  rclcpp::Subscription<Request>::SharedPtr turns;
  ArcDepthWindow valid;
  bool fault=false;
  // Retain the first cause, even if more callbacks run during disarm.
  const char* reason=nullptr;
  int64_t rejected_stamp=0;
  void reject(const char* why, int64_t stamp) {
    if(!fault) {
      reason=why;
      rejected_stamp=stamp;
      fault=true;
    }
  }
  int count=0;
  double demand=0;
  static bool at_goal(Pose p) {
    return p.x>=target-.030 && p.x<=target+.05 && std::abs(p.y)<=.05 && std::abs(p.yaw)<=.0872665;
  }
  bool ready(int64_t now) const {
    return joining() && !fault && count>=5 && valid.ready(now) && paths->get_publisher_count()==1 &&
           turns->get_publisher_count()==1;
  }
  void update(int64_t stamp,int64_t now) {
    if(stamp<=valid.last) reject("out_of_order",stamp);
    else if(now<stamp || now-stamp>=ArcDepthWindow::max_age) reject("stale_packet",stamp);
    else if(pending.size()>5) reject("pair_backlog",stamp);
    if(fault || !joining())return;
    auto& b=pending.at(stamp);
    if(!b.path || !b.command || !b.matched)return;
    if(!(std::hypot(b.pose.x-b.first.x,b.pose.y-b.first.y)<.07 &&
         std::abs(b.pose.yaw-b.first.yaw)<.22))reject("path_origin",stamp);
    else if(!valid.observe(stamp,now))reject("frame_gap",stamp);
    if(fault)return;
    demand=b.w;
    ++count;
    pending.erase(pending.begin(),pending.upper_bound(stamp));
  }
  void paired(const ReturnWindow& line,int64_t stamp,int64_t now) {
    if(!joining() || line.paired.last!=stamp)return;
    auto& b=pending[stamp];
    b.matched=true;
    b.pose=line.current;
    update(stamp,now);
  }
  void subscribe(rclcpp::Node& node,const std::string& ns) {
    paths=node.create_subscription<Path>(ns+"planning/path",4,[this,&node](const Path& m) {
      const auto stamp=rclcpp::Time(m.header.stamp).nanoseconds();
      have_path=true;
      Packet probe;
      auto& b=joining()?pending[stamp]:probe;
      if(m.header.frame_id!="odom" || m.poses.empty() || m.poses.size()>400 || b.path) {
        reject(m.poses.empty()?"empty_path":"path_header",stamp);
        return;
      }
      const auto& end=m.poses.back().pose;
      if(!(std::abs(end.position.x-target)<1.e-6 && std::abs(end.position.y)<1.e-6 &&
           std::abs(end.orientation.z)<1.e-6 && std::abs(end.orientation.w-1.)<1.e-6))reject("wrong_goal",stamp);
      Pose previous{};
      for(size_t i=0;i<m.poses.size();i++) {
        const auto& q=m.poses[i];
        const auto& r=q.pose.orientation;
        Pose p{q.pose.position.x,q.pose.position.y,2*std::atan2(r.z,r.w)};
        if(q.header!=m.header || !(r.x==0 && r.y==0 && std::abs(std::hypot(r.z,r.w)-1.)<.001 &&
           p.x>=-.035 && p.x<=target+.001 && std::abs(p.y)<=.72 && std::abs(p.yaw)<=.9 &&
           (!i || (p.x>=previous.x-1.e-5 && std::hypot(p.x-previous.x,p.y-previous.y)<.16))))
          reject("invalid_waypoint",stamp);
        if(!i)b.first=p;
        previous=p;
      }
      b.path=true;
      update(stamp,node.now().nanoseconds());
    });
    turns=node.create_subscription<Request>(ns+"planning/preview",4,[this,&node](const Request& m) {
      const auto stamp=rclcpp::Time(m.header.stamp).nanoseconds();
      have_command=true;
      Packet probe;
      auto& b=joining()?pending[stamp]:probe;
      const auto& u=m.twist;
      if(m.header.frame_id!="base_link" || b.command ||
         !(u.linear.x==.08 && u.linear.y==0 && u.linear.z==0 &&
           u.angular.x==0 && u.angular.y==0 && std::abs(u.angular.z)<=.15))reject("preview_command",stamp);
      b.command=true;
      b.w=u.angular.z;
      update(stamp,node.now().nanoseconds());
    });
  }
  double command(double previous) const {
    return std::round(1000.*std::clamp(demand,previous-.06,previous+.06))*.001;
  }
};
