#include <deque>
#include <future>
#include <pathsentry/msg/obstacles.hpp>
#include <pathsentry/msg/perception.hpp>
#include <pathsentry/msg/stereo_pair.hpp>
#include <pathsentry/msg/visual.hpp>
#include <pathsentry/topics.hpp>

#include "ps/depth.hpp"
#include "ps/ros_util.hpp"

namespace ps {
using namespace pathsentry::msg;
class Vision : public rclcpp::Node {
  Vehicle vehicle;
  Stereo stereo;
  Odometry vo;
  Depth depth;
  struct Pending {
    CameraFrame source;
    cv::Mat disparity;
  };
  // Match H2 while VO is computing so KeepLast does not starve depth.
  rclcpp::CallbackGroup::SharedPtr h2_group;
  std::mutex lock;
  std::deque<Pending> depths;
  std::deque<Perception::ConstSharedPtr> perception_queue;
  uint64_t previous_frame = 0, last_ns = 0;
  int count = 0;
  bool was_observed = false;
  rclcpp::Publisher<Visual>::SharedPtr motion;
  rclcpp::Publisher<Obstacles>::SharedPtr obstacles;
  rclcpp::Subscription<StereoPair>::SharedPtr pairs;
  rclcpp::Subscription<Perception>::SharedPtr boxes;
  void join() {
    // Do not pair "latest" detections with unrelated stereo depth.
    for (auto i = depths.begin(); i != depths.end(); ++i) {
      for (auto j = perception_queue.begin(); j != perception_queue.end(); ++j) {
        const auto& detection = **j;
        if (detection.source != i->source) continue;
        std::vector<Box> box;
        for (auto& d : detection.detections) box.push_back({d.class_id, d.x1, d.y1, d.x2, d.y2});
        auto scene = depth.project(i->disparity, box);
        Obstacles out;
        out.header = i->source.header;
        out.header.frame_id = "base_link";
        out.source_frame = i->source.frame_number;
        out.is_mock = vehicle.mock;
        out.observed = scene.observed && scene.obstacles.size() <= 1024;
        out.ray_origin = point_msg(cv::Point3f(stereo.origin));
        for (auto p : scene.rays) out.rays.push_back(point_msg(p));
        for (auto p : scene.obstacles)
          if (out.points.size() < 1024) out.points.push_back(point_msg(p));
        for (auto& d : scene.detections) {
          out.class_ids.push_back(d.first);
          out.detections.push_back(point_msg(d.second));
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                             "obstacle age_ms=%.1f observed=%d supported=%d centre=%d "
                             "unranged=%d cells=%zu",
                             (now() - rclcpp::Time(out.header.stamp)).seconds() * 1000,
                             int(out.observed), scene.supported, scene.centre,
                             scene.unranged, scene.obstacles.size());
        obstacles->publish(out);
        if (was_observed && !out.observed)
          RCLCPP_WARN(get_logger(),
                      "depth_lost frame=%llu stamp_ns=%lld supported=%d centre=%d unranged=%d cells=%zu",
                      static_cast<unsigned long long>(out.source_frame),
                      static_cast<long long>(rclcpp::Time(out.header.stamp).nanoseconds()),
                      scene.supported, scene.centre, scene.unranged, scene.obstacles.size());
        was_observed = out.observed;
        depths.erase(i);
        perception_queue.erase(j);
        return;
      }
    }
  }
  void process(StereoPair::UniquePtr in) {
    const auto& src = in->source;
    auto a = src.hardware_timestamp, b = in->right_timestamp;
    if (!a || !b || a <= last_ns || (a > b ? a - b : b - a) > 1000000 ||
        in->left.size() != 640 * 544 || in->right.size() != 640 * 544) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "invalid stereo pair");
      return;
    }
    const auto start = now();
    cv::Mat l, r;
    stereo.rectify(cv::Mat(544, 640, CV_8U, &in->left[0]), cv::Mat(544, 640, CV_8U, &in->right[0]),
                   l, r);
    // Bounded fork/join. No queue of stale images can build up on the X5.
    // Start the four-stripe SGBM on the caller while VO initializes its worker.
    auto tracking = std::async(std::launch::async, [this, l, r, a] {
      return vo.update(l, r, a * 1e-9);
    });
    auto d = depth.compute(l, r, Depth::Sampling::Projection);
    auto obs = tracking.get();
    Visual msg;
    msg.skew_ns = a > b ? a - b : b - a;
    msg.source = src;
    msg.previous_frame = previous_frame;
    msg.tracking = obs.tracking;
    msg.inliers = obs.inliers;
    msg.matches = obs.matches;
    msg.median_vertical_px = obs.vertical;
    msg.reprojection_px = obs.reprojection;
    msg.delta = message(obs.tracking ? obs.step : Pose{});
    last_ns = a;
    previous_frame = src.frame_number;
    motion->publish(msg);
    if (count % 60 == 0)
      RCLCPP_INFO(get_logger(),
                  "pairs=%d skew_us=%.2f matches=%d vertical=%.3f inliers=%d tracking=%d "
                  "vo_ms=%.1f age_ms=%.1f",
                  count + 1, (a > b ? a - b : b - a) * 0.001, obs.matches, obs.vertical,
                  obs.inliers, obs.tracking, (now() - start).seconds() * 1e3,
                  (now() - rclcpp::Time(src.header.stamp)).seconds() * 1e3);
    ++count;
    std::lock_guard<std::mutex> guard(lock);
    depths.push_back({src, std::move(d)});
    if (depths.size() > 4) depths.pop_front();
    join();
  }

 public:
  Vision()
      : Node("stereo_vo"),
        vehicle(vehicle_profile(*this)),
        stereo(declare_parameter<std::string>("calibration", calibration("gs130w")), vehicle),
        vo(stereo),
        depth(stereo) {
    motion = create_publisher<Visual>("location/visual", latest());
    obstacles = create_publisher<Obstacles>("perception/obstacles", latest());
    h2_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = h2_group;
    boxes = create_subscription<Perception>(
        perception, rclcpp::QoS(8).best_effort(),
        [this](Perception::ConstSharedPtr p) {
          std::lock_guard<std::mutex> guard(lock);
          perception_queue.push_back(p);
          if (perception_queue.size() > 12) perception_queue.pop_front();
          join();
        },
        options);
    pairs = create_subscription<StereoPair>(
        "camera/stereo", latest(), [this](StereoPair::UniquePtr p) { process(std::move(p)); });
    RCLCPP_INFO(get_logger(), "stereo baseline %.6f m, geometry mock=%d", stereo.baseline,
                vehicle.mock);
  }
};
}  // namespace ps
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  cv::setNumThreads(4);
  try {
    auto node = std::make_shared<ps::Vision>();
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(node);
    exec.spin();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("vision"), "%s", e.what());
    return 1;
  }
  rclcpp::shutdown();
}
