#include <hb_mem_mgr.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <memory>
#include <opencv2/core.hpp>
#include <pathsentry/msg/perception.hpp>
#include <pathsentry/msg/stereo_pair.hpp>
#include <pathsentry/topics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <utility>

#include "raw_head_runner.hpp"
#include "vio_pipeline.hpp"

namespace ps {
using pathsentry::msg::CameraFrame;
using pathsentry::msg::Perception;
using pathsentry::msg::StereoPair;

// Destruction order matters: return the VSE buffer before closing its flow.
struct Buffer {
  std::shared_ptr<deploy::LeftVioPipeline> owner;
  deploy::VseFrame frame;
};

struct Sample {
  CameraFrame metadata;
  std::shared_ptr<const Buffer> buffer;
};
}  // namespace ps

// The local subscription receives a reference-counted hardware buffer. DDS
// observers see only frame metadata, never physical addresses or process FDs.
template <>
struct rclcpp::TypeAdapter<ps::Sample, ps::CameraFrame> {
  using is_specialized = std::true_type;
  using custom_type = ps::Sample;
  using ros_message_type = ps::CameraFrame;

  static void convert_to_ros_message(const ps::Sample &src, ps::CameraFrame &dst) {
    dst = src.metadata;
  }

  static void convert_to_custom(const ps::CameraFrame &src, ps::Sample &dst) {
    dst = {src, nullptr};
  }
};

namespace ps {
using FrameTopic = rclcpp::TypeAdapter<Sample, CameraFrame>;

class Camera : public rclcpp::Node {
 public:
  explicit Camera(const rclcpp::NodeOptions &options) : Node("left_camera", options) {
    const bool stereo = declare_parameter<bool>("stereo", false);
    const int host = declare_parameter<int>("host", stereo ? 2 : 0);
    if (host < 0 || host > 3) throw std::invalid_argument("invalid camera host");
    if (stereo) pairs_ = create_publisher<StereoPair>("camera/stereo", latest());
    vio_ = std::make_shared<deploy::LeftVioPipeline>(host, nullptr, bool(pairs_));
    if (!vio_->initialize()) throw std::runtime_error(vio_->lastError());
    for (int i = 0; i < 5; ++i) {
      deploy::VseFrame warmup;
      deploy::VseFrame left, right;
      if (pairs_)
        vio_->acquireStereo(200, warmup, left, right);
      else
        vio_->acquire(200, warmup);
    }
    output_ = create_publisher<FrameTopic>(camera, latest());
    timer_ = create_wall_timer(std::chrono::nanoseconds(1000000000 / 15),
                               [this] { capture(); });
    RCLCPP_INFO(get_logger(), "SC132GS host=%d, 15 Hz", host);
  }

 private:
  template <class Bytes>
  void rotate(const deploy::Frame& frame, Bytes& out) {
    const auto& b = frame.layout;
    if (!b.y_virt || b.width != 544 || b.height != 640 || b.stride < 544 ||
        hb_mem_invalidate_buf_with_vaddr(reinterpret_cast<uint64_t>(b.y_virt), b.y_bytes))
      throw std::runtime_error("invalid stereo VSE plane");
    out.resize(640 * 544);
    cv::rotate(cv::Mat(640, 544, CV_8U, b.y_virt, b.stride), cv::Mat(544, 640, CV_8U, &out[0]),
               cv::ROTATE_90_CLOCKWISE);
  }
  void capture() {
    auto buffer = std::make_shared<Buffer>();
    buffer->owner = vio_;
    deploy::VseFrame left, right;
    if (!(pairs_ ? vio_->acquireStereo(100, buffer->frame, left, right)
                 : vio_->acquire(100, buffer->frame))) {
      if (++errors_ >= 10) throw std::runtime_error(vio_->lastError());
      RCLCPP_WARN(get_logger(), "%s", vio_->lastError().c_str());
      return;
    }
    errors_ = 0;
    CameraFrame metadata;
    metadata.header.stamp = now();
    metadata.header.frame_id = "left_camera_optical_frame";
    metadata.frame_number = buffer->frame.frameId();
    metadata.hardware_timestamp = buffer->frame.hardwareTimestamp();
    if (pairs_) {
      // With VIN ts_src=0, image timestamps on this X5 are monotonic ns.
      // Subtract acquisition age from ROS time before matching wheel samples.
      auto steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::steady_clock::now().time_since_epoch())
                           .count();
      const auto age = steady_ns - static_cast<int64_t>(metadata.hardware_timestamp);
      if (age < 0 || age > 1000000000LL)
        throw std::runtime_error("unexpected VIN clock or backlog");
      metadata.header.stamp = now() - rclcpp::Duration::from_nanoseconds(age);
      auto m = std::make_unique<StereoPair>();
      m->source = metadata;
      m->right_timestamp = right.timestamp;
      m->right_frame = right.id;
      rotate(left, m->left);
      rotate(right, m->right);
      pairs_->publish(std::move(m));
    }
    output_->publish(Sample{metadata, std::move(buffer)});
  }

  rclcpp::Publisher<StereoPair>::SharedPtr pairs_;
  int errors_ = 0;
  std::shared_ptr<deploy::LeftVioPipeline> vio_;
  rclcpp::Publisher<FrameTopic>::SharedPtr output_;
  rclcpp::TimerBase::SharedPtr timer_;
};

class Inference : public rclcpp::Node {
 public:
  explicit Inference(const rclcpp::NodeOptions &options)
      : Node("h2_inference", options),
        runner_({declare_parameter<std::string>("model",
            ament_index_cpp::get_package_share_directory("pathsentry") +
            "/models/h2_raw_head.bin")}) {
    if (!runner_.initialize()) throw std::runtime_error(runner_.lastError());
    output_ = create_publisher<Perception>(perception, latest());
    input_ = create_subscription<FrameTopic>(camera, latest(),
        [this](const Sample &sample) { infer(sample); });
  }

 private:
  void infer(const Sample &sample) {
    if (!sample.buffer) return;  // External metadata cannot be used as an image.
    if (!runner_.inferFromVse(sample.buffer->frame, result_)) {
      throw std::runtime_error(runner_.lastError());
    }
    auto msg = std::make_unique<Perception>();
    msg->source = sample.metadata;
    msg->infer_ms = result_.infer_ms;
    msg->post_ms = result_.post_ms;
    msg->mask = result_.mask;
    msg->detections.reserve(result_.detections.size());
    for (const auto &box : result_.detections) {
      pathsentry::msg::Detection d;
      d.class_id = box.cls;
      d.score = box.score;
      d.x1 = box.x1;
      d.y1 = box.y1;
      d.x2 = box.x2;
      d.y2 = box.y2;
      msg->detections.push_back(d);
    }
    output_->publish(std::move(msg));
    if (++count_ == 1 || count_ % 150 == 0) {
      RCLCPP_INFO(get_logger(), "published=%zu frame=%lu det=%zu infer=%.2f post=%.2f ms",
                  count_, sample.metadata.frame_number, result_.detections.size(),
                  result_.infer_ms, result_.post_ms);
    }
  }

  size_t count_ = 0;
  deploy::RawHeadRunner runner_;
  deploy::Result result_;
  rclcpp::Publisher<Perception>::SharedPtr output_;
  rclcpp::Subscription<FrameTopic>::SharedPtr input_;
};
}  // namespace ps

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    cv::setNumThreads(1);
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    auto inference = std::make_shared<ps::Inference>(options);
    auto camera = std::make_shared<ps::Camera>(options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(camera);
    executor.add_node(inference);
    executor.spin();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("perception"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
