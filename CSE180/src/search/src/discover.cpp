// discover: person detector node for the warehouse search (CSE180 final project).
//
// Runs a YOLOv8n model (exported to ONNX, models/yolov8n_480.onnx) through ONNX
// Runtime on the RGB camera image and keeps only COCO class 0, "person".
// OpenCV 4.6's dnn module cannot run the YOLOv8 head, so it is used here only
// for resizing, the input blob and non-maximum suppression
// (docs/discover_plan.md, step 1).
//
// Live mode (default):
//   ros2 run search discover --ros-args -p use_sim_time:=true
// subscribes to the camera image (image_topic), runs the detector on at most
// max_rate_hz frames per second of image time, and publishes every processed
// frame on /detections as a vision_msgs/Detection2DArray whose header is the
// image's header, copied exactly. A frame with nobody in it gives an empty
// array, so "nobody seen" can be told apart from "detector not running".
//
// Offline test mode, used for the smoke test and the ultralytics parity check:
//   ros2 run search discover --ros-args -p test_image:=/tmp/cap/p1_d35_rgb.png
//
// Debug output: with publish_debug_image (default true), every processed frame
// is also published on /detections/image (rgb8) with the boxes and scores drawn
// on it, but only while something subscribes (RViz Image display,
// rqt_image_view), so it costs nothing otherwise.

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

namespace discover
{

// ---------------------------------------------------------------------------
// Inference (no ROS types): shared by offline test mode and the live callback.
// ---------------------------------------------------------------------------

// YOLOv8 COCO output layout: rows 0-3 are the box (cx, cy, w, h) in input
// pixels, rows 4..83 are the 80 class scores. Person is class 0, i.e. row 4.
constexpr int kBoxRows = 4;
constexpr int kNumClasses = 80;
constexpr int kOutputRows = kBoxRows + kNumClasses;
constexpr int kPersonRow = kBoxRows + 0;

// Live mode processes a frame once this fraction of 1/max_rate_hz has passed
// since the last processed frame (see on_image()).
constexpr double kRateTolerance = 0.9;

// Letterbox padding value used by ultralytics, so the input matches training.
constexpr double kPadValue = 114.0;

// One person detection, in pixels of the original image.
struct Det
{
  cv::Rect2f box;
  float score;
};

// A loaded model plus what is needed to run it.
struct Model
{
  Ort::Session session{nullptr};
  std::string input_name;
  std::string output_name;
  int input_size = 0;      // square input side (480 for yolov8n_480.onnx)
  int num_candidates = 0;  // N in the [1, 84, N] output (4725 for a 480 input)
};

// One ONNX Runtime environment for the whole process; sessions must not
// outlive it. ERROR level hides the harmless "GPU device discovery failed"
// warning the container prints, since it has no GPU.
Ort::Env & ort_env()
{
  static Ort::Env env(ORT_LOGGING_LEVEL_ERROR, "discover");
  return env;
}

// Load the ONNX model and check that it has the shape detect() expects:
// one input [1, 3, S, S] and one output [1, 84, N]. Throws std::runtime_error
// with a readable message otherwise.
Model load_model(const std::string & path, int num_threads)
{
  if (!std::ifstream(path).good()) {
    throw std::runtime_error("model file not found or not readable: " + path);
  }

  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(std::max(1, num_threads));
  options.SetInterOpNumThreads(1);
  options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

  Model model;
  model.session = Ort::Session(ort_env(), path.c_str(), options);

  if (model.session.GetInputCount() != 1 || model.session.GetOutputCount() != 1) {
    throw std::runtime_error("expected a model with 1 input and 1 output: " + path);
  }

  Ort::AllocatorWithDefaultOptions allocator;
  model.input_name = model.session.GetInputNameAllocated(0, allocator).get();
  model.output_name = model.session.GetOutputNameAllocated(0, allocator).get();

  const auto in = model.session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  if (in.size() != 4 || in[0] != 1 || in[1] != 3 || in[2] <= 0 || in[2] != in[3]) {
    throw std::runtime_error(
            "expected a static input of shape [1, 3, S, S] (export with dynamic=False): " + path);
  }
  model.input_size = static_cast<int>(in[2]);

  const auto out = model.session.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  if (out.size() != 3 || out[0] != 1 || out[1] != kOutputRows || out[2] <= 0) {
    throw std::runtime_error(
            "expected an output of shape [1, 84, N] (a YOLOv8 COCO detection model): " + path);
  }
  model.num_candidates = static_cast<int>(out[2]);

  return model;
}

// Detect people in an 8-bit, 3-channel RGB image of any size.
// Returns boxes in the image's own pixels, sorted by score (highest first),
// with score > conf_threshold and overlapping boxes removed (NMS at nms_iou).
std::vector<Det> detect(
  Model & model, const cv::Mat & rgb, float conf_threshold, float nms_iou)
{
  if (rgb.empty() || rgb.type() != CV_8UC3) {
    throw std::invalid_argument("detect() needs a non-empty 8-bit 3-channel RGB image");
  }
  const int size = model.input_size;

  // 1. Letterbox: scale to fit size x size keeping the aspect ratio, then pad
  //    evenly with grey. A 320x240 image becomes 480x360 plus 60 px top/bottom.
  const float scale = std::min(
    static_cast<float>(size) / rgb.cols, static_cast<float>(size) / rgb.rows);
  const int resized_w = static_cast<int>(std::round(rgb.cols * scale));
  const int resized_h = static_cast<int>(std::round(rgb.rows * scale));
  const int pad_x = (size - resized_w) / 2;
  const int pad_y = (size - resized_h) / 2;

  cv::Mat resized;
  cv::resize(rgb, resized, cv::Size(resized_w, resized_h), 0, 0, cv::INTER_LINEAR);
  cv::Mat letterboxed;
  cv::copyMakeBorder(
    resized, letterboxed, pad_y, size - resized_h - pad_y, pad_x, size - resized_w - pad_x,
    cv::BORDER_CONSTANT, cv::Scalar::all(kPadValue));

  // 2. Blob: NCHW float in [0, 1]. The weights expect RGB and the image is
  //    already RGB, so no channel swap.
  cv::Mat blob = cv::dnn::blobFromImage(
    letterboxed, 1.0 / 255.0, cv::Size(), cv::Scalar(), /*swapRB=*/false, /*crop=*/false);

  // 3. Run. The tensor wraps the blob's memory (no copy).
  const std::vector<int64_t> input_shape{1, 3, size, size};
  const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ort::Value input = Ort::Value::CreateTensor<float>(
    memory, blob.ptr<float>(), blob.total(), input_shape.data(), input_shape.size());

  const char * input_names[] = {model.input_name.c_str()};
  const char * output_names[] = {model.output_name.c_str()};
  std::vector<Ort::Value> outputs = model.session.Run(
    Ort::RunOptions{nullptr}, input_names, &input, 1, output_names, 1);

  // 4. Decode. Output is [1, 84, N] row-major: value r of candidate i is
  //    data[r * N + i]. Map each person box back to the original image.
  const float * data = outputs.front().GetTensorData<float>();
  const int n = model.num_candidates;

  std::vector<cv::Rect2d> boxes;
  std::vector<float> scores;
  for (int i = 0; i < n; ++i) {
    const float score = data[kPersonRow * n + i];
    if (score <= conf_threshold) {
      continue;
    }
    const float cx = data[0 * n + i];
    const float cy = data[1 * n + i];
    const float w = data[2 * n + i];
    const float h = data[3 * n + i];

    const float x0 = std::clamp((cx - w / 2 - pad_x) / scale, 0.0f, static_cast<float>(rgb.cols));
    const float y0 = std::clamp((cy - h / 2 - pad_y) / scale, 0.0f, static_cast<float>(rgb.rows));
    const float x1 = std::clamp((cx + w / 2 - pad_x) / scale, 0.0f, static_cast<float>(rgb.cols));
    const float y1 = std::clamp((cy + h / 2 - pad_y) / scale, 0.0f, static_cast<float>(rgb.rows));
    if (x1 <= x0 || y1 <= y0) {
      continue;
    }
    boxes.emplace_back(x0, y0, x1 - x0, y1 - y0);
    scores.push_back(score);
  }

  // 5. NMS: the same person often yields several overlapping candidates.
  //    NMSBoxes returns the kept indices sorted by score, highest first.
  std::vector<int> keep;
  cv::dnn::NMSBoxes(boxes, scores, conf_threshold, nms_iou, keep);

  std::vector<Det> dets;
  dets.reserve(keep.size());
  for (const int k : keep) {
    dets.push_back(Det{cv::Rect2f(boxes[k]), scores[k]});
  }
  return dets;
}

// ---------------------------------------------------------------------------
// The ROS node.
// ---------------------------------------------------------------------------

class DiscoverNode : public rclcpp::Node
{
public:
  // Declares and checks the parameters and loads the model. Throws
  // std::exception with a readable message if either fails, so main() can
  // report it and exit instead of running without a detector.
  DiscoverNode()
  : rclcpp::Node("discover")
  {
    model_path_ = declare_parameter<std::string>("model_path", default_model_path());
    conf_threshold_ = declare_parameter<double>("conf_threshold", 0.5);
    nms_iou_ = declare_parameter<double>("nms_iou", 0.5);
    max_rate_hz_ = declare_parameter<double>("max_rate_hz", 3.0);
    num_threads_ = declare_parameter<int>("num_threads", 2);
    image_topic_ = declare_parameter<std::string>("image_topic", "/rgbd_camera/image");
    publish_debug_image_ = declare_parameter<bool>("publish_debug_image", true);
    test_image_ = declare_parameter<std::string>("test_image", "");

    if (!(conf_threshold_ > 0.0 && conf_threshold_ < 1.0)) {
      throw std::invalid_argument("conf_threshold must be in (0, 1)");
    }
    if (!(nms_iou_ > 0.0 && nms_iou_ <= 1.0)) {
      throw std::invalid_argument("nms_iou must be in (0, 1]");
    }
    if (!(max_rate_hz_ > 0.0)) {
      throw std::invalid_argument("max_rate_hz must be > 0");
    }
    if (num_threads_ < 1) {
      throw std::invalid_argument("num_threads must be >= 1");
    }

    model_ = load_model(model_path_, num_threads_);
    RCLCPP_INFO(
      get_logger(),
      "model %s loaded (ONNX Runtime %s, %d thread(s)): input [1, 3, %d, %d], output [1, %d, %d]; "
      "conf_threshold %.2f, nms_iou %.2f",
      model_path_.c_str(), Ort::GetVersionString().c_str(), num_threads_, model_.input_size,
      model_.input_size, kOutputRows, model_.num_candidates, conf_threshold_, nms_iou_);
  }

  bool offline_mode() const {return !test_image_.empty();}

  // Offline test mode: run the detector once on test_image and log the boxes.
  // Returns false if the image cannot be read.
  bool run_test_image()
  {
    const cv::Mat bgr = cv::imread(test_image_, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      RCLCPP_ERROR(get_logger(), "cannot read test_image %s", test_image_.c_str());
      return false;
    }
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);  // imread gives BGR; the model and camera use RGB

    detect(model_, rgb, conf_threshold_, nms_iou_);  // warm-up: the first run is slower
    const auto start = std::chrono::steady_clock::now();
    const std::vector<Det> dets = detect(model_, rgb, conf_threshold_, nms_iou_);
    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

    RCLCPP_INFO(
      get_logger(), "test_image %s (%dx%d): %zu person(s) above %.2f, %.1f ms",
      test_image_.c_str(), rgb.cols, rgb.rows, dets.size(), conf_threshold_, ms);
    for (const Det & d : dets) {
      RCLCPP_INFO(
        get_logger(), "  person %.3f  box x=%.0f y=%.0f w=%.0f h=%.0f", d.score, d.box.x, d.box.y,
        d.box.width, d.box.height);
    }
    return true;
  }

  // Live mode: subscribe to the camera and publish detections.
  void start_live()
  {
    detections_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>("detections", 10);
    if (publish_debug_image_) {
      debug_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "detections/image", rclcpp::SensorDataQoS());
    }

    // Best effort, depth 1: compatible with the RELIABLE camera publisher, and
    // frames that arrive during an inference are dropped instead of queued, so
    // the next processed frame is always the newest.
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(msg);});

    // Wall-clock timer: the summary should appear even if /clock stops.
    summary_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {log_summary();});

    RCLCPP_INFO(
      get_logger(), "live: %s -> %s, at most %.1f Hz of image time; debug image %s",
      image_sub_->get_topic_name(), detections_pub_->get_topic_name(), max_rate_hz_,
      debug_image_pub_ ? debug_image_pub_->get_topic_name() : "off");
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    ++frames_received_;

    // Rate limit on the image stamp (sim time), not the wall clock, so the
    // rate is the same however fast the simulation runs. A stamp earlier than
    // the last one means the simulation was reset: start over. The 10 %
    // tolerance lets a frame exactly one period later through despite
    // rounding and millisecond stamp jitter; without it, 2 Hz on a 10 Hz
    // camera became 1.67 Hz (every 6th frame instead of every 5th).
    const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
    if (have_last_stamp_ && stamp >= last_stamp_ &&
      (stamp - last_stamp_).seconds() < kRateTolerance / max_rate_hz_)
    {
      return;
    }

    cv_bridge::CvImageConstPtr image;
    try {
      image = cv_bridge::toCvShare(msg, "rgb8");  // no copy when the source is rgb8
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "cannot convert %s image: %s", msg->encoding.c_str(),
        e.what());
      return;
    }
    last_stamp_ = stamp;
    have_last_stamp_ = true;

    std::vector<Det> dets;
    const auto start = std::chrono::steady_clock::now();
    try {
      dets = detect(model_, image->image, conf_threshold_, nms_iou_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "detection failed: %s", e.what());
      return;
    }
    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

    vision_msgs::msg::Detection2DArray out;
    out.header = msg->header;  // exact copy: the search node pairs it with depth and TF by stamp
    out.detections.reserve(dets.size());
    for (const Det & d : dets) {
      vision_msgs::msg::Detection2D det;
      det.header = msg->header;
      det.bbox.center.position.x = d.box.x + d.box.width / 2.0;
      det.bbox.center.position.y = d.box.y + d.box.height / 2.0;
      det.bbox.center.theta = 0.0;
      det.bbox.size_x = d.box.width;
      det.bbox.size_y = d.box.height;
      vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
      hypothesis.hypothesis.class_id = "person";
      hypothesis.hypothesis.score = d.score;
      det.results.push_back(hypothesis);
      out.detections.push_back(det);
    }
    detections_pub_->publish(out);

    if (debug_image_pub_ && debug_image_pub_->get_subscription_count() > 0) {
      publish_debug_image(msg->header, image->image, dets);
    }

    ++frames_processed_;
    detections_total_ += dets.size();
    total_ms_ += ms;
    RCLCPP_DEBUG(
      get_logger(), "frame %d.%09u: %zu person(s), %.1f ms", msg->header.stamp.sec,
      msg->header.stamp.nanosec, dets.size(), ms);
  }

  // Draw the boxes and scores on a copy of the frame (the converted image is
  // shared with the incoming message, so it must not be drawn on) and publish
  // it with the same header as the detections.
  void publish_debug_image(
    const std_msgs::msg::Header & header, const cv::Mat & rgb, const std::vector<Det> & dets)
  {
    cv::Mat canvas = rgb.clone();
    const cv::Scalar green(0, 255, 0);  // RGB order, like the image
    for (const Det & d : dets) {
      cv::rectangle(canvas, cv::Rect(d.box), green, 1);
      const std::string label = cv::format("person %.2f", d.score);
      int baseline = 0;
      const cv::Size text = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.35, 1, &baseline);
      // Label above the box, or inside it when the box touches the top edge.
      const int y = d.box.y >= text.height + 4 ? static_cast<int>(d.box.y) - 3 :
        static_cast<int>(d.box.y) + text.height + 2;
      const cv::Point origin(static_cast<int>(d.box.x), y);
      cv::rectangle(
        canvas, origin + cv::Point(0, baseline), origin + cv::Point(text.width, -text.height),
        green, cv::FILLED);
      cv::putText(canvas, label, origin, cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 0, 0), 1);
    }
    debug_image_pub_->publish(*cv_bridge::CvImage(header, "rgb8", canvas).toImageMsg());
  }

  // Once every 10 s: what happened since the last summary.
  void log_summary()
  {
    const uint64_t received = frames_received_ - summary_received_;
    const uint64_t processed = frames_processed_ - summary_processed_;
    const uint64_t found = detections_total_ - summary_detections_;
    const double ms = total_ms_ - summary_ms_;
    if (received == 0) {
      RCLCPP_WARN(get_logger(), "no images on %s in the last 10 s", image_sub_->get_topic_name());
    } else {
      RCLCPP_INFO(
        get_logger(), "last 10 s: %lu image(s) received, %lu processed (mean %.1f ms), %lu person "
        "detection(s)", static_cast<unsigned long>(received),
        static_cast<unsigned long>(processed), processed ? ms / processed : 0.0,
        static_cast<unsigned long>(found));
    }
    summary_received_ = frames_received_;
    summary_processed_ = frames_processed_;
    summary_detections_ = detections_total_;
    summary_ms_ = total_ms_;
  }

  static std::string default_model_path()
  {
    return ament_index_cpp::get_package_share_directory("search") + "/models/yolov8n_480.onnx";
  }

  Model model_;

  // Parameters (see docs/discover_plan.md, step 7, for what each one does).
  std::string model_path_;
  double conf_threshold_ = 0.5;
  double nms_iou_ = 0.5;
  double max_rate_hz_ = 3.0;
  int num_threads_ = 2;
  std::string image_topic_;
  bool publish_debug_image_ = true;
  std::string test_image_;

  // Live mode.
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;  // null when off
  rclcpp::TimerBase::SharedPtr summary_timer_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  bool have_last_stamp_ = false;

  // Counters for the periodic summary: running totals, and their values at
  // the previous summary.
  uint64_t frames_received_ = 0;
  uint64_t frames_processed_ = 0;
  uint64_t detections_total_ = 0;
  double total_ms_ = 0.0;
  uint64_t summary_received_ = 0;
  uint64_t summary_processed_ = 0;
  uint64_t summary_detections_ = 0;
  double summary_ms_ = 0.0;
};

}  // namespace discover

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    auto node = std::make_shared<discover::DiscoverNode>();
    if (node->offline_mode()) {
      status = node->run_test_image() ? 0 : 1;
    } else {
      node->start_live();
      rclcpp::spin(node);
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("discover"), "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
