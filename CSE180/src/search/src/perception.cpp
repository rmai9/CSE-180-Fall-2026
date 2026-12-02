// Stage 5: the detector's boxes -> person positions in the map frame.
//
//   1. take the depth at the box centre: median of a 16 x 8 px patch, dropping
//      non-finite and non-positive pixels, as in the stage-2 depth cross-check
//      (README.md, section D.1);
//   2. back-project that pixel with the CameraInfo intrinsics into the optical
//      frame;
//   3. transform it into `map` with a lookup at the image stamp, after spinning
//      the node so the transform for that stamp is in the buffer.
//
// Step 3 uses the camera's own transform at the frame's stamp, so the estimate
// does not inherit the age of the robot's last known pose.

#include "perception.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

namespace perception
{
namespace
{

const char * DEPTH_TOPIC = "/rgbd_camera/depth_image";
const char * INFO_TOPIC = "/rgbd_camera/camera_info";
const char * DETECTIONS_TOPIC = "/detector/detections";

const std::string MAP_FRAME = "map";

// Long enough for the detector (2 Hz) to publish a new array and for the first
// depth frames at its stamp to arrive; short enough to stay inside a viewpoint.
const double SETTLE_SECONDS = 1.0;

// A detection and its depth frame come from the same camera instant, so they
// match exactly; anything further apart than this is a mismatch, not a frame.
const double STAMP_TOLERANCE = 0.06;   // s

const double ACCURACY_TARGET = 0.5;    // m, the project's target for the estimate

const std::size_t DEPTH_BUFFER = 20;   // ~2 s of depth at 10 Hz
const std::size_t PATCH_HALF_WIDTH = 8;
const std::size_t PATCH_HALF_HEIGHT = 4;

// Ground truth for the two people in the warehouse world, used only to score the
// estimate that this stage prints. Nothing below feeds it back into the result.
struct KnownPerson
{
  double x;
  double y;
  const char * name;
};

const KnownPerson KNOWN_PEOPLE[] = {
  {1.00, -1.00, "person 1"},
  {-12.00, 15.00, "person 2"},
};

const std::size_t KNOWN_PEOPLE_COUNT = sizeof(KNOWN_PEOPLE) / sizeof(KNOWN_PEOPLE[0]);

struct DepthFrame
{
  builtin_interfaces::msg::Time stamp;
  std::string frame_id;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::vector<float> data;
};

// Newest detection array. Kept with its receipt time so an old array can be
// reported as old instead of silently used.
struct DetectionFrame
{
  bool valid = false;
  builtin_interfaces::msg::Time stamp;
  std::string frame_id;
  vision_msgs::msg::Detection2DArray::SharedPtr array;
  std::chrono::steady_clock::time_point received;
};

std::deque<DepthFrame> depth_frames;
DetectionFrame latest_detections;
sensor_msgs::msg::CameraInfo::SharedPtr camera_info;
std::size_t arrays_received = 0;
bool bad_depth_warned = false;

// The node holds only weak references to a subscription, so its lifetime is the
// lifetime of the SharedPtr that create_subscription() returns. Dropping that
// return value unsubscribes at once; keeping them here is what makes the
// subscriptions live as long as the process.
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription;
rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription;
rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_subscription;

double seconds_of(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

double seconds_between(
  const builtin_interfaces::msg::Time & later, const builtin_interfaces::msg::Time & earlier)
{
  return seconds_of(later) - seconds_of(earlier);
}

tf2::TimePoint tf_time_of(const builtin_interfaces::msg::Time & stamp)
{
  return tf2::TimePoint(std::chrono::nanoseconds(
    static_cast<std::int64_t>(stamp.sec) * 1000000000LL + static_cast<std::int64_t>(stamp.nanosec)));
}

void on_depth(const rclcpp::Node::SharedPtr & node, const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (msg->encoding != "32FC1" || msg->step != msg->width * sizeof(float)) {
    if (!bad_depth_warned) {
      RCLCPP_WARN(
        node->get_logger(),
        "Ignoring depth frames: expected 32FC1 with step == width*4, got %s step=%u.",
        msg->encoding.c_str(), msg->step);
      bad_depth_warned = true;
    }
    return;
  }

  const std::size_t pixels = static_cast<std::size_t>(msg->width) * msg->height;
  if (msg->data.size() < pixels * sizeof(float)) {
    return;
  }

  DepthFrame frame;
  frame.stamp = msg->header.stamp;
  frame.frame_id = msg->header.frame_id;
  frame.width = msg->width;
  frame.height = msg->height;
  frame.data.resize(pixels);
  std::memcpy(frame.data.data(), msg->data.data(), pixels * sizeof(float));

  depth_frames.push_back(std::move(frame));
  while (depth_frames.size() > DEPTH_BUFFER) {
    depth_frames.pop_front();
  }
}

void on_detections(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
  latest_detections.valid = true;
  latest_detections.stamp = msg->header.stamp;
  latest_detections.frame_id = msg->header.frame_id;
  latest_detections.array = msg;
  latest_detections.received = std::chrono::steady_clock::now();
  ++arrays_received;
}

void on_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  camera_info = msg;
}

// Nearest depth frame to `stamp` within STAMP_TOLERANCE, or nullptr.
const DepthFrame * depth_for(
  const builtin_interfaces::msg::Time & stamp, double & matched_dt)
{
  const DepthFrame * best = nullptr;
  double best_dt = STAMP_TOLERANCE;

  for (const DepthFrame & frame : depth_frames) {
    const double dt = std::abs(seconds_between(frame.stamp, stamp));
    if (dt <= best_dt) {
      best_dt = dt;
      best = &frame;
    }
  }

  matched_dt = best_dt;
  return best;
}

// Median depth over a patch centred on (u, v), ignoring non-finite and
// non-positive pixels.
bool depth_at(const DepthFrame & frame, double u, double v, float & depth)
{
  const long cx = std::lround(u);
  const long cy = std::lround(v);

  std::vector<float> values;
  values.reserve(PATCH_HALF_WIDTH * 2 * PATCH_HALF_HEIGHT * 2);

  for (long y = cy - static_cast<long>(PATCH_HALF_HEIGHT);
    y < cy + static_cast<long>(PATCH_HALF_HEIGHT); ++y)
  {
    for (long x = cx - static_cast<long>(PATCH_HALF_WIDTH);
      x < cx + static_cast<long>(PATCH_HALF_WIDTH); ++x)
    {
      if (x < 0 || y < 0 ||
        x >= static_cast<long>(frame.width) || y >= static_cast<long>(frame.height))
      {
        continue;
      }
      const float d = frame.data[static_cast<std::size_t>(y) * frame.width + x];
      if (std::isfinite(d) && d > 0.0f) {
        values.push_back(d);
      }
    }
  }

  if (values.empty()) {
    return false;
  }

  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  depth = values[values.size() / 2];
  return true;
}

struct Estimate
{
  double map_x = 0.0;
  double map_y = 0.0;
  double score = 0.0;
  double depth = 0.0;
  double u = 0.0;
  double v = 0.0;
};

}  // namespace

void attach(const rclcpp::Node::SharedPtr & node)
{
  // Depth: best effort, so a slow consumer never back-pressures the camera
  // (measured in the detector package, README.md in src/detector).
  const auto depth_qos = rclcpp::SensorDataQoS();

  depth_subscription = node->create_subscription<sensor_msgs::msg::Image>(
    DEPTH_TOPIC, depth_qos,
    [node](const sensor_msgs::msg::Image::SharedPtr msg) {on_depth(node, msg);});

  info_subscription = node->create_subscription<sensor_msgs::msg::CameraInfo>(
    INFO_TOPIC, rclcpp::QoS(1),
    [](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {on_camera_info(msg);});

  detections_subscription = node->create_subscription<vision_msgs::msg::Detection2DArray>(
    DETECTIONS_TOPIC, rclcpp::QoS(5),
    [](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {on_detections(msg);});

  RCLCPP_INFO(
    node->get_logger(), "Perception attached: %s (best effort), %s, %s.",
    DEPTH_TOPIC, INFO_TOPIC, DETECTIONS_TOPIC);
}

void detach()
{
  depth_subscription.reset();
  info_subscription.reset();
  detections_subscription.reset();
  depth_frames.clear();
  latest_detections = DetectionFrame();
  camera_info.reset();
}

void report(
  const rclcpp::Node::SharedPtr & node,
  const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
  const std::string & moment)
{
  // Give the detector (2 Hz) a chance to publish, and the depth buffer and TF to
  // fill at that stamp.
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(static_cast<long>(SETTLE_SECONDS * 1000.0));
  const std::size_t arrays_before = arrays_received;

  while (rclcpp::ok() && arrays_received == arrays_before) {
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    rclcpp::spin_some(node);
  }

  if (!latest_detections.valid) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Observation at %s: no %s message received. Is the detector running? "
      "`PYTHONPATH=/.venv/lib/python3.12/site-packages:$PYTHONPATH ros2 run detector "
      "detector`",
      moment.c_str(), DETECTIONS_TOPIC);
    return;
  }

  const double age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - latest_detections.received).count();

  if (age > 2.0) {
    RCLCPP_WARN(
      node->get_logger(),
      "Observation at %s: the newest detection array is %.1f s old; the detector may "
      "have stopped.", moment.c_str(), age);
  }

  const vision_msgs::msg::Detection2DArray & array = *latest_detections.array;
  const builtin_interfaces::msg::Time stamp = latest_detections.stamp;

  RCLCPP_INFO(
    node->get_logger(),
    "Observation at %s: %zu detection(s) in the newest array (stamp %d.%09d, frame %s, "
    "%.2f s old)",
    moment.c_str(), array.detections.size(),
    stamp.sec, stamp.nanosec, latest_detections.frame_id.c_str(), age);

  if (array.detections.empty()) {
    RCLCPP_INFO(
      node->get_logger(),
      "Observation at %s: the detector saw nobody in that frame.", moment.c_str());
    return;
  }

  if (!camera_info) {
    RCLCPP_ERROR(
      node->get_logger(), "Observation at %s: no CameraInfo yet, cannot back-project.",
      moment.c_str());
    return;
  }

  const double fx = camera_info->k[0];
  const double fy = camera_info->k[4];
  const double cx = camera_info->k[2];
  const double cy = camera_info->k[5];

  if (fx <= 0.0 || fy <= 0.0) {
    RCLCPP_ERROR(
      node->get_logger(), "Observation at %s: CameraInfo has no usable intrinsics (fx=%.2f "
      "fy=%.2f).", moment.c_str(), fx, fy);
    return;
  }

  double matched_dt = 0.0;
  const DepthFrame * depth = depth_for(stamp, matched_dt);
  if (depth == nullptr) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Observation at %s: no depth image within %.0f ms of stamp %d.%09d (%zu buffered).",
      moment.c_str(), STAMP_TOLERANCE * 1000.0, stamp.sec, stamp.nanosec,
      depth_frames.size());
    return;
  }

  if (depth->frame_id != latest_detections.frame_id) {
    RCLCPP_WARN(
      node->get_logger(),
      "Observation at %s: depth frame is %s but the detections are in %s.",
      moment.c_str(), depth->frame_id.c_str(), latest_detections.frame_id.c_str());
  }

  geometry_msgs::msg::TransformStamped map_from_optical;
  try {
    // No timeout argument. This thread is the one that fills the buffer (the TF
    // listener lives on this node and report() spins it), so a blocking lookup
    // could never make progress and tf2_ros logs an ERROR for asking anyway. The
    // settle window above is what gives the transform time to arrive.
    map_from_optical = tf_buffer->lookupTransform(
      MAP_FRAME, depth->frame_id, tf_time_of(stamp));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Observation at %s: %s <- %s at stamp %d.%09d failed: %s",
      moment.c_str(), MAP_FRAME.c_str(), depth->frame_id.c_str(),
      stamp.sec, stamp.nanosec, ex.what());
    return;
  }

  std::vector<Estimate> estimates;
  estimates.reserve(array.detections.size());

  for (std::size_t i = 0; i < array.detections.size(); ++i) {
    const vision_msgs::msg::Detection2D & detection = array.detections[i];
    const double u = detection.bbox.center.position.x;
    const double v = detection.bbox.center.position.y;

    float z = 0.0f;
    if (!depth_at(*depth, u, v, z)) {
      RCLCPP_WARN(
        node->get_logger(),
        "Observation at %s: detection %zu at (%.1f, %.1f) has no valid depth in its patch; "
        "skipped.", moment.c_str(), i, u, v);
      continue;
    }

    // Optical frame: +x right, +y down, +z along the view direction.
    geometry_msgs::msg::PointStamped optical;
    optical.header.frame_id = depth->frame_id;
    optical.header.stamp = stamp;
    optical.point.x = (u - cx) * static_cast<double>(z) / fx;
    optical.point.y = (v - cy) * static_cast<double>(z) / fy;
    optical.point.z = z;

    geometry_msgs::msg::PointStamped map_point;
    tf2::doTransform(optical, map_point, map_from_optical);

    Estimate estimate;
    estimate.map_x = map_point.point.x;
    estimate.map_y = map_point.point.y;
    estimate.score = detection.results.empty() ? 0.0 : detection.results[0].hypothesis.score;
    estimate.depth = z;
    estimate.u = u;
    estimate.v = v;
    estimates.push_back(estimate);

    RCLCPP_INFO(
      node->get_logger(),
      "  box (%.1f, %.1f) score %.3f, depth %.2f m -> map (%.2f, %.2f)",
      u, v, estimate.score, estimate.depth, estimate.map_x, estimate.map_y);
  }

  if (estimates.empty()) {
    RCLCPP_WARN(
      node->get_logger(),
      "Observation at %s: %zu detection(s) but none could be localised (depth matched to "
      "within %.0f ms).", moment.c_str(), array.detections.size(), matched_dt * 1000.0);
    return;
  }

  // The strongest detection is compared with the nearest known person; this is
  // the stage-5 check, not something the node acts on.
  const Estimate & best = *std::max_element(
    estimates.begin(), estimates.end(),
    [](const Estimate & a, const Estimate & b) {return a.score < b.score;});

  const KnownPerson * nearest = &KNOWN_PEOPLE[0];
  double nearest_distance = std::hypot(best.map_x - nearest->x, best.map_y - nearest->y);
  for (std::size_t i = 1; i < KNOWN_PEOPLE_COUNT; ++i) {
    const double distance = std::hypot(
      best.map_x - KNOWN_PEOPLE[i].x, best.map_y - KNOWN_PEOPLE[i].y);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      nearest = &KNOWN_PEOPLE[i];
    }
  }

  RCLCPP_INFO(
    node->get_logger(),
    "Observation at %s: best estimate map (%.2f, %.2f), %.2f m from known %s (%.2f, %.2f) "
    "-- %s the %.1f m target.",
    moment.c_str(), best.map_x, best.map_y, nearest_distance, nearest->name,
    nearest->x, nearest->y,
    (nearest_distance <= ACCURACY_TARGET) ? "within" : "OUTSIDE", ACCURACY_TARGET);
}

}  // namespace perception
