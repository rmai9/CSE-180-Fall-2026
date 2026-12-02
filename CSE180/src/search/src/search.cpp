// search -- final project: find the people in the warehouse map and report them.
//
// The robot drives a short list of map-frame viewpoints, turns once at each of
// them, and drives back to the pose it saved at startup. While it does, every
// person box from the discover node (/detections) is placed in the map using the
// depth image for distance, cross-checked against the lidar (docs/discover_plan.md,
// step 13), and nearby sightings are
// merged into person candidates. Markers arrive in a later stage.
//
// Shape: one node named "search" created in main(), plus the course Navigator
// created in main() and handed by reference to the free functions below. That is
// the same structure as gotogoal/patrol/scout -- explicit state, no node subclass.

#include <algorithm>
#include <atomic>
#include <cstring>
#include <deque>
#include <limits>
#include <vector>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include <tf2/exceptions.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <navigation/navigation.hpp>

// ---------------------------------------------------------------------------
// Search plan, in the map frame.
//
// Both viewpoints are the poses used to photograph the two people in the stage-2
// detector experiment, so they are known free space 3.5-4 m from a person, facing
// it. Map-derived viewpoints replace this list in stage 8.
// ---------------------------------------------------------------------------
struct MapWaypoint
{
  double x;
  double y;
  double yaw;
  const char * name;
};

const MapWaypoint WAYPOINTS[] = {
  {1.00, 2.50, -1.5708, "3.5 m north of person 1, facing -y"},
  {-12.83, 11.09, 1.3620, "4.0 m south of person 2, facing +y"},
};

const std::size_t WAYPOINT_COUNT = sizeof(WAYPOINTS) / sizeof(WAYPOINTS[0]);

const double SPIN_ANGLE = 1.57;      // rad, a quarter turn at each viewpoint
const double SPIN_TIMEOUT = 60.0;    // s of wall clock

// Goal deadline. Nav2's own progress checker already aborts a goal that stops
// making progress (0.5 m in 10 s in params/nav2_params_wh_tb4.yaml), so this
// deadline is a backstop for a result that never arrives, not the primary
// stuck detector -- it only has to be generous. Measured in this map, the path
// is up to three times the straight-line distance: 16.2 m straight needed ~48 m
// of driving, because the aisles force a detour around the shelf rows.
const double CRUISE_SPEED = 0.25;    // m/s, about half the planner's top speed
const double DETOUR_FACTOR = 3.0;    // path length / straight-line distance
const double GOAL_OVERHEAD = 30.0;   // s
const double MIN_GOAL_TIMEOUT = 120.0;
const double MAX_GOAL_TIMEOUT = 600.0;

const double NAV2_READY_TIMEOUT = 60.0;   // s
const double TF_POSE_TIMEOUT = 30.0;      // s

const std::string MAP_FRAME = "map";
const std::string ROBOT_FRAME = "base_link";

// Robot pose in the map frame, refreshed from TF. /amcl_pose is not a continuous
// stream (it is published on AMCL updates, not periodically), so TF is the only
// always-available source.
geometry_msgs::msg::Pose robot_pose;
bool robot_pose_valid = false;
bool tf_failing = false;

std::shared_ptr<tf2_ros::Buffer> tf_buffer;

// The one executor this node is spun by (see spin_node()).
std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;

// Service every queued message of this node: TF, scans, camera info, detections.
//
// Not rclcpp::spin_some(): it takes at most one message per subscription per
// call. /tf carries hundreds of messages a second and this node is serviced
// about ten times a second, so the TF buffer got a random sample of them and
// AMCL's map -> odom was rarely in it. Latest-time lookups mostly still worked,
// but stamped lookups failed (step 13: all 71 person boxes dropped), and the
// "robot is 16.38 m / 24.12 m from the pose" log lines after a goal were stale
// poses from the same cause. spin_all() drains the queues, bounded to 50 ms.
void spin_node()
{
  executor->spin_all(std::chrono::milliseconds(50));
}

// ---------------------------------------------------------------------------
// People: /detections box -> map position. Depth image as the distance source
// (as the assignment specifies), the lidar as a cross-check.
//
// Depth: median of the finite depths in the central 50 % x 30 % of the box, in
// the depth image with the same stamp (RGB and depth stamps are identical);
// back-projected with fx, fy, cx, cy; transformed to map at the image stamp.
//
// Lidar: take the scan closest in time to the image, express its points in the
// camera frame at the image stamp (TF time travel through the map frame, so
// robot motion between scan and image is accounted for), keep the points whose
// pixel column falls inside the box, and use the nearest cluster of them.
// rplidar_link is mounted turned +90 deg relative to base_link, so beam index
// zero is not straight ahead: always go through TF. The lidar plane is 0.19 m
// high (shins), 1 degree between beams.
//
// Why both (docs/discover_plan.md, step 13): in a live test against Gazebo
// truth they agreed within 0.2 m on whole people, but for a person cut off by
// the image edge 1.5 m away the depth inside the box came from the wall behind
// and put them 10 m off, while the lidar was 0.06 m off. So when the two
// disagree by more than CROSS_CHECK_TOLERANCE the lidar is used: a lidar return
// inside the box's columns is a direct range measurement, while the depth median
// can come from the background beside or behind a partly visible person. With
// only one of them available, that one is used.
// ---------------------------------------------------------------------------
const std::string DETECTIONS_TOPIC = "detections";
const std::string SCAN_TOPIC = "/scan";
const std::string CAMERA_INFO_TOPIC = "/rgbd_camera/camera_info";
const std::string DEPTH_TOPIC = "/rgbd_camera/depth_image";

const double SCAN_MATCH_TOLERANCE = 0.06;  // s between image and scan stamps (scan at 10 Hz)
const double PENDING_TIMEOUT = 1.0;        // s of wall clock to wait for TF / depth / a scan
const double DEPTH_BOX_WIDTH = 0.50;       // central fraction of the box used for depth
const double DEPTH_BOX_HEIGHT = 0.30;
const double CROSS_CHECK_TOLERANCE = 0.5;  // m between the depth and lidar map points
const double CLUSTER_DEPTH = 0.30;         // m behind the nearest return that still counts
const double MAX_PERSON_RANGE = 10.0;      // m; detection range measured up to 9.5 m (step 11)
// Implied height = box height * range / fy. Step 12: real people 1.27-1.83 m, chairs ~1.0 m.
const double MIN_PERSON_HEIGHT = 1.2;      // m, only checked when the box is not cut off
const double MAX_PERSON_HEIGHT = 2.2;      // m
const double MERGE_RADIUS = 0.6;           // m between sightings of the same person (M)
const int CONFIRM_SIGHTINGS = 2;           // sightings before a candidate counts as a person

struct Pending
{
  vision_msgs::msg::Detection2DArray::ConstSharedPtr msg;
  std::chrono::steady_clock::time_point received;
};

struct PersonCandidate
{
  double sum_x = 0.0;
  double sum_y = 0.0;
  int sightings = 0;
  float best_score = 0.0f;
  double x() const {return sum_x / sightings;}
  double y() const {return sum_y / sightings;}
};

struct ProjectionStats
{
  std::size_t boxes = 0;
  std::size_t agreed = 0;        // depth and lidar within tolerance: depth used
  std::size_t disagreed = 0;     // both present but apart: lidar used
  std::size_t depth_only = 0;    // no usable lidar return
  std::size_t lidar_only = 0;    // no finite depth in the box
  std::size_t no_range = 0;      // neither
  std::size_t bad_height = 0;    // implied height not a person's
  std::size_t no_tf = 0;         // depth image or transform not available in time
};

std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> scans;
std::deque<sensor_msgs::msg::Image::ConstSharedPtr> depth_images;
std::deque<Pending> pending_detections;
sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info;
std::vector<PersonCandidate> candidates;
ProjectionStats projection_stats;
std::string last_projection_tf_error;

// Quaternion to yaw. Same formula as the odometry callback in patrol.cpp, just
// moved into a free function.
double yaw_of(const geometry_msgs::msg::Quaternion & orientation)
{
  const double x = orientation.x;
  const double y = orientation.y;
  const double z = orientation.z;
  const double w = orientation.w;

  return std::atan2(
    2.0 * (w * z + x * y),
    1.0 - 2.0 * (y * y + z * z));
}

double planar_distance(const geometry_msgs::msg::Pose & pose, double x, double y)
{
  return std::hypot(pose.position.x - x, pose.position.y - y);
}

// Build a map-frame pose from x, y and yaw, the form Navigator::GoToPose wants.
geometry_msgs::msg::Pose::SharedPtr pose_at(double x, double y, double yaw)
{
  auto pose = std::make_shared<geometry_msgs::msg::Pose>();

  pose->position.x = x;
  pose->position.y = y;
  pose->position.z = 0.0;

  pose->orientation.z = std::sin(yaw / 2.0);
  pose->orientation.w = std::cos(yaw / 2.0);

  return pose;
}

double goal_timeout_for(double distance)
{
  const double needed = GOAL_OVERHEAD + DETOUR_FACTOR * std::abs(distance) / CRUISE_SPEED;

  return std::max(MIN_GOAL_TIMEOUT, std::min(needed, MAX_GOAL_TIMEOUT));
}

// One lookup of map <- base_link at the newest available time, with the
// warn-once-on-failure behaviour from scout.cpp (there the consequence was a stop
// command; here it is skipping the update of the last known pose).
//
// Spin this node first (spin_node()): the TF buffer is only filled while it is
// being spun, and a Navigator call spins its own node, not this one. wait_for_task() spins on
// every iteration, so a pose read straight after a task ends is current to about
// one poll (100 ms).
void refresh_robot_pose(const rclcpp::Node::SharedPtr & node)
{
  try {
    const geometry_msgs::msg::TransformStamped map_to_robot =
      tf_buffer->lookupTransform(MAP_FRAME, ROBOT_FRAME, tf2::TimePointZero);

    robot_pose.position.x = map_to_robot.transform.translation.x;
    robot_pose.position.y = map_to_robot.transform.translation.y;
    robot_pose.position.z = map_to_robot.transform.translation.z;
    robot_pose.orientation = map_to_robot.transform.rotation;
    robot_pose_valid = true;

    if (tf_failing) {
      RCLCPP_WARN(node->get_logger(), "TF lookups recovered.");
      tf_failing = false;
    }
  } catch (const tf2::TransformException & ex) {
    if (!tf_failing) {
      RCLCPP_WARN(
        node->get_logger(), "TF lookup %s <- %s failed: %s",
        MAP_FRAME.c_str(), ROBOT_FRAME.c_str(), ex.what());
      tf_failing = true;
    }
  }
}

void update_robot_pose(const rclcpp::Node::SharedPtr & node)
{
  spin_node();
  refresh_robot_pose(node);
}

tf2::Transform to_tf2(const geometry_msgs::msg::Transform & t)
{
  return tf2::Transform(
    tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
    tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return rclcpp::Time(stamp).seconds();
}

// Add one map-frame sighting to the nearest candidate within MERGE_RADIUS, or
// start a new candidate.
void add_sighting(const rclcpp::Node::SharedPtr & node, double x, double y, float score)
{
  PersonCandidate * nearest = nullptr;
  double nearest_distance = MERGE_RADIUS;

  for (PersonCandidate & candidate : candidates) {
    const double d = std::hypot(candidate.x() - x, candidate.y() - y);
    if (d <= nearest_distance) {
      nearest = &candidate;
      nearest_distance = d;
    }
  }

  if (nearest == nullptr) {
    candidates.emplace_back();
    nearest = &candidates.back();
  }

  nearest->sum_x += x;
  nearest->sum_y += y;
  nearest->sightings += 1;
  nearest->best_score = std::max(nearest->best_score, score);

  if (nearest->sightings == CONFIRM_SIGHTINGS) {
    RCLCPP_INFO(
      node->get_logger(), "Person %zu confirmed at map x=%.2f y=%.2f (score %.2f).",
      static_cast<std::size_t>(nearest - candidates.data()) + 1,
      nearest->x(), nearest->y(), nearest->best_score);
  }
}

enum class Projection { DONE, RETRY };

// Median of the finite depths in the central part of a box, or NaN.
double box_depth(const sensor_msgs::msg::Image & depth, double u, double v, double w, double h)
{
  const int x0 = std::max(0, static_cast<int>(u - DEPTH_BOX_WIDTH * w / 2.0));
  const int x1 = std::min(static_cast<int>(depth.width) - 1, static_cast<int>(u + DEPTH_BOX_WIDTH * w / 2.0));
  const int y0 = std::max(0, static_cast<int>(v - DEPTH_BOX_HEIGHT * h / 2.0));
  const int y1 = std::min(static_cast<int>(depth.height) - 1, static_cast<int>(v + DEPTH_BOX_HEIGHT * h / 2.0));

  std::vector<float> values;
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      float d;
      std::memcpy(&d, &depth.data[y * depth.step + x * sizeof(float)], sizeof(float));
      if (std::isfinite(d) && d > 0.0f) {  // invalid pixels are +inf
        values.push_back(d);
      }
    }
  }
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}

// Place every box of one /detections message. RETRY: the depth image, a
// transform or a scan that may still arrive is not here yet.
Projection project_detections(
  const rclcpp::Node::SharedPtr & node, const vision_msgs::msg::Detection2DArray & msg)
{
  if (!camera_info) {
    return Projection::RETRY;
  }

  // The depth image with the same stamp (RGB and depth stamps are identical).
  sensor_msgs::msg::Image::ConstSharedPtr depth;
  for (const auto & image : depth_images) {
    if (image->header.stamp == msg.header.stamp) {
      depth = image;
      break;
    }
  }
  if (!depth) {
    return Projection::RETRY;
  }
  if (depth->encoding != "32FC1" || depth->is_bigendian) {
    RCLCPP_ERROR_ONCE(
      node->get_logger(), "Depth image encoding %s is not 32FC1; depth not used.",
      depth->encoding.c_str());
    depth.reset();
  }

  // The scan closest in time to the image; none if it is too far from the image.
  const double image_time = stamp_seconds(msg.header.stamp);
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  double best_dt = std::numeric_limits<double>::infinity();
  for (const auto & candidate : scans) {
    const double dt = std::abs(stamp_seconds(candidate->header.stamp) - image_time);
    if (dt < best_dt) {
      best_dt = dt;
      scan = candidate;
    }
  }
  if (best_dt > SCAN_MATCH_TOLERANCE) {
    // A later scan may still arrive; once one newer than the image exists, go on without.
    if (scans.empty() || stamp_seconds(scans.back()->header.stamp) < image_time) {
      return Projection::RETRY;
    }
    scan.reset();
  }

  tf2::Transform map_from_camera;
  tf2::Transform camera_from_lidar;
  tf2::Transform map_from_lidar;
  try {
    map_from_camera = to_tf2(tf_buffer->lookupTransform(
      MAP_FRAME, msg.header.frame_id, msg.header.stamp).transform);
    if (scan) {
      camera_from_lidar = to_tf2(tf_buffer->lookupTransform(
        msg.header.frame_id, msg.header.stamp,
        scan->header.frame_id, scan->header.stamp, MAP_FRAME).transform);
      map_from_lidar = to_tf2(tf_buffer->lookupTransform(
        MAP_FRAME, scan->header.frame_id, scan->header.stamp).transform);
    }
  } catch (const tf2::TransformException & ex) {
    last_projection_tf_error = ex.what();
    return Projection::RETRY;
  }

  const double fx = camera_info->k[0];
  const double cx = camera_info->k[2];
  const double fy = camera_info->k[4];
  const double cy = camera_info->k[5];
  const double image_height = camera_info->height;

  // Scan returns in the lidar frame and their pixel column.
  struct Return { tf2::Vector3 point; double range; double column; };
  std::vector<Return> returns;
  if (scan) {
    returns.reserve(scan->ranges.size());
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
      const double r = scan->ranges[i];
      if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
        continue;
      }
      const double angle = scan->angle_min + static_cast<double>(i) * scan->angle_increment;
      const tf2::Vector3 point(r * std::cos(angle), r * std::sin(angle), 0.0);
      const tf2::Vector3 in_camera = camera_from_lidar * point;
      if (in_camera.z() > 0.05) {
        returns.push_back({point, r, fx * in_camera.x() / in_camera.z() + cx});
      }
    }
  }
  const tf2::Vector3 camera_in_map = map_from_camera.getOrigin();

  for (const auto & detection : msg.detections) {
    ++projection_stats.boxes;
    const double u = detection.bbox.center.position.x;
    const double v = detection.bbox.center.position.y;
    const double w = detection.bbox.size_x;
    const double h = detection.bbox.size_y;
    const float score = detection.results.empty() ? 0.0f :
      static_cast<float>(detection.results[0].hypothesis.score);

    // Depth estimate: pinhole back-projection of the box centre at the median depth.
    bool have_depth = false;
    tf2::Vector3 depth_map;
    if (depth) {
      const double z = box_depth(*depth, u, v, w, h);
      if (std::isfinite(z) && z <= MAX_PERSON_RANGE) {
        const tf2::Vector3 in_camera((u - cx) * z / fx, (v - cy) * z / fy, z);
        depth_map = map_from_camera * in_camera;
        have_depth = true;
      }
    }

    // Lidar estimate: nearest cluster of returns inside the box's columns.
    bool have_lidar = false;
    tf2::Vector3 lidar_map;
    double nearest = std::numeric_limits<double>::infinity();
    for (const Return & ret : returns) {
      if (ret.column >= u - w / 2.0 && ret.column <= u + w / 2.0) {
        nearest = std::min(nearest, ret.range);
      }
    }
    if (std::isfinite(nearest) && nearest <= MAX_PERSON_RANGE) {
      tf2::Vector3 sum(0.0, 0.0, 0.0);
      int count = 0;
      for (const Return & ret : returns) {
        if (ret.column >= u - w / 2.0 && ret.column <= u + w / 2.0 &&
          ret.range <= nearest + CLUSTER_DEPTH)
        {
          sum += ret.point;
          ++count;
        }
      }
      lidar_map = map_from_lidar * (sum / count);
      have_lidar = true;
    }

    // Choose: depth when the lidar agrees or is missing, the lidar otherwise.
    auto planar_from_camera = [&](const tf2::Vector3 & p) {
        return std::hypot(p.x() - camera_in_map.x(), p.y() - camera_in_map.y());
      };
    tf2::Vector3 chosen;
    const char * source = "";
    if (have_depth && have_lidar) {
      const double gap = std::hypot(depth_map.x() - lidar_map.x(), depth_map.y() - lidar_map.y());
      if (gap <= CROSS_CHECK_TOLERANCE) {
        chosen = depth_map;
        source = "depth (lidar agrees)";
        ++projection_stats.agreed;
      } else {
        chosen = lidar_map;
        source = "lidar (depth disagrees)";
        ++projection_stats.disagreed;
        RCLCPP_INFO(
          node->get_logger(),
          "Depth and lidar disagree by %.2f m for a box at u=%.0f (score %.2f): using the lidar "
          "(depth %.2f m, lidar %.2f m from the camera).",
          gap, u, score, planar_from_camera(depth_map), planar_from_camera(lidar_map));
      }
    } else if (have_depth) {
      chosen = depth_map;
      source = "depth only";
      ++projection_stats.depth_only;
    } else if (have_lidar) {
      chosen = lidar_map;
      source = "lidar only";
      ++projection_stats.lidar_only;
    } else {
      ++projection_stats.no_range;
      continue;
    }

    // A box cut off at the top or bottom shows only part of the person, so its
    // implied height is a lower bound: only the upper limit applies then.
    const double range = (chosen - camera_in_map).length();
    const double implied_height = h * range / fy;
    const bool cut_off = (v - h / 2.0) <= 1.0 || (v + h / 2.0) >= image_height - 1.0;
    if (implied_height > MAX_PERSON_HEIGHT || (!cut_off && implied_height < MIN_PERSON_HEIGHT)) {
      ++projection_stats.bad_height;
      RCLCPP_DEBUG(
        node->get_logger(), "Box at u=%.0f rejected: implied height %.2f m at %.2f m.",
        u, implied_height, range);
      continue;
    }

    RCLCPP_DEBUG(
      node->get_logger(), "Person box score %.2f at %.2f m -> map x=%.2f y=%.2f (%s).",
      score, range, chosen.x(), chosen.y(), source);
    add_sighting(node, chosen.x(), chosen.y(), score);
  }
  return Projection::DONE;
}

// Called after every spin of this node: place the detections that can be placed.
void process_detections(const rclcpp::Node::SharedPtr & node)
{
  const auto now = std::chrono::steady_clock::now();
  std::deque<Pending> still_pending;

  for (Pending & item : pending_detections) {
    const Projection result = project_detections(node, *item.msg);
    if (result != Projection::RETRY) {
      continue;
    }
    if (now - item.received < std::chrono::duration<double>(PENDING_TIMEOUT)) {
      still_pending.push_back(item);
    } else {
      projection_stats.no_tf += item.msg->detections.size();
    }
  }
  pending_detections.swap(still_pending);
}

void spin_and_process(const rclcpp::Node::SharedPtr & node)
{
  spin_node();
  process_detections(node);
}

// ---------------------------------------------------------------------------
// Task bookkeeping.
//
// The Navigator has no goal timeout of its own, so wait_for_task() polls
// IsTaskComplete() (which spins the Navigator node for 100 ms itself) against a
// deadline and cancels on expiry. A timed-out goal is reported separately from
// one Nav2 aborted: the robot has to know whether it gave up or Nav2 did.
// ---------------------------------------------------------------------------
enum class Outcome { SUCCEEDED, ABORTED, CANCELED, UNKNOWN, TIMED_OUT, SHUTDOWN };

const char * outcome_name(Outcome outcome)
{
  switch (outcome) {
    case Outcome::SUCCEEDED: return "succeeded";
    case Outcome::ABORTED: return "aborted by Nav2";
    case Outcome::CANCELED: return "canceled";
    case Outcome::UNKNOWN: return "unknown result";
    case Outcome::TIMED_OUT: return "deadline expired";
    case Outcome::SHUTDOWN: return "interrupted";
  }
  return "unknown";
}

// ---------------------------------------------------------------------------
// Ctrl+C / SIGTERM handling.
//
// rclcpp's default handler shuts the context down on the first Ctrl+C. The
// Navigator then cannot send a cancel request any more: its destructor's
// CancelTask() threw "context is not valid", the process aborted (exit -6),
// and Nav2 kept driving the robot to the goal (measured 2026-12-02: ~10 m in
// the 16 s after Ctrl+C). So rclcpp's handler is disabled in main(), and the
// handler below only records the request. Every wait loop checks running(),
// wait_for_task() cancels the goal while the context is still valid, and
// main() shuts rclcpp down afterwards. A second signal exits at once (130),
// in case a blocking library call such as WaitUntilNav2Active() never returns.
// ---------------------------------------------------------------------------

volatile std::sig_atomic_t stop_signals = 0;

extern "C" void on_stop_signal(int)
{
  if (stop_signals++ > 0) {
    _exit(130);  // async-signal-safe; no cleanup on the second signal
  }
}

bool running()
{
  return stop_signals == 0 && rclcpp::ok();
}

Outcome wait_for_task(
  Navigator & navigator, const rclcpp::Node::SharedPtr & node, double timeout_s)
{
  // Wall clock, not the node clock: simulation time can pause or stall (and is
  // zero before the first /clock), and a deadline that never fires is a hang.
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(static_cast<long>(timeout_s * 1000.0));

  while (running()) {
    if (navigator.IsTaskComplete()) {
      switch (navigator.GetResult()) {
        case rclcpp_action::ResultCode::SUCCEEDED: return Outcome::SUCCEEDED;
        case rclcpp_action::ResultCode::ABORTED: return Outcome::ABORTED;
        case rclcpp_action::ResultCode::CANCELED: return Outcome::CANCELED;
        default: return Outcome::UNKNOWN;
      }
    }

    // Keep this node's subscriptions and the TF buffer serviced while waiting,
    // and place any person boxes that arrived.
    spin_and_process(node);

    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_WARN(
        node->get_logger(),
        "Task deadline of %.0f s expired; cancelling it.", timeout_s);
      navigator.CancelTask();
      return Outcome::TIMED_OUT;
    }
  }

  // Stop requested (Ctrl+C / SIGTERM): cancel the goal now, while the context
  // is still valid, so Nav2 does not keep driving after the node exits.
  if (stop_signals > 0 && rclcpp::ok()) {
    RCLCPP_WARN(node->get_logger(), "Stop requested: cancelling the running Nav2 task.");
    navigator.CancelTask();
    RCLCPP_WARN(
      node->get_logger(), "Nav2 task cancelled (result: %s).",
      navigator.GetResult() == rclcpp_action::ResultCode::CANCELED ? "canceled" : "other");
  }
  return Outcome::SHUTDOWN;
}

// Bounded replacement for the unchecked part of Navigator::WaitUntilNav2Active(),
// which waits for lifecycle services with no timeout and would hang forever if
// the stack is not running. Once both services are visible, its remaining waits
// have a server to talk to.
bool wait_for_nav2_services(const rclcpp::Node::SharedPtr & node, double timeout_s)
{
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start +
    std::chrono::milliseconds(static_cast<long>(timeout_s * 1000.0));

  bool amcl_ready = false;
  bool bt_ready = false;

  while (running()) {
    const auto services = node->get_service_names_and_types();
    amcl_ready = services.find("/amcl/get_state") != services.end();
    bt_ready = services.find("/bt_navigator/get_state") != services.end();

    if (amcl_ready && bt_ready) {
      const double waited = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
      RCLCPP_INFO(
        node->get_logger(),
        "Nav2 lifecycle services visible after %.1f s.", waited);
      return true;
    }

    spin_node();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_ERROR(
        node->get_logger(),
        "Nav2 did not appear within %.0f s (/amcl/get_state %s, "
        "/bt_navigator/get_state %s). Is the simulation with Nav2 running?",
        timeout_s,
        amcl_ready ? "present" : "missing",
        bt_ready ? "present" : "missing");
      return false;
    }
  }

  return false;
}

bool wait_for_robot_pose(const rclcpp::Node::SharedPtr & node, double timeout_s)
{
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(static_cast<long>(timeout_s * 1000.0));

  while (running() && !robot_pose_valid) {
    spin_node();
    refresh_robot_pose(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
  }

  return robot_pose_valid;
}

void report_people(const rclcpp::Node::SharedPtr & node)
{
  const ProjectionStats & st = projection_stats;
  RCLCPP_INFO(
    node->get_logger(),
    "Person boxes: %zu; placed with depth+lidar agreeing %zu, disagreeing (lidar used) %zu, "
    "depth only %zu, lidar only %zu; dropped: %zu no range, %zu implausible height, "
    "%zu depth image or transform missing.",
    st.boxes + st.no_tf, st.agreed, st.disagreed, st.depth_only, st.lidar_only,
    st.no_range, st.bad_height, st.no_tf);
  if (st.no_tf > 0 && !last_projection_tf_error.empty()) {
    RCLCPP_WARN(
      node->get_logger(), "Last transform error: %s", last_projection_tf_error.c_str());
  }

  std::size_t confirmed = 0;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const PersonCandidate & c = candidates[i];
    if (c.sightings >= CONFIRM_SIGHTINGS) {
      ++confirmed;
      RCLCPP_INFO(
        node->get_logger(), "  person %zu: map x=%.2f y=%.2f, %d sightings, best score %.2f",
        i + 1, c.x(), c.y(), c.sightings, c.best_score);
    }
  }
  RCLCPP_INFO(
    node->get_logger(), "People found: %zu (plus %zu single sightings ignored).",
    confirmed, candidates.size() - confirmed);
}

// ---------------------------------------------------------------------------
// The search state machine.
//
// One goal per state transition, exactly like the switch in scout.cpp: send,
// then wait, then advance. A failed waypoint does not stop the search -- it is
// counted and the robot moves on -- but a failed return home is reported.
// ---------------------------------------------------------------------------
void run_search(
  Navigator & navigator, const rclcpp::Node::SharedPtr & node,
  const geometry_msgs::msg::Pose & home)
{
  enum State { SEND_GOAL, WAIT_GOAL, SEND_SPIN, WAIT_SPIN, SEND_HOME, WAIT_HOME, DONE };

  State state = SEND_GOAL;
  std::size_t waypoint_index = 0;
  std::size_t waypoints_reached = 0;
  std::size_t waypoint_failures = 0;
  std::size_t spins_completed = 0;
  double goal_timeout = MIN_GOAL_TIMEOUT;
  std::string home_status = "not attempted";

  while (running() && state != DONE) {
    switch (state) {
      case SEND_GOAL: {
        const MapWaypoint & waypoint = WAYPOINTS[waypoint_index];
        auto goal = pose_at(waypoint.x, waypoint.y, waypoint.yaw);

        // Refresh first: after a failed goal the last known pose is the one from
        // before that goal started, and that misjudges the next deadline.
        update_robot_pose(node);
        const double distance = planar_distance(robot_pose, waypoint.x, waypoint.y);
        goal_timeout = goal_timeout_for(distance);

        RCLCPP_INFO(
          node->get_logger(),
          "Waypoint %zu/%zu (%s): map-frame goal x=%.2f y=%.2f yaw=%.2f, "
          "%.1f m away, deadline %.0f s",
          waypoint_index + 1, WAYPOINT_COUNT, waypoint.name,
          waypoint.x, waypoint.y, waypoint.yaw, distance, goal_timeout);

        if (navigator.GoToPose(goal)) {
          state = WAIT_GOAL;
        } else {
          RCLCPP_ERROR(
            node->get_logger(),
            "Waypoint %zu/%zu: goal was not accepted, skipping it.",
            waypoint_index + 1, WAYPOINT_COUNT);
          ++waypoint_failures;
          ++waypoint_index;
          state = (waypoint_index < WAYPOINT_COUNT) ? SEND_GOAL : SEND_HOME;
        }
        break;
      }

      case WAIT_GOAL: {
        const MapWaypoint & waypoint = WAYPOINTS[waypoint_index];
        const Outcome outcome = wait_for_task(navigator, node, goal_timeout);

        if (outcome == Outcome::SHUTDOWN) {
          RCLCPP_WARN(node->get_logger(), "Shutdown requested; abandoning the search.");
          state = DONE;
          break;
        }

        if (outcome == Outcome::SUCCEEDED) {
          ++waypoints_reached;
          update_robot_pose(node);
          RCLCPP_INFO(
            node->get_logger(),
            "Waypoint %zu/%zu reached; robot is %.2f m from the requested pose.",
            waypoint_index + 1, WAYPOINT_COUNT,
            planar_distance(robot_pose, waypoint.x, waypoint.y));
          state = SEND_SPIN;
          break;
        }

        ++waypoint_failures;
        RCLCPP_WARN(
          node->get_logger(),
          "Waypoint %zu/%zu failed (%s); continuing with the next waypoint.",
          waypoint_index + 1, WAYPOINT_COUNT, outcome_name(outcome));
        ++waypoint_index;
        state = (waypoint_index < WAYPOINT_COUNT) ? SEND_GOAL : SEND_HOME;
        break;
      }

      case SEND_SPIN: {
        RCLCPP_INFO(
          node->get_logger(),
          "Looking around: sending Spin %.2f rad, deadline %.0f s.",
          SPIN_ANGLE, SPIN_TIMEOUT);

        if (navigator.Spin(SPIN_ANGLE)) {
          state = WAIT_SPIN;
        } else {
          RCLCPP_ERROR(node->get_logger(), "Spin request was not accepted.");
          ++waypoint_index;
          state = (waypoint_index < WAYPOINT_COUNT) ? SEND_GOAL : SEND_HOME;
        }
        break;
      }

      case WAIT_SPIN: {
        const Outcome outcome = wait_for_task(navigator, node, SPIN_TIMEOUT);

        if (outcome == Outcome::SHUTDOWN) {
          RCLCPP_WARN(node->get_logger(), "Shutdown requested; abandoning the search.");
          state = DONE;
          break;
        }

        if (outcome == Outcome::SUCCEEDED) {
          ++spins_completed;
          update_robot_pose(node);
          RCLCPP_INFO(
            node->get_logger(),
            "Spin finished at waypoint %zu/%zu; robot yaw is now %.2f rad.",
            waypoint_index + 1, WAYPOINT_COUNT, yaw_of(robot_pose.orientation));
        } else {
          RCLCPP_WARN(
            node->get_logger(),
            "Spin at waypoint %zu/%zu did not finish (%s); continuing.",
            waypoint_index + 1, WAYPOINT_COUNT, outcome_name(outcome));
        }

        ++waypoint_index;
        state = (waypoint_index < WAYPOINT_COUNT) ? SEND_GOAL : SEND_HOME;
        break;
      }

      case SEND_HOME: {
        update_robot_pose(node);
        const double distance = planar_distance(
          robot_pose, home.position.x, home.position.y);
        goal_timeout = goal_timeout_for(distance);

        RCLCPP_INFO(
          node->get_logger(),
          "No more viewpoints: returning to the saved home pose x=%.2f y=%.2f "
          "yaw=%.2f, %.1f m away, deadline %.0f s.",
          home.position.x, home.position.y, yaw_of(home.orientation),
          distance, goal_timeout);

        if (navigator.GoToPose(std::make_shared<geometry_msgs::msg::Pose>(home))) {
          state = WAIT_HOME;
        } else {
          RCLCPP_ERROR(node->get_logger(), "Home goal was not accepted.");
          home_status = "rejected";
          state = DONE;
        }
        break;
      }

      case WAIT_HOME: {
        const Outcome outcome = wait_for_task(navigator, node, goal_timeout);

        if (outcome == Outcome::SHUTDOWN) {
          home_status = "interrupted";
          state = DONE;
          break;
        }

        if (outcome == Outcome::SUCCEEDED) {
          home_status = "reached";
          update_robot_pose(node);
          RCLCPP_INFO(
            node->get_logger(),
            "Home reached; robot is %.2f m from the saved pose.",
            planar_distance(robot_pose, home.position.x, home.position.y));
        } else {
          home_status = outcome_name(outcome);
          RCLCPP_ERROR(
            node->get_logger(), "Returning home failed (%s).", outcome_name(outcome));
        }

        state = DONE;
        break;
      }

      case DONE:
        break;
    }
  }

  RCLCPP_INFO(
    node->get_logger(),
    "Search finished: %zu/%zu waypoints reached, %zu failed, %zu spin(s) done, home %s.",
    waypoints_reached, WAYPOINT_COUNT, waypoint_failures, spins_completed,
    home_status.c_str());
  report_people(node);
}

int main(int argc, char ** argv)
{
  // rclcpp's own signal handler is off: see on_stop_signal() for why.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_stop_signal);
  std::signal(SIGTERM, on_stop_signal);

  // Same shape as the lab programs: one node created in main(), used by free
  // functions. This is the usual rclcpp structure, not code from the labs.
  rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("search");

  // TF buffer and listener, as in scout.cpp, but with the listener on this node's
  // own executor: the node is spun by hand below, so a dedicated listener thread
  // would put the node in a second executor.
  executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);

  tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener tf_listener(*tf_buffer, node, false);

  // Perception inputs (all serviced by spin_node() in the wait loops).
  auto scan_sub = node->create_subscription<sensor_msgs::msg::LaserScan>(
    SCAN_TOPIC, rclcpp::SensorDataQoS(),
    [](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
      scans.push_back(msg);
      while (scans.size() > 20) {  // 2 s at 10 Hz
        scans.pop_front();
      }
    });
  auto info_sub = node->create_subscription<sensor_msgs::msg::CameraInfo>(
    CAMERA_INFO_TOPIC, rclcpp::SensorDataQoS(),
    [](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {camera_info = msg;});
  auto depth_sub = node->create_subscription<sensor_msgs::msg::Image>(
    DEPTH_TOPIC, rclcpp::SensorDataQoS(),
    [](sensor_msgs::msg::Image::ConstSharedPtr msg) {
      depth_images.push_back(msg);
      while (depth_images.size() > 20) {  // 2 s at 10 Hz
        depth_images.pop_front();
      }
    });
  auto detections_sub = node->create_subscription<vision_msgs::msg::Detection2DArray>(
    DETECTIONS_TOPIC, 10,
    [](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
      if (!msg->detections.empty()) {
        pending_detections.push_back({msg, std::chrono::steady_clock::now()});
      }
    });

  int exit_code = 0;

  {
    // The course Navigator is also a node named "navigator". Every one of its
    // blocking calls spins its own node, so it is never added to an executor and
    // never spun from another thread; it is only driven by the calls below.
    //
    // Debug logging stays off: with it on, the library reports a successful goal
    // at ERROR severity (print_result_diagnostic), so the state machine logs its
    // own results instead of relying on the library's text.
    Navigator navigator(false, false);

    if (!wait_for_nav2_services(node, NAV2_READY_TIMEOUT)) {
      RCLCPP_ERROR(node->get_logger(), "Nav2 is not usable; exiting.");
      exit_code = 1;
    } else if (!wait_for_robot_pose(node, TF_POSE_TIMEOUT)) {
      RCLCPP_ERROR(
        node->get_logger(), "No %s <- %s transform; cannot save the home pose.",
        MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
      exit_code = 1;
    } else {
      const geometry_msgs::msg::Pose home = robot_pose;

      RCLCPP_INFO(
        node->get_logger(),
        "Home pose saved in map frame: x=%.2f y=%.2f yaw=%.2f",
        home.position.x, home.position.y, yaw_of(home.orientation));

      // WaitUntilNav2Active() republishes the Navigator's stored initial pose, and
      // that member is all zeros unless SetInitialPose was called first. Left
      // alone it overwrites AMCL's launch-provided pose with (0,0,0), which was
      // observed in the first stage-3 run: every DWB plan was empty and all three
      // goals were aborted. Passing the true pose back makes that republish a
      // no-op for localisation.
      navigator.SetInitialPose(std::make_shared<geometry_msgs::msg::Pose>(home));
      navigator.WaitUntilNav2Active();
      RCLCPP_INFO(node->get_logger(), "Nav2 is active.");

      if (running()) {
        run_search(navigator, node, home);
      }
    }
  }
  // Navigator is destroyed here, while the context is still valid (rclcpp's
  // signal handler is off). A goal interrupted by Ctrl+C was already cancelled
  // in wait_for_task(); the destructor's own CancelTask() is a no-op then.

  if (stop_signals > 0) {
    // A requested stop is not a failure: exit 0 (unless an error was already
    // recorded), so ros2 launch reports a clean finish rather than a crash.
    RCLCPP_WARN(node->get_logger(), "search stopped by signal, exiting.");
  } else {
    RCLCPP_INFO(node->get_logger(), "search finished, exiting.");
  }
  rclcpp::shutdown();
  return exit_code;
}
