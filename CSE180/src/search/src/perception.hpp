// Perception for stage 5: the detector's pixel boxes plus the depth image give a
// person position in the map frame.
//
// The detector (package `detector`) publishes Detection2DArray carrying the
// camera image's header, and the depth image from the same camera carries the
// identical stamp (README.md, section C). A detection is localised by taking the
// depth at its box centre, back-projecting with the CameraInfo intrinsics and
// transforming the optical-frame point into `map` at that stamp. The robot pose is
// not involved, which is what lets the result be checked against the known person
// positions independently of navigation, and what makes it immune to the stale
// robot pose that section E of README.md records.
#ifndef SEARCH_PERCEPTION_HPP_
#define SEARCH_PERCEPTION_HPP_

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

namespace perception
{

// Subscribe to the depth image, the camera info and the detector's arrays. The
// callbacks only store the newest messages (and a short depth buffer keyed by
// stamp); nothing is computed inside a callback.
void attach(const rclcpp::Node::SharedPtr & node);

// Destroy the subscriptions and drop the buffered messages. Must run before
// rclcpp::shutdown(): the subscriptions are owned by file-scope handles, and
// finalising them during static destruction (i.e. after the context is gone)
// aborts the process with std::system_error.
void detach();

// Localise the people visible right now and log them, with the distance to the
// nearest known person position. Spins `node` for up to one second first, so a
// fresh detection array and the depth frames at its stamp are present. An empty
// result is always explained: no detector, nobody in view, no matching depth,
// invalid depth at the box centre, or a failed TF lookup.
void report(
  const rclcpp::Node::SharedPtr & node,
  const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
  const std::string & moment);

}  // namespace perception

#endif  // SEARCH_PERCEPTION_HPP_
