"""Person detector for the warehouse search: camera frames in, person detections out.

The node keeps only the newest camera frame and runs on a fixed-rate timer, so the detection
rate does not follow the camera rate and a slow inference pass cannot build a queue of stale
frames. Person detection itself is not wired in yet (README.md); perception inside the search
node is stage 5 (search/README.md, section G).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

# The simulated camera is RELIABLE / VOLATILE at ~10 Hz (search/README.md, section C).
# Keep-last 1 is all this node wants: an older frame is never useful here.
CAMERA_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)


class Detector(Node):
    """Publishes one empty Detection2DArray per new camera frame, at rate_hz."""

    def __init__(self):
        super().__init__('detector')

        self.declare_parameter('image_topic', '/rgbd_camera/image')
        self.declare_parameter('output_topic', '/detector/detections')
        self.declare_parameter('rate_hz', 2.0)

        self.image_topic = self.get_parameter('image_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.rate_hz = self.get_parameter('rate_hz').value

        self.frame = None            # newest Image, nothing else is kept
        self.published_stamp = None   # stamp of the frame the timer last handled

        self.create_subscription(Image, self.image_topic, self.on_image, CAMERA_QOS)
        self.publisher = self.create_publisher(Detection2DArray, self.output_topic, 10)
        self.create_timer(1.0 / self.rate_hz, self.on_timer)

        self.get_logger().info(
            'detector: %s -> %s at %.1f Hz'
            % (self.image_topic, self.output_topic, self.rate_hz))

    def on_image(self, msg):
        if self.frame is None:
            self.get_logger().info(
                'first frame: %dx%d %s, frame %s'
                % (msg.width, msg.height, msg.encoding, msg.header.frame_id))
        self.frame = msg

    def on_timer(self):
        frame = self.frame
        if frame is None:
            return                    # no camera yet, so there is no stamp to report

        stamp = (frame.header.stamp.sec, frame.header.stamp.nanosec)
        if stamp == self.published_stamp:
            return                    # no new frame since the last publish
        self.published_stamp = stamp

        # The header is the source image's, so a consumer can pair the detections with that
        # frame (and, in stage 5, with the depth image that carries the same stamp).
        detections = Detection2DArray()
        detections.header.frame_id = frame.header.frame_id
        detections.header.stamp = frame.header.stamp
        # No person detection yet: every frame currently publishes an empty array.
        self.publisher.publish(detections)


def main():
    rclpy.init()
    node = Detector()

    # Ctrl+C: rclpy's signal handler shuts the context down and the executor then
    # raises instead of returning, so both exceptions mean "stopped normally" here.
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    node.destroy_node()
    if rclpy.ok():          # the signal handler may already have shut it down
        rclpy.shutdown()


if __name__ == '__main__':
    main()
