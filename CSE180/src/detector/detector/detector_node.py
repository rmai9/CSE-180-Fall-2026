"""Person detector for the warehouse search: camera frames in, person detections out.

The node keeps only the newest camera frame and runs inference on a fixed-rate timer, so the
detection rate does not follow the camera rate and a slow inference pass cannot build a queue
of stale frames. Only the person class is reported, and every Detection2DArray carries the
source image's header so a consumer can pair the detections with the depth frame that has the
same stamp.

ultralytics and torch are installed in the container venv, not in the interpreter that
`ros2 run` uses, so the node has to be started with that venv on PYTHONPATH (README.md).
Without it the node says so and exits 1.
"""
import os
import sys
import time

# ultralytics writes its settings and the matplotlib cache into the home directory, which is
# not writable in this container; point both at /tmp before it is imported (the stage-2
# experiment scripts do the same).
os.environ.setdefault('YOLO_CONFIG_DIR', '/tmp/yolo_cfg')
os.environ.setdefault('MPLCONFIGDIR', '/tmp/mpl_cfg')

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

PERSON_CLASS = 'person'

INSTALL_HINT = (
    'ultralytics is not importable. In this container it lives in /.venv, so start the node '
    'with PYTHONPATH=/.venv/lib/python3.12/site-packages:$PYTHONPATH (README.md)'
)

# The simulated camera publishes RELIABLE at ~10 Hz; this subscriber is deliberately
# BEST_EFFORT, which a reliable publisher serves happily. Measured in the warehouse: with a
# RELIABLE subscriber the camera stream fell to 7.7 Hz while the node was running, because a
# 0.5 s inference pass blocks the single-threaded executor and the bridge then waits on the
# reliable queue. Best-effort leaves the camera at 10 Hz for every other consumer, and a
# frame this node misses is replaced by the next one anyway.
CAMERA_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)


def import_yolo():
    """Import ultralytics, turning a missing dependency into one actionable message."""
    try:
        from ultralytics import YOLO
    except ImportError as ex:
        raise RuntimeError('%s (%s)' % (INSTALL_HINT, ex))
    return YOLO


class Detector(Node):
    """Publishes the people found in each new camera frame, at rate_hz."""

    def __init__(self):
        # Before Node.__init__, so a missing ultralytics fails without a half-built node.
        yolo = import_yolo()
        super().__init__('detector')

        self.declare_parameter('image_topic', '/rgbd_camera/image')
        self.declare_parameter('output_topic', '/detector/detections')
        self.declare_parameter('rate_hz', 2.0)
        self.declare_parameter('weights', 'yolo26n.pt')
        self.declare_parameter('imgsz', 480)
        self.declare_parameter('conf', 0.4)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('verbose', False)

        self.image_topic = self.get_parameter('image_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.rate_hz = self.get_parameter('rate_hz').value
        self.weights = self.get_parameter('weights').value
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.conf = float(self.get_parameter('conf').value)
        self.device = self.get_parameter('device').value
        self.verbose = bool(self.get_parameter('verbose').value)

        try:
            self.model = yolo(self.weights)
        except Exception as ex:  # noqa: BLE001 - bad path, missing weights, no network
            raise RuntimeError('could not load weights %r: %s' % (self.weights, ex))
        # The weights themselves are read on the first predict, so that call is slower; the
        # verbose log line makes it visible.
        self.get_logger().info(
            'model %s (imgsz=%d, conf=%.2f, device=%s)'
            % (self.weights, self.imgsz, self.conf, self.device))

        self.frame = None             # newest Image, nothing else is kept
        self.published_stamp = None   # stamp of the frame the timer last handled
        self.bad_format_warned = False
        self.slow_warned = False

        self.create_subscription(Image, self.image_topic, self.on_image, CAMERA_QOS)
        self.publisher = self.create_publisher(Detection2DArray, self.output_topic, 10)
        self.create_timer(1.0 / self.rate_hz, self.on_timer)

        self.get_logger().info(
            'detector: %s -> %s at %.1f Hz (person class only)'
            % (self.image_topic, self.output_topic, self.rate_hz))

    def on_image(self, msg):
        if self.frame is None:
            self.get_logger().info(
                'first frame: %dx%d %s, frame %s'
                % (msg.width, msg.height, msg.encoding, msg.header.frame_id))
        self.frame = msg

    def to_bgr(self, frame):
        """Image to the BGR array ultralytics expects for numpy input."""
        if frame.encoding != 'rgb8' or frame.step != frame.width * 3:
            if not self.bad_format_warned:
                self.get_logger().warn(
                    'expected rgb8 with step == width*3, got %s %dx%d step=%d; skipping'
                    % (frame.encoding, frame.width, frame.height, frame.step))
                self.bad_format_warned = True
            return None
        rgb = np.frombuffer(bytes(frame.data), dtype=np.uint8).reshape(
            frame.height, frame.width, 3)
        # ultralytics assumes OpenCV BGR order for numpy input; measured in the stage-2
        # experiments (search/README.md, section D.3).
        return np.ascontiguousarray(rgb[:, :, ::-1])

    def make_detection(self, box, frame):
        x1, y1, x2, y2 = [float(v) for v in box.xyxy[0]]

        detection = Detection2D()
        detection.header.frame_id = frame.header.frame_id
        detection.header.stamp = frame.header.stamp
        detection.bbox.center.position.x = (x1 + x2) / 2.0
        detection.bbox.center.position.y = (y1 + y2) / 2.0
        detection.bbox.size_x = x2 - x1
        detection.bbox.size_y = y2 - y1

        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = PERSON_CLASS
        hypothesis.hypothesis.score = float(box.conf[0])
        detection.results.append(hypothesis)
        return detection

    def on_timer(self):
        frame = self.frame
        if frame is None:
            return                    # no camera yet, so there is no stamp to report

        stamp = (frame.header.stamp.sec, frame.header.stamp.nanosec)
        if stamp == self.published_stamp:
            return                    # no new frame since the last publish
        self.published_stamp = stamp

        image = self.to_bgr(frame)
        if image is None:
            return

        started = time.perf_counter()
        try:
            boxes = self.model.predict(
                image, imgsz=self.imgsz, conf=self.conf, device=self.device,
                verbose=False)[0].boxes
        except Exception as ex:  # noqa: BLE001 - one bad frame must not kill the node
            self.get_logger().error('inference failed on this frame: %s' % ex)
            return
        elapsed = time.perf_counter() - started

        # The header is the source image's, so a consumer can pair the detections with that
        # frame and, in stage 5, with the depth image that carries the same stamp.
        detections = Detection2DArray()
        detections.header.frame_id = frame.header.frame_id
        detections.header.stamp = frame.header.stamp
        for box in sorted(boxes, key=lambda b: -float(b.conf[0])):
            if self.model.names[int(box.cls[0])] != PERSON_CLASS:
                continue
            detections.detections.append(self.make_detection(box, frame))

        # Ctrl+C during inference: the signal handler has already shut the context down by
        # now, so publishing would raise and abort the shutdown with a traceback.
        if not rclpy.ok():
            return
        try:
            self.publisher.publish(detections)
        except Exception:  # noqa: BLE001 - only tolerated once the context is gone
            if rclpy.ok():
                raise
            return

        if self.verbose:
            self.get_logger().info(
                '%d person(s) in %.0f ms, frame %d.%09d'
                % (len(detections.detections), elapsed * 1000.0, stamp[0], stamp[1]))
        elif elapsed > 1.0 / self.rate_hz and not self.slow_warned:
            self.get_logger().warn(
                'inference took %.0f ms, longer than the %.0f ms period at %.1f Hz'
                % (elapsed * 1000.0, 1000.0 / self.rate_hz, self.rate_hz))
            self.slow_warned = True


def main():
    rclpy.init()
    try:
        node = Detector()
    except RuntimeError as ex:
        rclpy.logging.get_logger('detector').error(str(ex))
        rclpy.shutdown()
        return 1

    # Ctrl+C: rclpy's signal handler shuts the context down and the executor then
    # raises instead of returning, so both exceptions mean "stopped normally" here.
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    node.destroy_node()
    if rclpy.ok():          # the signal handler may already have shut it down
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
