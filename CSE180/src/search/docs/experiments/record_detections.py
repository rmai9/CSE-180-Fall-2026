"""Step 12 recorder: every /detections box -> score + map position (depth + TF at stamp).

Usage: record_detections.py <stop_file> <max_s> <out.csv>
Depth: median of the inner 40 % x 40 % of the box in the 32FC1 depth image with the same
stamp. Map point: map <- camera optical frame at the image stamp.
"""
import collections, math, os, sys, time
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection2DArray

PEOPLE = {'person1': (1.0, -1.0), 'person2': (-12.0, 15.0)}
STOP, MAX_S, OUT = sys.argv[1], float(sys.argv[2]), sys.argv[3]

def qrot(q, v):
    x, y, z, w = q.x, q.y, q.z, q.w
    u = np.array([x, y, z]); v = np.array(v)
    return 2*np.dot(u, v)*u + (w*w - np.dot(u, u))*v + 2*w*np.cross(u, v)

class Rec(Node):
    def __init__(self):
        super().__init__('det_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.bridge = CvBridge(); self.K = None
        self.depth = collections.OrderedDict(); self.pending = []; self.rows = []
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.create_subscription(CameraInfo, '/rgbd_camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/rgbd_camera/depth_image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detections', self.on_dets, 10)
        self.n_msgs = 0; self.dropped = 0

    def on_info(self, m): self.K = m.k
    def on_depth(self, m):
        self.depth[(m.header.stamp.sec, m.header.stamp.nanosec)] = m
        while len(self.depth) > 60: self.depth.popitem(last=False)
    def on_dets(self, m):
        self.n_msgs += 1
        if m.detections: self.pending.append((time.monotonic(), m))

    def process(self):
        keep = []
        for t0, m in self.pending:
            key = (m.header.stamp.sec, m.header.stamp.nanosec)
            st = Time.from_msg(m.header.stamp)
            ok = key in self.depth and self.K is not None and \
                self.tf.can_transform('map', m.header.frame_id, st) and \
                self.tf.can_transform('map', 'base_link', st)
            if not ok:
                if time.monotonic() - t0 < 3.0: keep.append((t0, m))
                else: self.dropped += len(m.detections)
                continue
            d = self.bridge.imgmsg_to_cv2(self.depth[key], '32FC1')
            T = self.tf.lookup_transform('map', m.header.frame_id, st).transform
            R = self.tf.lookup_transform('map', 'base_link', st).transform.translation
            fx, cx, fy, cy = self.K[0], self.K[2], self.K[4], self.K[5]
            for det in m.detections:
                u, v = det.bbox.center.position.x, det.bbox.center.position.y
                w, h = det.bbox.size_x, det.bbox.size_y
                x0, x1 = int(u - 0.2*w), int(u + 0.2*w) + 1
                y0, y1 = int(v - 0.2*h), int(v + 0.2*h) + 1
                patch = d[max(y0, 0):y1, max(x0, 0):x1]
                patch = patch[np.isfinite(patch)]
                z = float(np.median(patch)) if patch.size else float('nan')
                if math.isfinite(z):
                    p = qrot(T.rotation, ((u-cx)*z/fx, (v-cy)*z/fy, z))
                    mx, my = p[0] + T.translation.x, p[1] + T.translation.y
                    name, dist = min(((n, math.hypot(mx-a, my-b)) for n, (a, b) in PEOPLE.items()), key=lambda e: e[1])
                else:
                    mx = my = dist = float('nan'); name = '-'
                self.rows.append((st.nanoseconds*1e-9, det.results[0].hypothesis.score, u, v, w, h, z,
                                  mx, my, name, dist, math.hypot(mx - R.x, my - R.y), R.x, R.y))
        self.pending = keep

def main():
    rclpy.init(); n = Rec(); t0 = time.monotonic()
    while time.monotonic() - t0 < MAX_S and not os.path.exists(STOP):
        rclpy.spin_once(n, timeout_sec=0.05); n.process()
    end = time.monotonic() + 3
    while n.pending and time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05); n.process()
    with open(OUT, 'w') as f:
        f.write('stamp,score,u,v,w,h,depth,map_x,map_y,nearest,dist_to_nearest,range,robot_x,robot_y\n')
        for r in n.rows: f.write(','.join(f'{x:.3f}' if isinstance(x, float) else str(x) for x in r) + '\n')
    print(f'/detections messages {n.n_msgs}, boxes projected {len(n.rows)}, dropped (no depth/TF) {n.dropped}')
    n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
