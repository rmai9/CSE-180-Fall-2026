"""Step 13 live test: person distance from lidar vs depth vs Gazebo truth.

Usage: lidar_vs_depth.py <out.csv>   (discover must be running)
For each test pose: teleport, settle, take 6 /detections frames. For each person box:
  lidar: scan points (in base_link via static TF) that project into the box's columns;
         nearest cluster (points within 0.3 m of the nearest), centroid in base_link.
  depth: median of the finite depths in the central 50 % x 30 % of the box,
         back-projected through K into base_link.
Map position = Gazebo ground-truth robot pose composed with the base_link point.
"""
import math, subprocess, sys, time
import numpy as np, rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection2DArray

PEOPLE = {'p1': (1.0, -1.0), 'p2': (-12.0, 15.0)}
# label, person, robot x, y, yaw (yaw offset makes the person sit near the image edge)
def facing(px, py, rx, ry, off=0.0): return math.atan2(py-ry, px-rx) + off
POSES = [('p1_n3.5', 'p1', 1, 2.5, None), ('p1_n6.0', 'p1', 1, 5.0, None),
         ('p1_e5.5_side', 'p1', 6.5, -1, None), ('p1_n4.0_edge', 'p1', 1, 3.0, 0.52),
         ('p2_s4.0', 'p2', -12, 11, None), ('p2_s7.0', 'p2', -12, 8, None),
         ('p2_n9.0', 'p2', -12, 24, None), ('p2_s4.0_edge', 'p2', -12, 11, -0.52)]

def tq(t):  # TransformStamped -> 4x4
    q = t.transform.rotation; x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    M = np.eye(4); M[:3, :3] = R
    M[:3, 3] = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
    return M

def teleport(x, y, yaw):
    req = (f'name: "turtlebot4", position: {{x: {x}, y: {y}, z: 0.01}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
    subprocess.run(['gz', 'service', '-s', '/world/warehouse/set_pose', '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], check=True, capture_output=True)

class T(Node):
    def __init__(self):
        super().__init__('lidar_vs_depth', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer(); TransformListener(self.tf, self); self.br = CvBridge()
        self.K = None; self.scan = None; self.depth = {}; self.dets = []
        self.create_subscription(CameraInfo, '/rgbd_camera/camera_info', lambda m: setattr(self, 'K', m.k), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), 10)
        self.create_subscription(Image, '/rgbd_camera/depth_image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detections', self.dets.append, 10)
    def on_depth(self, m):
        self.depth[(m.header.stamp.sec, m.header.stamp.nanosec)] = m
        if len(self.depth) > 40: self.depth.pop(next(iter(self.depth)))
    def spin_for(self, s):
        e = time.monotonic() + s
        while time.monotonic() < e: rclpy.spin_once(self, timeout_sec=0.05)

rclpy.init(); n = T()
e = time.monotonic() + 15
while time.monotonic() < e and not (n.tf.can_transform('base_link', 'rplidar_link', Time()) and
        n.tf.can_transform('base_link', 'oakd_rgb_camera_optical_frame', Time()) and n.K is not None and n.scan is not None):
    n.spin_for(0.2)
B_L = tq(n.tf.lookup_transform('base_link', 'rplidar_link', Time()))
B_C = tq(n.tf.lookup_transform('base_link', 'oakd_rgb_camera_optical_frame', Time()))
C_B = np.linalg.inv(B_C)
out = open(sys.argv[1], 'w'); out.write('pose,score,u,w,h,true_range,lidar_range,lidar_err,lidar_npts,depth_range,depth_err\n')
for label, who, rx, ry, off in POSES:
    px, py = PEOPLE[who]; yaw = facing(px, py, rx, ry, off or 0.0)
    teleport(rx, ry, yaw); n.spin_for(1.5); n.dets.clear()
    while len(n.dets) < 6: n.spin_for(0.1)
    fx, cx, fy, cy = n.K[0], n.K[2], n.K[4], n.K[5]
    c, s_ = math.cos(yaw), math.sin(yaw)
    to_map = lambda p: (rx + c*p[0] - s_*p[1], ry + s_*p[0] + c*p[1])
    true_r = math.hypot(px-rx, py-ry)
    sc = n.scan; a = sc.angle_min + np.arange(len(sc.ranges))*sc.angle_increment; r = np.array(sc.ranges)
    ok = np.isfinite(r) & (r >= sc.range_min) & (r <= sc.range_max)
    P = B_L @ np.vstack([r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok]), np.zeros(ok.sum()), np.ones(ok.sum())])  # base_link
    Pc = C_B @ P
    stats = []
    for m in n.dets[:6]:
        dimg = n.depth.get((m.header.stamp.sec, m.header.stamp.nanosec))
        for det in m.detections:
            u, v, w, h = det.bbox.center.position.x, det.bbox.center.position.y, det.bbox.size_x, det.bbox.size_y
            front = Pc[2] > 0.05
            col = fx*Pc[0]/np.where(front, Pc[2], 1) + cx
            sel = front & (col >= u - w/2) & (col <= u + w/2)
            lr = le = float('nan'); npts = int(sel.sum())
            if npts:
                pts = P[:2, sel]; d = np.hypot(pts[0], pts[1]); near = d <= d.min() + 0.3
                cen = pts[:, near].mean(axis=1); lr = float(np.hypot(*cen)); npts = int(near.sum())
                mx, my = to_map(cen); le = math.hypot(mx-px, my-py)
            dr = de = float('nan')
            if dimg is not None:
                D = n.br.imgmsg_to_cv2(dimg, '32FC1')
                x0, x1 = int(u - 0.25*w), int(u + 0.25*w) + 1; y0, y1 = int(v - 0.15*h), int(v + 0.15*h) + 1
                patch = D[max(0, y0):y1, max(0, x0):x1]; patch = patch[np.isfinite(patch)]
                if patch.size:
                    z = float(np.median(patch)); pb = B_C @ np.array([(u-cx)*z/fx, (v-cy)*z/fy, z, 1])
                    dr = math.hypot(pb[0], pb[1]); mx, my = to_map(pb); de = math.hypot(mx-px, my-py)
            stats.append((le, de))
            out.write(f'{label},{det.results[0].hypothesis.score:.2f},{u:.0f},{w:.0f},{h:.0f},{true_r:.2f},{lr:.2f},{le:.2f},{npts},{dr:.2f},{de:.2f}\n')
    if stats:
        L = [x for x, _ in stats if math.isfinite(x)]; D_ = [y for _, y in stats if math.isfinite(y)]
        print(f'{label:14s} true {true_r:4.1f} m  boxes {len(stats):2d}  lidar map err median '
              f'{np.median(L) if L else float("nan"):.2f} max {max(L) if L else float("nan"):.2f}  '
              f'depth map err median {np.median(D_) if D_ else float("nan"):.2f} max {max(D_) if D_ else float("nan"):.2f}', flush=True)
    else:
        print(f'{label:14s} true {true_r:4.1f} m  no person boxes', flush=True)
out.close(); n.destroy_node(); rclpy.shutdown()
