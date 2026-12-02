"""Step 11: detection range. Teleport the robot (gz set_pose) along a clear line toward
a person, facing it, and score N /detections frames at each distance.

Usage: range_sweep.py <label> <px> <py> <approach_deg> <dmin> <dmax> <step> <csv>
approach_deg: direction from the person to the robot (map/world frame).
"""
import math, subprocess, sys, time
import cv2, yaml

DRY = '--dry-run' in sys.argv
if DRY: sys.argv.remove('--dry-run')

# Footprint check on the Nav2 warehouse map: every cell within ROBOT_CLEAR of the robot
# centre must be free, else the pose is skipped (never teleport into a wall).
ROBOT_CLEAR = 0.35
_y = yaml.safe_load(open('/opt/ros/jazzy/share/nav2_bringup/maps/warehouse.yaml'))
_img = cv2.imread('/opt/ros/jazzy/share/nav2_bringup/maps/' + _y['image'], cv2.IMREAD_GRAYSCALE)
_res = _y['resolution']; _ox, _oy = _y['origin'][:2]

def pose_free(x, y):
    r_cells = int(math.ceil(ROBOT_CLEAR / _res))
    c0 = int((x - _ox) / _res); r0 = _img.shape[0] - 1 - int((y - _oy) / _res)
    for dr in range(-r_cells, r_cells + 1):
        for dc in range(-r_cells, r_cells + 1):
            if dr*dr + dc*dc > r_cells*r_cells: continue
            r, c = r0 + dr, c0 + dc
            if not (0 <= r < _img.shape[0] and 0 <= c < _img.shape[1]) or _img[r, c] <= 250:
                return False
    return True

label = sys.argv[1]; px, py, adeg = map(float, sys.argv[2:5])
dmin, dmax, step = map(float, sys.argv[5:8]); csv = open(sys.argv[8], 'a')
N = 10; CENTER_TOL = 60  # px from image centre (320 wide)

def teleport(x, y, yaw):
    req = (f'name: "turtlebot4", position: {{x: {x}, y: {y}, z: 0.01}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
    subprocess.run(['gz', 'service', '-s', '/world/warehouse/set_pose', '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                   check=True, capture_output=True)

a = math.radians(adeg); yaw = math.atan2(-math.sin(a), -math.cos(a))
poses = []
d = dmax
while d >= dmin - 1e-6:
    x, y = px + d*math.cos(a), py + d*math.sin(a)
    poses.append((d, x, y, pose_free(x, y)))
    d = round(d - step, 3)
for d, x, y, ok in poses:
    if DRY or not ok:
        print(f'{label} d={d:4.1f} m pose ({x:7.2f}, {y:7.2f}, yaw {yaw:5.2f}) '
              f'{"free" if ok else "BLOCKED - skipped"}', flush=True)
if DRY: sys.exit(0)
if not all(ok for *_, ok in poses):
    print(f'{label}: some poses blocked; they are skipped', flush=True)

import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

class Rec(Node):
    def __init__(self):
        super().__init__('range_sweep')
        self.msgs = []
        self.create_subscription(Detection2DArray, '/detections', self.msgs.append, 10)

rclpy.init(); node = Rec()
for d, x, y, ok in poses:
    if not ok: continue
    teleport(x, y, yaw)
    t = time.monotonic()
    while time.monotonic() - t < 1.5: rclpy.spin_once(node, timeout_sec=0.05)
    node.msgs.clear()
    while len(node.msgs) < N: rclpy.spin_once(node, timeout_sec=0.1)
    hits, scores, heights = 0, [], []
    for m in node.msgs[:N]:
        best = None
        for det in m.detections:
            if abs(det.bbox.center.position.x - 160) <= CENTER_TOL:
                s = det.results[0].hypothesis.score
                if best is None or s > best[0]: best = (s, det.bbox.size_y)
        if best:
            hits += 1; scores.append(best[0]); heights.append(best[1])
        csv.write(f'{label},{d:.1f},{best[0] if best else 0:.3f},{best[1] if best else 0:.0f}\n')
    ms = sum(scores)/len(scores) if scores else 0
    mh = sum(heights)/len(heights) if heights else 0
    print(f'{label} d={d:4.1f} m  {hits:2d}/{N}  mean score {ms:.2f}  mean box h {mh:3.0f} px', flush=True)
csv.close(); node.destroy_node(); rclpy.shutdown()
