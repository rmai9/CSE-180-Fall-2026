"""Measure how old the map <- base_link transform that a node reads is.

The age depends on how the node is spun, so there are two read patterns:

  continuous  spin once per iteration and read at ~20 Hz (an ordinary subscriber)
  spin-some   sleep 100 ms, spin_once(0), read -- what src/search.cpp does between
              Navigator::IsTaskComplete() calls inside wait_for_task()

Run one of each beside each other while something changes quickly (a Spin goal is the
clearest signal: the yaw moves ~1.57 rad in ~2 s) and compare the `stamp` column of the
two CSVs for the same `t`. The difference is the age the read pattern adds. Measured on
the container this stage used: 1.46 s of sim time, about 2.2 s of wall clock, arriving
in catches-up bursts rather than smoothly.

Columns: wall-clock seconds, map-frame x / y / yaw from TF, the stamp of the transform
that was read, and the map -> odom translation for reference (it churns as AMCL
re-anchors, which is normal and does not move the composed pose).
"""
import argparse
import csv
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros


class Probe(Node):
    def __init__(self, output):
        super().__init__('tf_pose_lag_probe')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self, spin_thread=False)
        self.file = open(output, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['t', 'x', 'y', 'yaw', 'stamp', 'map_odom_x', 'map_odom_y'])

    def read(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_link', Time())
            mo = self.buf.lookup_transform('map', 'odom', Time())
        except Exception:  # noqa: BLE001 - any tf2 lookup failure just skips the sample
            return
        q = tr.transform.rotation
        self.writer.writerow([
            round(self.get_clock().now().nanoseconds / 1e9, 3),
            round(tr.transform.translation.x, 4),
            round(tr.transform.translation.y, 4),
            round(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), 4),
            round(tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9, 3),
            round(mo.transform.translation.x, 4),
            round(mo.transform.translation.y, 4),
        ])
        self.file.flush()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=('continuous', 'spin-some'), required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--duration', type=float, default=45.0)
    args = parser.parse_args()

    rclpy.init()
    node = Probe(args.output)
    end = time.time() + args.duration
    while time.time() < end:
        if args.mode == 'spin-some':
            time.sleep(0.1)                 # Navigator::IsTaskComplete() blocks for 100 ms
            rclpy.spin_once(node, timeout_sec=0)
        else:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.read()
    node.file.close()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
