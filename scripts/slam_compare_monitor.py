#!/usr/bin/env python3
"""Compare two pose estimates with the simulator's true pose, on the same drive.

For Part 1 odom:=none (true pose only on /odom_ground_truth). Every Hector pose
(/slam_out_pose) is paired with the true pose of the same time, and at that time the TF
map -> base_footprint is looked up as well:

  - hector:  Hector's own scan-matching pose (no loop closure)
  - map:     the robot pose on the map used by Nav2 - with 3_slam_combined.launch.py this is
             SLAM Toolbox (on Hector odometry, with loop closure); with
             3_slam_hector.launch.py odom:=hector it equals Hector

Each estimate and the true pose are taken relative to their first value (the maps start at
the robot's start pose). Errors are written every 0.5 s (simulation time). Samples are
evaluated 1 s after their time, so that the TF of that moment has arrived (SLAM Toolbox
publishes map -> odom only after it has processed the scan).

Usage (development PC):
  python3 scripts/slam_compare_monitor.py /path/to/result.csv
Ctrl+C prints distance and max/final errors of both estimates.
"""

import bisect
import csv
import math
import signal
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative(ref, cur):
    dx, dy = cur[0] - ref[0], cur[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(cur[2] - ref[2]))


def error(ref_gt, gt, ref_est, est):
    g, e = relative(ref_gt, gt), relative(ref_est, est)
    return math.hypot(g[0] - e[0], g[1] - e[1]), abs(math.degrees(wrap(g[2] - e[2])))


class Monitor(Node):
    def __init__(self, out_path):
        super().__init__('slam_compare_monitor',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer(cache_time=Duration(seconds=30))
        TransformListener(self.tf, self)
        self.gt_t, self.gt_pose = [], []
        self.ref = None          # (gt, hector, map) at the first paired sample
        self.last_row_t = -1.0
        self.last_xy = None
        self.dist = 0.0
        self.max = {'hector': [0.0, 0.0], 'map': [0.0, 0.0]}
        self.final = {'hector': (0.0, 0.0), 'map': (0.0, 0.0)}
        self.file = open(out_path, 'w', newline='')
        self.w = csv.writer(self.file)
        self.w.writerow(['sim_t', 'true_x', 'true_y', 'dist_m', 'hector_pos_err_m',
                         'hector_yaw_err_deg', 'map_pos_err_m', 'map_yaw_err_deg'])
        self.create_subscription(Odometry, 'odom_ground_truth', self.on_gt, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, 'slam_out_pose', self.on_hector, 10)
        self.pending = []
        self.missed = 0
        self.create_timer(0.2, self.on_timer)

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt_t.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.gt_pose.append((p.position.x, p.position.y, yaw_of(p.orientation)))
        if len(self.gt_t) > 3000:
            del self.gt_t[:1000], self.gt_pose[:1000]

    def on_hector(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        i = bisect.bisect_left(self.gt_t, t)
        cands = [j for j in (i - 1, i) if 0 <= j < len(self.gt_t)]
        if not cands:
            return
        j = min(cands, key=lambda k: abs(self.gt_t[k] - t))
        if abs(self.gt_t[j] - t) > 0.02:
            return
        gt = self.gt_pose[j]
        hector = (msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation))
        self.pending.append((t, msg.header.stamp, gt, hector))

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.pending and now - self.pending[0][0] > 1.0:
            t, stamp, gt, hector = self.pending.pop(0)
            try:
                tr = self.tf.lookup_transform('map', 'base_footprint', Time.from_msg(stamp))
            except Exception:
                self.missed += 1
                continue
            m = (tr.transform.translation.x, tr.transform.translation.y,
                 yaw_of(tr.transform.rotation))
            self.evaluate(t, gt, hector, m)

    def evaluate(self, t, gt, hector, m):
        if self.ref is None:
            self.ref = (gt, hector, m)
        eh = error(self.ref[0], gt, self.ref[1], hector)
        em = error(self.ref[0], gt, self.ref[2], m)
        if self.last_xy is not None:
            self.dist += math.hypot(gt[0] - self.last_xy[0], gt[1] - self.last_xy[1])
        self.last_xy = gt[:2]
        for k, e in (('hector', eh), ('map', em)):
            self.max[k] = [max(self.max[k][0], e[0]), max(self.max[k][1], e[1])]
            self.final[k] = e
        if t - self.last_row_t >= 0.5:
            self.last_row_t = t
            self.w.writerow([f'{t:.2f}', f'{gt[0]:.3f}', f'{gt[1]:.3f}', f'{self.dist:.2f}',
                             f'{eh[0]:.4f}', f'{eh[1]:.3f}', f'{em[0]:.4f}', f'{em[1]:.3f}'])
            self.file.flush()

    def summary(self):
        return (f'distance_m={self.dist:.2f} tf_misses={self.missed} '
                f'hector: max {self.max["hector"][0]:.3f} m / {self.max["hector"][1]:.2f} deg, '
                f'final {self.final["hector"][0]:.3f} m / {self.final["hector"][1]:.2f} deg | '
                f'map: max {self.max["map"][0]:.3f} m / {self.max["map"][1]:.2f} deg, '
                f'final {self.final["map"][0]:.3f} m / {self.final["map"][1]:.2f} deg')


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: slam_compare_monitor.py <output.csv>')
    rclpy.init()
    node = Monitor(sys.argv[1])

    def stop(*_):
        print(node.summary(), flush=True)
        node.file.close()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
