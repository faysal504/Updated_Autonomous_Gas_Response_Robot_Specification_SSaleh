#!/usr/bin/env python3
"""Measure Hector's pose error against the simulator's true pose (simulation without odometry).

For Part 1 odom:=none: Gazebo publishes the true pose only on /odom_ground_truth and Hector is
the robot's only pose source. Each Hector pose (/slam_out_pose) is paired with the true pose of
the same time; both are taken relative to their first value (Hector's map starts at the robot's
start pose), and the difference is Hector's error.

Usage (development PC; Part 1 odom:=none and Part 3 Hector odom:=hector running):
  python3 scripts/hector_error_monitor.py /path/to/result.csv
Press Ctrl+C to stop: prints samples, distance, max position/heading error.
Same CSV columns as slam_error_monitor.py, one row every 0.5 s (simulation time).
"""

import bisect
import csv
import math
import signal
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def relative(ref, cur):
    """Pose cur expressed in the frame of pose ref; poses are (x, y, yaw)."""
    dx, dy = cur[0] - ref[0], cur[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(cur[2] - ref[2]))


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class HectorErrorMonitor(Node):
    def __init__(self, out_path):
        super().__init__('hector_error_monitor',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.gt_t, self.gt_pose = [], []
        self.ref_gt = self.ref_h = None
        self.last_row_t = -1.0
        self.last_xy = None
        self.distance = self.max_pos_err = self.max_yaw_err = 0.0
        self.samples = 0
        self.file = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['sim_t', 'robot_x', 'robot_y', 'dist', 'pos_err_m', 'yaw_err_deg'])
        self.create_subscription(Odometry, 'odom_ground_truth', self.on_gt, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, 'slam_out_pose', self.on_hector, 10)

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt_t.append(stamp_s(msg))
        self.gt_pose.append((p.position.x, p.position.y, yaw_of(p.orientation)))
        if len(self.gt_t) > 3000:
            del self.gt_t[:1000], self.gt_pose[:1000]

    def on_hector(self, msg):
        t = stamp_s(msg)
        i = bisect.bisect_left(self.gt_t, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.gt_t) and (best is None or
                                            abs(self.gt_t[j] - t) < abs(self.gt_t[best] - t)):
                best = j
        if best is None or abs(self.gt_t[best] - t) > 0.02:
            return
        gt = self.gt_pose[best]
        h = (msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation))
        if self.ref_gt is None:
            self.ref_gt, self.ref_h = gt, h
        g_rel, h_rel = relative(self.ref_gt, gt), relative(self.ref_h, h)
        pos_err = math.hypot(g_rel[0] - h_rel[0], g_rel[1] - h_rel[1])
        yaw_err = math.degrees(wrap(g_rel[2] - h_rel[2]))
        if self.last_xy is not None:
            self.distance += math.hypot(gt[0] - self.last_xy[0], gt[1] - self.last_xy[1])
        self.last_xy = gt[:2]
        self.max_pos_err = max(self.max_pos_err, pos_err)
        self.max_yaw_err = max(self.max_yaw_err, abs(yaw_err))
        if t - self.last_row_t >= 0.5:
            self.last_row_t = t
            self.samples += 1
            self.writer.writerow([f'{t:.2f}', f'{gt[0]:.3f}', f'{gt[1]:.3f}', f'{self.distance:.2f}',
                                  f'{pos_err:.4f}', f'{yaw_err:.3f}'])
            self.file.flush()

    def summary(self):
        return (f'samples={self.samples} distance_m={self.distance:.2f} '
                f'max_pos_err_m={self.max_pos_err:.4f} max_yaw_err_deg={self.max_yaw_err:.3f}')


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: hector_error_monitor.py <output.csv>')
    rclpy.init()
    node = HectorErrorMonitor(sys.argv[1])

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
