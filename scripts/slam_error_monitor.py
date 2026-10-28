#!/usr/bin/env python3
"""Measure SLAM localization error in the TurtleBot3 simulation (M3 test).

In this simulation /odom is ground truth (the diff-drive plugin's default odometry_source is
the world pose), so any change of the map -> odom transform from its first value is SLAM error.

Usage (development PC, with Parts 1 and 3 running, robot not yet moving):
  source ~/gas_response_robot/install/setup.bash
  python3 ~/gas_response_robot/scripts/slam_error_monitor.py /path/to/result.csv
Drive the robot, then press Ctrl+C: prints samples, distance, max position/yaw error.
The CSV has one row every 0.5 s (simulation time).
"""

import csv
import math
import signal
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SlamErrorMonitor(Node):
    def __init__(self, out_path):
        super().__init__('slam_error_monitor',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.ref = None
        self.last_xy = None
        self.distance = 0.0
        self.max_pos_err = 0.0
        self.max_yaw_err = 0.0
        self.samples = 0
        self.file = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['sim_t', 'robot_x', 'robot_y', 'dist', 'pos_err_m', 'yaw_err_deg'])
        self.create_timer(0.5, self.tick)

    def tick(self):
        try:
            map_odom = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            odom_base = self.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        except Exception:
            return
        t = map_odom.transform.translation
        cur = (t.x, t.y, yaw_of(map_odom.transform.rotation))
        if self.ref is None:
            self.ref = cur
        pos_err = math.hypot(cur[0] - self.ref[0], cur[1] - self.ref[1])
        d_yaw = cur[2] - self.ref[2]
        yaw_err = math.degrees(math.atan2(math.sin(d_yaw), math.cos(d_yaw)))

        bx = odom_base.transform.translation.x
        by = odom_base.transform.translation.y
        if self.last_xy is not None:
            self.distance += math.hypot(bx - self.last_xy[0], by - self.last_xy[1])
        self.last_xy = (bx, by)

        self.max_pos_err = max(self.max_pos_err, pos_err)
        self.max_yaw_err = max(self.max_yaw_err, abs(yaw_err))
        self.samples += 1
        stamp = map_odom.header.stamp.sec + map_odom.header.stamp.nanosec * 1e-9
        self.writer.writerow([f'{stamp:.2f}', f'{bx:.3f}', f'{by:.3f}', f'{self.distance:.2f}',
                              f'{pos_err:.4f}', f'{yaw_err:.3f}'])
        self.file.flush()

    def summary(self):
        return (f'samples={self.samples} distance_m={self.distance:.2f} '
                f'max_pos_err_m={self.max_pos_err:.4f} max_yaw_err_deg={self.max_yaw_err:.3f}')


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: slam_error_monitor.py <output.csv>')
    rclpy.init()
    node = SlamErrorMonitor(sys.argv[1])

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
