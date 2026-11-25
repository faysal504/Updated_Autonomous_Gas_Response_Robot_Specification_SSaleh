#!/usr/bin/env python3
"""Remove LiDAR readings that are too close to belong to anything but the robot itself.

Reads  /scan_raw (sensor_msgs/LaserScan from the LiDAR)
Sends  /scan     the same scan; every reading closer than `min_range` becomes +inf (no return)
                 and range_min is raised to `min_range`

Why: readings within about 0.25 m of the LiDAR lie inside or right at the robot's own body.
On the real robot they come from the chassis and the SO-101 arm; in the simulation, Gazebo's
ray sensor returns false readings of about 0.13 m in small worlds when the range is 12 m
(decision D-013). Nav2 keeps the robot at least ~0.3 m from obstacles anyway.

Parameters: min_range (0.25 m). The false readings reach 0.24 m (noise included); the robot
body reaches 0.21 m from the LiDAR (rear corners).
  blocked_sector_deg [from, to] (default [0, 0] = none): every reading in this sector becomes
  +inf, at any distance. Angles in the LiDAR frame, 0 = forward, 90 = left, counter-clockwise;
  `from` > `to` wraps through 0. For the project robot (robot:=gas_robot, M5.9, D-015):
  [150, 210], the SO-101 arm base right behind the LiDAR, at its height. The moving arm itself
  is always above the scan plane, so it is not masked.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanBodyFilter(Node):
    def __init__(self):
        super().__init__('scan_body_filter')
        self.min_range = float(self.declare_parameter('min_range', 0.25).value)
        sector = [float(a) for a in
                  self.declare_parameter('blocked_sector_deg', [0.0, 0.0]).value]
        if len(sector) != 2:
            raise ValueError('blocked_sector_deg needs two angles [from, to] in degrees')
        self.sector = None if sector[0] == sector[1] else (sector[0] % 360, sector[1] % 360)
        self.mask = None    # per-reading True = inside the sector; built for the first scan
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f'min_range {self.min_range} m, blocked sector '
            + (f'{self.sector[0]:.0f}..{self.sector[1]:.0f} deg' if self.sector else 'none'))

    def in_sector(self, deg):
        lo, hi = self.sector
        return lo <= deg <= hi if lo <= hi else (deg >= lo or deg <= hi)

    def on_scan(self, msg):
        inf = float('inf')
        n = len(msg.ranges)
        if self.sector and (self.mask is None or len(self.mask) != n):
            self.mask = [self.in_sector(
                math.degrees(msg.angle_min + i * msg.angle_increment) % 360) for i in range(n)]
        if self.sector:
            msg.ranges = [inf if (r < self.min_range or m) else r
                          for r, m in zip(msg.ranges, self.mask)]
        else:
            msg.ranges = [inf if r < self.min_range else r for r in msg.ranges]
        msg.range_min = max(msg.range_min, self.min_range)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanBodyFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
