#!/usr/bin/env python3
"""Remove LiDAR readings that belong to the robot itself (or to Gazebo's false short readings).

Reads  /scan_raw (sensor_msgs/LaserScan from the LiDAR)
Sends  /scan     the same scan; removed readings become +inf (no return)

Two ways to decide what is "the robot itself":

1. By distance (TurtleBot3 Waffle, default): every reading closer than `min_range` (0.25 m) is
   removed and range_min is raised to `min_range`. Readings within about 0.25 m of the LiDAR lie
   inside or right at the Waffle's body; in the simulation Gazebo's ray sensor also returns false
   readings of 0.07-0.24 m in small worlds when the range is 12 m (decision D-013).

2. By outline (the project robot, robot:=gas_robot, M5.9, D-015): `footprint` is the robot's
   outline seen from above in base_link and `lidar_xy` the LiDAR position in base_link. A
   reading is removed when its point lies inside the outline grown by `footprint_margin`
   (0.03 m). Its LiDAR sits at the front, so a 0.25 m circle would hide obstacles up to 0.22 m
   in front of the robot. Measured in turtlebot3_world (120 s of wandering, 1200 scans): of the
   false short readings only 1 lay outside the outline, 1 cm outside it - the 0.03 m margin
   removes it. Use min_range 0.05 (the C1 minimum) with this mode.

In both modes `blocked_sector_deg` [from, to] (default [0, 0] = none) removes every reading in a
sector at any distance. Angles in the LiDAR frame, 0 = forward, 90 = left, counter-clockwise;
`from` > `to` wraps through 0. For gas_robot: [150, 210], the SO-101 arm base right behind the
LiDAR, at its height (the moving arm itself is always above the scan plane, not masked).

Parameters: min_range [m], blocked_sector_deg [deg, deg], footprint (string
"[[x, y], ...]", convex, counter-clockwise; "" = off), lidar_xy [m, m], footprint_margin [m].
"""

import ast
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def outside_distance(x, y, poly):
    """Distance of (x, y) outside the convex counter-clockwise polygon (< 0 inside)."""
    best = -math.inf
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        ex, ey = bx - ax, by - ay
        best = max(best, ((x - ax) * ey - (y - ay) * ex) / math.hypot(ex, ey))
    return best


class ScanBodyFilter(Node):
    def __init__(self):
        super().__init__('scan_body_filter')
        self.min_range = float(self.declare_parameter('min_range', 0.25).value)
        sector = [float(a) for a in
                  self.declare_parameter('blocked_sector_deg', [0.0, 0.0]).value]
        if len(sector) != 2:
            raise ValueError('blocked_sector_deg needs two angles [from, to] in degrees')
        self.sector = None if sector[0] == sector[1] else (sector[0] % 360, sector[1] % 360)
        text = str(self.declare_parameter('footprint', '').value).strip()
        self.footprint = [tuple(map(float, p)) for p in ast.literal_eval(text)] if text else None
        self.lidar_xy = [float(v) for v in self.declare_parameter('lidar_xy', [0.0, 0.0]).value]
        self.margin = float(self.declare_parameter('footprint_margin', 0.03).value)
        self.mask = None    # per-reading True = always removed; built for the first scan
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f'min_range {self.min_range} m, blocked sector '
            + (f'{self.sector[0]:.0f}..{self.sector[1]:.0f} deg' if self.sector else 'none')
            + (f', outline of {len(self.footprint)} points + {self.margin} m, LiDAR at '
               f'{self.lidar_xy}' if self.footprint else ''))

    def in_sector(self, deg):
        lo, hi = self.sector
        return lo <= deg <= hi if lo <= hi else (deg >= lo or deg <= hi)

    def build(self, msg):
        n = len(msg.ranges)
        angles = [msg.angle_min + i * msg.angle_increment for i in range(n)]
        self.cos = [math.cos(a) for a in angles]
        self.sin = [math.sin(a) for a in angles]
        self.mask = [bool(self.sector) and self.in_sector(math.degrees(a) % 360) for a in angles]
        if self.footprint:
            # longest distance from the LiDAR to the grown outline: beyond it no point is inside
            lx, ly = self.lidar_xy
            self.reach = max(math.hypot(x - lx, y - ly) for x, y in self.footprint) + self.margin

    def on_scan(self, msg):
        inf = float('inf')
        if self.mask is None or len(self.mask) != len(msg.ranges):
            self.build(msg)
        out = list(msg.ranges)
        lx, ly = self.lidar_xy
        for i, r in enumerate(out):
            if r < self.min_range or self.mask[i]:
                out[i] = inf
            elif self.footprint and r < self.reach and outside_distance(
                    lx + r * self.cos[i], ly + r * self.sin[i], self.footprint) < self.margin:
                out[i] = inf
        msg.ranges = out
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
