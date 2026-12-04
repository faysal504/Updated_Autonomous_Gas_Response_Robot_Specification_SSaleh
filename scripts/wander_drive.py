#!/usr/bin/env python3
"""Drive the simulated robot around on its own (reactive wander) for a SLAM test.

Forward at LIN m/s while the way ahead is clear (with small random bends); otherwise turn in
place at ANG rad/s towards the side with more room until the way ahead is clear again. Runs for
DURATION s of simulation time, then stops the robot. The same SEED gives the same random bends,
so runs that differ only in speed can be compared.

Usage (development PC; Part 1 running, plus the SLAM part under test):
  python3 scripts/wander_drive.py <duration_s> [lin=0.20] [ang=1.0] [seed=1] [robot=waffle]
robot=gas_robot (Part 1 robot:=gas_robot): checks the room around the robot's whole outline,
see GasRobotWander.
"""
import math
import random
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def sector_min(scan, a0, a1):
    best = math.inf
    for i, r in enumerate(scan.ranges):
        a = math.atan2(math.sin(scan.angle_min + i * scan.angle_increment),
                       math.cos(scan.angle_min + i * scan.angle_increment))
        if a0 <= a <= a1 and math.isfinite(r) and r > scan.range_min:
            best = min(best, r)
    return best


class Wander(Node):
    def __init__(self, duration, lin, ang):
        super().__init__('wander_drive', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.duration, self.lin, self.ang = duration, lin, ang
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.scan = None
        self.start = None
        self.turning = 0          # 0 = forward, +1 left, -1 right
        self.curve = 0.0
        self.done = False
        self.create_timer(0.1, self.tick)

    def on_scan(self, msg):
        self.scan = msg

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0 or self.scan is None:
            return
        if self.start is None:
            self.start = now
            print(f'wander: start at sim t={now:.1f}', flush=True)
        cmd = Twist()
        if now - self.start > self.duration:
            self.pub.publish(cmd)
            self.done = True
            return
        front = sector_min(self.scan, -0.6, 0.6)
        left = sector_min(self.scan, 0.6, 1.6)
        right = sector_min(self.scan, -1.6, -0.6)
        if self.turning == 0:
            if front < 0.50 or min(left, right) < 0.22:
                self.turning = 1 if left > right else -1
            else:
                if random.random() < 0.02:
                    self.curve = random.uniform(-0.4, 0.4)
                cmd.linear.x = self.lin
                cmd.angular.z = self.curve
        if self.turning != 0:
            if front > 0.80 and min(left, right) > 0.25:
                self.turning = 0
                self.curve = 0.0
            else:
                cmd.angular.z = self.turning * self.ang
        self.pub.publish(cmd)


# The project robot (robot:=gas_robot, M5.9, D-015): outline seen from above in base_link [m]
# (convex, covers the CAD shape with >= 3 mm), LiDAR position, arm-base sector behind the LiDAR.
GAS_ROBOT_FOOTPRINT = [(-0.175, 0.0), (-0.15, -0.14), (0.35, -0.20), (0.372, -0.17),
                       (0.265, 0.035), (0.15, 0.142), (-0.15, 0.142)]
GAS_ROBOT_LIDAR = (0.226, 0.001)
GAS_ROBOT_MASK_DEG = (150.0, 210.0)


def outside_distance(p, poly):
    """Distance of p outside the convex CCW polygon (<= the true distance; < 0 inside)."""
    best = -math.inf
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        ex, ey = bx - ax, by - ay
        n = math.hypot(ex, ey)
        best = max(best, ((p[0] - ax) * ey - (p[1] - ay) * ex) / n)
    return best


class GasRobotWander(Wander):
    """Wander for the project robot: the LiDAR is 0.23 m in front of the turning centre and the
    arm and the rear stick out (0.41 m turning radius), so the free space is checked around the
    whole outline instead of around the LiDAR. Reads /scan_raw (the 0.25 m filter of /scan would
    hide obstacles close to the nose) and ignores readings inside the outline (the robot itself,
    Gazebo's false short readings) and in the arm-base sector.
      forward : while nothing is within FRONT m ahead of the outline
      turn    : in place towards the side with more room, only if nothing is within the turning
                circle (+ margin); otherwise
      back    : slowly backwards (at most BACK_S s) until the turning circle is free
    """
    FRONT, FRONT_FREE, TOUCH = 0.30, 0.45, 0.06
    TURN_R = 0.41 + 0.06
    BACK_V, BACK_S = 0.08, 3.0

    def __init__(self, duration, lin, ang):
        super().__init__(duration, lin, ang)
        self.create_subscription(LaserScan, 'scan_raw', self.on_raw, qos_profile_sensor_data)
        self.mode, self.back_until = 'forward', 0.0
        self.raw_pts = None

    def on_scan(self, msg):            # /scan is not used, only marks that scans arrive
        pass

    def on_raw(self, msg):
        pts = []
        lo, hi = GAS_ROBOT_MASK_DEG
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min:
                continue
            a = msg.angle_min + i * msg.angle_increment
            if lo <= math.degrees(a) % 360 <= hi:
                continue
            p = (GAS_ROBOT_LIDAR[0] + r * math.cos(a), GAS_ROBOT_LIDAR[1] + r * math.sin(a))
            d = outside_distance(p, GAS_ROBOT_FOOTPRINT)
            if d > 0.01:
                pts.append((p[0], p[1], d))
        self.raw_pts = pts
        self.scan = msg

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now == 0.0 or self.raw_pts is None:
            return
        if self.start is None:
            self.start = now
            print(f'wander (gas_robot): start at sim t={now:.1f}', flush=True)
        cmd = Twist()
        if now - self.start > self.duration:
            self.pub.publish(cmd)
            self.done = True
            return
        pts = self.raw_pts
        ahead = [d for x, y, d in pts if x > 0.1 and -0.23 < y < 0.17]
        front = min(ahead, default=math.inf)
        touch = min((d for _, _, d in pts), default=math.inf)
        turn_free = all(math.hypot(x, y) > self.TURN_R for x, y, _ in pts)
        left = min((d for x, y, d in pts if y > 0), default=math.inf)
        right = min((d for x, y, d in pts if y < 0), default=math.inf)

        if self.mode == 'forward' and (front < self.FRONT or touch < self.TOUCH):
            self.mode = 'turn' if turn_free else 'back'
            self.turning = 1 if left > right else -1
            self.back_until = now + self.BACK_S
        elif self.mode == 'turn':
            if front > self.FRONT_FREE and touch > self.TOUCH:
                self.mode, self.curve = 'forward', 0.0
            elif not turn_free:
                self.mode, self.back_until = 'back', now + self.BACK_S
        elif self.mode == 'back' and (turn_free or now > self.back_until):
            self.mode = 'turn'

        if self.mode == 'forward':
            if random.random() < 0.02:
                self.curve = random.uniform(-0.4, 0.4)
            cmd.linear.x = self.lin
            cmd.angular.z = self.curve
        elif self.mode == 'turn':
            cmd.angular.z = self.turning * self.ang
        else:
            rear = min((d for x, y, d in pts if x < -0.1), default=math.inf)
            cmd.linear.x = -self.BACK_V if rear > self.TOUCH else 0.0
        self.pub.publish(cmd)


def main():
    duration = float(sys.argv[1])
    lin = float(sys.argv[2]) if len(sys.argv) > 2 else 0.20
    ang = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    random.seed(int(sys.argv[4]) if len(sys.argv) > 4 else 1)
    robot = sys.argv[5] if len(sys.argv) > 5 else 'waffle'
    rclpy.init()
    node = (GasRobotWander if robot == 'gas_robot' else Wander)(duration, lin, ang)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        for _ in range(5):
            node.pub.publish(Twist())
        print('wander: stopped', flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
