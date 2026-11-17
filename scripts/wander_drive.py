#!/usr/bin/env python3
"""Drive the simulated robot around on its own (reactive wander) for a SLAM test.

Forward at LIN m/s while the way ahead is clear (with small random bends); otherwise turn in
place at ANG rad/s towards the side with more room until the way ahead is clear again. Runs for
DURATION s of simulation time, then stops the robot. The same SEED gives the same random bends,
so runs that differ only in speed can be compared.

Usage (development PC; Part 1 running, plus the SLAM part under test):
  python3 scripts/wander_drive.py <duration_s> [lin=0.20] [ang=1.0] [seed=1]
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


def main():
    duration = float(sys.argv[1])
    lin = float(sys.argv[2]) if len(sys.argv) > 2 else 0.20
    ang = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    random.seed(int(sys.argv[4]) if len(sys.argv) > 4 else 1)
    rclpy.init()
    node = Wander(duration, lin, ang)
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
