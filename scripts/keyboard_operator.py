#!/usr/bin/env python3
"""Play the human operator of the mapping run (M9.5, phase 1): drive the robot with the KEYBOARD
teleop program, as a person would, along a route through the place.

The script starts the same program a person uses,
  ros2 run turtlebot3_teleop teleop_keyboard
in a pseudo-terminal and types its keys (w / x faster / slower by 0.01 m/s, a / d turn
left / right by 0.1 rad/s, s stop). It decides which keys to press like a person looking at
RViz: the robot's pose on the map (TF map -> base_footprint, Hector) and the route's next
point; it turns in place when the point is far to the side, otherwise drives and steers; it
stops when the LiDAR sees something close in front. At "look" points it stops facing the
given direction for a few seconds (to let the camera read a code). At the end it presses s.

Usage (development PC; Part 1 robot:=gas_robot odom:=none, Part 3 Hector odom:=hector, Part 7):
  python3 scripts/keyboard_operator.py scripts/scenarios/m95_mapping_route.yaml
Route file: start [x, y] (world, = Part 1 x_pose / y_pose, heading 0) and points
  - {at: [x, y]}                      drive there
  - {at: [x, y], look_deg: 0, wait: 5} drive there, turn to look_deg (world), wait
Afterwards save the map and the code: ros2 service call /qr_mapper/save std_srvs/srv/Trigger

Option --guard <m> (simulation only): a person watching RViz stops when the laser scan no
longer lies on the map (the SLAM pose is lost). The script sees this from the simulator's true
pose (/odom_ground_truth, Part 1 odom:=none): when Hector's pose (/slam_out_pose, relative to
the start) is more than <m> metres off, it presses s, prints "MAP BROKEN" and exits with 3.
"""

import math
import os
import pty
import re
import select
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# teleop_keyboard ramps the speed: from 0.18 m/s it needed 3.6 s to stop and the robot drove
# circles, so the operator drives slower and waits to stand still before turning in place
DRIVE = 0.10        # [m/s] cruising speed the "operator" keeps
SLOW = 0.06         # [m/s] near the point
TURN = 0.25         # [rad/s] turning in place (Hector lost its pose in mapping tries 1-2)
FRONT_STOP = 0.30   # [m] stop when something is this close in front of the robot's front


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Keyboard:
    """The teleop_keyboard program in a pseudo-terminal; keys are typed into it."""

    def __init__(self):
        env = dict(os.environ, TURTLEBOT3_MODEL='waffle')
        self.master, slave = pty.openpty()
        self.proc = subprocess.Popen(
            ['ros2', 'run', 'turtlebot3_teleop', 'teleop_keyboard',
             '--ros-args', '-p', 'use_sim_time:=true'],
            stdin=slave, stdout=slave, stderr=slave, env=env, start_new_session=True)
        os.close(slave)
        self.v, self.w = 0.0, 0.0       # what the program says it is sending
        self.out = ''
        self.presses = 0

    def read(self):
        while select.select([self.master], [], [], 0)[0]:
            try:
                data = os.read(self.master, 4096).decode(errors='ignore')
            except OSError:
                return
            self.out += data
        found = re.findall(r'linear velocity ([-0-9.]+)\s+angular velocity ([-0-9.]+)',
                           self.out)
        if found:
            self.v, self.w = float(found[-1][0]), float(found[-1][1])
            self.out = self.out[-500:]

    def type(self, keys):
        """Tap the keys quickly one after the other (the program takes one per cycle)."""
        if keys:
            os.write(self.master, keys.encode())
            self.presses += len(keys)
            time.sleep(0.05 + 0.01 * len(keys))
        self.read()

    def set(self, v, w):
        """Press keys until the program sends (v, w)."""
        self.read()
        keys = ''
        cur_v, cur_w = self.v, self.w
        if (v == 0.0 and cur_v != 0.0) or (v == 0.0 and w == 0.0):
            if cur_v != 0.0 or cur_w != 0.0:
                keys = 's'                      # stop first, as a person would
            cur_v, cur_w = 0.0, 0.0
        dv = round((v - cur_v) / 0.01)
        dw = round((w - cur_w) / 0.1)
        keys += ('w' if dv > 0 else 'x') * abs(dv) + ('a' if dw > 0 else 'd') * abs(dw)
        self.type(keys)

    def close(self):
        if self.proc.poll() is not None:
            return
        self.type('s')
        time.sleep(0.5)
        try:
            os.killpg(self.proc.pid, 2)
            self.proc.wait(timeout=5)
        except Exception:
            pass


class Eyes(Node):
    """What the person sees in RViz: the robot on the map and the laser scan."""

    def __init__(self):
        super().__init__('keyboard_operator',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.front = float('inf')
        self.moving = (0.0, 0.0)        # what the keyboard program really sends (it ramps)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.truth0 = self.truth = self.slam = None
        self.create_subscription(Odometry, 'odom_ground_truth', self.on_truth, 10)
        self.create_subscription(PoseStamped, 'slam_out_pose', self.on_slam, 10)

    def on_cmd(self, msg):
        self.moving = (msg.linear.x, msg.angular.z)

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_slam(self, msg):
        self.slam = (msg.pose.position.x, msg.pose.position.y)

    def slam_error(self):
        """Hector's position error [m] against the true pose, both relative to the map's
        start (truth0 = the route's start in the world, heading 0; set by main)."""
        if self.truth0 is None or self.truth is None or self.slam is None:
            return 0.0
        x0, y0, a0 = self.truth0
        dx, dy = self.truth[0] - x0, self.truth[1] - y0
        c, s = math.cos(a0), math.sin(a0)
        tx, ty = c * dx + s * dy, -s * dx + c * dy
        return math.hypot(self.slam[0] - tx, self.slam[1] - ty)

    def on_scan(self, msg):
        r = np.asarray(msg.ranges)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min)
        # LiDAR 0.226 m ahead of the centre; robot front 0.372 m; half width about 0.22 m
        x, y = 0.226 + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        ahead = (x > 0.0) & (np.abs(y) < 0.25)
        self.front = float(np.min(x[ahead]) - 0.372) if np.any(ahead) else float('inf')

    def pose(self):
        t = self.tf.lookup_transform('map', 'base_footprint', Time())
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    args = sys.argv[1:]
    guard = None
    if '--guard' in args:
        i = args.index('--guard')
        guard = float(args[i + 1])
        del args[i:i + 2]
    if len(args) not in (1, 2):
        sys.exit('usage: keyboard_operator.py <route.yaml> [first point] [--guard <m>]')
    with open(args[0]) as f:
        route = yaml.safe_load(f)
    sx, sy = route['start']
    first = int(args[1]) if len(args) > 1 else 1             # continue from point N
    rclpy.init()
    eyes = Eyes()
    eyes.truth0 = (sx, sy, 0.0)     # the map starts where the route starts (Part 1 pose)
    while True:
        try:
            eyes.pose()
            break
        except Exception:
            eyes.spin_for(0.5)
    keys = Keyboard()
    eyes.spin_for(3.0)
    keys.read()
    t0 = time.time()
    driven = 0.0
    last = eyes.pose()
    try:
        for i, point in enumerate(route['points']):
            if i + 1 < first:
                continue
            gx, gy = point['at'][0] - sx, point['at'][1] - sy       # world -> map
            print(f'point {i + 1}/{len(route["points"])}: {point["at"]}', flush=True)
            started = time.time()
            blocked_since = None
            turning = False
            while True:
                eyes.spin_for(0.2)
                if guard is not None and eyes.slam_error() > guard:
                    keys.set(0.0, 0.0)
                    print(f'MAP BROKEN: the SLAM pose is {eyes.slam_error():.2f} m off '
                          f'(point {i + 1}, {time.time() - t0:.0f} s): stopped', flush=True)
                    keys.close()
                    sys.exit(3)
                x, y, yaw = eyes.pose()
                driven += math.hypot(x - last[0], y - last[1])
                last = (x, y, yaw)
                d = math.hypot(gx - x, gy - y)
                if d < 0.20:
                    break
                if time.time() - started > 180:
                    print('  could not reach it in 180 s: next point', flush=True)
                    break
                e = wrap(math.atan2(gy - y, gx - x) - yaw)
                # turn in place when far off (35 deg) and until nearly on course (12 deg): the
                # keyboard program ramps the turn, so stopping exactly at 20 deg overshot and
                # the robot turned left and right in turn
                if abs(e) > math.radians(35):
                    turning = True
                if turning and abs(e) < math.radians(12):
                    turning = False
                    keys.set(0.0, 0.0)
                    continue
                if turning:
                    if abs(eyes.moving[0]) > 0.01:              # still rolling: stop first
                        keys.set(0.0, 0.0)
                        continue
                    keys.set(0.0, math.copysign(TURN if abs(e) > 0.8 else 0.2, e))
                    continue
                if eyes.front < FRONT_STOP:
                    keys.set(0.0, 0.0)                         # something in front: stop
                    blocked_since = blocked_since or time.time()
                    if time.time() - blocked_since > 15:
                        print(f'  blocked in front ({eyes.front:.2f} m): next point', flush=True)
                        break
                    continue
                blocked_since = None
                v = DRIVE if d > 0.6 else SLOW
                w = max(-TURN, min(TURN, round(1.0 * e / 0.1) * 0.1))
                keys.set(v, w)
            keys.set(0.0, 0.0)
            if 'look_deg' in point:
                target = math.radians(point['look_deg'])
                while True:
                    eyes.spin_for(0.2)
                    e = wrap(target - eyes.pose()[2])
                    if abs(e) < math.radians(8):
                        break
                    keys.set(0.0, math.copysign(0.2 if abs(e) < 0.4 else TURN, e))
                keys.set(0.0, 0.0)
                print(f'  looking at {point["look_deg"]} deg for {point.get("wait", 5)} s',
                      flush=True)
                eyes.spin_for(float(point.get('wait', 5)))
    finally:
        keys.close()
    print(f'done: {driven:.1f} m in {time.time() - t0:.0f} s, {keys.presses} key presses',
          flush=True)
    eyes.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
