#!/usr/bin/env python3
"""Measure how long Nav2's global planner takes, without moving the robot.

For each goal (world coordinates, shifted into the map, which starts at the robot's start
pose) it asks the planner server for a path from the robot's current pose
(ComputePathToPose) a few times and prints the time, success and path length.

Usage (development PC; Parts 1, 3 and 4 running, robot standing still):
  python3 scripts/plan_timing.py --map-starts-at <sx> <sy> [--repeat 3] -- <x1>,<y1> <x2>,<y2> ...
("--" lets the goals start with a minus sign.)
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.parameter import Parameter


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map-starts-at', nargs=2, type=float, required=True)
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('goals', nargs='+')
    a = ap.parse_args()
    sx, sy = a.map_starts_at
    rclpy.init()
    nav = BasicNavigator(node_name='plan_timing')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    nav.waitUntilNav2Active(localizer='bt_navigator')
    start = PoseStamped()
    start.header.frame_id = 'map'
    for g in a.goals:
        gx, gy = (float(v) for v in g.split(','))
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = gx - sx, gy - sy
        goal.pose.orientation.w = 1.0
        for k in range(a.repeat):
            t0 = time.monotonic()
            path = nav.getPath(start, goal, use_start=False)
            dt = time.monotonic() - t0
            if path is None or not path.poses:
                print(f'goal ({gx}, {gy}) try {k + 1}: FAILED after {dt:.2f} s', flush=True)
                continue
            pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
            length = sum(math.hypot(b[0] - c[0], b[1] - c[1]) for c, b in zip(pts, pts[1:]))
            print(f'goal ({gx}, {gy}) try {k + 1}: OK in {dt:.2f} s, path {length:.1f} m',
                  flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
