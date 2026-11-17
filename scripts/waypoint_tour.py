#!/usr/bin/env python3
"""Drive a tour through waypoints with Nav2 and record each leg (result, time).

Each waypoint is sent as a Nav2 goal, facing the next waypoint. Waypoints are given in world
coordinates and shifted into the map, which starts at the robot's start pose (heading 0) with
Hector or the combined SLAM (--map-starts-at). Keep consecutive waypoints within 10 m (the
global costmap is a 20 m rolling window).

Usage (development PC; Parts 1, 3 and 4 running, robot not moving):
  python3 scripts/waypoint_tour.py <out.csv> --map-starts-at <x> <y> <x1>,<y1> <x2>,<y2> ...
Example (big_building, start (-10, 0), once round the ring corridor and back):
  python3 scripts/waypoint_tour.py tour.csv --map-starts-at -10 0 \\
      -10,-6 -3,-6 4,-6 10,-6 10,0 10,6 3,6 -4,6 -10,6 -10,0
"""

import csv
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter

LEG_TIMEOUT_S = 120.0   # simulation seconds per leg


def main():
    a = sys.argv
    if len(a) < 6 or a[2] != '--map-starts-at':
        sys.exit(__doc__)
    out_path, ox, oy = a[1], float(a[3]), float(a[4])
    pts = [tuple(float(v) for v in p.split(',')) for p in a[5:]]
    goals = []
    for k, (x, y) in enumerate(pts):
        nx, ny = pts[k + 1] if k + 1 < len(pts) else (x + (x - pts[k - 1][0]), y + (y - pts[k - 1][1]))
        goals.append((x, y, math.atan2(ny - y, nx - x)))

    rclpy.init()
    nav = BasicNavigator(node_name='waypoint_tour')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    nav.waitUntilNav2Active(localizer='bt_navigator')
    while nav.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(nav, timeout_sec=0.1)

    rows = []
    with open(out_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['leg', 'world_x', 'world_y', 'result', 'time_s'])
        for k, (x, y, yaw) in enumerate(goals, 1):
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp = nav.get_clock().now().to_msg()
            p.pose.position.x, p.pose.position.y = x - ox, y - oy
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            t0 = nav.get_clock().now().nanoseconds * 1e-9
            print(f'leg {k}/{len(goals)}: to world ({x:.1f}, {y:.1f})', flush=True)
            nav.goToPose(p)
            while not nav.isTaskComplete():
                if nav.get_clock().now().nanoseconds * 1e-9 - t0 > LEG_TIMEOUT_S:
                    nav.cancelTask()
                    break
                time.sleep(0.2)
            res = nav.getResult()
            dt = nav.get_clock().now().nanoseconds * 1e-9 - t0
            name = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.FAILED: 'FAILED',
                    TaskResult.CANCELED: 'CANCELED'}.get(res, str(res))
            print(f'   {name} in {dt:.1f} s', flush=True)
            rows.append(name)
            w.writerow([k, x, y, name, f'{dt:.1f}'])
            f.flush()
    ok = sum(r == 'SUCCEEDED' for r in rows)
    print(f'TOUR DONE: {ok}/{len(rows)} legs succeeded', flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
