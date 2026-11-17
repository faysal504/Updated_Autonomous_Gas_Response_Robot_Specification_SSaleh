#!/usr/bin/env python3
"""M5.5 test: send one goal that the robot has not seen yet and watch how it gets there.

Before sending, the script reads the SLAM map and reports what the robot knows about the goal
cell: "unknown" (inside the map, never seen), "outside the map", "free" or "occupied".
Then it sends the goal to Nav2 and prints the same status lines as nav_goal_test.py
(position, distance remaining, recoveries, nearest obstacle, STUCK).

Usage (development PC; Parts 1, 3 and 4 running, robot not moving, fresh start):
  cd ~/gas_response_robot && source install/setup.bash
  python3 scripts/goal_in_unknown_test.py <x> <y> <expect> <output.csv>
    <x> <y>     goal on the map [m]
    <expect>    succeed | fail   (fail = the goal is unreachable on purpose)
  With Hector SLAM add  --map-starts-at <world_x> <world_y>  (the robot's world start pose,
  heading 0): the goal is given in world coordinates and shifted into Hector's map, which
  starts at the robot's start pose.

The result row and the pose trail are written like in nav_goal_test.py, with two extra
columns: what was known about the goal cell before the run, and the distance driven.
"""

import csv
import math
import sys
import time

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

import nav_goal_test as base   # same folder: status lines, stuck detection, result row


def goal_knowledge(grid, x, y):
    """What the SLAM map says about the cell that contains (x, y)."""
    col = int((x - grid.info.origin.position.x) / grid.info.resolution)
    row = int((y - grid.info.origin.position.y) / grid.info.resolution)
    if not (0 <= col < grid.info.width and 0 <= row < grid.info.height):
        return 'outside the map'
    value = grid.data[row * grid.info.width + col]
    if value < 0:
        return 'unknown'
    return 'occupied' if value > 50 else 'free'


def main():
    if (len(sys.argv) not in (5, 8) or sys.argv[3] not in ('succeed', 'fail')
            or (len(sys.argv) == 8 and sys.argv[5] != '--map-starts-at')):
        sys.exit('usage: goal_in_unknown_test.py <x> <y> <succeed|fail> <output.csv> '
                 '[--map-starts-at <world_x> <world_y>]')
    x, y, expect, out_path = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3], sys.argv[4]
    if len(sys.argv) == 8:
        ox, oy = float(sys.argv[6]), float(sys.argv[7])
        print(f'Goal ({x:.2f}, {y:.2f}) in world coordinates -> ({x - ox:.2f}, {y - oy:.2f}) '
              f'in the map (map starts at world ({ox:.2f}, {oy:.2f}))', flush=True)
        x, y = x - ox, y - oy
    trail_path = out_path[:-4] + '_trail.csv' if out_path.endswith('.csv') else out_path + '_trail'

    rclpy.init()
    nav = BasicNavigator(node_name='goal_in_unknown_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)
    nav.create_subscription(LaserScan, 'scan', base.on_scan, qos_profile_sensor_data)
    latest = {}
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    nav.create_subscription(OccupancyGrid, 'map', lambda m: latest.__setitem__('map', m), map_qos)

    base.wait_for_nav2(nav)
    while rclpy.ok() and nav.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(nav, timeout_sec=0.1)
    end = time.monotonic() + 15.0
    while rclpy.ok() and 'map' not in latest and time.monotonic() < end:
        rclpy.spin_once(nav, timeout_sec=0.1)
    if 'map' not in latest:
        sys.exit('No /map received: is SLAM (Part 3) running?')

    start = base.robot_pose(nav, tf_buffer, timeout_s=30.0)
    if start is None:
        sys.exit('No map -> base_footprint transform: is SLAM (Part 3) running?')
    grid = latest['map']
    known = goal_knowledge(grid, x, y)
    straight = math.hypot(x - start[0], y - start[1])
    print(f'Start pose: ({start[0]:.2f}, {start[1]:.2f}). Goal: ({x:.2f}, {y:.2f}), '
          f'{straight:.2f} m away in a straight line.', flush=True)
    print(f'Map at start: {grid.info.width * grid.info.resolution:.1f} m x '
          f'{grid.info.height * grid.info.resolution:.1f} m. Goal cell before the run: '
          f'{known.upper()}.', flush=True)

    # Distance driven, sampled while the goal runs.
    driven = {'d': 0.0, 'last': start[:2]}

    def track():
        pose = base.pose_now(tf_buffer)
        if pose:
            step = math.hypot(pose[0] - driven['last'][0], pose[1] - driven['last'][1])
            if step > 0.02:
                driven['d'] += step
                driven['last'] = pose[:2]
    nav.create_timer(0.2, track)

    interrupted = False
    row = None
    with open(trail_path, 'w', newline='') as trail_file:
        trail = csv.writer(trail_file)
        trail.writerow(base.TRAIL_HEADER)
        try:
            row = base.run_goal(nav, tf_buffer, trail, 'goal_in_unknown', x, y, 0.0, expect)
        except KeyboardInterrupt:
            interrupted = True
            print('\nInterrupted: cancelling the goal ...', flush=True)
            try:
                nav.cancelTask()
            except Exception as exc:
                print(f'  cancel not confirmed: {exc}', flush=True)

    if row:
        with open(out_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(base.HEADER + ['goal_cell_before', 'straight_line_m', 'driven_m'])
            writer.writerow(row + [known, f'{straight:.2f}', f'{driven["d"]:.2f}'])
        print(f'\nGoal cell before the run: {known}. Straight line {straight:.2f} m, '
              f'driven {driven["d"]:.2f} m. Verdict: {row[-1]}. Results: {out_path}', flush=True)
    nav.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if row and row[-1] == 'PASS' and not interrupted else 1)


if __name__ == '__main__':
    main()
