#!/usr/bin/env python3
"""M4 acceptance test: repeated Nav2 goals, failure detection, return to the saved start pose.

Sequence:
  1. Save the robot's start pose on the map (as the mission does once localization is valid).
  2. Send each goal in GOALS in turn; record result, time and final distance to the goal.
     Goals marked expect='fail' are unreachable on purpose: the test passes only if Nav2
     reports failure for them (it must not claim success).
  3. Return to the saved start pose.
  4. Print a results table and write it to a CSV file.

Usage (development PC; Parts 1, 3 and 4 running in turtlebot3_world, robot not moving):
  cd ~/gas_response_robot && source install/setup.bash
  python3 scripts/nav_goal_test.py test_results/m4/<name>.csv

Goals are map coordinates for turtlebot3_world: pillars at x, y in {-1.1, 0, 1.1}, inside a
hexagonal wall about 2.5 m from the centre. The map frame matches the Gazebo world here,
because simulated odometry starts at the true pose and SLAM starts map = odom.
"""

import csv
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformListener

# name, x [m], y [m], final heading [deg], expected outcome
GOALS = [
    ('between_pillars_SE', 0.55, -0.55, 0.0, 'succeed'),
    ('east_side', 1.8, 0.0, 90.0, 'succeed'),
    ('north_side', 0.0, 1.7, 180.0, 'succeed'),
    ('west_side', -1.6, 0.55, -90.0, 'succeed'),
    ('south_side', 0.0, -1.7, 0.0, 'succeed'),
    ('inside_centre_pillar', 0.0, 0.0, 0.0, 'fail'),
]

GOAL_TIMEOUT_S = 120.0   # simulation seconds before a goal is cancelled and counted as failed


def make_pose(nav, x, y, yaw_deg):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    yaw = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def robot_pose(nav, tf_buffer, timeout_s=10.0):
    """Robot (x, y, yaw_deg) on the map, or None if TF is not available."""
    end = nav.get_clock().now() + Duration(seconds=timeout_s)
    while rclpy.ok() and nav.get_clock().now() < end:
        rclpy.spin_once(nav, timeout_sec=0.1)
        try:
            t = tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            continue
        q = t.transform.rotation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        return t.transform.translation.x, t.transform.translation.y, yaw
    return None


def run_goal(nav, tf_buffer, name, x, y, yaw_deg, expect):
    start = nav.get_clock().now()
    accepted = nav.goToPose(make_pose(nav, x, y, yaw_deg))
    timed_out = False
    if accepted:
        while not nav.isTaskComplete():
            if (nav.get_clock().now() - start).nanoseconds * 1e-9 > GOAL_TIMEOUT_S:
                nav.cancelTask()
                timed_out = True
                break
        result = nav.getResult()
    else:
        result = TaskResult.FAILED
    elapsed = (nav.get_clock().now() - start).nanoseconds * 1e-9

    pose = robot_pose(nav, tf_buffer)
    dist = math.hypot(pose[0] - x, pose[1] - y) if pose else float('nan')
    reached = result == TaskResult.SUCCEEDED and not timed_out
    passed = reached if expect == 'succeed' else not reached
    outcome = 'TIMEOUT' if timed_out else result.name
    print(f'  {name:22s} expect={expect:7s} result={outcome:9s} time={elapsed:6.1f}s '
          f'dist_to_goal={dist:5.2f}m -> {"PASS" if passed else "FAIL"}', flush=True)
    return [name, f'{x:.2f}', f'{y:.2f}', f'{yaw_deg:.0f}', expect, outcome,
            f'{elapsed:.1f}', f'{dist:.3f}', 'PASS' if passed else 'FAIL']


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: nav_goal_test.py <output.csv>')

    rclpy.init()
    nav = BasicNavigator(node_name='nav_goal_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)

    # SLAM Toolbox is not a lifecycle node in Humble, so wait for bt_navigator only.
    nav._waitForNodeToActivate('bt_navigator')

    start_pose = robot_pose(nav, tf_buffer, timeout_s=30.0)
    if start_pose is None:
        sys.exit('No map -> base_footprint transform: is SLAM (Part 3) running?')
    print(f'Saved start pose: x={start_pose[0]:.2f} y={start_pose[1]:.2f} '
          f'yaw={start_pose[2]:.0f} deg', flush=True)

    rows = []
    for goal in GOALS:
        rows.append(run_goal(nav, tf_buffer, *goal))
    rows.append(run_goal(nav, tf_buffer, 'return_to_start', *start_pose, 'succeed'))

    with open(sys.argv[1], 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['goal', 'x', 'y', 'yaw_deg', 'expect', 'result', 'time_s',
                         'dist_to_goal_m', 'verdict'])
        writer.writerows(rows)

    passed = sum(1 for r in rows if r[-1] == 'PASS')
    print(f'\n{passed}/{len(rows)} checks passed. Results: {sys.argv[1]}', flush=True)
    nav.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if passed == len(rows) else 1)


if __name__ == '__main__':
    main()
