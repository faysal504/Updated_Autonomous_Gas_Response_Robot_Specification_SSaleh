#!/usr/bin/env python3
"""M4 acceptance test: repeated Nav2 goals, failure detection, return to the saved start pose.

Sequence:
  1. Save the robot's start pose on the map (as the mission does once localization is valid).
  2. Send each goal in GOALS in turn; record result, time and final distance to the goal.
     Goals marked expect='fail' are unreachable on purpose: the test passes only if Nav2
     reports failure for them (it must not claim success).
  3. Return to the saved start pose.
  4. Print a results table and write it to a CSV file (rewritten after every goal, so an
     interrupted run keeps its results).

While a goal is active the script prints a status line every few seconds (position, distance
remaining, Nav2 recovery count, nearest LiDAR obstacle) and a STUCK line when the robot has
not moved or turned for a while. Every status sample is also written to <name>_trail.csv.
A Nav2 "succeeded" is accepted only if the robot really is within DIST_TOL_M of the goal;
otherwise the result is FALSE_SUCCESS. Ctrl+C cancels the active goal and saves the results.

Usage (development PC; Parts 1, 3 and 4 running in turtlebot3_world, robot not moving):
  cd ~/gas_response_robot && source install/setup.bash
  python3 scripts/nav_goal_test.py test_results/m4/<name>.csv
With Hector SLAM (its map starts at the robot's start pose, not at the world origin), give the
world start pose so the world-coordinate goals below are converted (start heading must be 0,
as spawned by Part 1):
  python3 scripts/nav_goal_test.py <name>.csv --map-starts-at -2.0 -0.5

Goals are map coordinates for turtlebot3_world: pillars at x, y in {-1.1, 0, 1.1}, inside a
hexagonal wall about 2.5 m from the centre. The map frame matches the Gazebo world here,
because simulated odometry starts at the true pose and SLAM starts map = odom.
"""

import csv
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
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
DIST_TOL_M = 0.30        # Nav2 goal tolerance is 0.25 m; a "success" farther away is not accepted
STATUS_PERIOD_S = 3.0    # simulation seconds between status lines
STUCK_AFTER_S = 6.0      # no movement for this long (simulation seconds) -> STUCK line
STUCK_MOVE_M = 0.05      # "no movement" = moved less than this ...
STUCK_TURN_DEG = 10.0    # ... and turned less than this

HEADER = ['goal', 'x', 'y', 'yaw_deg', 'expect', 'result', 'time_s', 'dist_to_goal_m',
          'recoveries', 'stuck_events', 'min_obstacle_m', 'verdict']
TRAIL_HEADER = ['goal', 't_s', 'x', 'y', 'yaw_deg', 'dist_remaining_m', 'recoveries',
                'nearest_obstacle_m', 'obstacle_bearing_deg', 'stuck']

scan_state = {'dist': float('nan'), 'bearing': float('nan')}


def on_scan(msg):
    """Keep the nearest LiDAR return and its direction (0 = ahead, +90 = left)."""
    best, best_i = float('inf'), -1
    for i, r in enumerate(msg.ranges):
        if msg.range_min < r < msg.range_max and r < best:
            best, best_i = r, i
    if best_i >= 0:
        bearing = math.degrees(msg.angle_min + best_i * msg.angle_increment)
        scan_state['dist'] = best
        scan_state['bearing'] = (bearing + 180.0) % 360.0 - 180.0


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


def pose_now(tf_buffer):
    """Latest robot (x, y, yaw_deg) on the map without waiting, or None."""
    try:
        t = tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    except Exception:
        return None
    q = t.transform.rotation
    yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    return t.transform.translation.x, t.transform.translation.y, yaw


def robot_pose(nav, tf_buffer, timeout_s=10.0):
    """Robot (x, y, yaw_deg) on the map, or None if TF is not available."""
    # Wall-clock timeout: the node's simulation clock may still read 0 right after start-up,
    # and a deadline computed from it would already be in the past once /clock arrives.
    end = time.monotonic() + timeout_s
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(nav, timeout_sec=0.1)
        pose = pose_now(tf_buffer)
        if pose:
            return pose
    return None


def wait_for_nav2(nav):
    """Wait until bt_navigator is active.

    BasicNavigator._waitForNodeToActivate waits for the answer without a timeout; if the first
    answer is lost (it can be, right after the service is discovered) the script hangs
    silently. Here every request has a timeout and is repeated.
    """
    client = nav.create_client(GetState, 'bt_navigator/get_state')
    print('Waiting for Nav2 (bt_navigator) ...', flush=True)
    while not client.wait_for_service(timeout_sec=2.0):
        print('  bt_navigator not found yet: is Part 4 running?', flush=True)
    while rclpy.ok():
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(nav, future, timeout_sec=2.0)
        if future.done() and future.result() is not None:
            state = future.result().current_state.label
            if state == 'active':
                print('Nav2 is active.', flush=True)
                return
            print(f'  bt_navigator state: {state}, waiting ...', flush=True)
        else:
            future.cancel()
            print('  no answer from bt_navigator yet, asking again ...', flush=True)
        time.sleep(0.5)


def run_goal(nav, tf_buffer, trail, name, x, y, yaw_deg, expect):
    def sim_s():
        return (nav.get_clock().now() - start).nanoseconds * 1e-9

    print(f'\n--> {name}: goal ({x:.2f}, {y:.2f}), expected to {expect}', flush=True)
    start = nav.get_clock().now()
    accepted = nav.goToPose(make_pose(nav, x, y, yaw_deg))
    timed_out = False
    recoveries = stuck_events = 0
    min_obstacle = float('inf')
    last_status = 0.0
    anchor, anchor_t, stuck_now = None, 0.0, False
    if accepted:
        while not nav.isTaskComplete():
            now = sim_s()
            if now > GOAL_TIMEOUT_S:
                nav.cancelTask()
                timed_out = True
                break
            pose = pose_now(tf_buffer)
            if pose is None:
                continue
            min_obstacle = min(min_obstacle, scan_state['dist'])
            fb = nav.getFeedback()
            remaining = fb.distance_remaining if fb else float('nan')
            recoveries = fb.number_of_recoveries if fb else recoveries

            # Stuck check: has the robot moved or turned since the anchor pose?
            if anchor is None:
                anchor, anchor_t = pose, now
            turned = abs((pose[2] - anchor[2] + 180.0) % 360.0 - 180.0)
            if math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) > STUCK_MOVE_M \
                    or turned > STUCK_TURN_DEG:
                anchor, anchor_t, stuck_now = pose, now, False
            elif now - anchor_t > STUCK_AFTER_S and not stuck_now:
                stuck_now = True
                stuck_events += 1
                print(f'    !! STUCK at ({pose[0]:.2f}, {pose[1]:.2f}) heading {pose[2]:.0f} deg: '
                      f'no movement for {STUCK_AFTER_S:.0f} s; nearest obstacle '
                      f'{scan_state["dist"]:.2f} m at {scan_state["bearing"]:.0f} deg '
                      f'(0 = ahead, +90 = left)', flush=True)

            if now - last_status >= STATUS_PERIOD_S:
                last_status = now
                print(f'    t={now:5.1f}s pos=({pose[0]:5.2f}, {pose[1]:5.2f}) '
                      f'heading={pose[2]:4.0f} remaining={remaining:4.2f}m '
                      f'recoveries={recoveries} nearest_obstacle={scan_state["dist"]:.2f}m'
                      f'{"  [STUCK]" if stuck_now else ""}', flush=True)
                trail.writerow([name, f'{now:.1f}', f'{pose[0]:.3f}', f'{pose[1]:.3f}',
                                f'{pose[2]:.0f}', f'{remaining:.2f}', recoveries,
                                f'{scan_state["dist"]:.3f}', f'{scan_state["bearing"]:.0f}',
                                int(stuck_now)])
        result = nav.getResult()
    else:
        result = TaskResult.FAILED
    elapsed = sim_s()

    pose = robot_pose(nav, tf_buffer)
    dist = math.hypot(pose[0] - x, pose[1] - y) if pose else float('nan')
    nav2_success = result == TaskResult.SUCCEEDED and not timed_out
    reached = nav2_success and dist <= DIST_TOL_M
    if timed_out:
        outcome = 'TIMEOUT'
    elif nav2_success and not reached:
        outcome = 'FALSE_SUCCESS'   # Nav2 said "succeeded" but the robot is not at the goal
    else:
        outcome = result.name
    # An unreachable goal passes only if Nav2 did not claim success.
    passed = reached if expect == 'succeed' else not nav2_success
    print(f'  {name:22s} expect={expect:7s} result={outcome:13s} time={elapsed:6.1f}s '
          f'dist_to_goal={dist:5.2f}m recoveries={recoveries} stuck={stuck_events} '
          f'-> {"PASS" if passed else "FAIL"}', flush=True)
    return [name, f'{x:.2f}', f'{y:.2f}', f'{yaw_deg:.0f}', expect, outcome,
            f'{elapsed:.1f}', f'{dist:.3f}', recoveries, stuck_events,
            f'{min_obstacle:.3f}', 'PASS' if passed else 'FAIL']


def save(path, rows):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)


def main():
    if len(sys.argv) not in (2, 5) or (len(sys.argv) == 5 and sys.argv[2] != '--map-starts-at'):
        sys.exit('usage: nav_goal_test.py <output.csv> [--map-starts-at <world_x> <world_y>]')
    out_path = sys.argv[1]
    goals = GOALS
    if len(sys.argv) == 5:
        ox, oy = float(sys.argv[3]), float(sys.argv[4])
        goals = [(name, x - ox, y - oy, yaw, expect) for name, x, y, yaw, expect in GOALS]
        print(f'Map starts at world ({ox:.2f}, {oy:.2f}): goals shifted by ({-ox:.2f}, {-oy:.2f})',
              flush=True)
    trail_path = out_path[:-4] + '_trail.csv' if out_path.endswith('.csv') else out_path + '_trail'

    rclpy.init()
    nav = BasicNavigator(node_name='nav_goal_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)
    nav.create_subscription(LaserScan, 'scan', on_scan, qos_profile_sensor_data)

    # SLAM Toolbox is not a lifecycle node in Humble, so wait for bt_navigator only.
    wait_for_nav2(nav)
    # Goal times are measured on the simulation clock: wait until this node has received it
    # (it reads 0 until the first /clock message arrives).
    while rclpy.ok() and nav.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(nav, timeout_sec=0.1)

    start_pose = robot_pose(nav, tf_buffer, timeout_s=30.0)
    if start_pose is None:
        sys.exit('No map -> base_footprint transform: is SLAM (Part 3) running?')
    print(f'Saved start pose: x={start_pose[0]:.2f} y={start_pose[1]:.2f} '
          f'yaw={start_pose[2]:.0f} deg', flush=True)

    rows = []
    interrupted = False
    with open(trail_path, 'w', newline='') as trail_file:
        trail = csv.writer(trail_file)
        trail.writerow(TRAIL_HEADER)
        try:
            for goal in goals + [('return_to_start', *start_pose, 'succeed')]:
                rows.append(run_goal(nav, tf_buffer, trail, *goal))
                save(out_path, rows)
                trail_file.flush()
        except KeyboardInterrupt:
            interrupted = True
            print('\nInterrupted: cancelling the active goal ...', flush=True)
            try:
                nav.cancelTask()
            except Exception as exc:  # the goal may already be finished
                print(f'  cancel not confirmed: {exc}', flush=True)
            save(out_path, rows)

    passed = sum(1 for r in rows if r[-1] == 'PASS')
    total = len(goals) + 1
    print(f'\n{passed}/{total} checks passed'
          f'{" (run interrupted, " + str(len(rows)) + " goals finished)" if interrupted else ""}. '
          f'Results: {out_path}  Trail: {trail_path}', flush=True)
    nav.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if passed == total and not interrupted else 1)


if __name__ == '__main__':
    main()
