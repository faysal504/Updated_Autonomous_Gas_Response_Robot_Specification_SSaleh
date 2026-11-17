#!/usr/bin/env python3
"""Test: the robot drives out, a new obstacle is put on its path, the robot drives back.

1. Drive from the start to goal B with Nav2 (the map now holds this path).
2. Spawn a new obstacle (default: models/test_chair, four thin legs) in Gazebo at the given
   world position, on the path just driven, where the robot at B cannot see it.
3. Drive back to the start. Every global plan (/plan) is checked: does it pass within
   `clearance` of the obstacle? The true pose (/odom_ground_truth) gives the closest distance
   the robot body came to the obstacle centre.

Positions are world coordinates; the map starts at the robot's start pose, heading 0
(--map-starts-at, as with Hector).

Usage (development PC; Part 1 odom:=none, Part 3 Hector odom:=hector, Part 4 running):
  python3 scripts/new_obstacle_return_test.py <out.csv> --map-starts-at <sx> <sy> \\
      --goal <bx> <by> --obstacle <ox> <oy> [--clearance 0.35]
"""

import argparse
import csv
import math
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry, Path
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

LEG_TIMEOUT_S = 180.0


def pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--map-starts-at', nargs=2, type=float, required=True)
    ap.add_argument('--goal', nargs=2, type=float, required=True)
    ap.add_argument('--obstacle', nargs=2, type=float, required=True)
    ap.add_argument('--clearance', type=float, default=0.35)
    ap.add_argument('--model', default=os.path.join(
        get_package_share_directory('gas_robot_bringup'), 'models', 'test_chair', 'model.sdf'))
    a = ap.parse_args()
    sx, sy = a.map_starts_at
    ox_m, oy_m = a.obstacle[0] - sx, a.obstacle[1] - sy        # obstacle in map coordinates

    rclpy.init()
    nav = BasicNavigator(node_name='new_obstacle_return_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    st = {'phase': 'out', 'plans': [], 'min_dist': float('inf'), 'true': None}

    def on_plan(msg):
        if not msg.poses:
            return
        d = min(math.hypot(p.pose.position.x - ox_m, p.pose.position.y - oy_m) for p in msg.poses)
        st['plans'].append((st['phase'], nav.get_clock().now().nanoseconds * 1e-9, d))

    def on_true(msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        st['true'] = (x, y)
        if st['phase'] == 'back':
            st['min_dist'] = min(st['min_dist'], math.hypot(x - a.obstacle[0], y - a.obstacle[1]))

    nav.create_subscription(Path, 'plan', on_plan, 10)
    nav.create_subscription(Odometry, 'odom_ground_truth', on_true, qos_profile_sensor_data)
    nav.waitUntilNav2Active(localizer='bt_navigator')
    while nav.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(nav, timeout_sec=0.1)

    def drive(x_m, y_m, yaw):
        t0 = nav.get_clock().now().nanoseconds * 1e-9
        nav.goToPose(pose(nav, x_m, y_m, yaw))
        while not nav.isTaskComplete():
            if nav.get_clock().now().nanoseconds * 1e-9 - t0 > LEG_TIMEOUT_S:
                nav.cancelTask()
                break
            time.sleep(0.1)
        res = nav.getResult()
        name = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.FAILED: 'FAILED',
                TaskResult.CANCELED: 'CANCELED'}.get(res, str(res))
        return name, nav.get_clock().now().nanoseconds * 1e-9 - t0

    bx, by = a.goal[0] - sx, a.goal[1] - sy
    print(f'leg 1: start -> B world ({a.goal[0]}, {a.goal[1]})', flush=True)
    r1, t1 = drive(bx, by, math.atan2(by, bx))
    print(f'   {r1} in {t1:.1f} s', flush=True)

    # spawn the obstacle where the robot drove, out of its sight
    cli = nav.create_client(SpawnEntity, '/spawn_entity')
    cli.wait_for_service(timeout_sec=10.0)
    req = SpawnEntity.Request()
    req.name = 'new_obstacle'
    req.xml = open(a.model).read()
    req.initial_pose.position.x, req.initial_pose.position.y = a.obstacle
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(nav, fut, timeout_sec=10.0)
    ok = fut.result() is not None and fut.result().success
    print(f'obstacle spawned at world ({a.obstacle[0]}, {a.obstacle[1]}): {ok}', flush=True)
    time.sleep(1.0)

    st['phase'] = 'back'
    print('leg 2: B -> start (the way back passes the new obstacle)', flush=True)
    r2, t2 = drive(0.0, 0.0, math.atan2(-by, -bx))
    print(f'   {r2} in {t2:.1f} s', flush=True)

    back = [p for p in st['plans'] if p[0] == 'back']
    crossing = [p for p in back if p[2] < a.clearance]
    t_first = back[0][1] if back else 0.0
    t_clear = next((p[1] for p in back if p[2] >= a.clearance and any(q[1] < p[1] for q in crossing)),
                   None)
    print(f'plans on the way back: {len(back)}; through the obstacle (< {a.clearance} m from its '
          f'centre): {len(crossing)}; first plan around it '
          f'{"%.1f s after the first plan" % (t_clear - t_first) if t_clear else "n/a"}; '
          f'closest true distance robot centre - obstacle centre {st["min_dist"]:.2f} m', flush=True)
    with open(a.out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['leg1', 'leg1_s', 'obstacle_spawned', 'leg2', 'leg2_s', 'plans_back',
                    'plans_through_obstacle', 'replan_after_s', 'min_dist_robot_obstacle_m'])
        w.writerow([r1, f'{t1:.1f}', ok, r2, f'{t2:.1f}', len(back), len(crossing),
                    f'{t_clear - t_first:.1f}' if t_clear else '', f'{st["min_dist"]:.2f}'])
    print(f'TEST {"PASS" if r1 == r2 == "SUCCEEDED" and ok else "FAIL"}', flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
