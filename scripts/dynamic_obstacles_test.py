#!/usr/bin/env python3
"""Patrol test with obstacles that appear, move and disappear between the legs.

Reads a scenario (scripts/scenarios/*.yaml): a start pose and a list of legs; before a leg,
chairs (models/test_chair) are spawned or deleted in Gazebo. For every leg it records the Nav2
result and time, how many global plans passed through each chair present (closer than
`clearance` to its centre), and the closest true distance (/odom_ground_truth) between the
robot centre and each chair. At the end it reads /map and reports, for every place where a
chair stands or stood, whether the map shows it as occupied, free or unknown - a removed chair
must disappear from the map once the robot has seen its place again.

Positions are world coordinates; the map starts at the robot's start pose, heading 0 (Hector).

Usage (development PC; Part 1 odom:=none world:=<scenario world> x_pose/y_pose = start,
Part 3 Hector odom:=hector, Part 4 Nav2):
  python3 scripts/dynamic_obstacles_test.py scripts/scenarios/house_chairs.yaml <out.csv>
"""

import csv
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

CLEARANCE = 0.35        # a plan closer than this to a chair centre goes "through" the chair
LEG_TIMEOUT_S = 180.0
LEG_OFFSETS = [(0.2, 0.2), (0.2, -0.2), (-0.2, 0.2), (-0.2, -0.2)]   # test_chair legs


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    sc = yaml.safe_load(open(sys.argv[1]))
    out_path = sys.argv[2]
    sx, sy = sc['start']
    model_xml = open(os.path.join(get_package_share_directory('gas_robot_bringup'),
                                  'models', 'test_chair', 'model.sdf')).read()

    rclpy.init()
    nav = BasicNavigator(node_name='dynamic_obstacles_test')
    nav.set_parameters([Parameter('use_sim_time', value=True)])
    chairs = {}          # name -> (x, y) world, present now
    all_places = []      # (name, x, y, still_there)
    st = {'leg': 0, 'plans': {}, 'mind': {}, 'map': None}

    def on_plan(msg):
        if not msg.poses or not chairs:
            return
        rec = st['plans'].setdefault(st['leg'], {})
        for name, (cx, cy) in chairs.items():
            d = min(math.hypot(p.pose.position.x - (cx - sx), p.pose.position.y - (cy - sy))
                    for p in msg.poses)
            n_all, n_thr = rec.get(name, (0, 0))
            rec[name] = (n_all + 1, n_thr + (d < CLEARANCE))

    def on_true(msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        rec = st['mind'].setdefault(st['leg'], {})
        for name, (cx, cy) in chairs.items():
            rec[name] = min(rec.get(name, float('inf')), math.hypot(x - cx, y - cy))

    nav.create_subscription(Path, 'plan', on_plan, 10)
    nav.create_subscription(Odometry, 'odom_ground_truth', on_true, qos_profile_sensor_data)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    nav.create_subscription(OccupancyGrid, 'map', lambda m: st.__setitem__('map', m), map_qos)
    spawn = nav.create_client(SpawnEntity, '/spawn_entity')
    delete = nav.create_client(DeleteEntity, '/delete_entity')
    nav.waitUntilNav2Active(localizer='bt_navigator')
    while nav.get_clock().now().nanoseconds == 0:
        rclpy.spin_once(nav, timeout_sec=0.1)

    def call(cli, req):
        cli.wait_for_service(timeout_sec=10.0)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(nav, fut, timeout_sec=10.0)
        return fut.result() is not None and fut.result().success

    def act(a):
        if 'spawn' in a:
            req = SpawnEntity.Request()
            req.name, req.xml = a['spawn'], model_xml
            req.initial_pose.position.x, req.initial_pose.position.y = a['at']
            ok = call(spawn, req)
            if ok:
                chairs[a['spawn']] = tuple(a['at'])
            return f'spawn {a["spawn"]} at {tuple(a["at"])}: {ok}'
        req = DeleteEntity.Request()
        req.name = a['delete']
        ok = call(delete, req)
        if ok and a['delete'] in chairs:
            x, y = chairs.pop(a['delete'])
            all_places.append((a['delete'], x, y, False))
        return f'delete {a["delete"]}: {ok}'

    rows = []
    prev = (sx, sy)
    for k, leg in enumerate(sc['legs'], 1):
        for a in leg.get('before', []):
            print(f'   {act(a)}', flush=True)
        if leg.get('before'):
            time.sleep(1.0)
        tx, ty = (sx, sy) if leg['to'] == 'start' else tuple(leg['to'])
        yaw = math.atan2(ty - prev[1], tx - prev[0])
        st['leg'] = k
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = tx - sx, ty - sy
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        print(f'leg {k}/{len(sc["legs"])}: to world ({tx}, {ty}); chairs: '
              f'{", ".join(f"{n} {c}" for n, c in chairs.items()) or "none"}', flush=True)
        t0 = nav.get_clock().now().nanoseconds * 1e-9
        nav.goToPose(p)
        while not nav.isTaskComplete():
            if nav.get_clock().now().nanoseconds * 1e-9 - t0 > LEG_TIMEOUT_S:
                nav.cancelTask()
                break
            time.sleep(0.1)
        res = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.FAILED: 'FAILED',
               TaskResult.CANCELED: 'CANCELED'}.get(nav.getResult(), 'UNKNOWN')
        dt = nav.get_clock().now().nanoseconds * 1e-9 - t0
        plans = st['plans'].get(k, {})
        mind = st['mind'].get(k, {})
        info = '; '.join(f'{n}: {plans.get(n, (0, 0))[1]}/{plans.get(n, (0, 0))[0]} plans through, '
                         f'closest {mind.get(n, float("inf")):.2f} m' for n in chairs)
        print(f'   {res} in {dt:.1f} s{"; " + info if info else ""}', flush=True)
        rows.append([k, tx, ty, res, f'{dt:.1f}', info])
        prev = (tx, ty)

    # map check at every place where a chair stands or stood
    end = time.monotonic() + 10
    while st['map'] is None and time.monotonic() < end:
        rclpy.spin_once(nav, timeout_sec=0.2)
    places = all_places + [(n, x, y, True) for n, (x, y) in chairs.items()]
    map_rows = []
    if st['map'] is not None:
        g = st['map']
        for name, x, y, there in places:
            vals = []
            for dx, dy in LEG_OFFSETS:
                c = int((x + dx - sx - g.info.origin.position.x) / g.info.resolution)
                r = int((y + dy - sy - g.info.origin.position.y) / g.info.resolution)
                cells = [g.data[(r + j) * g.info.width + (c + i)]
                         for i in (-1, 0, 1) for j in (-1, 0, 1)]   # 3x3 around each leg
                vals.append('occupied' if max(cells) > 50 else
                            'free' if all(0 <= v <= 50 for v in cells) else 'unknown')
            state = 'present' if there else 'removed'
            ok = (all(v == 'occupied' for v in vals) if there else
                  not any(v == 'occupied' for v in vals))
            print(f'map at {name} ({x}, {y}) [{state}]: legs {vals} -> {"OK" if ok else "WRONG"}',
                  flush=True)
            map_rows.append([name, x, y, state, ' '.join(vals), 'OK' if ok else 'WRONG'])

    with open(out_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['leg', 'world_x', 'world_y', 'result', 'time_s', 'chairs'])
        w.writerows(rows)
        w.writerow([])
        w.writerow(['map_place', 'x', 'y', 'chair', 'leg_cells', 'verdict'])
        w.writerows(map_rows)
    ok = sum(r[3] == 'SUCCEEDED' for r in rows)
    print(f'TEST DONE: {ok}/{len(rows)} legs succeeded; map places '
          f'{sum(m[5] == "OK" for m in map_rows)}/{len(map_rows)} OK', flush=True)
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
